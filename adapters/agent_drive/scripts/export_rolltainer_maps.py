#!/usr/bin/env python3
"""Write paired localization and SURGE inputs for the axis-aligned rolltainer room."""
from __future__ import annotations

import argparse
import hashlib
import math
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts/generators"))
from generate_world_map import (  # noqa: E402
    DEFAULT_MOVABLE_KEYWORDS,
    _compose_planar,
    _parse_pose,
    _sample_box_2d,
    _sample_cylinder_2d,
    is_movable_or_excluded_model,
)

STEP_M = 0.025
SCAN_Z_M = 0.120
WORLD = ROOT / "worlds/rolltainer/rolltainer_real_rack.sdf"


def pose(element):
    p = _parse_pose(element)
    if p[3] or p[4] or (element.find("pose") is not None and element.find("pose").attrib):
        raise ValueError("Only upright poses in the parent frame are supported")
    return p


def intervals(lo, hi):
    n = math.ceil((hi - lo) / STEP_M)
    for i in range(n + 1):
        yield lo + (hi - lo) * i / n


def room_clouds(world, scan_z_m: float = SCAN_Z_M):
    """Use the same static geometry for both clouds. Keep the floor inside the room."""
    if world.findall("include") or world.findall("model/model") or world.findall("model/include"):
        raise ValueError("Expand the room before exporting")
    walls = {}
    floor = False
    planar, scene = set(), set()
    for model in world.findall("model"):
        name = (model.get("name") or "").strip()
        if name == "ground_plane":
            if model.findtext("static", "false").strip() not in ("true", "1"):
                continue
        elif is_movable_or_excluded_model(model, name, DEFAULT_MOVABLE_KEYWORDS):
            continue
        for link in model.findall("link"):
            base = _compose_planar(pose(model), pose(link))
            for col in link.findall("collision"):
                x, y, z, _, _, yaw = _compose_planar(base, pose(col))
                geom = col.find("geometry")
                if model.get("name") == "ground_plane":
                    if z or geom.findtext("plane/normal", "").split() != ["0", "0", "1"]:
                        raise ValueError("Expected a horizontal floor at zero")
                    floor = True
                    continue
                if geom.find("box") is not None:
                    sx, sy, height = map(float, geom.findtext("box/size").split())
                    if not all(math.isfinite(v) and v > 0.001 for v in (sx, sy, height)):
                        raise ValueError("Invalid box size")
                    if model.get("name") == "room_walls":
                        if yaw:
                            raise ValueError("Room walls must be axis aligned")
                        walls[col.get("name")] = (x, y, sx, sy)
                    planar_outline = _sample_box_2d(x, y, yaw, sx, sy, 0.005)
                    # Keep float32 box faces 0.5 mm inside the solid so the 10 cm
                    # floor grid and 5 cm obstacle voxels agree at exact boundaries.
                    scene_outline = _sample_box_2d(x, y, yaw, sx - 0.001, sy - 0.001, STEP_M)
                elif geom.find("cylinder") is not None:
                    radius = float(geom.findtext("cylinder/radius"))
                    height = float(geom.findtext("cylinder/length"))
                    if not all(math.isfinite(v) and v > 0 for v in (radius, height)):
                        raise ValueError("Invalid cylinder size")
                    planar_outline = _sample_cylinder_2d(x, y, radius, 0.005)
                    scene_outline = _sample_cylinder_2d(x, y, radius, STEP_M)
                else:
                    raise ValueError(f"Unsupported static collision in {model.get('name')}")
                bottom, top = z - height / 2, z + height / 2
                if bottom <= scan_z_m <= top:
                    planar.update((round(a, 4), round(b, 4), 0.0) for a, b in planar_outline)
                heights = list(intervals(bottom, top))
                scene.update((round(a, 4), round(b, 4), round(c, 4))
                             for a, b in scene_outline for c in heights)
    if not floor or set(walls) != {"north_col", "south_col", "west_col", "east_col"}:
        raise ValueError("Expected the four rolltainer room walls and floor")
    north, south = walls["north_col"], walls["south_col"]
    east, west = walls["east_col"], walls["west_col"]
    xmin, xmax = south[0] + south[2]/2, north[0] - north[2]/2
    ymin, ymax = west[1] + west[3]/2, east[1] - east[3]/2
    if xmin >= xmax or ymin >= ymax or not planar:
        raise ValueError("Invalid room bounds or empty LiDAR slice")
    scene.update((round(x, 4), round(y, 4), 0.0)
                 for x in intervals(xmin, xmax) for y in intervals(ymin, ymax))
    return planar, scene


def write_cloud(path, points):
    count = len(points)
    header = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {count}\nDATA binary\n")
    xyz = struct.Struct("<fff")
    with path.open("xb") as f:
        f.write(header.encode("ascii"))
        f.writelines(xyz.pack(*p) for p in sorted(points))
    print(f"{path.name}   {count} points")


def export(world_path, out, scan_z_m: float = SCAN_Z_M):
    if not (math.isfinite(scan_z_m) and scan_z_m > 0.0):
        raise ValueError(f"Invalid scan_z_m: {scan_z_m!r}")
    raw = world_path.read_bytes()
    world = ET.fromstring(raw).find("world")
    if world is None:
        raise ValueError("No world in SDF")
    planar, scene = room_clouds(world, scan_z_m=scan_z_m)
    out.mkdir(parents=True, exist_ok=False)
    write_cloud(out / f"{out.name}_2d.pcd", planar)
    write_cloud(out / f"{out.name}.pcd", scene)
    (out / "world.sha256").write_text(f"{hashlib.sha256(raw).hexdigest()}  {world_path.name}\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", type=Path, default=WORLD)
    parser.add_argument("--scan-z", type=float, default=SCAN_Z_M, help=f"LiDAR slice height in metres (default: {SCAN_Z_M})")
    parser.add_argument("output", type=Path, help="New folder named after the map")
    args = parser.parse_args()
    export(args.world, args.output, scan_z_m=args.scan_z)
