#!/usr/bin/env python3
"""Deterministic 2D PCD map generator (and CLI wrapper for rolltainer world presets) for Gazebo Sim.

Zero external dependencies (Python stdlib only). Derives a deterministic ASCII PCD v0.7 static room
map from a world SDF's static collision primitives (excluding ground_plane and rolltainer* models)
so no map file is ever committed to git and repeated launches produce byte-identical map.pcd files.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import sys
import xml.etree.ElementTree as ET

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_PARENT_1 = os.path.abspath(os.path.join(_SCRIPT_DIR, ".."))
_PARENT_2 = os.path.abspath(os.path.join(_SCRIPT_DIR, "..", ".."))
_WORLDS_DIR = os.path.join(_PARENT_1, "worlds") if os.path.isdir(os.path.join(_PARENT_1, "worlds")) else os.path.join(_PARENT_2, "worlds")
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from rolltainer_world_gen import (  # noqa: E402
    CART_PRESETS,
    DEFAULT_PARKED_ROW,
    DEFAULT_PARKED_ROW_GAP_M,
    NAMED_POSES,
    SWIVEL_PATTERNS,
    CartPreset,
    get_cart_preset,
    get_named_pose,
    render_parked_row_world_sdf,
    render_rolltainer_pose_launch_args,
    render_rolltainer_pose_world_sdf,
    render_rolltainer_tool_yaml,
    render_rolltainer_world_sdf,
)


def _local_tag(tag: str) -> str:
    return tag.rsplit("}", 1)[1] if "}" in tag else tag


def _parse_pose(elem: ET.Element) -> tuple[float, float, float, float, float, float]:
    for child in elem:
        if _local_tag(child.tag) == "pose" and child.text:
            vals = [float(v) for v in child.text.strip().split()]
            if len(vals) == 6 and all(math.isfinite(v) for v in vals):
                return (vals[0], vals[1], vals[2], vals[3], vals[4], vals[5])
            raise ValueError(f"invalid <pose> '{child.text.strip()}' (expected 6 finite numbers)")
    return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def _compose_planar(
    a: tuple[float, float, float, float, float, float],
    b: tuple[float, float, float, float, float, float],
) -> tuple[float, float, float, float, float, float]:
    ca, sa = math.cos(a[5]), math.sin(a[5])
    x = a[0] + ca * b[0] - sa * b[1]
    y = a[1] + sa * b[0] + ca * b[1]
    z = a[2] + b[2]
    return (x, y, z, a[3] + b[3], a[4] + b[4], a[5] + b[5])


def _sample_box_2d(
    cx: float, cy: float, yaw: float, sx: float, sy: float, step_m: float
) -> list[tuple[float, float]]:
    hx, hy = sx * 0.5, sy * 0.5
    c, s = math.cos(yaw), math.sin(yaw)
    pts: list[tuple[float, float]] = []

    def add_seg(x0: float, y0: float, x1: float, y1: float) -> None:
        dist = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(math.ceil(dist / step_m)))
        for k in range(n):
            t = k / float(n)
            lx = x0 + t * (x1 - x0)
            ly = y0 + t * (y1 - y0)
            pts.append((cx + c * lx - s * ly, cy + s * lx + c * ly))

    add_seg(-hx, -hy, hx, -hy)
    add_seg(hx, -hy, hx, hy)
    add_seg(hx, hy, -hx, hy)
    add_seg(-hx, hy, -hx, -hy)
    return pts


def _sample_cylinder_2d(cx: float, cy: float, radius: float, step_m: float) -> list[tuple[float, float]]:
    n = max(16, int(math.ceil(2.0 * math.pi * radius / step_m)))
    return [
        (cx + radius * math.cos(2.0 * math.pi * k / n), cy + radius * math.sin(2.0 * math.pi * k / n))
        for k in range(n)
    ]


def generate_map_pcd_from_world(
    world_sdf_path: str,
    out_pcd_path: str,
    slice_z_m: float = 0.120,
    step_m: float = 0.005,
    exclude_prefixes: tuple[str, ...] = ("ground_plane", "rolltainer"),
) -> int:
    """Sample static world SDF primitives intersecting slice_z_m into a deterministic ASCII PCD v0.7 file."""
    if not math.isfinite(slice_z_m) or abs(slice_z_m) > 10.0:
        raise ValueError(f"slice_z_m={slice_z_m} must be finite and within [-10.0, 10.0] m")
    if not math.isfinite(step_m) or step_m < 0.001 or step_m > 1.0:
        raise ValueError(f"step_m={step_m} must be finite and within [0.001, 1.0] m")
    tree = ET.parse(world_sdf_path)
    root = tree.getroot()
    world_el = next((e for e in root.iter() if _local_tag(e.tag) == "world"), None)
    if world_el is None:
        raise ValueError(f"no <world> element found in {world_sdf_path}")

    quantized: set[tuple[int, int]] = set()
    for model in world_el:
        if _local_tag(model.tag) != "model":
            continue
        name = (model.attrib.get("name") or "").strip()
        if any(name == p or name.startswith(p) for p in exclude_prefixes):
            continue
        m_pose = _parse_pose(model)
        for link in model:
            if _local_tag(link.tag) != "link":
                continue
            l_pose = _compose_planar(m_pose, _parse_pose(link))
            for col in link:
                if _local_tag(col.tag) != "collision":
                    continue
                c_pose = _compose_planar(l_pose, _parse_pose(col))
                geom = next((g for g in col if _local_tag(g.tag) == "geometry"), None)
                if geom is None:
                    continue
                for shape in geom:
                    tag = _local_tag(shape.tag)
                    if tag == "box":
                        size_el = next((e for e in shape if _local_tag(e.tag) == "size"), None)
                        if size_el is None or not size_el.text:
                            continue
                        sx, sy, sz = (float(v) for v in size_el.text.strip().split())
                        if not all(math.isfinite(v) and v > 0.0 for v in (sx, sy, sz)):
                            raise ValueError(f"non-positive/non-finite <box><size>: {size_el.text.strip()}")
                        if not (c_pose[2] - sz * 0.5 <= slice_z_m <= c_pose[2] + sz * 0.5):
                            continue
                        for x, y in _sample_box_2d(c_pose[0], c_pose[1], c_pose[5], sx, sy, step_m):
                            quantized.add((int(round(x * 10000.0)), int(round(y * 10000.0))))
                    elif tag == "cylinder":
                        r_el = next((e for e in shape if _local_tag(e.tag) == "radius"), None)
                        l_el = next((e for e in shape if _local_tag(e.tag) == "length"), None)
                        if r_el is None or l_el is None or not r_el.text or not l_el.text:
                            continue
                        rad, length = float(r_el.text.strip()), float(l_el.text.strip())
                        if not (math.isfinite(rad) and rad > 0.0 and math.isfinite(length) and length > 0.0):
                            raise ValueError(f"non-positive/non-finite <cylinder> radius={rad} length={length}")
                        if not (c_pose[2] - length * 0.5 <= slice_z_m <= c_pose[2] + length * 0.5):
                            continue
                        for x, y in _sample_cylinder_2d(c_pose[0], c_pose[1], rad, step_m):
                            quantized.add((int(round(x * 10000.0)), int(round(y * 10000.0))))

    ordered = sorted(quantized)
    if not ordered:
        raise ValueError(f"no static room collision primitives intersect slice_z_m={slice_z_m} in {world_sdf_path}")

    parent = os.path.dirname(os.path.abspath(out_pcd_path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(out_pcd_path, "w", encoding="ascii", newline="\n") as fh:
        fh.write(
            "# .PCD v0.7 - Point Cloud Data file format\n"
            "VERSION 0.7\n"
            "FIELDS x y z\n"
            "SIZE 4 4 4\n"
            "TYPE F F F\n"
            "COUNT 1 1 1\n"
            f"WIDTH {len(ordered)}\n"
            "HEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {len(ordered)}\n"
            "DATA ascii\n"
        )
        for qx, qy in ordered:
            fh.write(f"{qx / 10000.0:.4f} {qy / 10000.0:.4f} 0.0000\n")
    return len(ordered)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cart", "--preset", dest="cart", choices=sorted(CART_PRESETS), default=None,
                        help="Rolltainer preset name (default: reference)")
    parser.add_argument("--pose", choices=sorted(NAMED_POSES), default="",
                        help="Named entry/carry pose (e.g. rack_long_entry_start, <preset>_long_entry_start, rack_on_deck_turn)")
    parser.add_argument("--row", default="",
                        help="Render a parked row of mixed presets: 'default' or comma-separated preset names")
    parser.add_argument("--row-gap", type=float, default=DEFAULT_PARKED_ROW_GAP_M,
                        help="Outer-to-outer gap [m] between adjacent rolltainers in --row (default: 0.30)")
    parser.add_argument("--caster-z-offset", type=float, default=0.0,
                        help="Vertical offset [m] applied to the rolltainer (0 = standing on floor)")
    parser.add_argument("--swivel-pattern", choices=SWIVEL_PATTERNS, default=None,
                        help="Named caster swivel pattern (all-aligned, all-inward, all-outward, mixed)")
    parser.add_argument("--swivel-yaws", default="",
                        help="Four comma-separated caster swivel yaws [rad] (c0,c1,c2,c3)")
    parser.add_argument("--swivel-seed", type=int, default=None,
                        help="Deterministic RNG seed for 4 random independent caster swivel yaws")
    parser.add_argument("--write-world", default="", help="Write generated primitive-only SDF world to this path")
    parser.add_argument("--write-launch-args", default="",
                        help="Write ros2 launch args (spawn_x/y/z/yaw, initial_lift_height_m) for --pose")
    parser.add_argument("--write-tool-yaml", default="",
                        help="Write matching rolltainer_pose/config.yaml to this path")
    parser.add_argument("--world", default="", help="Input world SDF basename (under worlds/) or host path")
    parser.add_argument("--write-map", default="", help="Write deterministic static 2D ASCII PCD map to this path")
    parser.add_argument("--write-nodes", default="",
                        help="Copy validated companion <world>_nodes.json (if present) to this path")
    parser.add_argument("--slice-z", type=float, default=0.120, help="LiDAR scan-plane slice height [m]")
    parser.add_argument("--step-m", type=float, default=0.005, help="Map boundary point spacing [m]")
    args = parser.parse_args()

    explicit_preset = args.cart
    if args.row and (args.pose or explicit_preset):
        parser.error("--row cannot be combined with --pose or --preset/--cart")
    if args.pose:
        pose_spec = get_named_pose(args.pose)
        preset: CartPreset = get_cart_preset(explicit_preset or pose_spec.preset_name)
    else:
        pose_spec = None
        preset = get_cart_preset(explicit_preset or "reference")
    did_work = False

    swivel_yaws = None
    if args.swivel_yaws:
        parts = [p.strip() for p in args.swivel_yaws.split(",")]
        if len(parts) != 4:
            parser.error("--swivel-yaws requires exactly 4 comma-separated radian values")
        try:
            swivel_yaws = tuple(float(p) for p in parts)
        except ValueError as exc:
            parser.error(f"invalid --swivel-yaws: {exc}")

    if args.write_world:
        if args.row:
            row_names = DEFAULT_PARKED_ROW if args.row == "default" else tuple(
                p.strip() for p in args.row.split(",") if p.strip()
            )
            sdf = render_parked_row_world_sdf(
                preset_names=row_names,
                gap_m=args.row_gap,
                swivel_pattern=args.swivel_pattern,
                swivel_seed=args.swivel_seed,
            )
        elif pose_spec is not None:
            sdf = render_rolltainer_pose_world_sdf(
                pose_spec.name,
                swivel_yaws_rad=swivel_yaws,
                swivel_pattern=args.swivel_pattern,
                swivel_seed=args.swivel_seed,
                preset_name=explicit_preset,
            )
        else:
            sdf = render_rolltainer_world_sdf(
                preset,
                caster_z_offset_m=args.caster_z_offset,
                swivel_yaws_rad=swivel_yaws,
                swivel_pattern=args.swivel_pattern,
                swivel_seed=args.swivel_seed,
            )
        parent = os.path.dirname(os.path.abspath(args.write_world))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(args.write_world, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(sdf)
        did_work = True

    if args.write_launch_args:
        if pose_spec is None:
            parser.error("--write-launch-args requires --pose")
        parent = os.path.dirname(os.path.abspath(args.write_launch_args))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(args.write_launch_args, "w", encoding="utf-8", newline="\n") as fh:
            fh.write("\n".join(render_rolltainer_pose_launch_args(pose_spec.name)) + "\n")
        did_work = True

    if args.write_tool_yaml:
        parent = os.path.dirname(os.path.abspath(args.write_tool_yaml))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(args.write_tool_yaml, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(render_rolltainer_tool_yaml(preset))
        did_work = True

    resolved_world = ""
    if args.world:
        if os.path.isfile(args.world):
            resolved_world = os.path.abspath(args.world)
        elif "\\" not in args.world and ".." not in args.world.split("/") and os.path.isfile(os.path.join(_WORLDS_DIR, args.world)):
            resolved_world = os.path.join(_WORLDS_DIR, args.world)
        elif "/" not in args.world and "\\" not in args.world:
            matches = [
                os.path.join(_WORLDS_DIR, entry, args.world)
                for entry in sorted(os.listdir(_WORLDS_DIR))
                if os.path.isdir(os.path.join(_WORLDS_DIR, entry))
                and os.path.isfile(os.path.join(_WORLDS_DIR, entry, args.world))
            ]
            if len(matches) == 1:
                resolved_world = matches[0]
        if not resolved_world:
            print(f"[generate_world_map] REFUSED: world SDF '{args.world}' not found", file=sys.stderr)
            return 2

    if args.write_map:
        world_in = resolved_world or args.write_world
        if not world_in:
            parser.error("--write-map requires --world (or --write-world)")
        n_pts = generate_map_pcd_from_world(world_in, args.write_map, slice_z_m=args.slice_z, step_m=args.step_m)
        print(f"MAP_GENERATED: points={n_pts} slice_z={args.slice_z:.3f} path={args.write_map}")
        did_work = True

    if args.write_nodes:
        world_ref = resolved_world or args.write_world
        if not world_ref:
            parser.error("--write-nodes requires --world (or --write-world)")
        dst_nodes = args.write_nodes
        if os.path.lexists(dst_nodes):
            os.unlink(dst_nodes)
        stem = os.path.splitext(os.path.basename(world_ref))[0]
        src_nodes = os.path.join(os.path.dirname(os.path.abspath(world_ref)), f"{stem}_nodes.json")
        if os.path.lexists(src_nodes):
            if not os.path.isfile(src_nodes):
                print(f"[generate_world_map] REFUSED: nav graph '{src_nodes}' is not a regular readable file", file=sys.stderr)
                return 2
            try:
                with open(src_nodes, encoding="utf-8") as fh:
                    raw = fh.read()
            except (OSError, UnicodeDecodeError) as exc:
                print(f"[generate_world_map] REFUSED: cannot read nav graph '{src_nodes}': {exc}", file=sys.stderr)
                return 2
            if not raw.strip():
                print(f"[generate_world_map] REFUSED: nav graph '{src_nodes}' is empty", file=sys.stderr)
                return 2
            try:
                data = json.loads(raw)
            except ValueError as exc:
                print(f"[generate_world_map] REFUSED: nav graph '{src_nodes}' is not valid JSON: {exc}", file=sys.stderr)
                return 2
            if not isinstance(data, dict) or not isinstance(data.get("nodes"), list) or (
                "edges" in data and not isinstance(data["edges"], list)
            ):
                print(f"[generate_world_map] REFUSED: nav graph '{src_nodes}' must be a JSON object with a 'nodes' list", file=sys.stderr)
                return 2
            parent = os.path.dirname(os.path.abspath(dst_nodes))
            if parent:
                os.makedirs(parent, exist_ok=True)
            shutil.copyfile(src_nodes, dst_nodes)
            print(f"NODES_STAGED: src={src_nodes} dst={dst_nodes}")
        did_work = True

    if not did_work:
        parser.error("specify at least one of --write-world, --write-launch-args, --write-tool-yaml, --write-map, or --write-nodes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
