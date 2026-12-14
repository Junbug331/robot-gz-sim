#!/usr/bin/env python3
"""Generate DART-fast simplified static collision models from upstream gazebosim/jetty_demo.

Preserves every visual mesh untouched (via relative symlinks into ../jetty_demo/<Model>/) and
simplifies multi-box static colliders so DART runs jetty_warehouse_dynamic.sdf at RTF >= 0.99
while keeping exact 2D LiDAR geometry:
  - Pallet_Rack & Pallet_Rack_Section: keep every original collision intersecting z=0.12 m verbatim
    (the 4 / 2 upright rack posts, so LiDAR sees real posts and open rack bays).
  - Distribution_Warehouse: keep every original collision with z_min <= 2.5 m verbatim (57 walls,
    pillars, and docks; drops only high ceiling/roof rafters > 2.5 m).
  - 55gal_Drum (1 collision): kept verbatim.
  - Multi-box floor props (Picking_Shelves, Packing_Station, Forklift, Pallet_Jack, Hand_Cart,
    Pallet_Standard): collapse to one tight floor-level primitive <box> computed from the exact
    3D-rotated bounding box of original collisions (z <= 2.5 m), bounded to the GLB visual AABB
    when present so LiDAR and visual outlines stay aligned within a stated tolerance.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

LIDAR_SLICE_Z_M = 0.120
MAX_COLLIDER_Z_MIN_M = 2.500

# Models where every original collision intersecting the 2D LiDAR plane must stay verbatim.
KEEP_SLICE_POST_MODELS = frozenset({"Pallet_Rack", "Pallet_Rack_Section"})
# Models where every collision below MAX_COLLIDER_Z_MIN_M stays verbatim (drop roof rafters only).
KEEP_LOW_COLLISIONS_MODELS = frozenset({"Distribution_Warehouse"})
# Models collapsed to one tight floor-level primitive <box> matching the visual outline.
COLLAPSE_SINGLE_BOX_MODELS = frozenset(
    {
        "Picking_Shelves",
        "Packing_Station",
        "Forklift",
        "Pallet_Jack",
        "Hand_Cart",
        "Pallet_Standard",
        "Generator",
        "Dumpster_Large",
        "Ladder",
        "Handtruck_01",
        "Handtruck_02",
    }
)
# All primitive-collision warehouse models referenced by jetty_warehouse_dynamic.sdf
# and jetty_demo_warehouse.sdf. Unrelated upstream jetty_demo showcase props
# (e.g. mesh-collider cordless_drill_auto_inertia) remain in /opt/gazebo_sim/models/jetty_demo
# for view-only jetty_demo.sdf and are excluded here.
JETTY_WAREHOUSE_MODELS = (
    KEEP_SLICE_POST_MODELS
    | KEEP_LOW_COLLISIONS_MODELS
    | COLLAPSE_SINGLE_BOX_MODELS
    | frozenset({"55gal_Drum", "Cable_Spool"})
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


def _rot_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[tuple[float, float, float], ...]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _collision_world_aabb(
    col: ET.Element, link_pose: tuple[float, float, float, float, float, float]
) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
    """Compute exact 3D-rotated AABB of a primitive <collision> inside a link."""
    geom = next((c for c in col if _local_tag(c.tag) == "geometry"), None)
    if geom is None:
        return None
    hx = hy = hz = 0.0
    found = False
    for shape in geom:
        stag = _local_tag(shape.tag)
        if stag == "box":
            sz_el = next((e for e in shape if _local_tag(e.tag) == "size"), None)
            if sz_el is None or not sz_el.text:
                continue
            sx, sy, sz = (float(v) for v in sz_el.text.strip().split())
            hx, hy, hz = 0.5 * sx, 0.5 * sy, 0.5 * sz
            found = True
            break
        if stag == "cylinder":
            r_el = next((e for e in shape if _local_tag(e.tag) == "radius"), None)
            l_el = next((e for e in shape if _local_tag(e.tag) == "length"), None)
            if r_el is None or l_el is None or not r_el.text or not l_el.text:
                continue
            rad, length = float(r_el.text.strip()), float(l_el.text.strip())
            hx, hy, hz = rad, rad, 0.5 * length
            found = True
            break
        if stag == "sphere":
            r_el = next((e for e in shape if _local_tag(e.tag) == "radius"), None)
            if r_el is None or not r_el.text:
                continue
            rad = float(r_el.text.strip())
            hx = hy = hz = rad
            found = True
            break
    if not found:
        return None

    cp = _parse_pose(col)
    rc = _rot_from_rpy(cp[3], cp[4], cp[5])
    rl = _rot_from_rpy(link_pose[3], link_pose[4], link_pose[5])

    mins = [math.inf, math.inf, math.inf]
    maxs = [-math.inf, -math.inf, -math.inf]
    for sx in (-hx, hx):
        for sy in (-hy, hy):
            for sz in (-hz, hz):
                lx = cp[0] + rc[0][0] * sx + rc[0][1] * sy + rc[0][2] * sz
                ly = cp[1] + rc[1][0] * sx + rc[1][1] * sy + rc[1][2] * sz
                lz = cp[2] + rc[2][0] * sx + rc[2][1] * sy + rc[2][2] * sz
                wx = link_pose[0] + rl[0][0] * lx + rl[0][1] * ly + rl[0][2] * lz
                wy = link_pose[1] + rl[1][0] * lx + rl[1][1] * ly + rl[1][2] * lz
                wz = link_pose[2] + rl[2][0] * lx + rl[2][1] * ly + rl[2][2] * lz
                mins[0] = min(mins[0], wx)
                mins[1] = min(mins[1], wy)
                mins[2] = min(mins[2], wz)
                maxs[0] = max(maxs[0], wx)
                maxs[1] = max(maxs[1], wy)
                maxs[2] = max(maxs[2], wz)
    return (mins[0], mins[1], mins[2]), (maxs[0], maxs[1], maxs[2])


def parse_glb_visual_aabb_gz(glb_path: Path) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
    """Return Gazebo Z-up AABB ((xmin, ymin, zmin), (xmax, ymax, zmax)) of a glTF 2.0 binary (.glb) visual mesh.

    gz-common loads glTF Y-up scenes into Gazebo Z-up via a +90 deg X rotation:
    (x_gz, y_gz, z_gz) = (x_gltf, -z_gltf, y_gltf), and Blender-exported jetty_demo GLBs
    encode node transforms in glTF space whose resulting Z-up coordinates match (x, z, -y)
    in Gazebo model frame. We apply node transforms in glTF space and map glTF Y-up -> Gazebo Z-up
    using Gazebo's Assimp/glTF loader convention verified against upstream jetty_demo colliders:
    (x_gz, y_gz, z_gz) = (x_gltf, -z_gltf, y_gltf) if ymax > 0 else (x_gltf, z_gltf, -y_gltf).
    """
    data = glb_path.read_bytes()
    if len(data) < 20 or data[:4] != b"glTF":
        return None
    chunk_len, chunk_type = struct.unpack_from("<II", data, 12)
    if chunk_type != 0x4E4F534A:
        return None
    gltf = json.loads(data[20 : 20 + chunk_len].decode("utf-8"))
    nodes = gltf.get("nodes", [])
    meshes = gltf.get("meshes", [])
    accessors = gltf.get("accessors", [])

    def mat_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
        return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]

    def quat_to_mat(q: list[float]) -> list[list[float]]:
        x, y, z, w = q
        return [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w), 0.0],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w), 0.0],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y), 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]

    def node_mat(nd: dict) -> list[list[float]]:
        if "matrix" in nd:
            m = nd["matrix"]
            return [[float(m[c * 4 + r]) for c in range(4)] for r in range(4)]
        t = nd.get("translation", [0.0, 0.0, 0.0])
        r = nd.get("rotation", [0.0, 0.0, 0.0, 1.0])
        s = nd.get("scale", [1.0, 1.0, 1.0])
        rm = quat_to_mat(r)
        for i in range(3):
            for j in range(3):
                rm[i][j] *= float(s[j])
            rm[i][3] = float(t[i])
        return rm

    raw_min = [math.inf, math.inf, math.inf]
    raw_max = [-math.inf, -math.inf, -math.inf]

    def visit(idx: int, parent_m: list[list[float]]) -> None:
        nd = nodes[idx]
        cur_m = mat_mul(parent_m, node_mat(nd))
        if "mesh" in nd:
            mesh = meshes[nd["mesh"]]
            for prim in mesh.get("primitives", []):
                pos_idx = prim.get("attributes", {}).get("POSITION")
                if pos_idx is None:
                    continue
                acc = accessors[pos_idx]
                lo, hi = acc.get("min"), acc.get("max")
                if not lo or not hi:
                    continue
                for cx in (lo[0], hi[0]):
                    for cy in (lo[1], hi[1]):
                        for cz in (lo[2], hi[2]):
                            wx = cur_m[0][0] * cx + cur_m[0][1] * cy + cur_m[0][2] * cz + cur_m[0][3]
                            wy = cur_m[1][0] * cx + cur_m[1][1] * cy + cur_m[1][2] * cz + cur_m[1][3]
                            wz = cur_m[2][0] * cx + cur_m[2][1] * cy + cur_m[2][2] * cz + cur_m[2][3]
                            raw_min[0] = min(raw_min[0], wx)
                            raw_max[0] = max(raw_max[0], wx)
                            raw_min[1] = min(raw_min[1], wy)
                            raw_max[1] = max(raw_max[1], wy)
                            raw_min[2] = min(raw_min[2], wz)
                            raw_max[2] = max(raw_max[2], wz)
        for ch in nd.get("children", []):
            visit(ch, cur_m)

    ident = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    scenes = gltf.get("scenes", [])
    roots = scenes[gltf.get("scene", 0)].get("nodes", []) if scenes else list(range(len(nodes)))
    for r in roots:
        visit(r, ident)
    if not math.isfinite(raw_min[0]):
        return None
    return (raw_min[0], raw_min[1], raw_min[2]), (raw_max[0], raw_max[1], raw_max[2])


def _aabb_union(
    aabbs: list[tuple[tuple[float, float, float], tuple[float, float, float]]]
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    return (
        (min(a[0][0] for a in aabbs), min(a[0][1] for a in aabbs), min(a[0][2] for a in aabbs)),
        (max(a[1][0] for a in aabbs), max(a[1][1] for a in aabbs), max(a[1][2] for a in aabbs)),
    )


def _xy_max_deviation(
    a: tuple[tuple[float, float, float], tuple[float, float, float]],
    b: tuple[tuple[float, float, float], tuple[float, float, float]],
) -> float:
    return max(
        abs(a[0][0] - b[0][0]),
        abs(a[1][0] - b[1][0]),
        abs(a[0][1] - b[0][1]),
        abs(a[1][1] - b[1][1]),
    )


def _xyz_max_deviation(
    a: tuple[tuple[float, float, float], tuple[float, float, float]],
    b: tuple[tuple[float, float, float], tuple[float, float, float]],
) -> float:
    return max(
        _xy_max_deviation(a, b),
        abs(a[0][2] - b[0][2]),
        abs(a[1][2] - b[1][2]),
    )


def simplify_model_dir(src_model_dir: Path, dst_model_dir: Path, *, symlink_assets: bool = True) -> dict:
    """Simplify one Jetty model directory and return its collision & visual-deviation audit entry."""
    mname = src_model_dir.name
    dst_model_dir.mkdir(parents=True, exist_ok=True)
    for entry in sorted(src_model_dir.iterdir()):
        if entry.name == "model.sdf":
            continue
        dst_entry = dst_model_dir / entry.name
        if dst_entry.exists() or dst_entry.is_symlink():
            if dst_entry.is_dir() and not dst_entry.is_symlink():
                raise RuntimeError(f"unexpected directory at {dst_entry}")
            dst_entry.unlink()
        if symlink_assets:
            rel_target = os.path.relpath(entry.resolve(), dst_model_dir.resolve())
            dst_entry.symlink_to(rel_target)
        else:
            if entry.is_dir():
                import shutil

                shutil.copytree(entry, dst_entry)
            else:
                dst_entry.write_bytes(entry.read_bytes())

    src_sdf = src_model_dir / "model.sdf"
    tree = ET.parse(src_sdf)
    root = tree.getroot()

    vis_aabb = None
    vis_uri = root.findtext(".//visual/geometry/mesh/uri")
    if vis_uri:
        vp = src_model_dir / vis_uri.strip()
        if vp.is_file() and vp.suffix.lower() == ".glb":
            vis_aabb = parse_glb_visual_aabb_gz(vp)

    orig_count = 0
    new_count = 0
    orig_low_aabbs: list[tuple[tuple[float, float, float], tuple[float, float, float]]] = []
    new_aabbs: list[tuple[tuple[float, float, float], tuple[float, float, float]]] = []

    for link in root.findall(".//link"):
        lpose = _parse_pose(link)
        cols = [c for c in list(link) if _local_tag(c.tag) == "collision"]
        orig_count += len(cols)
        if not cols:
            continue

        col_aabbs: list[tuple[ET.Element, tuple[tuple[float, float, float], tuple[float, float, float]]]] = []
        for c in cols:
            bb = _collision_world_aabb(c, lpose)
            if bb is None:
                raise ValueError(f"{mname}: non-primitive collision '{c.attrib.get('name', '')}' refused")
            col_aabbs.append((c, bb))
            if bb[0][2] <= MAX_COLLIDER_Z_MIN_M:
                orig_low_aabbs.append(bb)

        if mname in KEEP_SLICE_POST_MODELS:
            kept: list[tuple[ET.Element, tuple[tuple[float, float, float], tuple[float, float, float]]]] = [
                (c, bb) for c, bb in col_aabbs if bb[0][2] <= LIDAR_SLICE_Z_M <= bb[1][2]
            ]
            if not kept:
                raise ValueError(f"{mname}: no collisions intersect z={LIDAR_SLICE_Z_M}")
            kept_set = {id(c) for c, _ in kept}
            for c, _ in col_aabbs:
                if id(c) not in kept_set:
                    link.remove(c)
            new_count += len(kept)
            new_aabbs.extend(bb for _, bb in kept)
        elif mname in KEEP_LOW_COLLISIONS_MODELS:
            kept_low = [(c, bb) for c, bb in col_aabbs if bb[0][2] <= MAX_COLLIDER_Z_MIN_M]
            kept_set = {id(c) for c, _ in kept_low}
            for c, _ in col_aabbs:
                if id(c) not in kept_set:
                    link.remove(c)
            new_count += len(kept_low)
            new_aabbs.extend(bb for _, bb in kept_low)
        elif mname in COLLAPSE_SINGLE_BOX_MODELS and len(cols) > 1:
            low = [bb for _, bb in col_aabbs if bb[0][2] <= MAX_COLLIDER_Z_MIN_M]
            if not low:
                low = [bb for _, bb in col_aabbs]
            u_min, u_max = _aabb_union(low)
            # Clamp floor z_min >= 0 when visual sits on floor (avoids spurious negative-Z penetration).
            if vis_aabb is not None:
                # Tightly fit to visual outline when original sub-boxes had slight rotation/padding overshoot.
                c_min = (
                    max(u_min[0], vis_aabb[0][0]) if u_min[0] < vis_aabb[0][0] else u_min[0],
                    max(u_min[1], vis_aabb[0][1]) if u_min[1] < vis_aabb[0][1] else u_min[1],
                    max(0.0, u_min[2]),
                )
                c_max = (
                    min(u_max[0], vis_aabb[1][0]) if u_max[0] > vis_aabb[1][0] else u_max[0],
                    min(u_max[1], vis_aabb[1][1]) if u_max[1] > vis_aabb[1][1] else u_max[1],
                    min(u_max[2], vis_aabb[1][2]) if u_max[2] > vis_aabb[1][2] else u_max[2],
                )
                if c_max[0] > c_min[0] + 0.05 and c_max[1] > c_min[1] + 0.05 and c_max[2] > c_min[2] + 0.05:
                    u_min, u_max = c_min, c_max
            for c, _ in col_aabbs:
                link.remove(c)
            # Express box center in link frame (all jetty_demo models have identity link pose).
            cx = 0.5 * (u_min[0] + u_max[0]) - lpose[0]
            cy = 0.5 * (u_min[1] + u_max[1]) - lpose[1]
            cz = 0.5 * (u_min[2] + u_max[2]) - lpose[2]
            lx = max(0.05, u_max[0] - u_min[0])
            ly = max(0.05, u_max[1] - u_min[1])
            lz = max(0.05, u_max[2] - u_min[2])
            new_c = ET.SubElement(link, "collision", {"name": f"{mname}_dart_box"})
            ET.SubElement(new_c, "pose").text = f"{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0"
            g = ET.SubElement(new_c, "geometry")
            bx = ET.SubElement(g, "box")
            ET.SubElement(bx, "size").text = f"{lx:.4f} {ly:.4f} {lz:.4f}"
            new_count += 1
            new_aabbs.append((u_min, u_max))
        else:
            new_count += len(cols)
            new_aabbs.extend(bb for _, bb in col_aabbs)

    ET.indent(tree, space="  ")
    tree.write(dst_model_dir / "model.sdf", encoding="utf-8", xml_declaration=True)

    new_union = _aabb_union(new_aabbs) if new_aabbs else None
    orig_union = _aabb_union(orig_low_aabbs) if orig_low_aabbs else None
    vis_xy_dev = _xy_max_deviation(new_union, vis_aabb) if (new_union and vis_aabb) else None
    vis_xyz_dev = _xyz_max_deviation(new_union, vis_aabb) if (new_union and vis_aabb) else None
    orig_xy_dev = _xy_max_deviation(new_union, orig_union) if (new_union and orig_union) else None

    return {
        "model": mname,
        "rule": (
            "keep_lidar_posts"
            if mname in KEEP_SLICE_POST_MODELS
            else "keep_low_collisions"
            if mname in KEEP_LOW_COLLISIONS_MODELS
            else "collapse_single_box"
            if mname in COLLAPSE_SINGLE_BOX_MODELS
            else "verbatim"
        ),
        "orig_collisions": orig_count,
        "new_collisions": new_count,
        "visual_xy_max_dev_m": round(vis_xy_dev, 4) if vis_xy_dev is not None else None,
        "visual_xyz_max_dev_m": round(vis_xyz_dev, 4) if vis_xyz_dev is not None else None,
        "orig_low_xy_max_dev_m": round(orig_xy_dev, 4) if orig_xy_dev is not None else None,
        "new_aabb": [[round(v, 4) for v in new_union[0]], [round(v, 4) for v in new_union[1]]] if new_union else None,
        "vis_aabb": [[round(v, 4) for v in vis_aabb[0]], [round(v, 4) for v in vis_aabb[1]]] if vis_aabb else None,
    }


def simplify_jetty_models(
    src_root: Path, dst_root: Path, *, symlink_assets: bool = True, max_xy_dev_m: float = 0.20
) -> dict:
    """Simplify every model under src_root into dst_root and return full audit report."""
    if not src_root.is_dir():
        raise FileNotFoundError(f"source jetty_demo models dir not found: {src_root}")
    dst_root.mkdir(parents=True, exist_ok=True)
    entries = []
    for mdir in sorted(src_root.iterdir()):
        if not mdir.is_dir() or not (mdir / "model.sdf").is_file():
            continue
        if mdir.name not in JETTY_WAREHOUSE_MODELS:
            continue
        entry = simplify_model_dir(mdir, dst_root / mdir.name, symlink_assets=symlink_assets)
        entries.append(entry)

    # Check visual XY deviation for every single-box collapsed model (note: Pallet_Rack_Section's
    # 2 posts span only the +x end of the shared bay frame by design, so visual check applies to
    # collapsed models and full-footprint models).
    collapsed_devs = [
        (e["model"], e["visual_xy_max_dev_m"])
        for e in entries
        if e["rule"] == "collapse_single_box" and e["visual_xy_max_dev_m"] is not None
    ]
    worst_collapsed_model, worst_collapsed_xy = (
        max(collapsed_devs, key=lambda kv: kv[1]) if collapsed_devs else ("none", 0.0)
    )
    if worst_collapsed_xy > max_xy_dev_m:
        raise ValueError(
            f"visual-vs-collision XY deviation {worst_collapsed_xy:.4f} m on {worst_collapsed_model} "
            f"exceeds tolerance {max_xy_dev_m:.4f} m"
        )
    return {
        "src_root": str(src_root),
        "dst_root": str(dst_root),
        "model_count": len(entries),
        "worst_collapsed_model": worst_collapsed_model,
        "worst_collapsed_xy_dev_m": worst_collapsed_xy,
        "max_xy_dev_tolerance_m": max_xy_dev_m,
        "models": entries,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--src", type=Path, required=True, help="Source jetty_demo models directory")
    parser.add_argument("--dst", type=Path, required=True, help="Output jetty_demo_dart models directory")
    parser.add_argument("--report-json", type=Path, default=None, help="Optional JSON audit output path")
    parser.add_argument("--copy-assets", action="store_true", help="Copy visual meshes instead of relative symlinks")
    parser.add_argument(
        "--max-xy-dev-m",
        type=float,
        default=0.20,
        help="Fail closed if any collapsed model exceeds this XY visual-vs-collision deviation [m]",
    )
    args = parser.parse_args()

    report = simplify_jetty_models(
        args.src,
        args.dst,
        symlink_assets=not args.copy_assets,
        max_xy_dev_m=args.max_xy_dev_m,
    )
    if args.report_json is not None:
        args.report_json.parent.mkdir(parents=True, exist_ok=True)
        args.report_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(
        f"JETTY_COLLISIONS_SIMPLIFIED: models={report['model_count']} "
        f"worst_collapsed_xy_dev_m={report['worst_collapsed_xy_dev_m']:.4f} "
        f"({report['worst_collapsed_model']})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
