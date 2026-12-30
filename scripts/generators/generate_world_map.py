#!/usr/bin/env python3
"""Deterministic 2D PCD map generator (and CLI wrapper for rolltainer world presets) for Gazebo Sim.

Zero external dependencies (Python stdlib only). Derives a deterministic ASCII PCD v0.7 static room
map from a world SDF's static collision primitives (excluding ground_plane and rolltainer* models)
so no map file is ever committed to git and repeated launches produce byte-identical map.pcd files.
"""

from __future__ import annotations

import argparse
from array import array
import json
import math
import os
import re
import shutil
import sys
import xml.etree.ElementTree as ET

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_PARENT_1 = os.path.abspath(os.path.join(_SCRIPT_DIR, ".."))
_PARENT_2 = os.path.abspath(os.path.join(_SCRIPT_DIR, "..", ".."))
_WORLDS_DIR = os.path.join(_PARENT_1, "worlds") if os.path.isdir(os.path.join(_PARENT_1, "worlds")) else os.path.join(_PARENT_2, "worlds")
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

try:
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
    _HAS_ROLLTAINER_GEN = True
except ImportError:
    CART_PRESETS = {}  # type: ignore[assignment]
    DEFAULT_PARKED_ROW = ()  # type: ignore[assignment]
    DEFAULT_PARKED_ROW_GAP_M = 0.30
    NAMED_POSES = {}  # type: ignore[assignment]
    SWIVEL_PATTERNS = ()  # type: ignore[assignment]
    _HAS_ROLLTAINER_GEN = False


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


def _build_resource_dirs(world_sdf_path: str, resource_path: str = "") -> list[str]:
    dirs: list[str] = [os.path.dirname(os.path.abspath(world_sdf_path))]
    models_cand = os.path.join(_PARENT_1, "models") if os.path.isdir(os.path.join(_PARENT_1, "models")) else os.path.join(_PARENT_2, "models")
    if os.path.isdir(models_cand):
        dirs.append(os.path.abspath(models_cand))
    for raw in (resource_path, os.environ.get("GZ_SIM_RESOURCE_PATH", "")):
        for item in raw.split(":"):
            item = item.strip()
            if item and os.path.isdir(item):
                dirs.append(os.path.abspath(item))
    seen: set[str] = set()
    uniq: list[str] = []
    for d in dirs:
        if d not in seen:
            seen.add(d)
            uniq.append(d)
    return uniq


def _resolve_include_sdf(uri: str, search_dirs: list[str]) -> str | None:
    raw = uri.strip()
    if raw.startswith("model://"):
        raw = raw[len("model://") :]
    elif raw.startswith("file://"):
        raw = raw[len("file://") :]
    if not raw or raw.startswith(("http://", "https://")):
        return None
    if os.path.isabs(raw):
        if os.path.isfile(raw):
            return raw
        cand = os.path.join(raw, "model.sdf")
        return cand if os.path.isfile(cand) else None
    for base in search_dirs:
        cand_dir = os.path.join(base, raw)
        if os.path.isfile(cand_dir):
            return cand_dir
        cand_sdf = os.path.join(cand_dir, "model.sdf")
        if os.path.isfile(cand_sdf):
            return cand_sdf
    return None


# Movable vehicles, carts, people, and temporary floor props stay in the 3D world as
# live sensor obstacles, even when marked <static>true</static> for physics stability,
# and are excluded from generated static 2D/3D localization maps.
DEFAULT_MOVABLE_KEYWORDS: tuple[str, ...] = (
    "ground_plane",
    "floor_markings",
    "slip_patch_markers",
    "rolltainer",
    "forklift",
    "pallet_jack",
    "hand_cart",
    "handtruck",
    "hand_truck",
    "trolley",
    "dolly",
    "uboat",
    "u_boat",
    "cart",
    "vehicle",
    "truck",
    "worker",
    "person",
    "human",
    "pedestrian",
    "bystander",
    "ladder",
    "cone",
    "wet_floor",
    "spill",
    "obstacle",
    "55gal_drum",
    "cargo_drum",
    "cargo_box",
    "cable_spool",
    "dumpster",
    "pallet_standard",
    "dock_pallet",
    "staged_freight_pallet",
    "movable",
)

_MOTION_PLUGIN_MARKERS: tuple[str, ...] = (
    "WalkingPersonPlugin",
    "DiffDrive",
    "VelocityControl",
    "TrajectoryFollower",
    "MecanumDrive",
    "AckermannSteering",
)


def _element_static_flag(elem: ET.Element) -> bool | None:
    """Return True/False if <static> is declared on elem, or None if omitted."""
    for child in elem:
        if _local_tag(child.tag) == "static" and child.text is not None:
            val = child.text.strip().lower()
            if val in ("true", "1"):
                return True
            if val in ("false", "0"):
                return False
    return None


def _matches_excluded_name(name: str, exclude_patterns: tuple[str, ...]) -> bool:
    low = name.lower()
    if not low:
        return False
    return any(p.lower() in low for p in exclude_patterns if p)


def is_movable_or_excluded_model(
    model: ET.Element | None,
    name: str,
    exclude_patterns: tuple[str, ...] = DEFAULT_MOVABLE_KEYWORDS,
    *,
    uri: str = "",
    static_override: bool | None = None,
) -> bool:
    """Return True if a model/include is movable or non-map geometry and must be skipped from static maps."""
    if _matches_excluded_name(name, exclude_patterns):
        return True
    if uri:
        uri_base = os.path.basename(uri.rstrip("/"))
        if _matches_excluded_name(uri_base, exclude_patterns):
            return True
    if model is not None:
        # Non-static (<static>false</static> or omitted) models are physically movable.
        st = static_override if static_override is not None else _element_static_flag(model)
        if st is not True:
            return True
        for child in model:
            ctag = _local_tag(child.tag)
            if ctag == "plugin":
                pname = (child.attrib.get("name") or "").strip()
                pfile = (child.attrib.get("filename") or "").strip()
                if any(m in pname or m in pfile for m in _MOTION_PLUGIN_MARKERS):
                    return True
    return False


def _is_dynamic_worker_model(model: ET.Element, name: str, exclude_prefixes: tuple[str, ...]) -> bool:
    return is_movable_or_excluded_model(model, name, exclude_prefixes)


def _is_lidar_transparent_collision_name(name: str) -> bool:
    """Return True for physically solid clear-glass colliders that 2D/3D LiDAR passes through."""
    low = (name or "").lower()
    return ("glass_pane" in low) or ("lidar_transparent" in low)


def _sample_model_into(
    model: ET.Element,
    model_world_pose: tuple[float, float, float, float, float, float],
    slice_z_m: float,
    step_m: float,
    quantized: set[tuple[int, int]],
) -> None:
    for link in model:
        if _local_tag(link.tag) != "link":
            continue
        l_pose = _compose_planar(model_world_pose, _parse_pose(link))
        for col in link:
            if _local_tag(col.tag) != "collision":
                continue
            if _is_lidar_transparent_collision_name(col.attrib.get("name") or ""):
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
                    toks = size_el.text.strip().split()
                    if len(toks) < 3:
                        raise ValueError(f"invalid <box><size>: {size_el.text.strip()}")
                    # Match libsdformat Vector3d parsing, which reads the first 3 numbers (upstream
                    # jetty_demo/wall_mount_bracket/model.sdf carries 6 values in <box><size>).
                    sx, sy, sz = (float(v) for v in toks[:3])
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


def _collect_container_models(
    container_el: ET.Element,
    parent_pose: tuple[float, float, float, float, float, float],
    search_dirs: list[str],
    slice_z_m: float,
    step_m: float,
    exclude_prefixes: tuple[str, ...],
    quantized: set[tuple[int, int]],
    depth: int = 0,
    ignore_unresolved_includes: bool = False,
) -> None:
    if depth > 8:
        raise ValueError("SDF <include> recursion depth exceeded limit (8)")
    for child in container_el:
        ctag = _local_tag(child.tag)
        if ctag == "model":
            name = (child.attrib.get("name") or "").strip()
            if _is_dynamic_worker_model(child, name, exclude_prefixes):
                continue
            m_pose = _compose_planar(parent_pose, _parse_pose(child))
            _sample_model_into(child, m_pose, slice_z_m, step_m, quantized)
            _collect_container_models(
                child,
                m_pose,
                search_dirs,
                slice_z_m,
                step_m,
                exclude_prefixes,
                quantized,
                depth + 1,
                ignore_unresolved_includes=ignore_unresolved_includes,
            )
        elif ctag == "include":
            uri_el = next((e for e in child if _local_tag(e.tag) == "uri"), None)
            if uri_el is None or not (uri_el.text or "").strip():
                continue
            uri = uri_el.text.strip()
            name_el = next((e for e in child if _local_tag(e.tag) == "name"), None)
            inc_name = (name_el.text or "").strip() if name_el is not None else os.path.basename(uri.rstrip("/"))
            if is_movable_or_excluded_model(None, inc_name, exclude_prefixes, uri=uri):
                continue
            inc_static = _element_static_flag(child)
            if inc_static is False:
                continue
            inc_sdf = _resolve_include_sdf(uri, search_dirs)
            if inc_sdf is None:
                if ignore_unresolved_includes:
                    continue
                raise ValueError(f"unresolved <include> uri='{uri}' (pass --resource-path or run inside gazebo_sim image)")
            inc_pose = _compose_planar(parent_pose, _parse_pose(child))
            inc_root = ET.parse(inc_sdf).getroot()
            inc_search = [os.path.dirname(os.path.abspath(inc_sdf))] + search_dirs
            for inc_child in inc_root:
                if _local_tag(inc_child.tag) == "model":
                    eff_name = inc_name or (inc_child.attrib.get("name") or "").strip()
                    if is_movable_or_excluded_model(
                        inc_child, eff_name, exclude_prefixes, uri=uri, static_override=inc_static
                    ):
                        continue
                    # SDFormat <include><pose> replaces top-level <model><pose> when <pose> is present on <include>.
                    has_inc_pose = any(_local_tag(e.tag) == "pose" for e in child)
                    m_pose = inc_pose if has_inc_pose else _compose_planar(parent_pose, _parse_pose(inc_child))
                    _sample_model_into(inc_child, m_pose, slice_z_m, step_m, quantized)
                    _collect_container_models(
                        inc_child,
                        m_pose,
                        inc_search,
                        slice_z_m,
                        step_m,
                        exclude_prefixes,
                        quantized,
                        depth + 1,
                        ignore_unresolved_includes=ignore_unresolved_includes,
                    )


def generate_map_pcd_from_world(
    world_sdf_path: str,
    out_pcd_path: str,
    slice_z_m: float = 0.120,
    step_m: float = 0.005,
    exclude_prefixes: tuple[str, ...] = DEFAULT_MOVABLE_KEYWORDS,
    resource_path: str = "",
    ignore_unresolved_includes: bool = False,
) -> int:
    """Sample static world SDF primitives (including resolved <include> models) intersecting slice_z_m into ASCII PCD v0.7."""
    if not math.isfinite(slice_z_m) or abs(slice_z_m) > 10.0:
        raise ValueError(f"slice_z_m={slice_z_m} must be finite and within [-10.0, 10.0] m")
    if not math.isfinite(step_m) or step_m < 0.001 or step_m > 1.0:
        raise ValueError(f"step_m={step_m} must be finite and within [0.001, 1.0] m")
    tree = ET.parse(world_sdf_path)
    root = tree.getroot()
    world_el = next((e for e in root.iter() if _local_tag(e.tag) == "world"), None)
    if world_el is None:
        raise ValueError(f"no <world> element found in {world_sdf_path}")

    search_dirs = _build_resource_dirs(world_sdf_path, resource_path)
    quantized: set[tuple[int, int]] = set()
    _collect_container_models(
        world_el,
        (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        search_dirs,
        slice_z_m,
        step_m,
        exclude_prefixes,
        quantized,
        ignore_unresolved_includes=ignore_unresolved_includes,
    )

    ordered = sorted(quantized)
    if not ordered:
        raise ValueError(f"no static room collision primitives intersect slice_z_m={slice_z_m} in {world_sdf_path}")

    header = (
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
    if out_pcd_path == "-":
        sys.stdout.write(header)
        for qx, qy in ordered:
            sys.stdout.write(f"{qx / 10000.0:.4f} {qy / 10000.0:.4f} 0.0000\n")
        return len(ordered)

    parent = os.path.dirname(os.path.abspath(out_pcd_path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(out_pcd_path, "w", encoding="ascii", newline="\n") as fh:
        fh.write(header)
        for qx, qy in ordered:
            fh.write(f"{qx / 10000.0:.4f} {qy / 10000.0:.4f} 0.0000\n")
    return len(ordered)


_CEILING_BLOB_CORE_RE = re.compile(r"^ceiling_blob_(\d+)$")
_GOLDEN_ANGLE_RAD = math.pi * (3.0 - math.sqrt(5.0))
# Measured from real Livox MID-360 3D XYZI site scans (3.65-4.40 m ceilings):
# a physical 2.0 cm circular retro-reflective sticker blooms to ~5-8 cm at intensity >= 160.
_MID360_BLOB_BLOOM_DIAMETER_M = 0.060
_MID360_BLOB_POINTS_PER_MARKER = 100
_MID360_INTENSITY_FLOOR = 60.0
_MID360_INTENSITY_WALL = 75.0
_MID360_INTENSITY_CEILING = 55.0
_MID360_INTENSITY_BLOB_CENTER = 250.0
_MID360_INTENSITY_BLOB_EDGE = 175.0


def _parse_ceiling_slab_from_world(
    world_el: ET.Element,
) -> tuple[float, float, float, float, float] | None:
    """Return `(x_min, x_max, y_min, y_max, ceiling_underside_z)` from `warehouse_ceiling` if present."""
    for child in world_el:
        if _local_tag(child.tag) != "model":
            continue
        if (child.attrib.get("name") or "").strip() != "warehouse_ceiling":
            continue
        m_pose = _compose_planar((0.0, 0.0, 0.0, 0.0, 0.0, 0.0), _parse_pose(child))
        for link in child:
            if _local_tag(link.tag) != "link":
                continue
            l_pose = _compose_planar(m_pose, _parse_pose(link))
            for elem in link:
                if _local_tag(elem.tag) not in ("collision", "visual"):
                    continue
                e_pose = _compose_planar(l_pose, _parse_pose(elem))
                geom = next((g for g in elem if _local_tag(g.tag) == "geometry"), None)
                if geom is None:
                    continue
                box = next((s for s in geom if _local_tag(s.tag) == "box"), None)
                if box is None:
                    continue
                size_el = next((e for e in box if _local_tag(e.tag) == "size"), None)
                if size_el is None or not size_el.text:
                    continue
                toks = size_el.text.strip().split()
                if len(toks) < 3:
                    continue
                sx, sy, sz = (float(v) for v in toks[:3])
                return (
                    e_pose[0] - 0.5 * sx,
                    e_pose[0] + 0.5 * sx,
                    e_pose[1] - 0.5 * sy,
                    e_pose[1] + 0.5 * sy,
                    e_pose[2] - 0.5 * sz,
                )
    return None


def extract_ceiling_blobs_from_world(world_sdf_path: str) -> list[tuple[float, float, float, float]]:
    """Parse physical `ceiling_blob_NNN` cylinder visuals from `<model name="warehouse_ceiling_blobs">`.

    Ignores optical bloom helper visuals (`*_bloom`, `*_glow`). Returns list of
    `(x_m, y_m, ceiling_z_m, physical_diameter_m)` sorted by blob index.
    """
    tree = ET.parse(world_sdf_path)
    root = tree.getroot()
    world_el = next((e for e in root.iter() if _local_tag(e.tag) == "world"), None)
    if world_el is None:
        raise ValueError(f"no <world> element found in {world_sdf_path}")
    return _extract_ceiling_blobs_from_world_el(world_el)


def _extract_ceiling_blobs_from_world_el(
    world_el: ET.Element,
) -> list[tuple[float, float, float, float]]:
    indexed: list[tuple[int, float, float, float, float]] = []
    for child in world_el:
        if _local_tag(child.tag) != "model":
            continue
        if (child.attrib.get("name") or "").strip() != "warehouse_ceiling_blobs":
            continue
        m_pose = _compose_planar((0.0, 0.0, 0.0, 0.0, 0.0, 0.0), _parse_pose(child))
        for link in child:
            if _local_tag(link.tag) != "link":
                continue
            l_pose = _compose_planar(m_pose, _parse_pose(link))
            for vis in link:
                if _local_tag(vis.tag) != "visual":
                    continue
                vname = (vis.attrib.get("name") or "").strip()
                m = _CEILING_BLOB_CORE_RE.match(vname)
                if not m:
                    continue
                v_pose = _compose_planar(l_pose, _parse_pose(vis))
                geom = next((g for g in vis if _local_tag(g.tag) == "geometry"), None)
                if geom is None:
                    continue
                cyl = next((s for s in geom if _local_tag(s.tag) == "cylinder"), None)
                if cyl is None:
                    continue
                r_el = next((e for e in cyl if _local_tag(e.tag) == "radius"), None)
                l_el = next((e for e in cyl if _local_tag(e.tag) == "length"), None)
                if r_el is None or l_el is None or not r_el.text or not l_el.text:
                    continue
                rad = float(r_el.text.strip())
                length = float(l_el.text.strip())
                # Sticker top face sits flush on ceiling underside (v_pose.z + length / 2).
                indexed.append((int(m.group(1)), v_pose[0], v_pose[1], v_pose[2] + 0.5 * length, 2.0 * rad))
    indexed.sort(key=lambda row: row[0])
    return [(x, y, z, diam) for _, x, y, z, diam in indexed]


def _collect_3d_static_primitives(
    container_el: ET.Element,
    parent_pose: tuple[float, float, float, float, float, float],
    search_dirs: list[str],
    exclude_prefixes: tuple[str, ...],
    out_boxes: list[tuple[float, float, float, float, float, float, float]],
    out_cyls: list[tuple[float, float, float, float, float]],
    depth: int = 0,
    ignore_unresolved_includes: bool = False,
) -> None:
    if depth > 8:
        raise ValueError("SDF <include> recursion depth exceeded limit (8)")

    def _harvest_model(model: ET.Element, m_pose: tuple[float, float, float, float, float, float]) -> None:
        for link in model:
            if _local_tag(link.tag) != "link":
                continue
            l_pose = _compose_planar(m_pose, _parse_pose(link))
            for col in link:
                if _local_tag(col.tag) != "collision":
                    continue
                if _is_lidar_transparent_collision_name(col.attrib.get("name") or ""):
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
                        toks = size_el.text.strip().split()
                        if len(toks) < 3:
                            raise ValueError(f"invalid <box><size>: {size_el.text.strip()}")
                        sx, sy, sz = (float(v) for v in toks[:3])
                        if not all(math.isfinite(v) and v > 0.0 for v in (sx, sy, sz)):
                            raise ValueError(f"non-positive/non-finite <box><size>: {size_el.text.strip()}")
                        out_boxes.append((c_pose[0], c_pose[1], c_pose[2], c_pose[5], sx, sy, sz))
                    elif tag == "cylinder":
                        r_el = next((e for e in shape if _local_tag(e.tag) == "radius"), None)
                        l_el = next((e for e in shape if _local_tag(e.tag) == "length"), None)
                        if r_el is None or l_el is None or not r_el.text or not l_el.text:
                            continue
                        rad, length = float(r_el.text.strip()), float(l_el.text.strip())
                        if not (math.isfinite(rad) and rad > 0.0 and math.isfinite(length) and length > 0.0):
                            raise ValueError(f"non-positive/non-finite <cylinder> radius={rad} length={length}")
                        out_cyls.append((c_pose[0], c_pose[1], c_pose[2], rad, length))

    skip_ceiling_names = ("warehouse_ceiling", "warehouse_ceiling_blobs")
    for child in container_el:
        ctag = _local_tag(child.tag)
        if ctag == "model":
            name = (child.attrib.get("name") or "").strip()
            if name in skip_ceiling_names or _is_dynamic_worker_model(child, name, exclude_prefixes):
                continue
            m_pose = _compose_planar(parent_pose, _parse_pose(child))
            _harvest_model(child, m_pose)
            _collect_3d_static_primitives(
                child, m_pose, search_dirs, exclude_prefixes, out_boxes, out_cyls,
                depth + 1, ignore_unresolved_includes=ignore_unresolved_includes,
            )
        elif ctag == "include":
            uri_el = next((e for e in child if _local_tag(e.tag) == "uri"), None)
            if uri_el is None or not (uri_el.text or "").strip():
                continue
            uri = uri_el.text.strip()
            name_el = next((e for e in child if _local_tag(e.tag) == "name"), None)
            inc_name = (name_el.text or "").strip() if name_el is not None else os.path.basename(uri.rstrip("/"))
            if inc_name in skip_ceiling_names or is_movable_or_excluded_model(None, inc_name, exclude_prefixes, uri=uri):
                continue
            inc_static = _element_static_flag(child)
            if inc_static is False:
                continue
            inc_sdf = _resolve_include_sdf(uri, search_dirs)
            if inc_sdf is None:
                if ignore_unresolved_includes:
                    continue
                raise ValueError(f"unresolved <include> uri='{uri}' (pass --resource-path or run inside gazebo_sim image)")
            inc_pose = _compose_planar(parent_pose, _parse_pose(child))
            inc_root = ET.parse(inc_sdf).getroot()
            inc_search = [os.path.dirname(os.path.abspath(inc_sdf))] + search_dirs
            for inc_child in inc_root:
                if _local_tag(inc_child.tag) == "model":
                    eff_name = inc_name or (inc_child.attrib.get("name") or "").strip()
                    if eff_name in skip_ceiling_names or is_movable_or_excluded_model(
                        inc_child, eff_name, exclude_prefixes, uri=uri, static_override=inc_static
                    ):
                        continue
                    has_inc_pose = any(_local_tag(e.tag) == "pose" for e in child)
                    m_pose = inc_pose if has_inc_pose else _compose_planar(parent_pose, _parse_pose(inc_child))
                    _harvest_model(inc_child, m_pose)
                    _collect_3d_static_primitives(
                        inc_child, m_pose, inc_search, exclude_prefixes, out_boxes, out_cyls,
                        depth + 1, ignore_unresolved_includes=ignore_unresolved_includes,
                    )


def _sample_z_levels(z_lo: float, z_hi: float, step_z: float) -> list[float]:
    if z_hi < z_lo:
        return []
    span = z_hi - z_lo
    n = max(1, int(math.ceil(span / step_z)))
    return [z_lo + (span * k / float(n)) for k in range(n + 1)]


def generate_3d_intensity_pcd_from_world(
    world_sdf_path: str,
    out_pcd_path: str,
    *,
    wall_step_m: float = 0.038,
    floor_step_m: float = 0.045,
    ceiling_step_m: float = 0.15,
    exclude_prefixes: tuple[str, ...] = DEFAULT_MOVABLE_KEYWORDS,
    resource_path: str = "",
    ignore_unresolved_includes: bool = False,
) -> dict[str, int | float]:
    """Generate a binary PCD v0.7 (`x y z intensity` float32) on Livox MID-360 0..255 scale.

    Emits:
    - Floor plane (`z = 0.0`, intensity 60.0), keeping floor share < 25% of total cloud.
    - 3D static walls/racking/columns (`z >= 0.035 m`, intensity 75.0), excluding movable models.
    - Ceiling slab underside (`z = ceiling_z`, sparse 0.15 m grid, intensity 55.0) if present.
    - Retro-reflective ceiling markers from `warehouse_ceiling_blobs`: 100 points per marker on a
      6.0 cm measured MID-360 retro-reflective bloom disc (radial intensity 250 -> 175, ±2 mm z-spread).
    """
    if not math.isfinite(wall_step_m) or wall_step_m < 0.01 or wall_step_m > 0.25:
        raise ValueError(f"wall_step_m={wall_step_m} must be in [0.01, 0.25]")
    if not math.isfinite(floor_step_m) or floor_step_m < 0.02 or floor_step_m > 0.50:
        raise ValueError(f"floor_step_m={floor_step_m} must be in [0.02, 0.50]")
    if not math.isfinite(ceiling_step_m) or ceiling_step_m < 0.05 or ceiling_step_m > 1.0:
        raise ValueError(f"ceiling_step_m={ceiling_step_m} must be in [0.05, 1.0]")

    tree = ET.parse(world_sdf_path)
    root = tree.getroot()
    world_el = next((e for e in root.iter() if _local_tag(e.tag) == "world"), None)
    if world_el is None:
        raise ValueError(f"no <world> element found in {world_sdf_path}")

    search_dirs = _build_resource_dirs(world_sdf_path, resource_path)
    boxes: list[tuple[float, float, float, float, float, float, float]] = []
    cyls: list[tuple[float, float, float, float, float]] = []
    _collect_3d_static_primitives(
        world_el,
        (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        search_dirs,
        exclude_prefixes,
        boxes,
        cyls,
        ignore_unresolved_includes=ignore_unresolved_includes,
    )
    ceiling_slab = _parse_ceiling_slab_from_world(world_el)
    blobs = _extract_ceiling_blobs_from_world_el(world_el)

    if not boxes and not cyls and ceiling_slab is None:
        raise ValueError(f"no static 3D primitives found in {world_sdf_path}")

    ceiling_z_cap = ceiling_slab[4] if ceiling_slab is not None else None

    # 1. Sample 3D static walls / racking / columns first so we know above-floor count for floor ratio guard.
    wall_buf = array("f")
    min_x, max_x = float("inf"), float("-inf")
    min_y, max_y = float("inf"), float("-inf")

    for cx, cy, cz, yaw, sx, sy, sz in boxes:
        z_lo = max(0.035, cz - 0.5 * sz)
        z_hi = cz + 0.5 * sz
        if ceiling_z_cap is not None:
            z_hi = min(z_hi, ceiling_z_cap - 0.005)
        if z_hi < z_lo:
            continue
        ring = _sample_box_2d(cx, cy, yaw, sx, sy, wall_step_m)
        z_levels = _sample_z_levels(z_lo, z_hi, wall_step_m)
        for px, py in ring:
            if px < min_x:
                min_x = px
            if px > max_x:
                max_x = px
            if py < min_y:
                min_y = py
            if py > max_y:
                max_y = py
            for pz in z_levels:
                wall_buf.append(px)
                wall_buf.append(py)
                wall_buf.append(pz)
                wall_buf.append(_MID360_INTENSITY_WALL)

    for cx, cy, cz, rad, length in cyls:
        z_lo = max(0.035, cz - 0.5 * length)
        z_hi = cz + 0.5 * length
        if ceiling_z_cap is not None:
            z_hi = min(z_hi, ceiling_z_cap - 0.005)
        if z_hi < z_lo:
            continue
        ring = _sample_cylinder_2d(cx, cy, rad, wall_step_m)
        z_levels = _sample_z_levels(z_lo, z_hi, wall_step_m)
        for px, py in ring:
            if px < min_x:
                min_x = px
            if px > max_x:
                max_x = px
            if py < min_y:
                min_y = py
            if py > max_y:
                max_y = py
            for pz in z_levels:
                wall_buf.append(px)
                wall_buf.append(py)
                wall_buf.append(pz)
                wall_buf.append(_MID360_INTENSITY_WALL)

    # 2. Sample ceiling slab underside if present.
    ceil_buf = array("f")
    if ceiling_slab is not None:
        cx0, cx1, cy0, cy1, cz_under = ceiling_slab
        nx = max(2, int(math.floor((cx1 - cx0) / ceiling_step_m)) + 1)
        ny = max(2, int(math.floor((cy1 - cy0) / ceiling_step_m)) + 1)
        dx = (cx1 - cx0) / float(nx - 1)
        dy = (cy1 - cy0) / float(ny - 1)
        for ix in range(nx):
            px = cx0 + ix * dx
            for iy in range(ny):
                py = cy0 + iy * dy
                ceil_buf.append(px)
                ceil_buf.append(py)
                ceil_buf.append(cz_under)
                ceil_buf.append(_MID360_INTENSITY_CEILING)

    # 3. Sample ceiling blobs (100 points per blob on measured 6.0 cm MID-360 bloom disc).
    blob_buf = array("f")
    for bx, by, bz, phys_d in blobs:
        eff_r = 0.5 * max(phys_d, _MID360_BLOB_BLOOM_DIAMETER_M)
        n_pts = _MID360_BLOB_POINTS_PER_MARKER
        for k in range(n_pts):
            frac = math.sqrt((k + 0.5) / float(n_pts))
            r = eff_r * frac
            ang = k * _GOLDEN_ANGLE_RAD
            px = bx + r * math.cos(ang)
            py = by + r * math.sin(ang)
            pz = bz + 0.002 * math.sin(ang)
            inten = _MID360_INTENSITY_BLOB_CENTER - (
                _MID360_INTENSITY_BLOB_CENTER - _MID360_INTENSITY_BLOB_EDGE
            ) * frac
            blob_buf.append(px)
            blob_buf.append(py)
            blob_buf.append(pz)
            blob_buf.append(inten)

    # 4. Sample floor plane (z = 0.0, intensity 60.0), adapting spacing only if needed to keep floor < 25%.
    if ceiling_slab is not None:
        fx0, fx1, fy0, fy1 = ceiling_slab[0], ceiling_slab[1], ceiling_slab[2], ceiling_slab[3]
    else:
        fx0, fx1, fy0, fy1 = min_x, max_x, min_y, max_y

    n_above = (len(wall_buf) + len(ceil_buf) + len(blob_buf)) // 4
    eff_floor_step = floor_step_m
    floor_area = max(0.01, (fx1 - fx0) * (fy1 - fy0))
    max_floor_pts = max(400, int(0.22 * n_above / 0.78)) if n_above > 0 else 10000
    est_floor_pts = floor_area / (eff_floor_step * eff_floor_step)
    if est_floor_pts > max_floor_pts:
        eff_floor_step = math.sqrt(floor_area / float(max_floor_pts))

    floor_buf = array("f")
    fnx = max(2, int(math.floor((fx1 - fx0) / eff_floor_step)) + 1)
    fny = max(2, int(math.floor((fy1 - fy0) / eff_floor_step)) + 1)
    fdx = (fx1 - fx0) / float(fnx - 1)
    fdy = (fy1 - fy0) / float(fny - 1)
    for ix in range(fnx):
        px = fx0 + ix * fdx
        for iy in range(fny):
            py = fy0 + iy * fdy
            floor_buf.append(px)
            floor_buf.append(py)
            floor_buf.append(0.0)
            floor_buf.append(_MID360_INTENSITY_FLOOR)

    n_floor = len(floor_buf) // 4
    n_wall = len(wall_buf) // 4
    n_ceiling = len(ceil_buf) // 4
    n_blob_pts = len(blob_buf) // 4
    n_total = n_floor + n_wall + n_ceiling + n_blob_pts

    if sys.byteorder != "little":
        floor_buf.byteswap()
        wall_buf.byteswap()
        ceil_buf.byteswap()
        blob_buf.byteswap()

    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        f"WIDTH {n_total}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n_total}\n"
        "DATA binary\n"
    ).encode("ascii")

    parent = os.path.dirname(os.path.abspath(out_pcd_path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(out_pcd_path, "wb") as fh:
        fh.write(header)
        fh.write(floor_buf.tobytes())
        fh.write(wall_buf.tobytes())
        fh.write(ceil_buf.tobytes())
        fh.write(blob_buf.tobytes())

    return {
        "total_points": n_total,
        "floor_points": n_floor,
        "wall_points": n_wall,
        "ceiling_points": n_ceiling,
        "blob_points": n_blob_pts,
        "blob_count": len(blobs),
        "floor_fraction": (n_floor / float(n_total)) if n_total else 0.0,
    }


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
    parser.add_argument("--out-3d-pcd", default="", help="Write deterministic 3D binary XYZI PCD map to this path")
    parser.add_argument("--out-blobs-txt", default="", help="Write ceiling blob markers.txt parsed from world SDF")
    parser.add_argument("--write-nodes", default="",
                        help="Copy validated companion <world>_nodes.json (if present) to this path")
    parser.add_argument("--slice-z", type=float, default=0.120, help="LiDAR scan-plane slice height [m]")
    parser.add_argument("--step-m", type=float, default=0.005, help="Map boundary point spacing [m]")
    parser.add_argument("--wall-step-m", type=float, default=0.038, help="3D PCD wall/racking sampling spacing [m]")
    parser.add_argument("--floor-step-m", type=float, default=0.045, help="3D PCD floor grid spacing [m]")
    parser.add_argument("--ceiling-step-m", type=float, default=0.15, help="3D PCD ceiling grid spacing [m]")
    parser.add_argument(
        "--resource-path",
        default="",
        help="Colon-separated model directories for resolving SDF <include> URIs (supplements GZ_SIM_RESOURCE_PATH)",
    )
    parser.add_argument(
        "--ignore-unresolved-includes",
        action="store_true",
        help="Skip unresolved/online <include> URIs (used only for view-only upstream showcase worlds)",
    )
    parser.add_argument(
        "--exclude-pattern",
        action="append",
        default=[],
        help="Additional case-insensitive substring of model/include names to exclude from the static map (repeatable)",
    )
    args = parser.parse_args()

    explicit_preset = args.cart
    if args.row and (args.pose or explicit_preset):
        parser.error("--row cannot be combined with --pose or --preset/--cart")
    pose_spec = None
    preset = None
    if _HAS_ROLLTAINER_GEN:
        if args.pose:
            pose_spec = get_named_pose(args.pose)
            preset = get_cart_preset(explicit_preset or pose_spec.preset_name)
        else:
            preset = get_cart_preset(explicit_preset or "reference")
    elif args.write_world or args.write_launch_args or args.write_tool_yaml:
        parser.error("rolltainer_world_gen.py is required for --write-world/--write-launch-args/--write-tool-yaml")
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
        extra_excl = tuple(p.strip() for p in (args.exclude_pattern or []) if p.strip())
        n_pts = generate_map_pcd_from_world(
            world_in,
            args.write_map,
            slice_z_m=args.slice_z,
            step_m=args.step_m,
            exclude_prefixes=DEFAULT_MOVABLE_KEYWORDS + extra_excl,
            resource_path=args.resource_path,
            ignore_unresolved_includes=args.ignore_unresolved_includes,
        )
        if args.write_map != "-":
            print(f"MAP_GENERATED: points={n_pts} slice_z={args.slice_z:.3f} path={args.write_map}")
        else:
            print(f"MAP_GENERATED: points={n_pts} slice_z={args.slice_z:.3f} path=-", file=sys.stderr)
        did_work = True

    if args.out_3d_pcd:
        world_in = resolved_world or args.write_world
        if not world_in:
            parser.error("--out-3d-pcd requires --world (or --write-world)")
        extra_excl = tuple(p.strip() for p in (args.exclude_pattern or []) if p.strip())
        stats = generate_3d_intensity_pcd_from_world(
            world_in,
            args.out_3d_pcd,
            wall_step_m=args.wall_step_m,
            floor_step_m=args.floor_step_m,
            ceiling_step_m=args.ceiling_step_m,
            exclude_prefixes=DEFAULT_MOVABLE_KEYWORDS + extra_excl,
            resource_path=args.resource_path,
            ignore_unresolved_includes=args.ignore_unresolved_includes,
        )
        print(
            f"MAP_3D_GENERATED: total={stats['total_points']} floor={stats['floor_points']} "
            f"walls={stats['wall_points']} ceiling={stats['ceiling_points']} "
            f"blobs={stats['blob_count']} ({stats['blob_points']} pts) "
            f"floor_frac={stats['floor_fraction']:.3f} path={args.out_3d_pcd}"
        )
        did_work = True

    if args.out_blobs_txt:
        world_in = resolved_world or args.write_world
        if not world_in:
            parser.error("--out-blobs-txt requires --world (or --write-world)")
        blobs = extract_ceiling_blobs_from_world(world_in)
        from ceiling_blobs_lib import format_markers_txt  # noqa: E402

        parent = os.path.dirname(os.path.abspath(args.out_blobs_txt))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(args.out_blobs_txt, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(format_markers_txt([(x, y, z) for x, y, z, _ in blobs]))
        print(f"BLOBS_TXT_GENERATED: blobs={len(blobs)} path={args.out_blobs_txt}")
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
        parser.error(
            "specify at least one of --write-world, --write-launch-args, --write-tool-yaml, "
            "--write-map, --out-3d-pcd, --out-blobs-txt, or --write-nodes"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
