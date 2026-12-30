#!/usr/bin/env python3
"""Generate Gazebo URDF visual fragments and binary STL meshes for trolley_cart from local geometry/.

Reads module-owned trolley geometry from geometry/trolley_parts.py,
passing the 2D LiDAR half-beam width explicitly, and writes:
  - <out_dir>/trolley_body_visual.xacro  (xacro macro with <visual> elements only; zero <collision>)
  - <out_dir>/<mesh_name>.stl            (watertight binary STL visual meshes)
"""

import argparse
import math
import os
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

# Gazebo's own 2D LiDAR device constant (2160 beams across 360 deg -> half beam = 1/12 deg).
STL27L_HALF_BEAM_DEG = 360.0 / 2160.0 / 2.0
TROLLEY_SCANNER_POSE = (0.395847, 0.015285, -1.564128)
TROLLEY_SCAN_Z_M = 0.135


def _rgba_text(color_rgb) -> tuple[str, str]:
    """Format calibrated OGRE2 linear RGB/RGBA tuple into deterministic URDF material name + text."""
    vals = [max(0.0, min(1.0, float(v))) for v in color_rgb]
    if len(vals) == 3:
        r, g, b = vals
        a = 1.0
    else:
        r, g, b, a = vals[0], vals[1], vals[2], vals[3]
    key = (
        f"trolley_rgba_{int(round(r * 255)):03d}_{int(round(g * 255)):03d}_"
        f"{int(round(b * 255)):03d}_{int(round(a * 255)):03d}"
    )
    return key, f"{r:.4f} {g:.4f} {b:.4f} {a:.4f}"


def _write_binary_stl(path: Path, triangles: np.ndarray) -> None:
    """Write an (M, 3, 3) float32 triangle array as a valid binary STL with unit facet normals."""
    tris = np.asarray(triangles, dtype=np.float32)
    if tris.ndim != 3 or tris.shape[1:] != (3, 3) or tris.shape[0] == 0:
        raise ValueError(f"invalid triangle array shape {tris.shape} for {path}")
    edges1 = tris[:, 1, :] - tris[:, 0, :]
    edges2 = tris[:, 2, :] - tris[:, 0, :]
    normals = np.cross(edges1, edges2)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    valid = norms[:, 0] > 1e-12
    normals = np.where(valid[:, None], normals / np.where(valid[:, None], norms, 1.0), 0.0).astype(np.float32)

    header = b"gazebo_sim procedural trolley visual mesh".ljust(80, b"\x00")[:80]
    with path.open("wb") as fh:
        fh.write(header)
        fh.write(struct.pack("<I", tris.shape[0]))
        for idx in range(tris.shape[0]):
            n = normals[idx]
            v0, v1, v2 = tris[idx]
            fh.write(
                struct.pack(
                    "<12fH",
                    float(n[0]), float(n[1]), float(n[2]),
                    float(v0[0]), float(v0[1]), float(v0[2]),
                    float(v1[0]), float(v1[1]), float(v1[2]),
                    float(v2[0]), float(v2[1]), float(v2[2]),
                    0,
                )
            )


def _polygon_normal(pts: np.ndarray) -> np.ndarray:
    normal = np.zeros(3, dtype=np.float64)
    n = len(pts)
    for i in range(n):
        a = pts[i] - pts[0]
        b = pts[(i + 1) % n] - pts[0]
        normal += np.cross(a, b)
    return normal


def _fillet_section(vertices: np.ndarray, radius: float, arc_segments: int) -> np.ndarray:
    """Round each polygon corner in-plane with circular fillets."""
    arcs = []
    n = len(vertices)
    for i in range(n):
        corner = vertices[i]
        sides = np.stack((vertices[(i - 1) % n] - corner, vertices[(i + 1) % n] - corner))
        lengths = np.linalg.norm(sides, axis=1)
        before, after = sides / lengths[:, None]
        angle = math.acos(float(np.clip(before @ after, -1.0, 1.0)))
        tangent = min(radius / math.tan(angle * 0.5), 0.49 * float(lengths.min()))
        center = corner + (before + after) * tangent / (1.0 + math.cos(angle))
        a = corner + tangent * before - center
        b = corner + tangent * after - center
        arc_angle = math.pi - angle
        sin_arc = math.sin(arc_angle)
        for step in range(arc_segments + 1):
            frac = step / arc_segments
            pt = center + (math.sin((1.0 - frac) * arc_angle) * a + math.sin(frac * arc_angle) * b) / sin_arc
            arcs.append(pt)
    return np.asarray(arcs, dtype=np.float64)


def _fan_cap_triangles(ring: np.ndarray, reverse: bool) -> list[np.ndarray]:
    center = ring.mean(axis=0)
    n = len(ring)
    out = []
    for i in range(n):
        j = (i + 1) % n
        if reverse:
            out.append(np.stack((center, ring[j], ring[i])))
        else:
            out.append(np.stack((center, ring[i], ring[j])))
    return out


def _triangulate_prism(part: dict) -> np.ndarray:
    """Triangulate a plain extruded prism or tapered rounded-end cheek into (M, 3, 3) float32."""
    corners = np.asarray(part["corners_m"], dtype=np.float64)
    sweep = np.asarray(part["sweep_m"], dtype=np.float64)
    normal = _polygon_normal(corners)
    end_profile = part.get("end_profile_m")

    if end_profile is not None:
        end = np.asarray(end_profile, dtype=np.float64)
        if float(normal @ sweep) < 0.0:
            corners = corners[::-1]
            end = end[::-1]
        axis = sweep / np.linalg.norm(sweep)
        edge_r = float(part.get("edge_radius_m", 0.005))
        start = _fillet_section(corners, edge_r, arc_segments=5)
        bend = start + sweep
        tip = _fillet_section(end, edge_r, arc_segments=5)
        axial = np.outer((tip - bend) @ axis, axis)
        transverse = tip - bend - axial
        sweep_segments = 12
        theta = np.linspace(0.0, math.pi * 0.5, sweep_segments + 1)[:, None, None]
        rings = np.concatenate(([start], bend + axial * np.sin(theta) + transverse * (1.0 - np.cos(theta))))
    else:
        if float(normal @ sweep) < 0.0:
            corners = corners[::-1]
        rings = np.stack((corners, corners + sweep), axis=0)

    tris: list[np.ndarray] = []
    tris.extend(_fan_cap_triangles(rings[0], reverse=True))
    tris.extend(_fan_cap_triangles(rings[-1], reverse=False))
    ring_count, width, _ = rings.shape
    for r in range(ring_count - 1):
        for i in range(width):
            j = (i + 1) % width
            p00, p01 = rings[r, i], rings[r, j]
            p10, p11 = rings[r + 1, i], rings[r + 1, j]
            tris.append(np.stack((p00, p01, p11)))
            tris.append(np.stack((p00, p11, p10)))
    return np.asarray(tris, dtype=np.float32)


def _rod_pose_and_length(start_m, end_m) -> tuple[tuple[float, float, float], tuple[float, float, float], float]:
    s = np.asarray(start_m, dtype=np.float64)
    e = np.asarray(end_m, dtype=np.float64)
    diff = e - s
    length = float(np.linalg.norm(diff))
    if length <= 1e-9:
        return (float(s[0]), float(s[1]), float(s[2])), (0.0, 0.0, 0.0), 0.0
    u = diff / length
    mid = 0.5 * (s + e)
    pitch = math.acos(max(-1.0, min(1.0, float(u[2]))))
    yaw = math.atan2(float(u[1]), float(u[0])) if math.hypot(float(u[0]), float(u[1])) > 1e-9 else 0.0
    return (float(mid[0]), float(mid[1]), float(mid[2])), (0.0, pitch, yaw), length


def _add_visual(parent: ET.Element, name: str, xyz, rpy, color_rgb) -> ET.Element:
    vis = ET.SubElement(parent, "visual", {"name": f"trolley_{name}"})
    ET.SubElement(
        vis,
        "origin",
        {
            "xyz": f"{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f}",
            "rpy": f"{rpy[0]:.6f} {rpy[1]:.6f} {rpy[2]:.6f}",
        },
    )
    geom = ET.SubElement(vis, "geometry")
    mat_name, rgba = _rgba_text(color_rgb)
    mat = ET.SubElement(vis, "material", {"name": mat_name})
    ET.SubElement(mat, "color", {"rgba": rgba})
    return geom


def generate_trolley_visuals(out_dir: Path, mesh_uri_prefix: str = "") -> dict[str, int]:
    """Generate trolley_body_visual.xacro and all binary STL visual meshes into out_dir."""
    here_str = str(Path(__file__).resolve().parent)
    if here_str not in sys.path:
        sys.path.insert(0, here_str)

    from geometry.trolley_parts import trolley_parts

    parts = trolley_parts(TROLLEY_SCANNER_POSE, TROLLEY_SCAN_Z_M, half_beam_deg=STL27L_HALF_BEAM_DEG)
    out_dir.mkdir(parents=True, exist_ok=True)
    out_abs = out_dir.resolve()
    uri_base = mesh_uri_prefix.rstrip("/") if mesh_uri_prefix else f"file://{out_abs}"

    xacro_ns = "http://www.ros.org/wiki/xacro"
    ET.register_namespace("xacro", xacro_ns)
    root = ET.Element("robot", {"xmlns:xacro": xacro_ns})
    macro = ET.SubElement(root, f"{{{xacro_ns}}}macro", {"name": "trolley_cart_body_visuals"})

    counts = {"boxes": 0, "rods": 0, "prisms": 0, "sculpted": 0, "domes": 0, "triangles": 0}

    # Corner casters are articulated 2-joint dynamic swivel links in trolley_cart.urdf.xacro,
    # so omit their static baked duplicates from the runtime chassis visual (model.stl keeps them).
    _dynamic_caster_prefixes = ("caster_tread_", "caster_fork_", "caster_hub_")

    for mesh_part in parts.get("sculpted", []):
        tris = np.asarray(mesh_part["tris"], dtype=np.float32)
        stl_path = out_abs / f"{mesh_part['name']}.stl"
        _write_binary_stl(stl_path, tris)
        geom = _add_visual(macro, mesh_part["name"], (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), mesh_part["color"])
        ET.SubElement(geom, "mesh", {"filename": f"{uri_base}/{mesh_part['name']}.stl"})
        counts["sculpted"] += 1
        counts["triangles"] += int(tris.shape[0])

    for box in parts["boxes"]:
        if box.get("group") == "ray_only" or box["name"].startswith(_dynamic_caster_prefixes):
            continue
        geom = _add_visual(macro, box["name"], box["center_m"], (0.0, 0.0, 0.0), box["color"])
        sx, sy, sz = box["size_m"]
        ET.SubElement(geom, "box", {"size": f"{sx:.6f} {sy:.6f} {sz:.6f}"})
        counts["boxes"] += 1

    for rod in parts["rods"]:
        if rod.get("group") == "ray_only" or rod["name"].startswith(_dynamic_caster_prefixes):
            continue
        mid, rpy, length = _rod_pose_and_length(rod["start_m"], rod["end_m"])
        if length <= 1e-6:
            continue
        geom = _add_visual(macro, rod["name"], mid, rpy, rod["color"])
        ET.SubElement(geom, "cylinder", {"radius": f"{float(rod['radius_m']):.6f}", "length": f"{length:.6f}"})
        counts["rods"] += 1

    for dome in parts["domes"]:
        geom = _add_visual(macro, dome["name"], dome["center_m"], (0.0, 0.0, 0.0), dome["color"])
        ET.SubElement(geom, "sphere", {"radius": f"{float(dome['radius_m']):.6f}"})
        counts["domes"] += 1

    for prism in parts["prisms"]:
        tris = _triangulate_prism(prism)
        stl_path = out_abs / f"{prism['name']}.stl"
        _write_binary_stl(stl_path, tris)
        geom = _add_visual(macro, prism["name"], (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), prism["color"])
        ET.SubElement(geom, "mesh", {"filename": f"{uri_base}/{prism['name']}.stl"})
        counts["prisms"] += 1
        counts["triangles"] += int(tris.shape[0])

    # Render clean xacro XML (replace ElementTree namespace wrapper with standard xmlns:xacro header).
    ET.indent(root, space="  ")
    raw_xml = ET.tostring(root, encoding="unicode")
    raw_xml = raw_xml.replace(
        f'<robot xmlns:xacro="{xacro_ns}" xmlns:xacro="{xacro_ns}">',
        f'<robot xmlns:xacro="{xacro_ns}">',
    )
    xacro_out = out_abs / "trolley_body_visual.xacro"
    xacro_out.write_text('<?xml version="1.0"?>\n' + raw_xml + "\n", encoding="utf-8")
    return counts


def export_trolley_model_stl(out_path: Path) -> int:
    """Export combined watertight binary model.stl (metres) for browser rendering."""
    here = Path(__file__).resolve().parent
    common_dir = here.parent / "common"
    for p in (str(here), str(common_dir)):
        if p not in sys.path:
            sys.path.insert(0, p)

    from geometry.trolley_parts import trolley_parts
    from stl_primitives import box_tris, cylinder_axis, transform_tris, write_binary_stl

    parts = trolley_parts(TROLLEY_SCANNER_POSE, TROLLEY_SCAN_Z_M, half_beam_deg=STL27L_HALF_BEAM_DEG)
    tris = []
    for mesh_part in parts.get("sculpted", []):
        tris.extend(mesh_part["tris"])
    for box in parts["boxes"]:
        if box.get("group") == "ray_only":
            continue
        cx, cy, cz = (float(v) for v in box["center_m"])
        sx, sy, sz = (float(v) for v in box["size_m"])
        tris.extend(box_tris(cx, cy, cz, sx, sy, sz))
    for rod in parts["rods"]:
        if rod.get("group") == "ray_only":
            continue
        s = tuple(float(v) for v in rod["start_m"])
        e = tuple(float(v) for v in rod["end_m"])
        tris.extend(cylinder_axis(s, e, float(rod["radius_m"]), segs=12))
    for dome in parts["domes"]:
        cx, cy, cz = (float(v) for v in dome["center_m"])
        r = float(dome["radius_m"])
        tris.extend(cylinder_axis((cx, cy, cz - r), (cx, cy, cz + r), r, segs=12))
    for prism in parts["prisms"]:
        arr = _triangulate_prism(prism)
        for tri in arr:
            tris.append((
                (float(tri[0, 0]), float(tri[0, 1]), float(tri[0, 2])),
                (float(tri[1, 0]), float(tri[1, 1]), float(tri[1, 2])),
                (float(tri[2, 0]), float(tri[2, 1]), float(tri[2, 2])),
            ))
    # Drive wheels & hubs (wb=0.264 m, wr=0.0855 m) and upside-down 2D LiDAR housing.
    for y_sign in (1.0, -1.0):
        yc = y_sign * 0.132
        tris.extend(cylinder_axis((0.0, yc - 0.021, 0.0855), (0.0, yc + 0.021, 0.0855), 0.0855, segs=24))
        tris.extend(cylinder_axis((0.0, yc - 0.022, 0.0855), (0.0, yc + 0.022, 0.0855), 0.068, segs=20))
    stl_local = list(cylinder_axis((0.000186, -0.012184, -0.0093), (0.000186, -0.012184, 0.0067), 0.017645, segs=16))
    tris.extend(transform_tris(stl_local, (TROLLEY_SCANNER_POSE[0], TROLLEY_SCANNER_POSE[1], TROLLEY_SCAN_Z_M), (0.0, 0.0, TROLLEY_SCANNER_POSE[2])))
    return write_binary_stl(out_path.resolve(), tris, "trolley_cart_model")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--out-dir",
        default=str(Path(__file__).resolve().parent / "meshes"),
        help="Output directory for generated xacro and STL meshes (default: ./meshes)",
    )
    parser.add_argument(
        "--mesh-uri-prefix",
        default="",
        help="Optional URI prefix for <mesh filename=...> (default: file://<out_dir>)",
    )
    parser.add_argument(
        "--export-model-stl",
        default="",
        help="Optional output path to export combined browser model.stl in metres",
    )
    args = parser.parse_args(argv)
    if args.export_model_stl:
        size = export_trolley_model_stl(Path(args.export_model_stl))
        print(f"TROLLEY_MODEL_STL: {os.path.abspath(args.export_model_stl)} ({size} bytes, {(size - 84) // 50} tris)", flush=True)
        return 0
    counts = generate_trolley_visuals(Path(args.out_dir), mesh_uri_prefix=args.mesh_uri_prefix)
    print(
        f"TROLLEY_VISUALS: GENERATED sculpted={counts['sculpted']} boxes={counts['boxes']} "
        f"rods={counts['rods']} prisms={counts['prisms']} domes={counts['domes']} "
        f"triangles={counts['triangles']} out_dir={os.path.abspath(args.out_dir)}",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
