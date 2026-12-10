#!/usr/bin/env python3
"""Generate watertight procedural binary STL meshes for RealSense D455 and WitMotion WT901C.

Zero external dependencies (Python stdlib only, zero external CAD provenance).
All coordinates are in metres in each sensor link's REP-103 frame (+X forward, +Y left, +Z up):
  - realsense_d455_{body,glass}.stl: origin at Left IR / depth reference (d455_link).
    Housing 26 x 124 x 29 mm (Intel D400 Series datasheet), baseline 95 mm,
    depth-to-color -59 mm along +Y, front glass at x = +0.0046 m.
  - wt901_housing.stl: origin at housing center (wt901_imu_link).
    Housing 51.3 x 36.0 x 15.0 mm (WitMotion WT901C datasheet).
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

from stl_primitives import (  # noqa: E402
    Tri,
    box_tris as _box_tris,
    cylinder_axis as _cylinder_axis,
    extrude_polygon_x as _extrude_polygon_x,
    rounded_rect_ring as _rounded_rect_ring,
    write_binary_stl as _write_binary_stl,
)

# Intel RealSense D455 mechanical dimensions (metres; Intel D400 Series Datasheet).
D455_DEPTH_M = 0.026
D455_WIDTH_M = 0.124
D455_HEIGHT_M = 0.029
D455_FRONT_GLASS_X_M = 0.0046  # silicon plane to front glass
D455_DEPTH_PY_M = 0.0475       # Left IR offset from housing centerline (half of 95 mm baseline)
D455_COLOR_OFFSET_Y_M = -0.059
D455_INFRA2_OFFSET_Y_M = -0.095
D455_PROJECTOR_OFFSET_Y_M = -0.0305

# WitMotion WT901C enclosed housing dimensions (metres; WitMotion WT901C Datasheet).
WT901_LEN_M = 0.0513
WT901_WID_M = 0.0360
WT901_HEIGHT_M = 0.0150


def build_realsense_d455_body_tris() -> list[Tri]:
    """Silver anodized aluminum D455 enclosure in Left-IR (depth) frame (exact 26 x 124 x 29 mm)."""
    x_front = D455_FRONT_GLASS_X_M - 0.0020
    x_back_outer = D455_FRONT_GLASS_X_M - D455_DEPTH_M
    x_back_shell = x_back_outer + 0.0015
    yc = -D455_DEPTH_PY_M
    hy = D455_WIDTH_M * 0.5
    hz = D455_HEIGHT_M * 0.5
    r = 0.0035

    ring_yz = _rounded_rect_ring(yc - hy, yc + hy, -hz, hz, r, r, r, r, segs=6)
    tris = _extrude_polygon_x(ring_yz, x_back_shell, x_front)

    # Rear tripod/mount boss plate flush at x_back_outer so overall depth is exact 26.0 mm.
    boss_yz = _rounded_rect_ring(yc - 0.020, yc + 0.020, -0.009, 0.009, 0.002, 0.002, 0.002, 0.002, segs=4)
    tris.extend(_extrude_polygon_x(boss_yz, x_back_outer, x_back_shell))
    return tris


def build_realsense_d455_glass_tris() -> list[Tri]:
    """Dark front optical glass faceplate and four optical window bezels (Left IR, Proj, RGB, Right IR)."""
    x0 = D455_FRONT_GLASS_X_M - 0.0020
    x_face = D455_FRONT_GLASS_X_M - 0.0004
    x1 = D455_FRONT_GLASS_X_M
    yc = -D455_DEPTH_PY_M
    hy = D455_WIDTH_M * 0.5 - 0.0030
    hz = D455_HEIGHT_M * 0.5 - 0.0030
    r = 0.0025

    face_yz = _rounded_rect_ring(yc - hy, yc + hy, -hz, hz, r, r, r, r, segs=6)
    tris = _extrude_polygon_x(face_yz, x0, x_face)

    # Four circular lens aperture rings flush to x1 = D455_FRONT_GLASS_X_M at exact D455 Y stations.
    lenses = (
        (0.0, 0.0055),                       # Left IR (infra1 / depth origin)
        (D455_PROJECTOR_OFFSET_Y_M, 0.0045), # IR pattern projector
        (D455_COLOR_OFFSET_Y_M, 0.0058),     # RGB global-shutter sensor
        (D455_INFRA2_OFFSET_Y_M, 0.0055),    # Right IR (infra2, 95 mm baseline)
    )
    for ly, rad in lenses:
        tris.extend(_cylinder_axis((x_face - 0.0002, ly, 0.0), (x1, ly, 0.0), rad, segs=14))
    return tris


def build_realsense_d455_combined_tris() -> list[Tri]:
    """Combined D455 body + glass triangles for single-mesh model.stl export."""
    return build_realsense_d455_body_tris() + build_realsense_d455_glass_tris()


def build_wt901_housing_tris() -> list[Tri]:
    """WitMotion WT901C enclosed IMU housing (exact 51.3 x 36.0 x 15.0 mm) centered at origin."""
    body_len = 0.0430
    body_wid = WT901_WID_M
    ridge_h = 0.0006
    body_h = WT901_HEIGHT_M - ridge_h
    flange_t = 0.0030
    z_bot = -WT901_HEIGHT_M * 0.5

    # Main rectangular enclosure (z_bot .. z_bot + body_h).
    tris = _box_tris(0.0, 0.0, z_bot + body_h * 0.5, body_len, body_wid, body_h)
    # Two flush bottom mounting ears along +/-X bringing total length to exact 51.3 mm.
    ear_len = (WT901_LEN_M - body_len) * 0.5
    ear_z = z_bot + flange_t * 0.5
    for sx in (-1.0, 1.0):
        tris.extend(_box_tris(sx * (body_len * 0.5 + ear_len * 0.5), 0.0, ear_z, ear_len, body_wid * 0.85, flange_t))
    # Raised +X orientation ridge on top face finishing flush at +WT901_HEIGHT_M / 2 (total height exact 15.0 mm).
    ridge_z = z_bot + body_h + ridge_h * 0.5
    tris.extend(_box_tris(0.006, 0.0, ridge_z, 0.016, 0.004, ridge_h))
    tris.extend(_box_tris(0.015, 0.0, ridge_z, 0.004, 0.010, ridge_h))
    return tris


def generate_all(out_dir: Path | None = None) -> dict[Path, int]:
    """Generate D455 and WT901 binary STLs into models/common/meshes/ (or out_dir)."""
    target = out_dir or (_HERE / "meshes")
    specs: list[tuple[Path, list[Tri], str]] = [
        (target / "realsense_d455_body.stl", build_realsense_d455_body_tris(), "realsense_d455_body"),
        (target / "realsense_d455_glass.stl", build_realsense_d455_glass_tris(), "realsense_d455_glass"),
        (target / "wt901_housing.stl", build_wt901_housing_tris(), "wt901_housing"),
    ]
    return {path: _write_binary_stl(path, tris, label) for path, tris, label in specs}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default="", help="Override output directory for generated STLs")
    args = parser.parse_args()
    out_dir = Path(args.out_dir).resolve() if args.out_dir else None
    written = generate_all(out_dir=out_dir)
    for path, size in sorted(written.items()):
        print(f"STL: {path} ({size} bytes, {(size - 84) // 50} tris)")
    print(f"TOTAL: {len(written)} meshes, {sum(written.values())} bytes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
