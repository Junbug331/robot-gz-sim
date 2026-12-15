#!/usr/bin/env python3
"""Generate watertight procedural binary STL meshes for RealSense D435, swappable 2D LiDARs,
TurtleBot3 Waffle Pi / Burger decks, and OpenMANIPULATOR-X links.

Zero external dependencies (Python stdlib only). All coordinates are in metres in each link's
REP-103 frame (+X forward, +Y left, +Z up).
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
    extrude_polygon_z as _extrude_polygon_z,
    rounded_rect_ring as _rounded_rect_ring,
    write_binary_stl as _write_binary_stl,
)

# Intel RealSense D435 mechanical dimensions (metres; Intel D400 Series Datasheet & _d435.urdf.xacro).
D435_DEPTH_M = 0.02505
D435_WIDTH_M = 0.0900
D435_HEIGHT_M = 0.0250
D435_FRONT_GLASS_X_M = 0.0043
D435_HOUSING_CY_M = -0.0175       # housing center relative to Left IR (depth origin)
D435_COLOR_OFFSET_Y_M = 0.0150    # RGB sensor +15 mm along +Y
D435_INFRA2_OFFSET_Y_M = -0.0500  # Right IR -50 mm along +Y (50 mm baseline)
D435_PROJECTOR_OFFSET_Y_M = -0.0210


def build_realsense_d435_body_tris() -> list[Tri]:
    """Silver anodized aluminum D435 enclosure in Left-IR (depth) frame (90.0 x 25.05 x 25.0 mm)."""
    x_front = D435_FRONT_GLASS_X_M - 0.0020
    x_back_outer = D435_FRONT_GLASS_X_M - D435_DEPTH_M
    x_back_shell = x_back_outer + 0.0012
    yc = D435_HOUSING_CY_M
    hy = D435_WIDTH_M * 0.5
    hz = D435_HEIGHT_M * 0.5
    r = 0.0035

    ring_yz = _rounded_rect_ring(yc - hy, yc + hy, -hz, hz, r, r, r, r, segs=6)
    tris = _extrude_polygon_x(ring_yz, x_back_shell, x_front)
    boss_yz = _rounded_rect_ring(yc - 0.016, yc + 0.016, -0.008, 0.008, 0.002, 0.002, 0.002, 0.002, segs=4)
    tris.extend(_extrude_polygon_x(boss_yz, x_back_outer, x_back_shell))
    return tris


def build_realsense_d435_glass_tris() -> list[Tri]:
    """Dark front optical glass faceplate and four optical window bezels (RGB +15, IR1 0, Proj -21, IR2 -50 mm)."""
    x0 = D435_FRONT_GLASS_X_M - 0.0020
    x_face = D435_FRONT_GLASS_X_M - 0.0004
    x1 = D435_FRONT_GLASS_X_M
    yc = D435_HOUSING_CY_M
    hy = D435_WIDTH_M * 0.5 - 0.0025
    hz = D435_HEIGHT_M * 0.5 - 0.0025
    r = 0.0025

    face_yz = _rounded_rect_ring(yc - hy, yc + hy, -hz, hz, r, r, r, r, segs=6)
    tris = _extrude_polygon_x(face_yz, x0, x_face)
    lenses = (
        (D435_COLOR_OFFSET_Y_M, 0.0048),      # RGB sensor (+15 mm)
        (0.0, 0.0048),                        # Left IR (infra1 / depth origin)
        (D435_PROJECTOR_OFFSET_Y_M, 0.0040),  # IR pattern projector
        (D435_INFRA2_OFFSET_Y_M, 0.0048),     # Right IR (infra2, 50 mm baseline)
    )
    for ly, rad in lenses:
        tris.extend(_cylinder_axis((x_face - 0.0002, ly, 0.0), (x1, ly, 0.0), rad, segs=14))
    return tris


def build_lidar_lds02_tris() -> list[Tri]:
    """ROBOTIS LDS-02 360-deg planar scanner housing (70 x 90 x 42 mm; scan plane at z = 0)."""
    tris = _box_tris(-0.008, 0.0, -0.020, 0.090, 0.070, 0.022)
    tris.extend(_cylinder_axis((0.0, 0.0, -0.009), (0.0, 0.0, 0.011), 0.032, segs=24))
    tris.extend(_cylinder_axis((0.0, 0.0, 0.011), (0.0, 0.0, 0.015), 0.034, segs=24))
    return tris


def build_lidar_ydlidar_tg_tris() -> list[Tri]:
    """EAI YDLIDAR TG50/TG15 cylindrical enclosed scanner (Phi 75.8 x 34.7 mm; scan plane at z = 0)."""
    tris = _cylinder_axis((0.0, 0.0, -0.022), (0.0, 0.0, -0.008), 0.0379, segs=28)
    tris.extend(_cylinder_axis((0.0, 0.0, -0.008), (0.0, 0.0, 0.008), 0.0365, segs=28))
    tris.extend(_cylinder_axis((0.0, 0.0, 0.008), (0.0, 0.0, 0.0127), 0.0379, segs=28))
    return tris


def build_lidar_rplidar_s3_tris() -> list[Tri]:
    """SLAMTEC RPLIDAR S3 compact optical scanner (55.6 x 59.8 x 41.3 mm; scan plane at z = 0)."""
    ring = _rounded_rect_ring(-0.0299, 0.0299, -0.0278, 0.0278, 0.006, 0.006, 0.006, 0.006, segs=4)
    tris = _extrude_polygon_z(ring, -0.0273, -0.008)
    tris.extend(_cylinder_axis((0.0, 0.0, -0.008), (0.0, 0.0, 0.009), 0.0265, segs=24))
    tris.extend(_cylinder_axis((0.0, 0.0, 0.009), (0.0, 0.0, 0.014), 0.0278, segs=24))
    return tris


def build_tb3_waffle_pi_chassis_tris() -> list[Tri]:
    """TurtleBot3 Waffle Pi two-tier chassis deck (266 x 266 mm centered at x=-0.064, z=0..0.094 m in base_link)."""
    ring = _rounded_rect_ring(-0.197, 0.069, -0.133, 0.133, 0.018, 0.018, 0.018, 0.018, segs=6)
    tris = _extrude_polygon_z(ring, 0.008, 0.016)      # lower base plate
    tris.extend(_extrude_polygon_z(ring, 0.086, 0.094))  # upper manipulation deck plate
    # 4 corner hexagonal/cylindrical standoffs + 2 mid supports
    for sx in (-0.175, -0.064, 0.047):
        for sy in (-0.112, 0.112):
            tris.extend(_cylinder_axis((sx, sy, 0.016), (sx, sy, 0.086), 0.006, segs=10))
    # Rear 3S LiPo battery pack + OpenCR 1.0 board + Raspberry Pi 4 silhouette
    tris.extend(_box_tris(-0.135, 0.0, 0.036, 0.075, 0.110, 0.032))
    tris.extend(_box_tris(-0.020, 0.0, 0.056, 0.105, 0.075, 0.014))
    # Drive motor housings around wheel axle (x=0, y=+-0.110, z=0.023)
    for sy in (-0.110, 0.110):
        tris.extend(_box_tris(0.0, sy, 0.023, 0.046, 0.036, 0.034))
    return tris


def build_tb3_burger_chassis_tris() -> list[Tri]:
    """TurtleBot3 Burger lowered 3-tier manipulation chassis (140 x 140 mm centered at x=-0.032, z=0.008..0.105 m)."""
    ring = _rounded_rect_ring(-0.102, 0.038, -0.070, 0.070, 0.014, 0.014, 0.014, 0.014, segs=6)
    tris = _extrude_polygon_z(ring, 0.008, 0.015)       # lower plate
    tris.extend(_extrude_polygon_z(ring, 0.052, 0.058))  # mid electronics plate
    tris.extend(_extrude_polygon_z(ring, 0.098, 0.105))  # top arm/lidar deck plate
    for sx in (-0.088, 0.024):
        for sy in (-0.056, 0.056):
            tris.extend(_cylinder_axis((sx, sy, 0.015), (sx, sy, 0.098), 0.005, segs=10))
    # Battery + OpenCR + motor blocks
    tris.extend(_box_tris(-0.048, 0.0, 0.033, 0.070, 0.085, 0.028))
    tris.extend(_box_tris(-0.032, 0.0, 0.072, 0.085, 0.075, 0.016))
    for sy in (-0.054, 0.054):
        tris.extend(_box_tris(0.0, sy, 0.023, 0.042, 0.028, 0.032))
    return tris


def build_omx_link1_tris() -> list[Tri]:
    """OpenMANIPULATOR-X link1 base pedestal (mounts to base_link, joint1 at (0.012, 0, 0.017))."""
    tris = _box_tris(0.0, 0.0, 0.0085, 0.064, 0.052, 0.017)
    tris.extend(_cylinder_axis((0.012, 0.0, 0.0), (0.012, 0.0, 0.020), 0.020, segs=20))
    return tris


def build_omx_link2_tris() -> list[Tri]:
    """OpenMANIPULATOR-X link2 shoulder turret (joint2 at (0, 0, 0.0595))."""
    tris = _cylinder_axis((0.0, 0.0, 0.002), (0.0, 0.0, 0.024), 0.020, segs=20)
    tris.extend(_box_tris(0.0, 0.0, 0.046, 0.034, 0.042, 0.046))
    tris.extend(_cylinder_axis((0.0, -0.023, 0.0595), (0.0, 0.023, 0.0595), 0.014, segs=16))
    return tris


def build_omx_link3_tris() -> list[Tri]:
    """OpenMANIPULATOR-X link3 upper arm (0.024 m forward, 0.128 m up to joint3)."""
    # Vertical spar + forward offset elbow bracket
    tris = _box_tris(0.0, 0.0, 0.064, 0.024, 0.030, 0.128)
    tris.extend(_box_tris(0.012, 0.0, 0.128, 0.048, 0.034, 0.030))
    tris.extend(_cylinder_axis((0.024, -0.020, 0.128), (0.024, 0.020, 0.128), 0.014, segs=16))
    return tris


def build_omx_link4_tris() -> list[Tri]:
    """OpenMANIPULATOR-X link4 forearm (0.124 m along +X to joint4)."""
    tris = _box_tris(0.062, 0.0, 0.0, 0.124, 0.030, 0.026)
    tris.extend(_box_tris(0.116, 0.0, 0.0, 0.036, 0.036, 0.034))
    tris.extend(_cylinder_axis((0.124, -0.020, 0.0), (0.124, 0.020, 0.0), 0.013, segs=16))
    return tris


def build_omx_link5_tris() -> list[Tri]:
    """OpenMANIPULATOR-X link5 wrist + gripper actuator housing + parallel rail (gripper joints at x=0.0817)."""
    tris = _box_tris(0.032, 0.0, 0.0, 0.064, 0.034, 0.032)
    # XM430 gripper servo block + linear guide rail
    tris.extend(_box_tris(0.068, 0.0, 0.0, 0.034, 0.046, 0.038))
    tris.extend(_box_tris(0.082, 0.0, 0.0, 0.012, 0.082, 0.016))
    return tris


def build_omx_finger_tris() -> list[Tri]:
    """OpenMANIPULATOR-X parallel gripper finger (origin at gripper_{left,right}_joint, tip at x=+0.056 m)."""
    tris = _box_tris(0.024, 0.005, 0.0, 0.054, 0.010, 0.022)
    tris.extend(_box_tris(0.044, 0.002, 0.0, 0.022, 0.006, 0.022))
    return tris


def generate_all(out_dir: Path | None = None) -> dict[Path, int]:
    target = out_dir or (_HERE / "meshes")
    specs: list[tuple[Path, list[Tri], str]] = [
        (target / "realsense_d435_body.stl", build_realsense_d435_body_tris(), "realsense_d435_body"),
        (target / "realsense_d435_glass.stl", build_realsense_d435_glass_tris(), "realsense_d435_glass"),
        (target / "lidar_lds02_housing.stl", build_lidar_lds02_tris(), "lidar_lds02_housing"),
        (target / "lidar_ydlidar_tg_housing.stl", build_lidar_ydlidar_tg_tris(), "lidar_ydlidar_tg_housing"),
        (target / "lidar_rplidar_s3_housing.stl", build_lidar_rplidar_s3_tris(), "lidar_rplidar_s3_housing"),
        (target / "tb3_waffle_pi_chassis.stl", build_tb3_waffle_pi_chassis_tris(), "tb3_waffle_pi_chassis"),
        (target / "tb3_burger_chassis.stl", build_tb3_burger_chassis_tris(), "tb3_burger_chassis"),
        (target / "omx_link1.stl", build_omx_link1_tris(), "omx_link1"),
        (target / "omx_link2.stl", build_omx_link2_tris(), "omx_link2"),
        (target / "omx_link3.stl", build_omx_link3_tris(), "omx_link3"),
        (target / "omx_link4.stl", build_omx_link4_tris(), "omx_link4"),
        (target / "omx_link5.stl", build_omx_link5_tris(), "omx_link5"),
        (target / "omx_finger.stl", build_omx_finger_tris(), "omx_finger"),
    ]
    return {path: _write_binary_stl(path, tris, label) for path, tris, label in specs}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default="", help="Override output directory for generated STLs")
    args = parser.parse_args()
    out_dir = Path(args.out_dir).resolve() if args.out_dir else None
    written = generate_all(out_dir=out_dir)
    for path, size in sorted(written.items()):
        print(f"STL: {path.name} ({size} bytes, {(size - 84) // 50} tris)")
    print(f"TOTAL: {len(written)} meshes, {sum(written.values())} bytes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
