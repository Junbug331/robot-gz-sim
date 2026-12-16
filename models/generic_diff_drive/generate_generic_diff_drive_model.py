#!/usr/bin/env python3
"""Deterministic procedural binary STL generator for models/generic_diff_drive/model.stl.

Generates a closed, watertight base-frame mesh in metres (x forward, y left, z up, floor at z=0)
matching models/generic_diff_drive/generic_diff_drive.urdf.xacro.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

_HERE = Path(__file__).resolve().parent
_COMMON = _HERE.parent / "common"
if str(_COMMON) not in sys.path:
    sys.path.insert(0, str(_COMMON))

from stl_primitives import Tri, box_tris, cylinder_axis, write_binary_stl  # noqa: E402

# Dimensions pinned to models/generic_diff_drive/generic_diff_drive.urdf.xacro (metres, base_link).
WHEEL_BASE_M = 0.50
WHEEL_RADIUS_M = 0.08
WHEEL_WIDTH_M = 0.045
CHASSIS_LENGTH_M = 0.60
CHASSIS_WIDTH_M = 0.45
CHASSIS_HEIGHT_M = 0.25


def build_generic_diff_drive_model_tris() -> list[Tri]:
    """Assemble closed base_link mesh (metres, floor z=0) for generic_diff_drive."""
    tris: list[Tri] = []
    chassis_center_z_m = WHEEL_RADIUS_M + CHASSIS_HEIGHT_M * 0.5
    chassis_top_z_m = WHEEL_RADIUS_M + CHASSIS_HEIGHT_M

    # Main rectangular chassis hull.
    tris.extend(box_tris(0.0, 0.0, chassis_center_z_m, CHASSIS_LENGTH_M, CHASSIS_WIDTH_M, CHASSIS_HEIGHT_M))

    # Front orientation stripe (+x forward indicator).
    tris.extend(box_tris(CHASSIS_LENGTH_M * 0.5 + 0.01, 0.0, chassis_center_z_m, 0.02, CHASSIS_WIDTH_M * 0.8, 0.06))

    # Static left and right drive wheels resting on z=0.
    half_track_m = WHEEL_BASE_M * 0.5
    half_wheel_w_m = WHEEL_WIDTH_M * 0.5
    for y_sign in (1.0, -1.0):
        base_wheel_y_m = y_sign * half_track_m
        base_p0_m = (0.0, base_wheel_y_m - half_wheel_w_m, WHEEL_RADIUS_M)
        base_p1_m = (0.0, base_wheel_y_m + half_wheel_w_m, WHEEL_RADIUS_M)
        tris.extend(cylinder_axis(base_p0_m, base_p1_m, WHEEL_RADIUS_M, segs=24))

    # Top LiDAR housing at (+0.18, 0.0, chassis_top_z_m .. chassis_top_z_m + 0.06).
    tris.extend(
        cylinder_axis(
            (0.18, 0.0, chassis_top_z_m),
            (0.18, 0.0, chassis_top_z_m + 0.06),
            0.045,
            segs=24,
        )
    )

    # Top IMU block at (0.0, 0.0, chassis_top_z_m + 0.01).
    tris.extend(box_tris(0.0, 0.0, chassis_top_z_m + 0.01, 0.04, 0.04, 0.02))
    return tris


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--out",
        default=str(_HERE / "model.stl"),
        help="Output binary STL path (default: models/generic_diff_drive/model.stl)",
    )
    args = parser.parse_args(argv)
    out_path = Path(args.out).resolve()
    tris = build_generic_diff_drive_model_tris()
    size_bytes = write_binary_stl(out_path, tris, "generic_diff_drive_model")
    print(f"STL: {out_path} ({size_bytes} bytes, {len(tris)} tris)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
