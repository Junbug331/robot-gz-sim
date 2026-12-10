#!/usr/bin/env python3
"""Generate watertight procedural bench-AMR chassis hull (bench_amr_hull.stl) in metres.

Replaces external CAD body copies with an owned procedural hull matching the exact measured
outer envelope (0.800 x 0.600 x 0.233 m, z in [0.0415, 0.2745] m) with rounded vertical corners
and diagonal corner LiDAR recesses. Zero external dependencies (Python stdlib only).
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

from stl_primitives import (  # noqa: E402
    Tri,
    extrude_polygon_z,
    rounded_rect_ring,
    write_binary_stl,
)

# Measured outer chassis envelope (metres): x in [-0.400, +0.400], y in [-0.300, +0.300], z in [0.0415, 0.2745].
HULL_LEN_M = 0.800
HULL_WID_M = 0.600
HULL_Z_BOT_M = 0.0415
HULL_Z_TOP_M = 0.2745
CORNER_R_M = 0.045        # UNKNOWN (visual corner fillet placeholder)
LIDAR_BAND_Z0_M = 0.165   # Lower shelf below z=0.211 m diagonal LiDAR window
LIDAR_BAND_Z1_M = 0.255   # Upper lip above diagonal LiDAR window
POCKET_DEPTH_X_M = 0.115  # UNKNOWN (diagonal corner recess X cutout)
POCKET_DEPTH_Y_M = 0.115  # UNKNOWN (diagonal corner recess Y cutout)


def _diagonal_recess_ring(hx: float, hy: float, r: float, dx: float, dy: float) -> list[tuple[float, float]]:
    """CCW 2D polygon with diagonal corner cutouts at (-X,-Y) and (+X,+Y) for corner LiDARs."""
    cut_x = hx - dx
    cut_y = hy - dy
    pts: list[tuple[float, float]] = [
        (-cut_x, -hy),
    ]
    # (+X, -Y) rounded corner
    for k in range(9):
        a = -math.pi * 0.5 + (math.pi * 0.5) * (k / 8.0)
        pts.append((hx - r + r * math.cos(a), -hy + r + r * math.sin(a)))
    # (+X, +Y) corner recess
    pts.extend([
        (hx, cut_y),
        (cut_x, cut_y),
        (cut_x, hy),
    ])
    # (-X, +Y) rounded corner
    for k in range(9):
        a = math.pi * 0.5 + (math.pi * 0.5) * (k / 8.0)
        pts.append((-hx + r + r * math.cos(a), hy - r + r * math.sin(a)))
    # (-X, -Y) corner recess
    pts.extend([
        (-hx, -cut_y),
        (-cut_x, -cut_y),
    ])
    return pts


def build_bench_amr_hull() -> list[Tri]:
    hx = HULL_LEN_M * 0.5
    hy = HULL_WID_M * 0.5
    full_ring = rounded_rect_ring(-hx, hx, -hy, hy, CORNER_R_M, CORNER_R_M, CORNER_R_M, CORNER_R_M, segs=8)
    recess_ring = _diagonal_recess_ring(hx, hy, CORNER_R_M, POCKET_DEPTH_X_M, POCKET_DEPTH_Y_M)
    top_cap_ring = rounded_rect_ring(
        -hx + 0.004, hx - 0.004, -hy + 0.004, hy - 0.004,
        CORNER_R_M - 0.004, CORNER_R_M - 0.004, CORNER_R_M - 0.004, CORNER_R_M - 0.004, segs=8,
    )
    tris: list[Tri] = []
    # Lower chassis skirt (full outer X/Y envelope from z_bot to LiDAR band).
    tris.extend(extrude_polygon_z(full_ring, HULL_Z_BOT_M, LIDAR_BAND_Z0_M))
    # Middle LiDAR window band (diagonal recesses at (-X,-Y) and (+X,+Y)).
    tris.extend(extrude_polygon_z(recess_ring, LIDAR_BAND_Z0_M, LIDAR_BAND_Z1_M))
    # Upper deck rim + beveled top plate reaching exact z_top = 0.2745 m.
    tris.extend(extrude_polygon_z(full_ring, LIDAR_BAND_Z1_M, HULL_Z_TOP_M - 0.006))
    tris.extend(extrude_polygon_z(top_cap_ring, HULL_Z_TOP_M - 0.006, HULL_Z_TOP_M))
    return tris


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--out",
        default=str(_HERE / "meshes" / "bench_amr_hull.stl"),
        help="Output binary STL path",
    )
    args = parser.parse_args()
    out_path = Path(args.out).resolve()
    size = write_binary_stl(out_path, build_bench_amr_hull(), "bench_amr_hull")
    print(f"STL: {out_path} ({size} bytes, {(size - 84) // 50} tris)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
