#!/usr/bin/env python3
"""Generate watertight procedural bench-AMR chassis hulls and browser model.stl meshes in metres.

Generates:
  - models/common/meshes/bench_amr_hull.stl (0.800 x 0.600 x 0.233 m, sw_ne recesses)
  - models/dual_lidar_amr/model.stl (leadshine1 browser 3D mesh, wb=0.552 m)
  - models/leadshine2_amr/meshes/leadshine_compact_hull.stl + model.stl (0.820 x 0.520 m, nw_se, wb=0.474 m)
  - models/leadshine3_amr/meshes/leadshine_compact_hull.stl + model.stl (0.820 x 0.520 m, nw_se, wb=0.461 m)
  - models/arm_amr/model.stl (arm_amr browser 3D mesh, wb=0.565 m, inverted TiM571 + WT901)

Zero external dependencies (Python stdlib only).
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
    box_tris,
    cylinder_axis,
    extrude_polygon_z,
    rounded_rect_ring,
    transform_tris,
    write_binary_stl,
)

# Standard bench AMR outer chassis envelope (metres): 0.800 x 0.600 x 0.233 m, z in [0.0415, 0.2745].
HULL_LEN_M = 0.800
HULL_WID_M = 0.600
HULL_Z_BOT_M = 0.0415
HULL_Z_TOP_M = 0.2745
CORNER_R_M = 0.045
LIDAR_BAND_Z0_M = 0.165
LIDAR_BAND_Z1_M = 0.255
POCKET_DEPTH_X_M = 0.115
POCKET_DEPTH_Y_M = 0.115


def _diagonal_recess_ring_sw_ne(hx: float, hy: float, r: float, dx: float, dy: float) -> list[tuple[float, float]]:
    """CCW 2D polygon with diagonal corner cutouts at (-X,-Y) and (+X,+Y) for corner LiDARs."""
    cut_x = hx - dx
    cut_y = hy - dy
    pts: list[tuple[float, float]] = [(-cut_x, -hy)]
    for k in range(9):
        a = -math.pi * 0.5 + (math.pi * 0.5) * (k / 8.0)
        pts.append((hx - r + r * math.cos(a), -hy + r + r * math.sin(a)))
    pts.extend([(hx, cut_y), (cut_x, cut_y), (cut_x, hy)])
    for k in range(9):
        a = math.pi * 0.5 + (math.pi * 0.5) * (k / 8.0)
        pts.append((-hx + r + r * math.cos(a), hy - r + r * math.sin(a)))
    pts.extend([(-hx, -cut_y), (-cut_x, -cut_y)])
    return pts


def _diagonal_recess_ring_nw_se(hx: float, hy: float, r: float, dx: float, dy: float) -> list[tuple[float, float]]:
    """CCW 2D polygon with opposite-diagonal corner cutouts at (-X,+Y) and (+X,-Y)."""
    cut_x = hx - dx
    cut_y = hy - dy
    pts: list[tuple[float, float]] = [(cut_x, -hy), (cut_x, -cut_y), (hx, -cut_y)]
    # (+X, +Y) rounded corner
    for k in range(9):
        a = 0.0 + (math.pi * 0.5) * (k / 8.0)
        pts.append((hx - r + r * math.cos(a), hy - r + r * math.sin(a)))
    # (-X, +Y) corner recess
    pts.extend([(-cut_x, hy), (-cut_x, cut_y), (-hx, cut_y)])
    # (-X, -Y) rounded corner
    for k in range(9):
        a = math.pi + (math.pi * 0.5) * (k / 8.0)
        pts.append((-hx + r + r * math.cos(a), -hy + r + r * math.sin(a)))
    return pts


def build_bench_amr_hull(
    length_m: float = HULL_LEN_M,
    width_m: float = HULL_WID_M,
    diagonal: str = "sw_ne",
) -> list[Tri]:
    hx = length_m * 0.5
    hy = width_m * 0.5
    full_ring = rounded_rect_ring(-hx, hx, -hy, hy, CORNER_R_M, CORNER_R_M, CORNER_R_M, CORNER_R_M, segs=8)
    if diagonal == "sw_ne":
        recess_ring = _diagonal_recess_ring_sw_ne(hx, hy, CORNER_R_M, POCKET_DEPTH_X_M, POCKET_DEPTH_Y_M)
    elif diagonal == "nw_se":
        recess_ring = _diagonal_recess_ring_nw_se(hx, hy, CORNER_R_M, POCKET_DEPTH_X_M, POCKET_DEPTH_Y_M)
    else:
        raise ValueError(f"unsupported diagonal '{diagonal}' (expected sw_ne|nw_se)")
    top_cap_ring = rounded_rect_ring(
        -hx + 0.004, hx - 0.004, -hy + 0.004, hy - 0.004,
        CORNER_R_M - 0.004, CORNER_R_M - 0.004, CORNER_R_M - 0.004, CORNER_R_M - 0.004, segs=8,
    )
    tris: list[Tri] = []
    tris.extend(extrude_polygon_z(full_ring, HULL_Z_BOT_M, LIDAR_BAND_Z0_M))
    tris.extend(extrude_polygon_z(recess_ring, LIDAR_BAND_Z0_M, LIDAR_BAND_Z1_M))
    tris.extend(extrude_polygon_z(full_ring, LIDAR_BAND_Z1_M, HULL_Z_TOP_M - 0.006))
    tris.extend(extrude_polygon_z(top_cap_ring, HULL_Z_TOP_M - 0.006, HULL_Z_TOP_M))
    return tris


def _sick_tim_tris(x: float, y: float, z: float, yaw: float, upside_down: bool) -> list[Tri]:
    body_z = 0.0365 if upside_down else -0.0365
    win_z = -0.004 if upside_down else 0.004
    local: list[Tri] = []
    local.extend(box_tris(0.0, 0.0, body_z, 0.060, 0.061, 0.046))
    local.extend(cylinder_axis((0.0, 0.0, win_z - 0.018), (0.0, 0.0, win_z + 0.018), 0.029, segs=16))
    return transform_tris(local, (x, y, z), (0.0, 0.0, yaw))


def build_amr_model_stl(
    length_m: float,
    width_m: float,
    diagonal: str,
    wheel_base_m: float,
    wheel_radius_m: float,
    lidars: list[tuple[float, float, float, float]],
    lidar_upside_down: bool,
    imu_size_m: tuple[float, float, float] = (0.060, 0.035, 0.015),
) -> list[Tri]:
    """Assemble full browser model.stl in metres: hull + drive wheels + casters + TiM571s + IMU."""
    tris = build_bench_amr_hull(length_m=length_m, width_m=width_m, diagonal=diagonal)
    half_wb = wheel_base_m * 0.5
    for y_sign in (1.0, -1.0):
        yc = y_sign * half_wb
        tris.extend(cylinder_axis((0.0, yc - 0.018, wheel_radius_m), (0.0, yc + 0.018, wheel_radius_m), wheel_radius_m, segs=24))
        tris.extend(cylinder_axis((0.0, yc - 0.019, wheel_radius_m), (0.0, yc + 0.019, wheel_radius_m), 0.044, segs=16))
    for x_pos in (0.300, -0.300):
        tris.extend(cylinder_axis((x_pos, -0.016, 0.040), (x_pos, 0.016, 0.040), 0.040, segs=16))
    for lx, ly, lz, lyaw in lidars:
        tris.extend(_sick_tim_tris(lx, ly, lz, lyaw, upside_down=lidar_upside_down))
    tris.extend(box_tris(0.0, 0.0, 0.150, imu_size_m[0], imu_size_m[1], imu_size_m[2]))
    return tris


def generate_all_amr_meshes(models_root: Path) -> list[tuple[Path, int]]:
    results: list[tuple[Path, int]] = []
    targets: list[tuple[Path, list[Tri], str]] = [
        (
            models_root / "common" / "meshes" / "bench_amr_hull.stl",
            build_bench_amr_hull(0.800, 0.600, "sw_ne"),
            "bench_amr_hull",
        ),
        (
            models_root / "dual_lidar_amr" / "model.stl",
            build_amr_model_stl(
                0.800, 0.600, "sw_ne", 0.552, 0.080,
                [(-0.375396, -0.277527, 0.211, 2.363027), (0.367606, 0.271892, 0.211, -0.780788)],
                lidar_upside_down=False,
            ),
            "dual_lidar_amr_model",
        ),
        (
            models_root / "leadshine2_amr" / "meshes" / "leadshine_compact_hull.stl",
            build_bench_amr_hull(0.820, 0.520, "nw_se"),
            "leadshine2_compact_hull",
        ),
        (
            models_root / "leadshine2_amr" / "model.stl",
            build_amr_model_stl(
                0.820, 0.520, "nw_se", 0.474, 0.080,
                [(-0.382227, 0.225045, 0.211, 0.798967), (0.385541, -0.230343, 0.211, -2.351115)],
                lidar_upside_down=False,
            ),
            "leadshine2_amr_model",
        ),
        (
            models_root / "leadshine3_amr" / "meshes" / "leadshine_compact_hull.stl",
            build_bench_amr_hull(0.820, 0.520, "nw_se"),
            "leadshine3_compact_hull",
        ),
        (
            models_root / "leadshine3_amr" / "model.stl",
            build_amr_model_stl(
                0.820, 0.520, "nw_se", 0.461, 0.080,
                [(-0.382335, 0.232542, 0.211, 0.788392), (0.359798, -0.227328, 0.211, -2.356972)],
                lidar_upside_down=False,
            ),
            "leadshine3_amr_model",
        ),
        (
            models_root / "arm_amr" / "model.stl",
            build_amr_model_stl(
                0.800, 0.600, "sw_ne", 0.565, 0.080,
                [(-0.332722, -0.249546, 0.211, -0.785670), (0.336925, 0.224190, 0.211, 2.366757)],
                lidar_upside_down=True,
                imu_size_m=(0.0513, 0.0360, 0.0150),
            ),
            "arm_amr_model",
        ),
    ]
    for path, tris, label in targets:
        size = write_binary_stl(path, tris, label)
        results.append((path, size))
    return results


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--out",
        default=str(_HERE / "meshes" / "bench_amr_hull.stl"),
        help="Output binary STL path (single-hull mode)",
    )
    parser.add_argument("--length", type=float, default=HULL_LEN_M)
    parser.add_argument("--width", type=float, default=HULL_WID_M)
    parser.add_argument("--diagonal", choices=("sw_ne", "nw_se"), default="sw_ne")
    parser.add_argument("--all-models", action="store_true", help="Generate all AMR hulls and browser model.stl files")
    parser.add_argument("--models-root", default=str(_HERE.parent), help="models/ directory for --all-models")
    args = parser.parse_args()

    if args.all_models:
        for path, size in generate_all_amr_meshes(Path(args.models_root).resolve()):
            print(f"STL: {path} ({size} bytes, {(size - 84) // 50} tris)")
        return 0

    out_path = Path(args.out).resolve()
    tris = build_bench_amr_hull(length_m=args.length, width_m=args.width, diagonal=args.diagonal)
    size = write_binary_stl(out_path, tris, "bench_amr_hull")
    print(f"STL: {out_path} ({size} bytes, {(size - 84) // 50} tris)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
