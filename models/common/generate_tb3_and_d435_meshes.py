#!/usr/bin/env python3
"""Generate watertight procedural binary STL meshes for active swappable 2D LiDAR housings.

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
    cylinder_axis as _cylinder_axis,
    extrude_polygon_z as _extrude_polygon_z,
    rounded_rect_ring as _rounded_rect_ring,
    write_binary_stl as _write_binary_stl,
)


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


def generate_all(out_dir: Path | None = None) -> dict[Path, int]:
    target = out_dir or (_HERE / "meshes")
    specs: list[tuple[Path, list[Tri], str]] = [
        (target / "lidar_ydlidar_tg_housing.stl", build_lidar_ydlidar_tg_tris(), "lidar_ydlidar_tg_housing"),
        (target / "lidar_rplidar_s3_housing.stl", build_lidar_rplidar_s3_tris(), "lidar_rplidar_s3_housing"),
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
