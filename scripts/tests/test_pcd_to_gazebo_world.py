#!/usr/bin/env python3
"""Unit and integration tests for scripts/generators/pcd_to_gazebo_world_gen.py and Kumkang-2F 3D world."""

from __future__ import annotations

import json
import math
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
SCRIPTS_ROOT = SCRIPT_DIR.parent
REPO_ROOT = SCRIPTS_ROOT.parent
GENERATORS_DIR = SCRIPTS_ROOT / "generators"
CHECKS_DIR = SCRIPTS_ROOT / "checks"
MODELS_DIR = REPO_ROOT / "models"
KUMKANG_SDF = REPO_ROOT / "worlds" / "real_sites" / "kumkang_2f_20261210.sdf"
KUMKANG_META = REPO_ROOT / "worlds" / "real_sites" / "kumkang_2f_20261210_meta.json"

for _p in (str(GENERATORS_DIR), str(CHECKS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_world_primitives  # noqa: E402
import generate_world_map as gwm  # noqa: E402
import pcd_to_gazebo_world_gen as gen  # noqa: E402

FILE_MODEL_URI_RE = re.compile(r"file:///opt/gazebo_sim/models/([^<\s\"']+)")


def _write_binary_xyzi_pcd(path: Path, pts: np.ndarray) -> None:
    arr = np.asarray(pts, dtype="<f4")
    assert arr.ndim == 2 and arr.shape[1] == 4
    hdr = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        f"WIDTH {len(arr)}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(arr)}\n"
        "DATA binary\n"
    ).encode("ascii")
    path.write_bytes(hdr + arr.tobytes())


def _write_ascii_xyzi_pcd(path: Path, pts: list[tuple[float, float, float, float]]) -> None:
    lines = [
        "# .PCD v0.7",
        "VERSION 0.7",
        "FIELDS x y z intensity",
        "SIZE 4 4 4 4",
        "TYPE F F F F",
        "COUNT 1 1 1 1",
        f"WIDTH {len(pts)}",
        "HEIGHT 1",
        "VIEWPOINT 0 0 0 1 0 0 0",
        f"POINTS {len(pts)}",
        "DATA ascii",
    ]
    for x, y, z, inten in pts:
        lines.append(f"{x:.4f} {y:.4f} {z:.4f} {inten:.1f}")
    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def _make_synthetic_room_pcd(yaw_deg: float = 0.0) -> np.ndarray:
    """Create a synthetic 6m x 4m x 2.70m room with floor, ceiling, walls, desk, doorway header, and 4 blobs."""
    pts: list[tuple[float, float, float, float]] = []
    # Floor (z=0.0) and ceiling (z=2.70)
    for ix in range(-30, 31):
        for iy in range(-20, 21):
            x = ix * 0.10
            y = iy * 0.10
            pts.append((x, y, 0.0, 40.0))
            pts.append((x, y, 2.70, 50.0))

    # Full-height perimeter walls (leave 1.2 m doorway at x=+3.0, y in [-0.6, +0.6] with upper header z>=2.0)
    for z in np.linspace(0.05, 2.65, 27):
        for x in np.linspace(-3.0, 3.0, 121):
            pts.append((float(x), -2.0, float(z), 70.0))
            pts.append((float(x), +2.0, float(z), 70.0))
        for y in np.linspace(-2.0, 2.0, 81):
            pts.append((-3.0, float(y), float(z), 70.0))
            if abs(y) >= 0.65 or z >= 2.05:
                pts.append((+3.0, float(y), float(z), 70.0))

    # Floor-standing cabinet along north wall (x in [-1.5, -0.5], y in [1.3, 1.9], z in [0.05, 1.10])
    for z in np.linspace(0.05, 1.10, 12):
        for x in np.linspace(-1.5, -0.5, 21):
            for y in np.linspace(1.3, 1.9, 13):
                pts.append((float(x), float(y), float(z), 65.0))

    # Low obstacle box (x in [1.0, 1.4], y in [-1.6, -1.2], z in [0.05, 0.30])
    for z in np.linspace(0.05, 0.30, 6):
        for x in np.linspace(1.0, 1.4, 9):
            for y in np.linspace(-1.6, -1.2, 9):
                pts.append((float(x), float(y), float(z), 60.0))

    # Transient walking-person ghost floating in center (0.0, 0.0): tiny 1-cell leg + mid torso
    for z in np.linspace(0.65, 1.55, 10):
        for dx in (-0.15, -0.05, 0.05, 0.15):
            for dy in (-0.15, -0.05, 0.05, 0.15):
                pts.append((dx, dy, float(z), 55.0))

    # 4 retro-reflective ceiling blobs at z=2.70 (12 pts each on 5 cm disc, intensity 210)
    for bx, by in ((-1.5, -0.5), (1.2, 0.8), (-0.8, 0.6), (0.9, -0.7)):
        for k in range(12):
            ang = 2.0 * math.pi * k / 12.0
            r = 0.025 * (0.5 + 0.5 * (k % 2))
            pts.append((bx + r * math.cos(ang), by + r * math.sin(ang), 2.70, 210.0))

    arr = np.asarray(pts, dtype=np.float32)
    if abs(yaw_deg) > 1e-6:
        th = math.radians(yaw_deg)
        c, s = math.cos(th), math.sin(th)
        rx = c * arr[:, 0] - s * arr[:, 1]
        ry = s * arr[:, 0] + c * arr[:, 1]
        arr[:, 0] = rx
        arr[:, 1] = ry
    return arr


class TestPcdToGazeboWorldGen(unittest.TestCase):
    def test_ascii_and_binary_loading_and_nan_filtering(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            p_asc = tdp / "a.pcd"
            p_bin = tdp / "b.pcd"
            rows = [
                (0.0, 1.0, 0.5, 42.0),
                (1.0, 2.0, 2.7, 210.0),
                (float("nan"), 0.0, 0.0, 50.0),
                (2.0, -1.0, 0.1, 80.0),
            ]
            _write_ascii_xyzi_pcd(p_asc, rows)
            _write_binary_xyzi_pcd(p_bin, np.asarray(rows, dtype=np.float32))
            xyz_a, i_a, f_a = gen.load_pcd_xyzi(p_asc)
            xyz_b, i_b, f_b = gen.load_pcd_xyzi(p_bin)
            self.assertEqual(len(xyz_a), 3)
            self.assertEqual(len(xyz_b), 3)
            self.assertEqual(f_a, "intensity")
            self.assertEqual(f_b, "intensity")
            np.testing.assert_allclose(xyz_a, xyz_b, atol=1e-4)
            np.testing.assert_allclose(i_a, i_b, atol=1e-4)

    def test_missing_or_empty_pcd_fails_fast(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            with self.assertRaises(FileNotFoundError):
                gen.load_pcd_xyzi(Path(td) / "missing.pcd")
            empty = Path(td) / "empty.pcd"
            empty.write_text("", encoding="ascii")
            with self.assertRaises(ValueError):
                gen.load_pcd_xyzi(empty)

    def test_marker_extract_exact_clustering_and_shape_gate(self) -> None:
        pts = []
        # Valid circular 6 cm disc (12 pts, I=200) -> accepted
        for k in range(12):
            ang = 2.0 * math.pi * k / 12.0
            pts.append((1.0 + 0.03 * math.cos(ang), 2.0 + 0.03 * math.sin(ang), 2.70, 200.0))
        # Elongated 40 cm x 4 cm line streak (12 pts, I=220, ratio=0.1 < 0.6) -> rejected on shape
        for k in range(12):
            pts.append((-2.0 + 0.035 * k, 0.0, 2.70, 220.0))
        # Too few points (3 pts < min_points=5) -> rejected
        for k in range(3):
            pts.append((0.0 + 0.01 * k, -1.5, 2.70, 230.0))
        # Diffuse background below threshold (I=80) -> ignored
        for k in range(20):
            pts.append((float(k) * 0.1, 0.5, 0.0, 80.0))

        arr = np.asarray(pts, dtype=np.float32)
        summary = gen.extract_markers_exact(arr[:, :3], arr[:, 3], intensity_field="intensity")
        self.assertEqual(len(summary.markers), 1)
        self.assertEqual(summary.n_clusters, 2)
        self.assertEqual(summary.n_rejected_shape, 1)
        m = summary.markers[0]
        self.assertAlmostEqual(m.x, 1.0, places=3)
        self.assertAlmostEqual(m.y, 2.0, places=3)
        self.assertAlmostEqual(m.z, 2.70, places=3)
        self.assertTrue(m.is_ceiling)

    def test_synthetic_rotated_room_end_to_end(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            pcd = tdp / "rot_room.pcd"
            sdf = tdp / "rot_room.sdf"
            meta_p = tdp / "rot_room_meta.json"
            _write_binary_xyzi_pcd(pcd, _make_synthetic_room_pcd(yaw_deg=17.5))

            rc = gen.main([
                "--pcd", str(pcd),
                "--out-sdf", str(sdf),
                "--out-meta", str(meta_p),
                "--world-name", "synthetic_rot_room",
                "--min-points-low", "1",
                "--min-points-mid", "1",
                "--min-points-upper", "1",
            ])
            self.assertEqual(rc, 0)
            self.assertTrue(sdf.is_file())
            meta = json.loads(meta_p.read_text(encoding="utf-8"))

            # Verify building yaw recovered within 0.25 deg of 17.5 deg
            self.assertAlmostEqual(meta["building_yaw_deg"], 17.5, delta=0.25)
            # Verify all 4 ceiling blobs extracted & zero occluded
            self.assertEqual(meta["marker_extraction"]["total_markers"], 4)
            self.assertEqual(meta["marker_extraction"]["occluded_ceiling_blobs"], 0)
            # Verify doorway upper header + furniture + full walls all present
            tiers = meta["tier_box_counts"]
            self.assertGreater(tiers.get("full_wall", 0), 0)
            self.assertGreater(tiers.get("floor_furniture", 0), 0)
            self.assertGreater(tiers.get("low_obstacle", 0), 0)
            self.assertGreater(tiers.get("upper_header", 0), 0)
            # Verify high 2D LiDAR recall/precision and ghost person cleared from center (0, 0)
            self.assertGreaterEqual(meta["lidar_fidelity_primary"]["recall_10cm"], 0.95)
            self.assertGreaterEqual(meta["lidar_fidelity_primary"]["precision_15cm"], 0.95)
            self.assertGreater(len(meta["spawn_poses"]), 0)
            # Verify primitive guard passes
            count, violations = check_world_primitives.inspect_sdf_collisions(str(sdf))
            self.assertEqual(violations, [])
            self.assertGreater(count, 5)
            # Verify round-trip ceiling blob extraction via generate_world_map
            blobs = gwm.extract_ceiling_blobs_from_world(str(sdf))
            self.assertEqual(len(blobs), 4)

    def test_kumkang_2f_world_primitives_offline_and_ir_hygiene(self) -> None:
        self.assertTrue(KUMKANG_SDF.is_file(), f"missing {KUMKANG_SDF}")
        self.assertTrue(KUMKANG_META.is_file(), f"missing {KUMKANG_META}")

        raw = KUMKANG_SDF.read_text(encoding="utf-8")
        # 100% offline hygiene
        for banned in ("http://", "https://", "fuel.gazebosim.org", "model://"):
            self.assertNotIn(banned, raw)
        for rel in sorted(set(FILE_MODEL_URI_RE.findall(raw))):
            asset = (MODELS_DIR / rel).resolve()
            asset.relative_to(MODELS_DIR.resolve())
            self.assertTrue(asset.is_file() and asset.stat().st_size > 0, f"missing local asset {asset}")

        # Strict primitive collision guard + compact RTF budget
        col_count, violations = check_world_primitives.inspect_sdf_collisions(str(KUMKANG_SDF))
        self.assertEqual(violations, [], f"primitive violations: {violations}")
        self.assertGreaterEqual(col_count, 400)
        self.assertLessEqual(col_count, 1200)

        # camera_0 IR safety: ZERO non-zero <emissive> outside warehouse_ceiling_blobs
        root = ET.parse(KUMKANG_SDF).getroot()
        for model in root.findall("./world/model"):
            if model.attrib.get("name") == "warehouse_ceiling_blobs":
                continue
            for em in model.findall(".//emissive"):
                vals = [float(v) for v in (em.text or "").split()[:3]]
                self.assertTrue(
                    all(abs(v) <= 1e-6 for v in vals),
                    f"non-blob model {model.attrib.get('name')} has non-zero emissive {em.text}",
                )

    def test_kumkang_2f_blobs_spawns_and_map_generation_compat(self) -> None:
        meta = json.loads(KUMKANG_META.read_text(encoding="utf-8"))
        mk = meta["marker_extraction"]
        self.assertEqual(mk["total_markers"], 67)
        self.assertEqual(mk["ceiling_markers"], 51)
        self.assertEqual(mk["occluded_ceiling_blobs"], 0)

        # 1-to-1 centroid agreement between SDF and metadata
        sdf_blobs = gwm.extract_ceiling_blobs_from_world(str(KUMKANG_SDF))
        self.assertEqual(len(sdf_blobs), 67)
        max_err = max(
            math.sqrt((a["x"] - b[0]) ** 2 + (a["y"] - b[1]) ** 2 + (a["z"] - b[2]) ** 2)
            for a, b in zip(mk["markers"], sdf_blobs)
        )
        self.assertLess(max_err, 0.001, f"blob centroid mismatch {max_err:.6f} m")

        # LiDAR fidelity & passability gates
        fid = meta["lidar_fidelity_primary"]
        self.assertGreaterEqual(fid["recall_10cm"], 0.95)
        self.assertGreaterEqual(fid["precision_10cm"], 0.90)
        self.assertGreaterEqual(fid["precision_15cm"], 0.95)
        self.assertLessEqual(fid["symmetric_chamfer_m"], 0.04)
        self.assertGreaterEqual(meta["corridor_passability"]["main_drivable_area_m2"], 100.0)
        self.assertGreaterEqual(len(meta["spawn_poses"]), 3)
        for sp in meta["spawn_poses"]:
            self.assertGreaterEqual(sp["clearance_m"], 0.65)

        # generate_world_map.py 2D & 3D PCD compatibility
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            out_2d = tdp / "kumkang_2d.pcd"
            out_3d = tdp / "kumkang_3d.pcd"
            n2d = gwm.generate_map_pcd_from_world(str(KUMKANG_SDF), str(out_2d), slice_z_m=0.135, step_m=0.05)
            self.assertGreater(n2d, 5000)
            info_3d = gwm.generate_3d_intensity_pcd_from_world(
                str(KUMKANG_SDF), str(out_3d), wall_step_m=0.20, floor_step_m=0.25, ceiling_step_m=0.40
            )
            self.assertEqual(info_3d["blob_count"], 67)
            self.assertLess(info_3d["floor_fraction"], 0.25)

        # CLI primitive check exit code == 0
        proc = subprocess.run(
            [sys.executable, str(CHECKS_DIR / "check_world_primitives.py"), str(KUMKANG_SDF)],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stdout + proc.stderr)


if __name__ == "__main__":
    unittest.main()
