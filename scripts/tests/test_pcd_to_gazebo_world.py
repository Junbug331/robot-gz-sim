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
KUMKANG_GLARE_SDF = REPO_ROOT / "worlds" / "real_sites" / "kumkang_2f_20261210_demo_glare.sdf"
KUMKANG_GLARE_META = REPO_ROOT / "worlds" / "real_sites" / "kumkang_2f_20261210_demo_glare_meta.json"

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


def _make_synthetic_realism_room_pcd(
    yaw_deg: float = 12.0,
    slope_a: float = 0.008,
    slope_b: float = -0.006,
    slope_c: float = 0.015,
) -> np.ndarray:
    """Synthetic sloped 6m x 4m room with framed doorway, dark cabinet, bright ceiling light fixtures, and 4 blobs."""
    pts: list[tuple[float, float, float, float]] = []

    def fz(x: float, y: float) -> float:
        return slope_a * x + slope_b * y + slope_c

    # Floor (sloped) and ceiling (2.70 m above local floor, with 2 clean bright light fixtures + 1 near-blob patch)
    for ix in range(-60, 61):
        for iy in range(-40, 41):
            x = ix * 0.05
            y = iy * 0.05
            z0 = fz(x, y)
            pts.append((x, y, z0, 40.0))
            ci = 50.0
            # Light fixture 1: x in [-0.6, +0.6], y in [0.95, 1.25] (well clear of blobs)
            if -0.60 <= x <= 0.60 and 0.95 <= y <= 1.25:
                ci = 125.0
            # Light fixture 2: x in [-0.6, +0.6], y in [-1.25, -0.95] (well clear of blobs)
            elif -0.60 <= x <= 0.60 and -1.25 <= y <= -0.95:
                ci = 125.0
            # Deliberate near-blob bright patch right next to blob (-1.5, -0.5) -> MUST be excluded by >=0.25m moat!
            elif -1.65 <= x <= -1.25 and -0.65 <= y <= -0.35:
                ci = 125.0
            pts.append((x, y, z0 + 2.70, ci))

    # Full-height perimeter walls (1.2 m framed glass doorway at x=+3.0, y in [-0.6, +0.6] with header z>=2.05)
    for hz in np.linspace(0.05, 2.65, 27):
        for x in np.linspace(-3.0, 3.0, 121):
            pts.append((float(x), -2.0, fz(float(x), -2.0) + float(hz), 70.0))
            pts.append((float(x), +2.0, fz(float(x), +2.0) + float(hz), 70.0))
        for y in np.linspace(-2.0, 2.0, 81):
            pts.append((-3.0, float(y), fz(-3.0, float(y)) + float(hz), 70.0))
            if abs(y) >= 0.65 or hz >= 2.05:
                pts.append((+3.0, float(y), fz(+3.0, float(y)) + float(hz), 70.0))

    # Dark low-remission cabinet along north wall (intensity = 2.0 -> must be tagged _dark_col)
    for hz in np.linspace(0.05, 1.10, 12):
        for x in np.linspace(-2.2, -1.2, 21):
            for y in np.linspace(1.3, 1.9, 13):
                pts.append((float(x), float(y), fz(float(x), float(y)) + float(hz), 2.0))

    # 4 retro-reflective ceiling blobs (12 pts each on 5 cm disc, intensity 210)
    for bx, by in ((-1.5, -0.5), (1.5, 0.8), (-1.5, 0.6), (1.5, -0.7)):
        bz = fz(bx, by) + 2.70
        for k in range(12):
            ang = 2.0 * math.pi * k / 12.0
            r = 0.025 * (0.5 + 0.5 * (k % 2))
            pts.append((bx + r * math.cos(ang), by + r * math.sin(ang), bz, 210.0))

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

    def test_synthetic_glass_glare_and_sloped_floor_flags(self) -> None:
        yaw_deg = 12.0
        slope_a, slope_b, slope_c = 0.008, -0.006, 0.015
        th = math.radians(yaw_deg)
        ct, st = math.cos(th), math.sin(th)
        # Plane z = a_loc*x_loc + b_loc*y_loc + c rotated by +yaw_deg into world (x, y)
        exp_a = slope_a * ct - slope_b * st
        exp_b = slope_a * st + slope_b * ct

        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            pcd = tdp / "realism_room.pcd"
            sdf = tdp / "realism_room.sdf"
            meta_p = tdp / "realism_room_meta.json"
            _write_binary_xyzi_pcd(
                pcd,
                _make_synthetic_realism_room_pcd(
                    yaw_deg=yaw_deg, slope_a=slope_a, slope_b=slope_b, slope_c=slope_c
                ),
            )

            rc = gen.main([
                "--pcd", str(pcd),
                "--out-sdf", str(sdf),
                "--out-meta", str(meta_p),
                "--world-name", "synthetic_realism_room",
                "--min-points-low", "1",
                "--min-points-mid", "1",
                "--min-points-upper", "1",
                "--add-glass-panes",
                "--add-ceiling-glare-panels",
                "--preserve-floor-slope",
            ])
            self.assertEqual(rc, 0)
            meta = json.loads(meta_p.read_text(encoding="utf-8"))

            # 1. Primitive collision guard passes (tilted <box> ground_plane allowed, zero meshes/planes)
            col_count, violations = check_world_primitives.inspect_sdf_collisions(str(sdf))
            self.assertEqual(violations, [], f"primitive violations: {violations}")
            self.assertGreater(col_count, 5)

            root = ET.parse(sdf).getroot()
            gp_model = root.find("./world/model[@name='ground_plane']")
            self.assertIsNotNone(gp_model)
            self.assertIsNotNone(gp_model.find(".//collision/geometry/box"))
            self.assertIsNone(gp_model.find(".//collision/geometry/plane"))

            # 2. Floor slope fit accuracy, under-wall anchoring, and sloped spawn Z accuracy
            fs = meta["floor_slope"]
            self.assertTrue(fs["preserved"])
            self.assertAlmostEqual(fs["a"], exp_a, delta=0.001)
            self.assertAlmostEqual(fs["b"], exp_b, delta=0.001)
            self.assertAlmostEqual(fs["c"], slope_c, delta=0.005)
            self.assertAlmostEqual(fs["slope_deg"], math.degrees(math.atan(math.hypot(exp_a, exp_b))), delta=0.05)
            self.assertLess(fs["wall_floor_anchor_z_m"], fs["min_z_obs_m"])
            self.assertGreater(len(meta["spawn_poses"]), 0)
            for sp in meta["spawn_poses"]:
                fz_sp = fs["a"] * sp["x"] + fs["b"] * sp["y"] + fs["c"]
                self.assertAlmostEqual(sp["floor_z_m"], fz_sp, delta=0.001)
                self.assertAlmostEqual(sp["z"], fz_sp + 0.02, delta=0.001)

            # 3. Glass panes: visual-only translucent doorway glass (alpha in [0.25, 0.35], ZERO collision, ZERO emissive)
            self.assertGreaterEqual(meta["glass_panes"]["count"], 1)
            glass_model = root.find("./world/model[@name='site_glass_partitions']")
            self.assertIsNotNone(glass_model)
            # partition glass panes carry physically solid `*_glass_pane_col` collisions (blocking
            # robot chassis & triggering ContactMonitor while SweptLidar & generate_world_map skip them);
            # doorway openings stay visual-only.
            glass_cols = glass_model.findall(".//collision")
            self.assertEqual(len(glass_cols), meta["glass_panes"]["partition_count"])
            for gc in glass_cols:
                self.assertIn("glass_pane", gc.attrib.get("name", "").lower())
            pane_vis = [v for v in glass_model.findall(".//visual") if v.attrib.get("name", "").endswith("_pane")]
            self.assertEqual(len(pane_vis), meta["glass_panes"]["count"])
            for pv in pane_vis:
                dif = [float(x) for x in pv.findtext(".//material/diffuse", "0 0 0 1").split()]
                self.assertGreaterEqual(dif[3], 0.25)
                self.assertLessEqual(dif[3], 0.35)
                self.assertIsNone(pv.find(".//material/emissive"))

            # 4. Low-remission dark cabinet tagged with _dark_col (matches SweptLidarRaycaster low_remission_pattern)
            self.assertGreaterEqual(meta["low_remission_surfaces"]["tagged_boxes"], 1)
            dark_cols = [c for c in root.findall(".//collision") if "dark" in c.attrib.get("name", "").lower()]
            self.assertEqual(len(dark_cols), meta["low_remission_surfaces"]["tagged_boxes"])

            # 5. Overhead ceiling glare panels: >= 2 real panels, emissive 0.92..0.98, cast_shadows=false, ZERO collision,
            #    strictly >= 0.25 m from ALL 4 blobs (near-blob patch excluded!)
            gl_meta = meta["ceiling_glare_panels"]
            self.assertTrue(gl_meta["enabled"])
            self.assertEqual(gl_meta["count"], 2)
            self.assertGreaterEqual(gl_meta["measured_min_blob_dist_m"], 0.25)
            glare_model = root.find("./world/model[@name='ceiling_glare_panels']")
            self.assertIsNotNone(glare_model)
            self.assertEqual(len(glare_model.findall(".//collision")), 0)
            diff_vis = [v for v in glare_model.findall(".//visual") if v.attrib.get("name", "").endswith("_diffuser")]
            self.assertEqual(len(diff_vis), 2)
            for dv in diff_vis:
                self.assertEqual((dv.findtext("cast_shadows") or "").strip().lower(), "false")
                em = [float(x) for x in dv.findtext(".//material/emissive", "0 0 0 1").split()[:3]]
                self.assertTrue(all(0.92 <= val <= 0.98 for val in em), f"unexpected glare emissive {em}")

            # 6. Blobs & LiDAR fidelity unaffected
            self.assertEqual(meta["marker_extraction"]["total_markers"], 4)
            self.assertEqual(meta["marker_extraction"]["occluded_ceiling_blobs"], 0)
            self.assertEqual(len(gwm.extract_ceiling_blobs_from_world(str(sdf))), 4)
            self.assertGreaterEqual(meta["lidar_fidelity_primary"]["recall_10cm"], 0.95)
            self.assertGreaterEqual(meta["lidar_fidelity_primary"]["precision_15cm"], 0.95)

            # 7. Default-OFF behavior check: re-run without the 3 opt-in flags -> flat plane, 0 glass, 0 dark, 0 glare
            sdf_clean = tdp / "clean.sdf"
            meta_clean_p = tdp / "clean_meta.json"
            rc2 = gen.main([
                "--pcd", str(pcd),
                "--out-sdf", str(sdf_clean),
                "--out-meta", str(meta_clean_p),
                "--world-name", "synthetic_clean_default",
                "--min-points-low", "1",
                "--min-points-mid", "1",
                "--min-points-upper", "1",
            ])
            self.assertEqual(rc2, 0)
            meta_c = json.loads(meta_clean_p.read_text(encoding="utf-8"))
            self.assertFalse(meta_c["floor_slope"]["preserved"])
            self.assertEqual(meta_c["glass_panes"]["count"], 0)
            self.assertEqual(meta_c["low_remission_surfaces"]["tagged_boxes"], 0)
            self.assertEqual(meta_c["ceiling_glare_panels"]["count"], 0)
            root_c = ET.parse(sdf_clean).getroot()
            self.assertIsNotNone(root_c.find("./world/model[@name='ground_plane']//collision/geometry/plane"))
            self.assertIsNone(root_c.find("./world/model[@name='site_glass_partitions']"))
            self.assertIsNone(root_c.find("./world/model[@name='ceiling_glare_panels']"))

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
        self.assertGreaterEqual(fid["recall_10cm"], 0.995)
        self.assertGreaterEqual(fid["precision_10cm"], 0.90)
        self.assertGreaterEqual(fid["precision_15cm"], 0.95)
        self.assertLessEqual(fid["symmetric_chamfer_m"], 0.04)
        self.assertGreaterEqual(meta["lidar_fidelity_lifter_030m"]["recall_10cm"], 0.995)
        self.assertGreaterEqual(meta["corridor_passability"]["main_drivable_area_m2"], 100.0)
        self.assertGreaterEqual(len(meta["spawn_poses"]), 5)
        for sp in meta["spawn_poses"]:
            self.assertGreaterEqual(sp["clearance_m"], 0.65)
            self.assertAlmostEqual(sp["z"], 0.02, places=4)

        # Clean baseline keeps flat floor, 0 glare panels, and enables solid LiDAR-transparent glass + dark tagging
        self.assertFalse(meta["floor_slope"]["preserved"])
        self.assertEqual(meta["ceiling_glare_panels"]["count"], 0)
        self.assertTrue(meta["glass_panes"]["enabled"])
        self.assertGreaterEqual(meta["glass_panes"]["count"], 15)
        self.assertGreaterEqual(meta["glass_panes"]["partition_count"], 8)
        self.assertGreaterEqual(meta["low_remission_surfaces"]["tagged_boxes"], 50)
        root_base = ET.parse(KUMKANG_SDF).getroot()
        glass_m = root_base.find("./world/model[@name='site_glass_partitions']")
        self.assertIsNotNone(glass_m)
        glass_cols_base = glass_m.findall(".//collision")
        self.assertEqual(len(glass_cols_base), meta["glass_panes"]["partition_count"])
        for gc in glass_cols_base:
            self.assertIn("glass_pane", gc.attrib.get("name", "").lower())
        self.assertIsNone(root_base.find("./world/model[@name='ceiling_glare_panels']"))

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

    def test_kumkang_2f_demo_glare_variant_full_validation(self) -> None:
        self.assertTrue(KUMKANG_GLARE_SDF.is_file(), f"missing {KUMKANG_GLARE_SDF}")
        self.assertTrue(KUMKANG_GLARE_META.is_file(), f"missing {KUMKANG_GLARE_META}")

        raw = KUMKANG_GLARE_SDF.read_text(encoding="utf-8")
        for banned in ("http://", "https://", "fuel.gazebosim.org", "model://"):
            self.assertNotIn(banned, raw)
        for rel in sorted(set(FILE_MODEL_URI_RE.findall(raw))):
            asset = (MODELS_DIR / rel).resolve()
            asset.relative_to(MODELS_DIR.resolve())
            self.assertTrue(asset.is_file() and asset.stat().st_size > 0, f"missing local asset {asset}")

        # Primitive collision guard + CLI check
        col_count, violations = check_world_primitives.inspect_sdf_collisions(str(KUMKANG_GLARE_SDF))
        self.assertEqual(violations, [], f"primitive violations: {violations}")
        self.assertGreaterEqual(col_count, 400)
        self.assertLessEqual(col_count, 1200)
        proc = subprocess.run(
            [sys.executable, str(CHECKS_DIR / "check_world_primitives.py"), str(KUMKANG_GLARE_SDF)],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stdout + proc.stderr)

        meta = json.loads(KUMKANG_GLARE_META.read_text(encoding="utf-8"))
        root = ET.parse(KUMKANG_GLARE_SDF).getroot()

        # 1. Zero non-zero <emissive> outside warehouse_ceiling_blobs and ceiling_glare_panels
        for model in root.findall("./world/model"):
            if model.attrib.get("name") in ("warehouse_ceiling_blobs", "ceiling_glare_panels"):
                continue
            for em in model.findall(".//emissive"):
                vals = [float(v) for v in (em.text or "").split()[:3]]
                self.assertTrue(
                    all(abs(v) <= 1e-6 for v in vals),
                    f"unexpected emissive {em.text} in {model.attrib.get('name')}",
                )

        # 2. Sloped floor <box> slab + under-wall anchor + accurate sloped spawn Z heights
        fs = meta["floor_slope"]
        self.assertTrue(fs["preserved"])
        self.assertGreater(fs["slope_deg"], 0.10)
        self.assertLess(fs["slope_deg"], 0.25)
        self.assertGreaterEqual(fs["span_obs_m"], 0.045)
        self.assertLess(fs["wall_floor_anchor_z_m"], fs["min_z_obs_m"])
        gp_model = root.find("./world/model[@name='ground_plane']")
        self.assertIsNotNone(gp_model)
        self.assertIsNotNone(gp_model.find(".//collision/geometry/box"))
        self.assertIsNone(gp_model.find(".//collision/geometry/plane"))
        gp_pose = [float(v) for v in gp_model.findtext(".//collision/pose", "0 0 0 0 0 0").split()]
        self.assertAlmostEqual(gp_pose[3], fs["roll_rad"], places=5)
        self.assertAlmostEqual(gp_pose[4], fs["pitch_rad"], places=5)
        # Verify wall bottoms extend below min_z_obs_m
        walls_model = root.find("./world/model[@name='site_full_walls']")
        self.assertIsNotNone(walls_model)
        for col in walls_model.findall(".//collision"):
            p = [float(v) for v in col.findtext("pose", "0 0 0 0 0 0").split()]
            sz = [float(v) for v in col.findtext(".//box/size", "0 0 0").split()]
            self.assertLess(p[2] - 0.5 * sz[2], fs["min_z_obs_m"])
        # Verify every spawn sits right on the sloped floor + 0.02 m
        self.assertGreaterEqual(len(meta["spawn_poses"]), 5)
        for sp in meta["spawn_poses"]:
            fz_sp = fs["a"] * sp["x"] + fs["b"] * sp["y"] + fs["c"]
            self.assertAlmostEqual(sp["floor_z_m"], fz_sp, delta=0.001)
            self.assertAlmostEqual(sp["z"], fz_sp + 0.02, delta=0.001)
            self.assertGreaterEqual(sp["clearance_m"], 0.65)

        # 3. Physically solid, LiDAR-transparent glass partition panes + dark low-remission tags
        self.assertGreaterEqual(meta["glass_panes"]["count"], 15)
        self.assertGreaterEqual(meta["glass_panes"]["partition_count"], 8)
        glass_model = root.find("./world/model[@name='site_glass_partitions']")
        self.assertIsNotNone(glass_model)
        glass_cols = glass_model.findall(".//collision")
        self.assertEqual(len(glass_cols), meta["glass_panes"]["partition_count"])
        for gc in glass_cols:
            self.assertIn("glass_pane", gc.attrib.get("name", "").lower())
        dark_cols = [c for c in root.findall(".//collision") if "dark" in c.attrib.get("name", "").lower()]
        self.assertEqual(len(dark_cols), meta["low_remission_surfaces"]["tagged_boxes"])
        self.assertGreaterEqual(len(dark_cols), 50)

        # 4. Real detected ceiling glare panels: emissive 0.92..0.98, cast_shadows=false, ZERO collision,
        #    strictly >= 0.25 m from ALL 67 blobs
        gl_meta = meta["ceiling_glare_panels"]
        self.assertTrue(gl_meta["enabled"])
        self.assertGreaterEqual(gl_meta["count"], 10)
        self.assertGreaterEqual(gl_meta["measured_min_blob_dist_m"], 0.25)
        glare_model = root.find("./world/model[@name='ceiling_glare_panels']")
        self.assertIsNotNone(glare_model)
        self.assertEqual(len(glare_model.findall(".//collision")), 0)
        diff_vis = [v for v in glare_model.findall(".//visual") if v.attrib.get("name", "").endswith("_diffuser")]
        self.assertEqual(len(diff_vis), gl_meta["count"])
        for dv in diff_vis:
            self.assertEqual((dv.findtext("cast_shadows") or "").strip().lower(), "false")
            em = [float(x) for x in dv.findtext(".//material/emissive", "0 0 0 1").split()[:3]]
            self.assertTrue(all(0.92 <= val <= 0.98 for val in em), f"unexpected glare emissive {em}")

        # Cross-check exact distance from every glare panel to every one of the 67 SDF blobs
        sdf_blobs = gwm.extract_ceiling_blobs_from_world(str(KUMKANG_GLARE_SDF))
        self.assertEqual(len(sdf_blobs), 67)
        mk = meta["marker_extraction"]
        self.assertEqual(mk["total_markers"], 67)
        self.assertEqual(mk["occluded_ceiling_blobs"], 0)
        max_err = max(
            math.sqrt((a["x"] - b[0]) ** 2 + (a["y"] - b[1]) ** 2 + (a["z"] - b[2]) ** 2)
            for a, b in zip(mk["markers"], sdf_blobs)
        )
        self.assertLess(max_err, 0.001)
        for panel in gl_meta["panels"]:
            for bx, by, _, _ in sdf_blobs:
                d_edge = gen._point_to_oriented_rect_dist_2d(
                    bx, by, panel["cx"], panel["cy"], panel["sx"], panel["sy"], panel["yaw"]
                )
                self.assertGreaterEqual(d_edge, 0.249, f"{panel['name']} too close to blob ({d_edge:.4f} m)")

        # 5. LiDAR slice fidelity >= 99% on both Smart-Cart 0.135m and Lifter 0.30m
        self.assertGreaterEqual(meta["lidar_fidelity_primary"]["recall_10cm"], 0.99)
        self.assertGreaterEqual(meta["lidar_fidelity_lifter_030m"]["recall_10cm"], 0.99)

        # 6. generate_world_map.py compatibility on sloped glare variant
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            out_2d = tdp / "kumkang_glare_2d.pcd"
            out_3d = tdp / "kumkang_glare_3d.pcd"
            n2d = gwm.generate_map_pcd_from_world(str(KUMKANG_GLARE_SDF), str(out_2d), slice_z_m=0.135, step_m=0.05)
            self.assertGreater(n2d, 5000)
            info_3d = gwm.generate_3d_intensity_pcd_from_world(
                str(KUMKANG_GLARE_SDF), str(out_3d), wall_step_m=0.20, floor_step_m=0.25, ceiling_step_m=0.40
            )
            self.assertEqual(info_3d["blob_count"], 67)
            self.assertLess(info_3d["floor_fraction"], 0.25)

    def test_subcell_trim_removes_corridor_wall_quantization_bias(self) -> None:
        """Corridor walls offset near a 10 cm cell edge must land within < 1.5 cm of true PCD surface."""
        pts: list[tuple[float, float, float, float]] = []
        # 6 m long corridor with walls at x = -1.185 m and x = +1.115 m (both off-grid on 0.10 m cells)
        # plus a short T-junction stub at y = 0.0 on the left wall.
        for x in np.linspace(-1.15, 1.08, 46):
            for y in np.linspace(-3.0, 3.0, 121):
                pts.append((float(x), float(y), 0.0, 40.0))
                pts.append((float(x), float(y), 2.70, 50.0))
        for z in np.linspace(0.05, 2.65, 53):
            for y in np.linspace(-3.0, 3.0, 121):
                pts.append((-1.185, float(y), float(z), 70.0))
                pts.append((+1.115, float(y), float(z), 70.0))
            for x in np.linspace(-1.185, -0.95, 11):
                pts.append((float(x), 0.0, float(z), 70.0))
        arr = np.asarray(pts, dtype=np.float32)
        with tempfile.TemporaryDirectory() as td:
            pcd = Path(td) / "corridor.pcd"
            _write_binary_xyzi_pcd(pcd, arr)
            _, _, boxes_trim, _ = gen.build_world_from_pcd(
                pcd, world_name="trim_on", auto_align_manhattan=False, subcell_trim=True
            )
            _, _, boxes_raw, _ = gen.build_world_from_pcd(
                pcd, world_name="trim_off", auto_align_manhattan=False, subcell_trim=False
            )

        def inner_faces(bxs: list[gen.ArchBox]) -> tuple[float, float]:
            l_faces = [b.cx + 0.5 * b.sx for b in bxs if b.tier == "full_wall" and b.cx < -0.5 and b.sy >= 2.0]
            r_faces = [b.cx - 0.5 * b.sx for b in bxs if b.tier == "full_wall" and b.cx > +0.5 and b.sy >= 2.0]
            return max(l_faces), min(r_faces)

        l_trim, r_trim = inner_faces(boxes_trim)
        l_raw, r_raw = inner_faces(boxes_raw)
        self.assertLess(abs(l_trim - (-1.185)), 0.015, f"trimmed left wall {l_trim:.4f} vs -1.185")
        self.assertLess(abs(r_trim - (+1.115)), 0.015, f"trimmed right wall {r_trim:.4f} vs +1.115")
        raw_width_err = abs((r_raw - l_raw) - 2.300)
        trim_width_err = abs((r_trim - l_trim) - 2.300)
        self.assertLess(trim_width_err, 0.020)
        self.assertLess(trim_width_err, raw_width_err)


if __name__ == "__main__":
    unittest.main()
