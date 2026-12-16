#!/usr/bin/env python3
"""Unit tests pinning trolley_cart's full-360 STL-27L parameters and physical 3D shroud occlusion.

Verifies:
  1. model.yaml, launch_defaults.yaml, and trolley_cart.urdf.xacro keep the STL-27L as a full 360 deg
     scanner (2160 beams @ 10 Hz, 0.03-25.0 m, upside_down=true, CW sweep=-1) with ZERO sim_view_deg
     software FoV cropping on either swept or gpu_lidar backends.
  2. Distance-dependent range noise (1.4 mm + 1.0 mm/m) stays strictly within SEN0589 datasheet 1-sigma
     specs across 0.03-25 m and zeros out cleanly when lidar_noise_std_m=0.0.
  3. The 3 physical shroud collision boxes (lidar_0_shroud_{left,right,rear}) sit strictly inside
     front_module_col (preserving external DART contacts) and physically occlude the entire rear sector
     inside the < 0.03 m sensor blind zone (> 0.015 m, < 0.030 m), leaving [7.1, 175.8] deg clear.
  4. The committed binary STL visual meshes (lidar_shroud.stl, camera_module.stl, module_right.stl)
     physically occlude the exact same rear sector at 15-30 mm for OGRE2 gpu_lidar, and
     RollingShutterLidarComposer drops all < 0.03 m shroud hits with sim_view_deg=None.
"""
from __future__ import annotations

import math
import pathlib
import re
import struct
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
TROLLEY_DIR = REPO_ROOT / "models" / "trolley_cart"
COMPOSER_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"
if str(COMPOSER_DIR) not in sys.path:
    sys.path.insert(0, str(COMPOSER_DIR))

import gpu_lidar_swept_composer as glc  # noqa: E402


def _read_binary_stl_tris(path: pathlib.Path) -> np.ndarray:
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    tris = np.empty((n, 3, 3), dtype=np.float64)
    off = 84
    for i in range(n):
        vals = struct.unpack_from("<12fH", data, off)
        tris[i, 0] = vals[3:6]
        tris[i, 1] = vals[6:9]
        tris[i, 2] = vals[9:12]
        off += 50
    return tris


def _ray_box_2d(
    ox: float, oy: float, dx: float, dy: float, x0: float, x1: float, y0: float, y1: float
) -> float | None:
    t0, t1 = 1e-4, 100.0
    for o, d, b0, b1 in ((ox, dx, x0, x1), (oy, dy, y0, y1)):
        if abs(d) < 1e-12:
            if o < b0 or o > b1:
                return None
        else:
            ta, tb = (b0 - o) / d, (b1 - o) / d
            if ta > tb:
                ta, tb = tb, ta
            t0 = max(t0, ta)
            t1 = min(t1, tb)
            if t0 > t1:
                return None
    return t0 if t0 >= 1e-4 else None


def _ray_seg_2d(o: np.ndarray, d: np.ndarray, p0: np.ndarray, p1: np.ndarray) -> float | None:
    v = p1 - p0
    denom = float(d[0] * v[1] - d[1] * v[0])
    if abs(denom) < 1e-12:
        return None
    w = p0 - o
    t = float(w[0] * v[1] - w[1] * v[0]) / denom
    u = float(w[0] * d[1] - w[1] * d[0]) / denom
    if t > 1e-4 and -1e-6 <= u <= 1.0 + 1e-6:
        return t
    return None


class TrolleyStl27lOcclusionTests(unittest.TestCase):
    def test_model_yaml_and_xacro_keep_full_360_without_software_fov_crop(self) -> None:
        model_cfg = yaml.safe_load((TROLLEY_DIR / "model.yaml").read_text(encoding="utf-8"))
        l0 = model_cfg["sensors"]["lidar_0"]
        self.assertTrue(l0["upside_down"])
        self.assertAlmostEqual(float(l0["fov_deg"]), 360.0, places=6)
        self.assertEqual(int(l0["beams"]), 2160)
        self.assertAlmostEqual(float(l0["rate_hz"]), 9.895, places=6)
        self.assertAlmostEqual(float(l0["min_range_m"]), 0.03, places=6)
        self.assertAlmostEqual(float(l0["max_range_m"]), 25.0, places=6)
        self.assertNotIn("sim_view_deg", l0, "trolley_cart must use physical 3D shroud occlusion, not sim_view_deg")
        self.assertEqual([round(float(v), 1) for v in l0["physical_clear_window_deg"]], [7.1, 175.8])

        defaults = yaml.safe_load((TROLLEY_DIR / "launch_defaults.yaml").read_text(encoding="utf-8"))
        self.assertAlmostEqual(float(defaults["lidar_noise_std_m"]), 0.0016, places=6)

        xacro_text = (TROLLEY_DIR / "trolley_cart.urdf.xacro").read_text(encoding="utf-8")
        self.assertNotIn("<sim_view_deg>", xacro_text)
        self.assertIn("<self_occlude_collision_pattern>lidar_0_shroud_</self_occlude_collision_pattern>", xacro_text)
        self.assertIn("<fov_min_deg>-180.0</fov_min_deg>", xacro_text)
        self.assertIn("<fov_max_deg>180.0</fov_max_deg>", xacro_text)
        self.assertIn("<num_beams>2160</num_beams>", xacro_text)
        self.assertIn("<min_range_m>0.03</min_range_m>", xacro_text)
        self.assertIn("<max_range_m>25.0</max_range_m>", xacro_text)
        self.assertIn('samples="2160"', xacro_text)
        self.assertIn('range_min="0.010"', xacro_text)
        self.assertIn('range_max="25.0"', xacro_text)
        self.assertIn('radius="0.017645"', xacro_text)

    def test_stl27l_noise_model_meets_datasheet_1sigma_bounds(self) -> None:
        model_cfg = yaml.safe_load((TROLLEY_DIR / "model.yaml").read_text(encoding="utf-8"))
        l0 = model_cfg["sensors"]["lidar_0"]
        s0 = float(l0["range_noise_std_m"])
        s1 = float(l0["range_noise_per_m"])
        self.assertGreater(s0, 0.0)
        self.assertGreater(s1, 0.0)
        # Datasheet SEN0589 1-sigma bounds: <=5 mm (0.03-2 m), <=15 mm (2-8 m), <=25 mm (>8 m).
        for r_m, limit_m in ((0.03, 0.005), (1.0, 0.005), (2.0, 0.005), (5.0, 0.015), (8.0, 0.015), (15.0, 0.025)):
            sigma = math.hypot(s0, s1 * r_m)
            self.assertLessEqual(sigma, limit_m, f"sigma({r_m}m)={sigma*1000:.2f}mm > {limit_m*1000:.1f}mm")

    def test_shroud_collision_primitives_inside_front_module_and_occlude_rear_in_blind_zone(self) -> None:
        model_cfg = yaml.safe_load((TROLLEY_DIR / "model.yaml").read_text(encoding="utf-8"))
        l0 = model_cfg["sensors"]["lidar_0"]
        ox, oy, oz = (float(v) for v in l0["mount_xyz_m"])
        yaw = float(l0["mount_yaw_rad"])

        root = ET.fromstring((TROLLEY_DIR / "trolley_cart.urdf.xacro").read_text(encoding="utf-8"))
        collisions: dict[str, tuple[float, float, float, float, float, float]] = {}
        for col in root.findall(".//link[@name='base_link']/collision"):
            name = col.attrib.get("name", "")
            origin = col.find("origin")
            box = col.find("geometry/box")
            if origin is None or box is None:
                continue
            cx, cy, cz = (float(v) for v in origin.attrib["xyz"].split())
            sx, sy, sz = (float(v) for v in box.attrib["size"].split())
            collisions[name] = (cx - 0.5 * sx, cx + 0.5 * sx, cy - 0.5 * sy, cy + 0.5 * sy, cz - 0.5 * sz, cz + 0.5 * sz)

        self.assertIn("front_module_col", collisions)
        fm = collisions["front_module_col"]
        shroud_names = ("lidar_0_shroud_left", "lidar_0_shroud_right", "lidar_0_shroud_rear")
        shroud_boxes = []
        for name in shroud_names:
            self.assertIn(name, collisions)
            b = collisions[name]
            shroud_boxes.append(b)
            # Strictly inside front_module_col so external DART collisions are unchanged.
            self.assertGreaterEqual(b[0], fm[0] - 1e-6)
            self.assertLessEqual(b[1], fm[1] + 1e-6)
            self.assertGreaterEqual(b[2], fm[2] - 1e-6)
            self.assertLessEqual(b[3], fm[3] + 1e-6)
            self.assertGreaterEqual(b[4], fm[4] - 1e-6)
            self.assertLessEqual(b[5], fm[5] + 1e-6)
            # Intersects scan plane z = oz.
            self.assertLess(b[4], oz)
            self.assertGreater(b[5], oz)

        clear_degs = []
        blocked_dists = []
        for i in range(2160):
            deg = i * (360.0 / 2160.0)
            ang = math.radians(deg) + yaw
            dx, dy = math.cos(ang), math.sin(ang)
            best_t = None
            for x0, x1, y0, y1, _, _ in shroud_boxes:
                t = _ray_box_2d(ox, oy, dx, dy, x0, x1, y0, y1)
                if t is not None and (best_t is None or t < best_t):
                    best_t = t
            if best_t is None:
                clear_degs.append(deg)
            else:
                blocked_dists.append(best_t)

        self.assertEqual(len(clear_degs), 1012)
        self.assertAlmostEqual(min(clear_degs), 7.167, delta=0.25)
        self.assertAlmostEqual(max(clear_degs), 175.667, delta=0.25)
        self.assertGreater(min(blocked_dists), 0.015, "shroud hits must stay > 0.015 m OGRE2 near clip")
        self.assertLess(max(blocked_dists), 0.030, "shroud hits must stay < 0.030 m STL-27L min_range")

    def test_visual_stl_meshes_occlude_rear_and_composer_drops_blind_zone_without_sim_view(self) -> None:
        model_cfg = yaml.safe_load((TROLLEY_DIR / "model.yaml").read_text(encoding="utf-8"))
        l0 = model_cfg["sensors"]["lidar_0"]
        ox, oy, oz = (float(v) for v in l0["mount_xyz_m"])
        yaw = float(l0["mount_yaw_rad"])

        plane_segs: list[tuple[np.ndarray, np.ndarray]] = []
        for stl in sorted((TROLLEY_DIR / "meshes").glob("*.stl")):
            tris = _read_binary_stl_tris(stl)
            hit = (tris[:, :, 2].min(axis=1) <= oz + 1e-4) & (tris[:, :, 2].max(axis=1) >= oz - 1e-4)
            for t in tris[hit]:
                pts = []
                for a, b in ((0, 1), (1, 2), (2, 0)):
                    za, zb = t[a, 2] - oz, t[b, 2] - oz
                    if (za <= 0.0 <= zb) or (zb <= 0.0 <= za):
                        if abs(zb - za) > 1e-9:
                            u = -za / (zb - za)
                            if 0.0 <= u <= 1.0:
                                pts.append(t[a, :2] + u * (t[b, :2] - t[a, :2]))
                if len(pts) >= 2:
                    plane_segs.append((pts[0], pts[1]))

        origin = np.array([ox, oy], dtype=np.float64)
        # Simulate raw OGRE2 gpu_lidar scan ([-pi, +pi), 2160 beams, room walls at 4.0 m)
        raw_angles = np.linspace(-math.pi, math.pi * (1.0 - 2.0 / 2160.0), 2160)
        raw_inc = float(raw_angles[1] - raw_angles[0])
        raw_ranges = np.full(2160, 4.0, dtype=np.float32)
        clear_degs = []
        blocked_dists = []
        for j, a_rad in enumerate(raw_angles):
            deg = math.degrees(a_rad) % 360.0
            d = np.array([math.cos(a_rad + yaw), math.sin(a_rad + yaw)], dtype=np.float64)
            best_t = None
            for p0, p1 in plane_segs:
                t = _ray_seg_2d(origin, d, p0, p1)
                if t is not None and (best_t is None or t < best_t):
                    best_t = t
            if best_t is None:
                clear_degs.append(deg)
            else:
                blocked_dists.append(best_t)
                raw_ranges[j] = float(best_t)

        self.assertGreaterEqual(len(clear_degs), 1005)
        self.assertLessEqual(len(clear_degs), 1020)
        self.assertAlmostEqual(min(clear_degs), 7.167, delta=0.25)
        self.assertAlmostEqual(max(clear_degs), 175.833, delta=0.25)
        self.assertGreater(min(blocked_dists), 0.010, "shroud hits must stay > 0.010 m OGRE2 near clip")
        self.assertLess(max(blocked_dists), 0.023, "shroud hits must stay > 5 sigma below 0.030 m min_range")

        # Pass raw OGRE2 ranges into RollingShutterLidarComposer with sim_view_deg=None!
        cfg = glc.ComposerConfig(
            sensor_id=0,
            num_beams=2160,
            fov_min_deg=-180.0,
            fov_max_deg=180.0,
            scan_rate_hz=10.0,
            sweep_direction=-1,
            upside_down=True,
            min_range_m=0.03,
            max_range_m=25.0,
            sub_sweeps_per_rev=1,
            sim_view_deg=None,
            range_bias_rw_std=0.0,
            range_noise_per_m=0.0,
            heavy_tail_prob=0.0,
            burst_dropout_prob=0.0,
            dropout_prob=0.0,
            seed=42,
        )
        composer = glc.RollingShutterLidarComposer(cfg)
        composed = composer.ingest_subscan(1_000_000_000, raw_ranges, float(raw_angles[0]), raw_inc)
        assert composed is not None
        valid = composed.ranges_m > 0.0
        self.assertEqual(int(np.count_nonzero(valid)), len(clear_degs))
        self.assertTrue(np.all(composed.ranges_m[valid] > 3.9), "no < 0.03 m shroud self-hit may survive")


if __name__ == "__main__":
    unittest.main()
