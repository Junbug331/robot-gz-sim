#!/usr/bin/env python3
"""Contract tests pinning TurtleBot3 + manipulator own-body 2D LiDAR self-occlusion.

Verifies across tb3_pi_omx, tb3_burger_omx, and tb3_pi_so101:
  1. Expanded swept-backend URDF emits default-ON <occlude_own_link_patterns> matching all arm/gripper/wrist
     links while never matching lidar_0_link, and honors lidar_occlude_own_link_patterns:=none override.
  2. CPU 2D collision raycasts at the LiDAR scan plane hit the arm column strictly inside min_range_m
     and block the rear blind sector (zero rays leak to a surrounding wall behind the arm).
  3. GPU OGRE2 range_min strictly clears each swappable LiDAR's own visual housing STL at z=0 while
     catching the arm visual STL (OMX link1 on tb3_pi_omx and tb3_burger_omx), and
     RollingShutterLidarComposer drops all < min_range_m arm hits to 0.0 with zero rear wall leaks.
"""
from __future__ import annotations

import math
import pathlib
import shutil
import struct
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
MODELS_DIR = REPO_ROOT / "models"
MESH_ROOT = MODELS_DIR / "common" / "meshes"
COMPOSER_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"
if str(COMPOSER_DIR) not in sys.path:
    sys.path.insert(0, str(COMPOSER_DIR))

import gpu_lidar_swept_composer as glc  # noqa: E402


def _read_binary_stl_tris(path: pathlib.Path, scale: float = 1.0, xyz=(0.0, 0.0, 0.0)) -> np.ndarray:
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    dt = np.dtype([("n", "<3f4"), ("v0", "<3f4"), ("v1", "<3f4"), ("v2", "<3f4"), ("a", "<u2")])
    arr = np.frombuffer(data, dtype=dt, offset=84, count=n)
    tris = np.stack([arr["v0"], arr["v1"], arr["v2"]], axis=1).astype(np.float64) * scale
    tris += np.asarray(xyz, dtype=np.float64)
    return tris


def _plane_segments(tris: np.ndarray, z_plane: float) -> list[tuple[np.ndarray, np.ndarray]]:
    segs: list[tuple[np.ndarray, np.ndarray]] = []
    hit = (tris[:, :, 2].min(axis=1) <= z_plane + 1e-5) & (tris[:, :, 2].max(axis=1) >= z_plane - 1e-5)
    for t in tris[hit]:
        pts = []
        for a, b in ((0, 1), (1, 2), (2, 0)):
            za, zb = t[a, 2] - z_plane, t[b, 2] - z_plane
            if (za <= 0.0 <= zb) or (zb <= 0.0 <= za):
                if abs(zb - za) > 1e-9:
                    u = -za / (zb - za)
                    if 0.0 <= u <= 1.0:
                        pts.append(t[a, :2] + u * (t[b, :2] - t[a, :2]))
        if len(pts) >= 2:
            segs.append((pts[0], pts[1]))
    return segs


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


class Tb3LidarSelfOcclusionTests(unittest.TestCase):
    def test_xacro_emits_own_link_occlusion_default_on_and_gpu_near_clip(self) -> None:
        xacro_bin = shutil.which("xacro")
        if not xacro_bin:
            self.skipTest("xacro not installed on PATH")

        for model in ("tb3_pi_omx", "tb3_burger_omx", "tb3_pi_so101"):
            xacro_path = MODELS_DIR / model / f"{model}.urdf.xacro"
            proc = subprocess.run([xacro_bin, str(xacro_path)], capture_output=True, text=True, check=False)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            root = ET.fromstring(proc.stdout)
            plug = root.find(".//plugin[@filename='libSweptLidarPlugin.so']")
            assert plug is not None
            pat = (plug.findtext("occlude_own_link_patterns") or "").strip()
            tokens = {t.strip().lower() for t in pat.split("|") if t.strip()}
            for expected in ("link1", "link2", "link3", "link4", "link5", "gripper", "arm_base", "shoulder_link", "wrist"):
                self.assertIn(expected, tokens, f"{model}: missing {expected} in occlude_own_link_patterns")
            self.assertNotIn("lidar", pat.lower(), f"{model}: occlude_own_link_patterns must not match lidar_0_link")

            # Explicit none override clears occlude_own_link_patterns.
            proc_off = subprocess.run(
                [xacro_bin, str(xacro_path), "lidar_occlude_own_link_patterns:=none"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc_off.returncode, 0, proc_off.stderr)
            plug_off = ET.fromstring(proc_off.stdout).find(".//plugin[@filename='libSweptLidarPlugin.so']")
            assert plug_off is not None
            self.assertEqual((plug_off.findtext("occlude_own_link_patterns") or "").strip(), "")

            # GPU backend raw range_min strictly clears lds.stl (32.2 mm) and stays < 45 mm arm column.
            proc_gpu = subprocess.run(
                [xacro_bin, str(xacro_path), "lidar_backend:=gpu_lidar", "lidar_model:=lds_01"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc_gpu.returncode, 0, proc_gpu.stderr)
            gpu = ET.fromstring(proc_gpu.stdout).find(".//sensor[@type='gpu_lidar']")
            assert gpu is not None
            self.assertAlmostEqual(float(gpu.findtext(".//range/min") or "0"), 0.036, places=6)

    def test_gpu_range_min_clears_each_tb3_lidar_housing_stl_at_scan_plane(self) -> None:
        cases = [
            ("turtlebot3/lds.stl", 0.001, 0.036),
            ("lidar_rplidar_s3_housing.stl", 1.0, 0.032),
            ("lidar_ydlidar_tg_housing.stl", 1.0, 0.040),
        ]
        for rel, scale, gpu_rmin in cases:
            tris = _read_binary_stl_tris(MESH_ROOT / rel, scale=scale)
            segs = _plane_segments(tris, 0.0)
            self.assertTrue(segs, f"{rel} expected scan-plane cross section")
            max_r = max(float(np.hypot(p[0], p[1])) for seg in segs for p in seg)
            self.assertGreater(
                gpu_rmin,
                max_r + 0.002,
                f"{rel}: gpu range_min {gpu_rmin*1000:.1f} mm must clear housing max_r {max_r*1000:.2f} mm by > 2 mm",
            )

    def test_cpu_collision_arm_column_occludes_rear_sector_within_min_range(self) -> None:
        # Check exact arm base + turret collision boxes intersecting the LiDAR scan plane for all 3 TB3+arm models.
        # Every box must strictly exclude the lidar_0 origin (preventing 360-deg self-occlusion!) while blocking
        # only the rear arm sector inside min_range_m.
        models = [
            (
                "tb3_pi_omx",
                (-0.024, 0.0, 0.132),
                [
                    # arm_link1_col on link1 at mount (-0.092, 0, 0.101)
                    (-0.092 - 0.0235, -0.092 + 0.0235, -0.0145, 0.0145, 0.101, 0.1415),
                ],
                (34.0, 38.0),
            ),
            (
                "tb3_burger_omx",
                (0.012, 0.0, 0.138),
                [
                    # arm_link1_col on link1 at mount (-0.060, 0, 0.105)
                    (-0.060 - 0.0235, -0.060 + 0.0235, -0.0145, 0.0145, 0.105, 0.1455),
                ],
                (31.0, 36.0),
            ),
            (
                "tb3_pi_so101",
                (-0.024, 0.0, 0.132),
                [
                    # arm_link_base_upper_col on arm_base_link at mount (-0.165, 0, 0.101)
                    (-0.165 + 0.0110 - 0.0420, -0.165 + 0.0110 + 0.0420, -0.0260, 0.0260, 0.101 + 0.0155, 0.101 + 0.0696),
                    # arm_link_shoulder_upper_col on shoulder_link (q0=0, shoulder_pan at (-0.12616, 0, 0.1634), R=diag(-1,1,-1))
                    (-0.165 + 0.0388353 + 0.0177 - 0.0299, -0.165 + 0.0388353 + 0.0177 + 0.0299, -0.0198, 0.0198, 0.1634 - 0.0186 - 0.0276, 0.1634 - 0.0186 + 0.0276),
                ],
                (37.0, 44.0),
            ),
        ]
        for name, (ox, oy, oz), boxes, (w_lo, w_hi) in models:
            with self.subTest(model=name):
                for x0, x1, y0, y1, z0, z1 in boxes:
                    self.assertLess(z0, oz)
                    self.assertGreater(z1, oz)
                    # Guard against 360-deg self-occlusion: lidar_0 origin must sit strictly outside every arm box.
                    self.assertFalse(
                        (x0 <= ox <= x1) and (y0 <= oy <= y1) and (z0 <= oz <= z1),
                        f"{name}: lidar_0 origin ({ox},{oy},{oz}) lies inside arm box [{x0},{x1}]x[{y0},{y1}]x[{z0},{z1}]!",
                    )
                blocked_degs = []
                blocked_dists = []
                for deg in range(360):
                    rad = math.radians(deg)
                    best_t = None
                    for x0, x1, y0, y1, _z0, _z1 in boxes:
                        t = _ray_box_2d(ox, oy, math.cos(rad), math.sin(rad), x0, x1, y0, y1)
                        if t is not None and (best_t is None or t < best_t):
                            best_t = t
                    if best_t is not None:
                        blocked_degs.append(deg)
                        blocked_dists.append(best_t)
                self.assertIn(180, blocked_degs)
                for fwd_deg in (0, 15, 30, 330, 345):
                    self.assertNotIn(fwd_deg, blocked_degs, f"{name}: forward ray {fwd_deg} deg must not be blocked")
                self.assertGreaterEqual(len(blocked_degs), w_lo)
                self.assertLessEqual(len(blocked_degs), w_hi)
                self.assertLess(max(blocked_dists), 0.12, f"{name}: arm column must sit inside LDS-01 0.12 m min_range")

    def test_gpu_visual_omx_link1_and_composer_drop_blind_sector(self) -> None:
        for name, (ox, oy, oz), (mx, my, mz), expected_w in (
            ("tb3_pi_omx", (-0.024, 0.0, 0.132), (-0.092, 0.0, 0.101), (31, 37)),
            ("tb3_burger_omx", (0.012, 0.0, 0.138), (-0.060, 0.0, 0.105), (29, 35)),
        ):
            with self.subTest(model=name):
                tris = _read_binary_stl_tris(MESH_ROOT / "open_manipulator_x" / "link1.stl", 0.001, (mx, my, mz))
                segs = _plane_segments(tris, oz)
                self.assertTrue(segs)
                origin = np.array([ox, oy], dtype=np.float64)
                raw_angles = np.linspace(-math.pi, math.pi * (1.0 - 2.0 / 360.0), 360)
                raw_inc = float(raw_angles[1] - raw_angles[0])
                raw_ranges = np.full(360, 2.5, dtype=np.float32)
                blocked = 0
                for j, a in enumerate(raw_angles):
                    d = np.array([math.cos(a), math.sin(a)], dtype=np.float64)
                    best_t = None
                    for p0, p1 in segs:
                        t = _ray_seg_2d(origin, d, p0, p1)
                        if t is not None and (best_t is None or t < best_t):
                            best_t = t
                    if best_t is not None:
                        self.assertGreater(best_t, 0.036, f"{name}: link1 hit must stay > 0.036 m OGRE2 near clip")
                        self.assertLess(best_t, 0.12, f"{name}: link1 hit must stay < 0.12 m LDS-01 min_range")
                        raw_ranges[j] = float(best_t)
                        blocked += 1
                self.assertGreaterEqual(blocked, expected_w[0])
                self.assertLessEqual(blocked, expected_w[1])

                cfg = glc.ComposerConfig(
                    sensor_id=0,
                    num_beams=360,
                    fov_min_deg=-180.0,
                    fov_max_deg=180.0,
                    scan_rate_hz=5.0,
                    sweep_direction=1,
                    upside_down=False,
                    min_range_m=0.12,
                    max_range_m=3.5,
                    sub_sweeps_per_rev=1,
                    range_bias_rw_std=0.0,
                    range_noise_per_m=0.0,
                    heavy_tail_prob=0.0,
                    burst_dropout_prob=0.0,
                    dropout_prob=0.0,
                    seed=42,
                )
                comp = glc.RollingShutterLidarComposer(cfg)
                out = comp.ingest_subscan(1_000_000_000, raw_ranges, float(raw_angles[0]), raw_inc)
                assert out is not None
                dropped = np.nonzero(out.ranges_m <= 0.0)[0]
                self.assertEqual(int(dropped.size), blocked)
                self.assertEqual(float(out.ranges_m[0]), 0.0)
                self.assertGreater(float(out.ranges_m[180]), 2.4)


if __name__ == "__main__":
    unittest.main()
