#!/usr/bin/env python3
"""Unit tests for scripts/lib/geom2d_clearance.py and scripts/checks/run_full_verification.sh."""

from __future__ import annotations

import math
from pathlib import Path
import subprocess
import sys
import unittest

REPO_ROOT = Path(__file__).resolve().parents[2]
LIB_DIR = REPO_ROOT / "scripts" / "lib"
CHECKS_DIR = REPO_ROOT / "scripts" / "checks"

if str(LIB_DIR) not in sys.path:
    sys.path.insert(0, str(LIB_DIR))

import geom2d_clearance as g2d  # noqa: E402


class Geom2DClearanceTests(unittest.TestCase):
    def test_wrap_angle_rad_and_compose_2d(self) -> None:
        self.assertAlmostEqual(g2d.wrap_angle_rad(3.0 * math.pi), math.pi, places=9)
        self.assertAlmostEqual(g2d.wrap_angle_rad(-3.0 * math.pi / 2.0), math.pi / 2.0, places=9)
        w_t_c, w_yaw_c = g2d.compose_pose_2d((1.0, 2.0), math.pi / 2.0, (0.5, 0.0), math.pi / 2.0)
        self.assertAlmostEqual(w_t_c[0], 1.0, places=9)
        self.assertAlmostEqual(w_t_c[1], 2.5, places=9)
        self.assertAlmostEqual(abs(w_yaw_c), math.pi, places=9)

    def test_3d_rotation_and_compose_tf_chain(self) -> None:
        a_R_b = g2d.rpy_to_rot_3x3(0.0, 0.0, math.pi / 2.0)
        b_R_c = g2d.rot_y_3x3(math.pi / 2.0)
        a_T_b = (a_R_b, (1.0, 2.0, 3.0))
        b_T_c = (b_R_c, (1.0, 0.0, 0.0))
        a_R_c, a_t_c = g2d.compose_tf_3d(a_T_b, b_T_c)
        self.assertAlmostEqual(a_t_c[0], 1.0, places=9)
        self.assertAlmostEqual(a_t_c[1], 3.0, places=9)
        self.assertAlmostEqual(a_t_c[2], 3.0, places=9)
        a_v = g2d.mul_rot_vec(a_R_c, (0.0, 0.0, 1.0))
        self.assertAlmostEqual(a_v[0], 0.0, places=9)
        self.assertAlmostEqual(a_v[1], 1.0, places=9)
        self.assertAlmostEqual(a_v[2], 0.0, places=9)

    def test_convex_hull_and_polygon_distances(self) -> None:
        pts = [(0.0, 0.0), (1.0, 0.0), (0.5, 0.5), (1.0, 1.0), (0.0, 1.0), (0.2, 0.3)]
        hull = g2d.convex_hull_2d(pts)
        self.assertEqual(len(hull), 4)

        sq_a = g2d.obb_corners_2d(0.0, 0.0, 0.5, 0.5, 0.0)
        sq_b_sep = g2d.obb_corners_2d(1.25, 0.0, 0.5, 0.5, 0.0)
        sq_b_ov = g2d.obb_corners_2d(0.80, 0.0, 0.5, 0.5, 0.0)

        self.assertFalse(g2d.convex_polys_overlap(sq_a, sq_b_sep))
        self.assertAlmostEqual(g2d.convex_poly_unsigned_distance_m(sq_a, sq_b_sep), 0.25, places=9)
        self.assertAlmostEqual(g2d.convex_poly_signed_distance_m(sq_a, sq_b_sep), 0.25, places=9)

        self.assertTrue(g2d.convex_polys_overlap(sq_a, sq_b_ov))
        self.assertEqual(g2d.convex_poly_unsigned_distance_m(sq_a, sq_b_ov), 0.0)
        self.assertAlmostEqual(g2d.convex_poly_signed_distance_m(sq_a, sq_b_ov), -0.20, places=9)

    def test_circle_signed_distance_and_point_in_poly(self) -> None:
        sq = g2d.obb_corners_2d(0.0, 0.0, 1.0, 1.0, 0.0)
        self.assertTrue(g2d.point_in_convex_poly((0.0, 0.0), sq))
        self.assertFalse(g2d.point_in_convex_poly((2.0, 0.0), sq))
        self.assertAlmostEqual(g2d.poly_to_circle_signed_distance_m(sq, (1.5, 0.0), 0.2), 0.3, places=9)
        self.assertAlmostEqual(g2d.poly_to_circle_signed_distance_m(sq, (0.0, 0.0), 0.2), -1.2, places=9)

    def test_rolling_1s_rtf_detects_brief_dip(self) -> None:
        # 5 seconds at 1.0 RTF except [2.0s, 3.0s] dipping to 0.75 RTF.
        pairs: list[tuple[int, int]] = []
        sim_ns = 0
        wall_ns = 0
        for step in range(50):
            pairs.append((sim_ns, wall_ns))
            wall_ns += 100_000_000
            sim_ns += 75_000_000 if 20 <= step < 30 else 100_000_000
        pairs.append((sim_ns, wall_ns))
        min_1s, overall = g2d.compute_rolling_1s_rtf_ns(pairs)
        self.assertAlmostEqual(overall, 0.95, places=6)
        self.assertAlmostEqual(min_1s, 0.75, places=6)
        self.assertEqual(g2d.compute_rolling_1s_rtf_ns([(0, 0)]), (0.0, 0.0))


class RunFullVerificationContractTests(unittest.TestCase):
    def test_script_exists_is_valid_bash_and_client_agnostic(self) -> None:
        script = CHECKS_DIR / "run_full_verification.sh"
        self.assertTrue(script.is_file())
        syn = subprocess.run(["bash", "-n", str(script)], capture_output=True, text=True, check=False)
        self.assertEqual(syn.returncode, 0, msg=syn.stderr)

        hlp = subprocess.run(["bash", str(script), "--help"], capture_output=True, text=True, check=False)
        self.assertEqual(hlp.returncode, 0, msg=hlp.stderr)
        self.assertIn("--image", hlp.stdout)

        bad = subprocess.run(["bash", str(script), "--skip-host"], capture_output=True, text=True, check=False)
        self.assertNotEqual(bad.returncode, 0)

        text = script.read_text(encoding="utf-8")
        # Core verification entrypoint must stay client-agnostic (auto-discovers adapters/*).
        adapters_dir = REPO_ROOT / "adapters"
        if adapters_dir.is_dir():
            for child in adapters_dir.iterdir():
                if child.is_dir():
                    self.assertNotIn(child.name, text)
        self.assertNotIn("ulamr_a600", text)


if __name__ == "__main__":
    unittest.main()
