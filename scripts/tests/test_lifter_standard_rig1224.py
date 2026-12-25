#!/usr/bin/env python3
"""Contract tests for Lead-approved lifter_amr standard settings (12-24 rig) and opt-in rig1224 rack world."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

REPO_ROOT = Path(__file__).resolve().parents[2]
for _p in (
    REPO_ROOT / "scripts" / "lib",
    REPO_ROOT / "scripts" / "checks",
    REPO_ROOT / "scripts" / "generators",
):
    sp = str(_p)
    if sp not in sys.path:
        sys.path.insert(0, sp)

import check_world_primitives  # noqa: E402
import realism_presets as rp  # noqa: E402
import rolltainer_real_rack_sdf as rr  # noqa: E402

MODELS_DIR = REPO_ROOT / "models"
WORLDS_DIR = REPO_ROOT / "worlds" / "rolltainer"


class LifterStandardRig1224Tests(unittest.TestCase):
    def test_lifter_standard_values_and_other_robots_untouched(self) -> None:
        std_lifter = rp.resolve_realism_overrides("standard", "lifter_amr")
        self.assertEqual(std_lifter["wheel_state_rate_hz"], "50.0")
        self.assertAlmostEqual(float(std_lifter["wheel_vel_filter_tau_s"]), 0.062, places=4)
        self.assertAlmostEqual(float(std_lifter["lidar_period_jitter_std_s"]), 0.00191, places=6)
        self.assertAlmostEqual(float(std_lifter["imu_accel_noise_std_mps2"]), 0.0048, places=5)
        self.assertAlmostEqual(float(std_lifter["imu_gyro_noise_std_rad_s"]), 0.00045, places=6)
        # Approved refinements (1) bounded crystal jitter + (2) perpendicular wall intensity 10755
        # + (3) TiM571 motion-coupled edge law (Lead GO 2026-12-25).
        self.assertEqual(std_lifter["lidar_bounded_period_jitter"], "true")
        self.assertAlmostEqual(float(std_lifter["lidar_normal_intensity"]), 10755.0, places=1)
        self.assertEqual(int(std_lifter["lidar_1_extra_phase_offset_ns"]), 9220000)
        self.assertAlmostEqual(float(std_lifter["lidar_edge_spot_beam_corr"]), 0.995, places=4)
        self.assertAlmostEqual(float(std_lifter["lidar_edge_spot_val_beam_corr"]), 0.99998, places=6)
        self.assertAlmostEqual(float(std_lifter["lidar_edge_spot_beam_corr_ratio_mid"]), 3.2, places=4)
        self.assertAlmostEqual(float(std_lifter["lidar_edge_spot_beam_corr_ratio_width"]), 0.20, places=4)
        self.assertAlmostEqual(float(std_lifter["lidar_edge_spot_range_power"]), 0.85, places=4)
        self.assertAlmostEqual(float(std_lifter["lidar_edge_spot_short_step_peak_m"]), 1.45, places=4)
        self.assertNotIn("lidar_lone_ghost_rate_per_scan", std_lifter)

        # Other robots' standard presets stay strictly untouched (bounded jitter + TiM571 edge law stay OFF).
        std_cart = rp.resolve_realism_overrides("standard", "trolley_cart")
        self.assertNotIn("wheel_vel_filter_tau_s", std_cart)
        self.assertNotIn("wheel_state_rate_hz", std_cart)
        self.assertNotIn("lidar_bounded_period_jitter", std_cart)
        self.assertNotIn("lidar_edge_spot_beam_corr", std_cart)
        self.assertAlmostEqual(float(std_cart["lidar_period_jitter_std_s"]), 0.00040, places=6)
        for tb3 in ("tb3_pi_omx", "tb3_burger_omx", "tb3_pi_so101"):
            ov = rp.resolve_realism_overrides("standard", tb3)
            self.assertNotIn("wheel_vel_filter_tau_s", ov)
            self.assertNotIn("lidar_bounded_period_jitter", ov)
            self.assertNotIn("lidar_edge_spot_beam_corr", ov)
            self.assertAlmostEqual(float(ov["imu_accel_bias_init_std_mps2"]), 0.12, places=4)

        # ideal/nominal stays empty.
        self.assertEqual(rp.resolve_realism_overrides("ideal", "lifter_amr"), {})

    def test_xacro_zero_slip_zeroes_vel_filter_tau(self) -> None:
        xacro_src = (MODELS_DIR / "lifter_amr" / "lifter_amr.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn('<xacro:arg name="wheel_vel_filter_tau_s" default="0.0"/>', xacro_src)
        self.assertIn("<vel_filter_tau_s>${0.0 if zs else float('$(arg wheel_vel_filter_tau_s)')}</vel_filter_tau_s>", xacro_src)

    def test_opt_in_rig1224_rack_draws_swivel_angles_per_seed_and_keeps_legacy_unchanged(self) -> None:
        legacy_path = WORLDS_DIR / "rolltainer_real_rack.sdf"
        rig_path = WORLDS_DIR / "rolltainer_real_rack_rig1224.sdf"
        self.assertEqual(
            legacy_path.read_text(encoding="utf-8"),
            rr.build_rolltainer_validation_worlds()["rolltainer_real_rack"],
        )
        expected_1224 = rr.build_lifter_rig_1224_world(swivel_seed=1224)
        self.assertEqual(rig_path.read_text(encoding="utf-8"), expected_1224)

        # Different seeds produce distinct non-aligned swivel yaws.
        other_seed = rr.build_lifter_rig_1224_world(swivel_seed=9999)
        self.assertNotEqual(expected_1224, other_seed)

        count, violations = check_world_primitives.inspect_sdf_collisions(str(rig_path))
        self.assertGreaterEqual(count, 40)
        self.assertEqual(violations, [])

        root = ET.parse(rig_path).getroot()
        cart = root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(cart)
        yaws = []
        for idx in range(4):
            sw = cart.find(f"./link[@name='caster_{idx}_swivel']")
            wh = cart.find(f"./link[@name='caster_{idx}_wheel']")
            self.assertIsNotNone(sw)
            self.assertIsNotNone(wh)
            sw_pose = [float(v) for v in sw.findtext("./pose").split()]
            wh_pose = [float(v) for v in wh.findtext("./pose").split()]
            self.assertAlmostEqual(sw_pose[2], 0.180, places=4)
            self.assertAlmostEqual(wh_pose[2], 0.0725, places=4)
            yaws.append(sw_pose[5])
        # All 4 swivel yaws drawn from seed (not all equal to 0.0).
        self.assertEqual(len(set(round(y, 4) for y in yaws)), 4)

    def test_analyzer_first_order_lpf_recovers_known_tau(self) -> None:
        try:
            import numpy as np
            import analyze_lifter_rig_1224 as analyzer
        except ModuleNotFoundError:
            self.skipTest("numpy not installed in host python")

        dt = 0.005
        t = np.arange(0.0, 10.0, dt)
        x = np.sin(2.0 * math.pi * 0.25 * t) * np.exp(-0.5 * ((t - 5.0) / 1.8) ** 2)
        y = analyzer.apply_first_order_lpf(t, x, 0.062)
        fit = analyzer.fit_lpf_tau(t, x, t, y, dt=0.005)
        self.assertIsNotNone(fit)
        self.assertAlmostEqual(fit["tau_s"], 0.062, delta=0.002)
        self.assertLess(fit["fit_rmse_radps"], 1e-4)


if __name__ == "__main__":
    unittest.main()
