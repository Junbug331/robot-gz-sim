#!/usr/bin/env python3
"""Verify IMU noise/scale/bias defaults and fidelity evidence across all built-in robot models.

Pure Python test (stdlib + PyYAML): confirms every model's launch_defaults.yaml carries valid
positive scales and non-negative noise sigmas, rig .93 and .85 pin their measured WT901 values,
and IMU_FIDELITY.md documents every robot's evidence and UNKNOWN settling measurement.
"""
from __future__ import annotations

import pathlib
import unittest
import yaml

MODELS_DIR = pathlib.Path(__file__).resolve().parents[2] / "models"
ALL_ROBOTS = ("lifter_amr", "trolley_cart", "arm_amr", "dual_lidar_amr", "compact_amr_wb474", "compact_amr_wb461", "generic_diff_drive")


class RobotImuDefaultsTests(unittest.TestCase):
    def test_all_launch_defaults_have_valid_imu_params(self) -> None:
        for robot in ALL_ROBOTS:
            with self.subTest(robot=robot):
                path = MODELS_DIR / robot / "launch_defaults.yaml"
                data = yaml.safe_load(path.read_text(encoding="utf-8"))
                self.assertIsInstance(data, dict)
                self.assertGreaterEqual(float(data["imu_latency_s"]), 0.0)
                for key in (
                    "imu_latency_jitter_s",
                    "imu_accel_noise_std_mps2",
                    "imu_gyro_noise_std_rad_s",
                    "imu_accel_bias_rw_std",
                    "imu_gyro_bias_rw_std",
                    "imu_accel_bias_init_std_mps2",
                    "imu_gyro_bias_init_std_rad_s",
                    "imu_orient_rp_noise_std_rad",
                    "imu_orient_yaw_noise_std_rad",
                ):
                    if key in data:
                        self.assertGreaterEqual(float(data[key]), 0.0, f"{robot}.{key} negative")
                for key in ("imu_accel_scale", "imu_gyro_scale"):
                    if key in data:
                        self.assertGreater(float(data[key]), 0.0, f"{robot}.{key} non-positive")
                if robot != "generic_diff_drive":
                    self.assertGreater(float(data["imu_orient_rp_noise_std_rad"]), 0.0, f"{robot} missing orient RP noise")
                    self.assertGreater(float(data["imu_orient_yaw_noise_std_rad"]), 0.0, f"{robot} missing orient yaw noise")
                    self.assertEqual(str(data.get("imu_orient_yaw_bias_drift", "")).lower(), "true")

    def test_rig93_and_rig85_measured_wt901_values_pinned(self) -> None:
        r93 = yaml.safe_load((MODELS_DIR / "lifter_amr" / "launch_defaults.yaml").read_text(encoding="utf-8"))
        self.assertAlmostEqual(float(r93["imu_accel_noise_std_mps2"]), 0.00516, places=5)
        self.assertAlmostEqual(float(r93["imu_gyro_noise_std_rad_s"]), 0.000527, places=6)
        self.assertAlmostEqual(float(r93["imu_accel_scale"]), 1.0353, places=4)
        self.assertAlmostEqual(float(r93["imu_gyro_scale"]), 0.9930, places=4)
        self.assertAlmostEqual(float(r93["imu_gyro_bias_init_std_rad_s"]), 0.00004, places=5)
        self.assertAlmostEqual(float(r93["imu_gyro_bias_rw_std"]), 0.000012, places=7)
        self.assertAlmostEqual(float(r93["imu_gyro_bias_rw_bound_rad_s"]), 0.00020, places=6)
        self.assertAlmostEqual(float(r93["imu_latency_jitter_s"]), 0.0002, places=4)

        # Regression for seed 55204 (unbounded 0.0002 rad/s/sqrt(s) drifted to 0.33 deg/s over 250 s):
        # verify bounded RW keeps every seed far below 0.025 deg/s over 300 s.
        import math, random
        rw_std = float(r93["imu_gyro_bias_rw_std"])
        rw_bound = float(r93["imu_gyro_bias_rw_bound_rad_s"])
        init_std = float(r93["imu_gyro_bias_init_std_rad_s"])
        dt_s = 1.0 / 106.26
        root_dt = math.sqrt(dt_s)
        max_abs_deg_s = 0.0
        for seed in (55201, 55202, 55203, 55204, 55205, 2386444535, 1, 42, 999):
            rng = random.Random(seed)
            origin = rng.gauss(0.0, init_std)
            b = origin
            for _ in range(int(300.0 / dt_s)):
                b = max(origin - rw_bound, min(origin + rw_bound, b + rw_std * root_dt * rng.gauss(0.0, 1.0)))
                max_abs_deg_s = max(max_abs_deg_s, abs(math.degrees(b)))
        self.assertLess(max_abs_deg_s, 0.025, f"lifter gyro bias excursion too large: {max_abs_deg_s:.4f} deg/s")

        r85 = yaml.safe_load((MODELS_DIR / "trolley_cart" / "launch_defaults.yaml").read_text(encoding="utf-8"))
        self.assertAlmostEqual(float(r85["imu_accel_noise_std_mps2"]), 0.0080, places=4)
        self.assertAlmostEqual(float(r85["imu_gyro_noise_std_rad_s"]), 0.00054, places=5)
        self.assertAlmostEqual(float(r85["imu_accel_bias_rw_std"]), 0.00010, places=6)
        self.assertAlmostEqual(float(r85["imu_accel_bias_rw_bound_mps2"]), 0.005, places=4)
        self.assertAlmostEqual(float(r85["imu_gyro_bias_init_std_rad_s"]), 0.00004, places=5)
        self.assertAlmostEqual(float(r85["imu_gyro_bias_rw_std"]), 0.000020, places=7)
        self.assertAlmostEqual(float(r85["imu_gyro_bias_rw_bound_rad_s"]), 0.00020, places=6)
        self.assertAlmostEqual(float(r85["imu_accel_scale"]), 0.9684, places=4)
        self.assertAlmostEqual(float(r85["imu_gyro_scale"]), 0.9931, places=4)
        self.assertAlmostEqual(float(r85["imu_latency_jitter_s"]), 0.00001, places=5)
        self.assertAlmostEqual(float(r85["imu_accel_quant_mps2"]), 0.004789, places=6)
        self.assertAlmostEqual(float(r85["imu_gyro_quant_rad_s"]), 0.0010652, places=7)
        self.assertEqual(str(r85["imu_reports_orientation"]).strip().lower(), "false")

        # Regression for Smart-Cart standstill creep: verify bounded RW keeps every seed far below 0.025 deg/s over 300 s.
        cart_rw = float(r85["imu_gyro_bias_rw_std"])
        cart_bound = float(r85["imu_gyro_bias_rw_bound_rad_s"])
        cart_init = float(r85["imu_gyro_bias_init_std_rad_s"])
        dt_c = 1.0 / 106.20
        root_dt_c = math.sqrt(dt_c)
        cart_max_deg_s = 0.0
        for seed in (1, 42, 999, 55201, 55204, 561216, 561218):
            rng = random.Random(seed)
            origin = rng.gauss(0.0, cart_init)
            b = origin
            for _ in range(int(300.0 / dt_c)):
                b = max(origin - cart_bound, min(origin + cart_bound, b + cart_rw * root_dt_c * rng.gauss(0.0, 1.0)))
                cart_max_deg_s = max(cart_max_deg_s, abs(math.degrees(b)))
        self.assertLess(cart_max_deg_s, 0.025, f"trolley_cart gyro bias excursion too large: {cart_max_deg_s:.4f} deg/s")

    def test_imu_fidelity_register_covers_all_robots_and_unknowns(self) -> None:
        doc = (MODELS_DIR / "IMU_FIDELITY.md").read_text(encoding="utf-8")
        for robot in ALL_ROBOTS:
            self.assertIn(robot, doc, f"IMU_FIDELITY.md missing robot {robot}")
        self.assertIn("UNKNOWN", doc)
        self.assertIn("rig93_spin_dataset_20261209_2150", doc)
        self.assertIn("rig93_spin_dataset_eskf_on_20261209", doc)


if __name__ == "__main__":
    unittest.main()
