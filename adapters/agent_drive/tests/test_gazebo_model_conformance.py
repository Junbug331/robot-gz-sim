#!/usr/bin/env python3
"""Conformance test: verify robot-gz-sim built-in model specs agree with agent_drive robot profiles
and robot_models/ (formerly sim/robots/) evidence without sharing files across the module boundary.

Queries the simulator module strictly through its stated CLI (`run_gazebo_sim.sh --describe-models --json`).
"""
from __future__ import annotations

import json
import subprocess
import sys
import unittest
from pathlib import Path
import yaml

SIM_ROOT = Path(__file__).resolve().parents[3]
RUN_SIM = SIM_ROOT / "scripts" / "run_gazebo_sim.sh"
ROBOTS_DIR = SIM_ROOT / "adapters" / "agent_drive" / "robots"
REPO_ROOT = SIM_ROOT.parents[1] if len(SIM_ROOT.parents) > 1 else SIM_ROOT


def query_module_models() -> dict:
    proc = subprocess.run(
        ["bash", str(RUN_SIM), "--describe-models", "--json"],
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        raise AssertionError(f"run_gazebo_sim.sh --describe-models --json failed rc={proc.returncode}: {proc.stderr}")
    payload = json.loads(proc.stdout)
    assert payload.get("model_schema_version") == 1, f"unexpected schema version: {payload}"
    return payload["models"]


class GazeboModelConformanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.module_models = query_module_models()

    def test_every_agent_drive_robot_profile_has_conforming_module_model(self) -> None:
        robot_files = sorted(ROBOTS_DIR.glob("*.robot.yaml"))
        self.assertGreaterEqual(len(robot_files), 5)
        for ry in robot_files:
            stem = ry.name[:-len(".robot.yaml")]
            with self.subTest(robot=stem):
                ad = yaml.safe_load(ry.read_text(encoding="utf-8"))
                sim_model = ad.get("sim_model")
                self.assertTrue(sim_model, f"{ry.name} missing sim_model mapping")
                self.assertIn(sim_model, self.module_models, f"module missing built-in model '{sim_model}'")
                mod = self.module_models[sim_model]
                self.assertEqual(mod.get("model_schema_version"), 1)
                self.assertEqual(mod.get("model"), sim_model)

                # Wheel kinematics & limits must agree exactly.
                for key in ("wheel_base_m", "wheel_radius_m"):
                    self.assertAlmostEqual(
                        float(ad["geometry"][key]),
                        float(mod["geometry"][key]),
                        places=6,
                    )
                for key in ("max_wheel_speed_rad_s", "default_stop_decel_rad_s2", "max_watchdog_stop_s"):
                    self.assertAlmostEqual(
                        float(ad["limits"][key]),
                        float(mod["limits"][key]),
                        places=6,
                    )

                # LiDAR mount extrinsics & scan rates must agree where present.
                for sensor in ("lidar_0", "lidar_1"):
                    if sensor in ad.get("sensors", {}):
                        self.assertIn(sensor, mod.get("sensors", {}))
                        for sk in ("fov_deg", "rate_hz", "beams"):
                            self.assertAlmostEqual(
                                float(ad["sensors"][sensor][sk]),
                                float(mod["sensors"][sensor][sk]),
                                places=6,
                            )
                        if "mount_xyz_m" in ad["sensors"][sensor]:
                            for a, b in zip(ad["sensors"][sensor]["mount_xyz_m"], mod["sensors"][sensor]["mount_xyz_m"]):
                                self.assertAlmostEqual(float(a), float(b), places=6)
                            self.assertAlmostEqual(
                                float(ad["sensors"][sensor]["mount_yaw_rad"]),
                                float(mod["sensors"][sensor]["mount_yaw_rad"]),
                                places=6,
                            )

    def test_lifter_approximate_tape_hull_fits_within_profile_footprint_and_matches_deck(self) -> None:
        mod = self.module_models["lifter_amr"]
        ad = yaml.safe_load((ROBOTS_DIR / "ulamr_a600_vesc.robot.yaml").read_text(encoding="utf-8"))
        self.assertEqual(ad["sim_model"], "lifter_amr")
        # Hull collider (1.360 x 0.720 m) matches the declared robot_footprint and .83/.93 model.stl bounding box.
        self.assertAlmostEqual(float(mod["geometry"]["hull_length_m"]), 1.360, places=6)
        self.assertAlmostEqual(float(mod["geometry"]["hull_width_m"]), 0.720, places=6)
        self.assertAlmostEqual(float(mod["geometry"]["hull_length_m"]), float(ad["geometry"]["chassis_length_m"]), places=6)
        self.assertAlmostEqual(float(mod["geometry"]["hull_width_m"]), float(ad["geometry"]["chassis_width_m"]), places=6)
        # Deck dimensions and stroke agree exactly.
        for key in ("lift_deck_length_m", "lift_deck_width_m", "lift_deck_down_top_z_m", "lift_deck_stroke_m"):
            self.assertAlmostEqual(float(mod["geometry"][key]), float(ad["geometry"][key]), places=6)
        # Dedicated WT901 IMU and front/back D455 mounts agree between robot.yaml and model.yaml.
        self.assertEqual(ad["sensors"]["imu"]["model"], "wt901")
        self.assertEqual(mod["sensors"]["imu"]["model"], "wt901")
        self.assertAlmostEqual(float(ad["sensors"]["imu"]["rate_hz"]), float(mod["sensors"]["imu"]["rate_hz"]), places=2)
        for sensor in ("lidar_0", "lidar_1"):
            self.assertEqual(ad["sensors"][sensor]["model"], "sick_tim571")
            self.assertEqual(mod["sensors"][sensor]["model"], "sick_tim571")
            self.assertAlmostEqual(float(mod["sensors"][sensor]["fov_deg"]), 270.0, places=6)
            self.assertEqual(int(mod["sensors"][sensor]["beams"]), 811)
            self.assertAlmostEqual(float(mod["sensors"][sensor]["rate_hz"]), 15.0, places=6)
            self.assertAlmostEqual(float(mod["sensors"][sensor]["min_range_m"]), 0.05, places=6)
            self.assertAlmostEqual(float(mod["sensors"][sensor]["max_range_m"]), 25.0, places=6)
            self.assertFalse(bool(mod["sensors"][sensor]["upside_down"]))
        for sensor in ("front_depth", "back_depth"):
            self.assertEqual(ad["sensors"][sensor]["model"], "realsense_d455")
            self.assertEqual(mod["sensors"][sensor]["model"], "realsense_d455")
            for a, b in zip(ad["sensors"][sensor]["mount_xyz_m"], mod["sensors"][sensor]["mount_xyz_m"]):
                self.assertAlmostEqual(float(a), float(b), places=6)

    def test_kt_cart_deck_height_agrees_with_agent_drive_robot_models_evidence(self) -> None:
        candidates = (
            REPO_ROOT / "robot_models" / "kt_cart" / "dimensions.py",
            REPO_ROOT / "sim" / "robots" / "kt_cart" / "dimensions.py",
            SIM_ROOT.parent / "agent_drive" / "robot_models" / "kt_cart" / "dimensions.py",
            SIM_ROOT.parent / "agent_drive" / "sim" / "robots" / "kt_cart" / "dimensions.py",
        )
        dims_py = next((p for p in candidates if p.is_file()), None)
        if dims_py is None:
            self.skipTest("robot_models/kt_cart/dimensions.py (or legacy sim/robots/kt_cart/dimensions.py) absent")
        ns: dict = {}
        exec(dims_py.read_text(encoding="utf-8"), ns)
        mod = self.module_models["trolley_cart"]
        self.assertAlmostEqual(float(mod["geometry"]["deck_top_z_m"]), float(ns["DECK_TOP_M"]), places=6)

    def test_bench_amr_models_match_outer_envelope_exactly(self) -> None:
        for stem in ("arm_amr", "dual_lidar_amr"):
            mod = self.module_models[stem]
            self.assertAlmostEqual(float(mod["geometry"]["chassis_length_m"]), 0.800, places=6)
            self.assertAlmostEqual(float(mod["geometry"]["chassis_width_m"]), 0.600, places=6)
            self.assertAlmostEqual(float(mod["geometry"]["chassis_height_m"]), 0.2745, places=6)
            self.assertAlmostEqual(float(mod["geometry"]["chassis_bottom_z_m"]), 0.0415, places=6)

    def test_all_dual_tim571_models_match_datasheet_specs(self) -> None:
        for stem in ("lifter_amr", "arm_amr", "dual_lidar_amr", "compact_amr_wb461", "compact_amr_wb474"):
            mod = self.module_models[stem]
            for sensor in ("lidar_0", "lidar_1"):
                with self.subTest(model=stem, sensor=sensor):
                    cfg = mod["sensors"][sensor]
                    self.assertEqual(cfg["model"], "sick_tim571")
                    self.assertAlmostEqual(float(cfg["fov_deg"]), 270.0, places=6)
                    self.assertAlmostEqual(float(cfg["angular_resolution_deg"]), 0.3333, places=4)
                    self.assertEqual(int(cfg["beams"]), 811)
                    self.assertAlmostEqual(float(cfg["rate_hz"]), 15.0, places=6)
                    self.assertAlmostEqual(float(cfg["min_range_m"]), 0.05, places=6)
                    self.assertAlmostEqual(float(cfg["max_range_m"]), 25.0, places=6)
                    self.assertAlmostEqual(float(cfg["range_noise_std_m"]), 0.003, places=6)
                    self.assertAlmostEqual(float(cfg["range_noise_per_m"]), 0.0004, places=6)
                    self.assertAlmostEqual(float(cfg["range_bias_rw_std"]), 0.0005, places=6)


if __name__ == "__main__":
    unittest.main()
