#!/usr/bin/env python3
"""Conformance test: verify robot-gz-sim built-in model specs agree with agent_drive robot profiles
and robot_models/ (formerly sim/robots/) evidence without sharing files across the module boundary.

Queries the simulator module strictly through its stated CLI (`run_gazebo_sim.sh --describe-models --json`).
"""
from __future__ import annotations

import json
import re
import struct
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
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
        # Deck dimensions and stroke agree exactly (User 2026-12-17: lowered deck top = 0.150 m).
        for key in ("lift_deck_length_m", "lift_deck_width_m", "lift_deck_down_top_z_m", "lift_deck_stroke_m"):
            self.assertAlmostEqual(float(mod["geometry"][key]), float(ad["geometry"][key]), places=6)
        self.assertAlmostEqual(float(mod["geometry"]["lift_deck_down_top_z_m"]), 0.150, places=6)
        # Xacro lift_deck_joint origin + half deck box thickness and rolltainer_pose config agree with 0.150 m.
        lifter_xacro = (SIM_ROOT / "models" / "lifter_amr" / "lifter_amr.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn('xyz="0.150 0 ${0.1425 + static_lift_z}"', lifter_xacro)
        rt_cfg = yaml.safe_load(
            (SIM_ROOT / "adapters" / "agent_drive" / "config" / "ulamr_a600_vesc" / "tools" / "rolltainer_pose" / "config.yaml")
            .read_text(encoding="utf-8")
        )
        self.assertAlmostEqual(float(rt_cfg["deck_rest_top_z"]), 0.150, places=6)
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
                    if stem == "lifter_amr":
                        self.assertAlmostEqual(float(cfg["range_bias_rw_std"]), 0.000018, places=7)
                        self.assertAlmostEqual(float(cfg["range_bias_corr_time_s"]), 1200.0, places=3)
                    else:
                        self.assertAlmostEqual(float(cfg["range_bias_rw_std"]), 0.0005, places=6)

    @staticmethod
    def _binary_stl_xy_bbox(stl_path: Path) -> tuple[float, float, float, float]:
        data = stl_path.read_bytes()
        tri_count = struct.unpack_from("<I", data, 80)[0]
        xs: list[float] = []
        ys: list[float] = []
        off = 84
        for _ in range(tri_count):
            if off + 50 > len(data):
                break
            vals = struct.unpack_from("<12fH", data, off)
            off += 50
            xs.extend((vals[3], vals[6], vals[9]))
            ys.extend((vals[4], vals[7], vals[10]))
        return (min(xs), max(xs), min(ys), max(ys))

    @staticmethod
    def _find_box_collider_xy(xacro_path: Path, col_name: str) -> tuple[float, float, float, float]:
        root = ET.fromstring(xacro_path.read_text(encoding="utf-8"))
        for col in root.findall(".//collision"):
            if col.attrib.get("name") == col_name:
                origin = col.find("origin")
                box = col.find("geometry/box")
                assert origin is not None and box is not None
                cx, cy, _ = (float(v) for v in origin.attrib["xyz"].split())
                sx, sy, _ = (float(v) for v in box.attrib["size"].split())
                return (cx - 0.5 * sx, cx + 0.5 * sx, cy - 0.5 * sy, cy + 0.5 * sy)
        raise AssertionError(f"box collision '{col_name}' not found in {xacro_path}")

    def test_amr_body_colliders_enclose_model_stl_hulls(self) -> None:
        models_dir = SIM_ROOT / "models"
        for stem in ("compact_amr_wb461", "compact_amr_wb474", "arm_amr", "dual_lidar_amr"):
            with self.subTest(model=stem):
                stl_min_x, stl_max_x, stl_min_y, stl_max_y = self._binary_stl_xy_bbox(
                    models_dir / stem / "model.stl"
                )
                col_min_x, col_max_x, col_min_y, col_max_y = self._find_box_collider_xy(
                    models_dir / stem / f"{stem}.urdf.xacro", f"{stem}_body_col"
                )
                self.assertLessEqual(col_min_x, stl_min_x + 1e-4)
                self.assertGreaterEqual(col_max_x, stl_max_x - 1e-4)
                self.assertLessEqual(col_min_y, stl_min_y + 1e-4)
                self.assertGreaterEqual(col_max_y, stl_max_y - 1e-4)

    def test_front_bumpers_sit_outside_chassis_colliders(self) -> None:
        models_dir = SIM_ROOT / "models"
        cases = (
            ("lifter_amr", "lifter_body_col"),
            ("compact_amr_wb461", "compact_amr_wb461_body_col"),
            ("compact_amr_wb474", "compact_amr_wb474_body_col"),
            ("arm_amr", "arm_amr_body_col"),
            ("dual_lidar_amr", "dual_lidar_amr_body_col"),
            ("tb3_burger_omx", "tb3_base_col"),
            ("tb3_pi_omx", "tb3_base_chassis_col"),
            ("tb3_pi_so101", "tb3_base_chassis_col"),
        )
        for stem, body_col in cases:
            with self.subTest(model=stem):
                xacro_path = models_dir / stem / f"{stem}.urdf.xacro"
                _, body_max_x, _, _ = self._find_box_collider_xy(xacro_path, body_col)
                text = xacro_path.read_text(encoding="utf-8")
                m = re.search(
                    r'<xacro:bumper_contact\b[^>]*name="front_bumper"[^>]*xyz="([^"]+)"[^>]*size_x="([^"]+)"',
                    text,
                    re.S,
                )
                self.assertIsNotNone(m, f"front_bumper macro missing in {xacro_path}")
                bx = float(m.group(1).split()[0])
                bsx = float(m.group(2))
                bumper_min_x = bx - 0.5 * bsx
                self.assertGreaterEqual(
                    bumper_min_x,
                    body_max_x - 1e-6,
                    f"{stem}: front_bumper min_x={bumper_min_x:.4f} buried inside {body_col} max_x={body_max_x:.4f}",
                )

    def test_tb3_footprints_enclose_asymmetric_rear_chassis(self) -> None:
        models_dir = SIM_ROOT / "models"
        cfg_dir = SIM_ROOT / "adapters" / "agent_drive" / "config"
        expected = {
            "tb3_burger_omx": ("tb3_base_col", -0.101, 0.073),
            "tb3_pi_omx": ("tb3_base_chassis_col", -0.2045, 0.0765),
            "tb3_pi_so101": ("tb3_base_chassis_col", -0.2045, 0.0765),
        }
        for stem, (col_name, exp_min_x, exp_max_x) in expected.items():
            with self.subTest(model=stem):
                cfg = yaml.safe_load((cfg_dir / stem / "main.yaml").read_text(encoding="utf-8"))
                raw_fp = cfg["robot_footprint"]
                fp = raw_fp["vertices"] if isinstance(raw_fp, dict) else raw_fp
                fp_xs = [float(p[0]) for p in fp]
                fp_ys = [float(p[1]) for p in fp]
                col_min_x, col_max_x, col_min_y, col_max_y = self._find_box_collider_xy(
                    models_dir / stem / f"{stem}.urdf.xacro", col_name
                )
                self.assertAlmostEqual(min(fp_xs), exp_min_x, places=4)
                self.assertAlmostEqual(max(fp_xs), exp_max_x, places=4)
                self.assertLessEqual(min(fp_xs), col_min_x + 2e-3)
                self.assertGreaterEqual(max(fp_xs), col_max_x - 2e-3)
                self.assertLessEqual(min(fp_ys), col_min_y + 2e-3)
                self.assertGreaterEqual(max(fp_ys), col_max_y - 2e-3)


if __name__ == "__main__":
    unittest.main()
