#!/usr/bin/env python3
"""Regression tests proving launch/CLI plumbing uses model.yaml capabilities, not hardcoded robot names."""
from __future__ import annotations

import re
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
LAUNCH_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch"
MODELS_DIR = REPO_ROOT / "models"

if str(LAUNCH_DIR) not in sys.path:
    sys.path.insert(0, str(LAUNCH_DIR))

from launch_lib.model_loader import load_robot_kinematics
from launch_lib.sensor_nodes import build_imu_node

ROBOT_NAME_RE = re.compile(
    r"""["'](lifter_amr|trolley_cart|tb3_pi_omx|tb3_pi_so101|tb3_burger_omx|generic_diff_drive|arm_amr|dual_lidar_amr|compact_amr_wb461|compact_amr_wb474)["']"""
)


class _DummyNode:
    def __init__(self, **kwargs):
        self.kwargs = kwargs


class TestModelCapabilitiesNoHardcoding(unittest.TestCase):
    def test_no_hardcoded_robot_names_in_core_launch_and_docker_plumbing(self) -> None:
        targets = [
            REPO_ROOT / "scripts" / "lib" / "docker_run.sh",
            LAUNCH_DIR / "launch_lib" / "model_loader.py",
            LAUNCH_DIR / "launch_lib" / "sensor_nodes.py",
        ]
        for path in targets:
            text = path.read_text(encoding="utf-8")
            # Ignore comments and docstrings; inspect executable statements.
            code_lines = [
                ln for ln in text.splitlines()
                if not ln.lstrip().startswith("#")
            ]
            hits = ROBOT_NAME_RE.findall("\n".join(code_lines))
            self.assertEqual(
                hits,
                [],
                f"{path.relative_to(REPO_ROOT)} still hardcodes robot model name(s): {hits}",
            )

    def test_shipped_models_preserve_expected_capabilities_and_lidar_specs(self) -> None:
        expected = {
            "lifter_amr": (True, False, 811, 1, 0.05, "/model/lifter_amr/lift_joint_state"),
            "trolley_cart": (False, False, 2160, -1, 0.03, ""),
            "generic_diff_drive": (False, False, 720, 1, 0.05, ""),
            "tb3_pi_omx": (False, True, 360, 1, 0.16, ""),
            "tb3_pi_so101": (False, True, 360, 1, 0.16, ""),
            "tb3_pi_tim571_so101": (False, True, 811, 1, 0.05, ""),
            "tb3_burger_omx": (False, True, 360, 1, 0.16, ""),
        }
        for robot, (can_lift, gpu_only, beams, sweep_dir, min_r, lift_topic) in expected.items():
            kin = load_robot_kinematics(robot, str(MODELS_DIR))
            self.assertEqual(kin["can_lift_deck"], can_lift, robot)
            self.assertEqual(kin["gpu_only_depth"], gpu_only, robot)
            self.assertEqual(kin["lidar_0"]["beams"], beams, robot)
            self.assertEqual(kin["lidar_0"]["sweep_direction"], sweep_dir, robot)
            self.assertAlmostEqual(kin["lidar_0"]["min_range_m"], min_r, places=6, msg=robot)
            self.assertEqual(kin["gz_lift_state_topic"], lift_topic, robot)

    def test_custom_lift_and_gpu_depth_robot_works_without_code_changes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            model_dir = root / "custom_pallet_mover"
            model_dir.mkdir(parents=True)
            (model_dir / "model.yaml").write_text(
                "\n".join(
                    [
                        "model_schema_version: 1",
                        "model: custom_pallet_mover",
                        "kind: amr",
                        "capabilities:",
                        "  can_lift_deck: true",
                        "  gpu_only_depth: true",
                        "geometry:",
                        "  wheel_base_m: 0.62",
                        "  wheel_radius_m: 0.10",
                        "limits:",
                        "  max_wheel_speed_rad_s: 20.0",
                        "sensors:",
                        "  lidar_0:",
                        "    fov_deg: 360.0",
                        "    beams: 1080",
                        "    sweep_direction: -1",
                        "    min_range_m: 0.04",
                        "  front_depth:",
                        "    model: orbbec_gemini_336",
                        "    ros_ns: front_rgbd",
                        "    topic: /depth_0/image",
                    ]
                )
                + "\n",
                encoding="utf-8",
            )
            kin = load_robot_kinematics("custom_pallet_mover", str(root))
            self.assertTrue(kin["can_lift_deck"])
            self.assertTrue(kin["gpu_only_depth"])
            self.assertEqual(kin["gz_lift_state_topic"], "/model/custom_pallet_mover/lift_joint_state")
            self.assertEqual(kin["lidar_0"]["beams"], 1080)
            self.assertEqual(kin["lidar_0"]["sweep_direction"], -1)
            self.assertAlmostEqual(kin["lidar_0"]["min_range_m"], 0.04, places=6)

            defaults = {
                "imu_accel_quant_mps2": 0.0,
                "imu_gyro_quant_rad_s": 0.0,
                "imu_accel_bias_rw_std": 0.0,
                "imu_gyro_bias_rw_std": 0.0,
                "imu_accel_bias_init_std_mps2": 0.0,
                "imu_gyro_bias_init_std_rad_s": 0.0,
                "imu_latency_jitter_s": 0.0,
                "imu_accel_noise_std_mps2": 0.0,
                "imu_gyro_noise_std_rad_s": 0.0,
                "imu_orient_rp_noise_std_rad": 0.0,
                "imu_orient_yaw_noise_std_rad": 0.0,
                "imu_orient_yaw_bias_drift": 0.0,
                "imu_accel_scale": 1.0,
                "imu_gyro_scale": 1.0,
                "imu_mount_rpy_rad": [0.0, 0.0, 0.0],
                "imu_reports_orientation": False,
            }
            node = build_imu_node(
                defaults=defaults,
                derived_seeds={"imu_model": 1, "imu_jitter": 2},
                imu_latency_s="0.01",
                imu_remappings=[],
                Node=_DummyNode,
                use_sim_time_stamp=False,
                robot="custom_pallet_mover",
                kinematics=kin,
            )
            self.assertEqual(
                node.kwargs["parameters"][0]["lift_state_gz_topic"],
                "/model/custom_pallet_mover/lift_joint_state",
            )


if __name__ == "__main__":
    unittest.main()
