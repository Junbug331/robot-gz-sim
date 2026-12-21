#!/usr/bin/env python3
"""Tests for vendor-neutral RGB-D launch arguments and depth_source aliases with legacy backward compatibility."""
from __future__ import annotations

import os
import subprocess
import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
MODELS_DIR = REPO_ROOT / "models"
LAUNCH_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch"
RUN_SCRIPT = REPO_ROOT / "scripts" / "run_gazebo_sim.sh"
if str(LAUNCH_DIR) not in sys.path:
    sys.path.insert(0, str(LAUNCH_DIR))

from launch_lib import model_loader, sensor_nodes, transport_nodes


class _FakeContext:
    def __init__(self, values: dict[str, str]):
        self.launch_configurations = dict(values)


class _FakeLaunchConfiguration:
    def __init__(self, name: str):
        self.name = name

    def perform(self, context: _FakeContext) -> str:
        return context.launch_configurations[self.name]


class _FakeDeclareLaunchArgument:
    def __init__(self, name: str, default_value: str = "", **kwargs):
        self.name = name
        self.default_value = str(default_value)


def _minimal_ctx(**overrides: str) -> _FakeContext:
    declared = transport_nodes.declare_extra_launch_arguments("/tmp", DeclareLaunchArgument=_FakeDeclareLaunchArgument)
    base = {arg.name: arg.default_value for arg in declared}
    base.update({"enable_depth": "true", "wrist_camera_model": "orbbec_gemini_336"})
    base.update(overrides)
    return _FakeContext(base)


class TestRgbdNeutralAliases(unittest.TestCase):
    def test_neutral_rgbd_launch_args_resolve_and_override_legacy(self) -> None:
        kin = model_loader.load_robot_kinematics("tb3_pi_omx", str(MODELS_DIR))
        defaults = model_loader.load_robot_defaults("tb3_pi_omx", str(MODELS_DIR))
        ctx = _minimal_ctx(
            depth_source="rgbd",
            enable_front_rgbd_color="true",
            enable_front_rgbd_imu="true",
            rgbd_depth_width="1280",
            rgbd_depth_height="800",
            rgbd_depth_fps="30",
            rgbd_color_width="1920",
            rgbd_color_height="1080",
            rgbd_color_fps="30",
            rgbd_subpixel_rms_px="0.05",
            rgbd_edge_dropout_prob="0.12",
        )
        opts = sensor_nodes.resolve_sensor_options(
            ctx,
            "tb3_pi_omx",
            defaults,
            kin,
            {"spawn_x": 0.0, "spawn_y": 0.0, "spawn_z": 0.0, "spawn_yaw": 0.0, "initial_lift_height_m": 0.0},
            True,
            LaunchConfiguration=_FakeLaunchConfiguration,
        )
        self.assertEqual(opts["depth_source"], "rgbd")
        self.assertTrue(opts["is_rendered_depth"])
        self.assertTrue(opts["f_color"])
        self.assertTrue(opts["f_depth"])
        self.assertTrue(opts["f_imu"])
        self.assertEqual(opts["d455_depth_w_int"], 1280)
        self.assertEqual(opts["d455_depth_h_int"], 800)
        self.assertEqual(opts["d455_color_w"], "1920")
        self.assertEqual(opts["d455_color_h"], "1080")
        self.assertAlmostEqual(opts["d455_subpixel_rms_px"], 0.05)
        self.assertAlmostEqual(opts["d455_edge_dropout_prob"], 0.12)

    def test_stereo_depth_source_and_cli_dry_run_accept_neutral_names(self) -> None:
        env = dict(os.environ)
        env["GAZEBO_SIM_IMAGE"] = "gazebo_sim:local"
        r = subprocess.run(
            [
                str(RUN_SCRIPT),
                "--headless",
                "--gpu",
                "cpu",
                "--robot",
                "lifter_amr",
                "--world",
                "worlds/basic/calibration_room.sdf",
                "--enable-depth",
                "--dry-run",
                "--",
                "depth_source:=rgbd",
                "enable_front_rgbd_imu:=true",
            ],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("depth_mode=gpu", r.stdout)

        r_bad = subprocess.run(
            [
                str(RUN_SCRIPT),
                "--headless",
                "--gpu",
                "cpu",
                "--robot",
                "lifter_amr",
                "--world",
                "worlds/basic/calibration_room.sdf",
                "--enable-depth",
                "--depth-mode",
                "cpu",
                "--dry-run",
                "--",
                "depth_source:=rgbd",
            ],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(r_bad.returncode, 2)
        self.assertIn("conflicts with --depth-mode cpu", r_bad.stderr)

    def test_depth_relay_cpp_and_cmake_support_neutral_names(self) -> None:
        cpp = (REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "src" / "DepthRelay.cpp").read_text(encoding="utf-8")
        self.assertIn('source == "rgbd"', cpp)
        self.assertIn('source == "stereo_depth"', cpp)
        cmake = (REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "CMakeLists.txt").read_text(encoding="utf-8")
        self.assertIn("stereo_depth_processor_node", cmake)


if __name__ == "__main__":
    unittest.main()
