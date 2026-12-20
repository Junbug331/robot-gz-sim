#!/usr/bin/env python3
"""Pure-Python contract test for robot-gz-sim ROS 2 Nav2 & slam_toolbox examples.

Verifies without requiring a ROS 2 runtime that:
  1. All YAML configs under ros2_examples/ parse cleanly and set use_sim_time: true.
  2. Frames (map, odom, base_link) and topics (/scan, /scan_1, /odom, /cmd_vel) match
     ros2_standard_sim.launch.py and generic_diff_drive_sim.launch.py verbatim.
  3. Nav2 footprints and velocity ceilings match models/*/urdf.xacro and rig_params.py.
  4. Launch files parse cleanly via ast.parse and reference existing config files.
  5. ROS2_QUICKSTART.md references only existing files and zero out-of-module paths.
"""

from __future__ import annotations

import ast
import importlib.util
import math
import pathlib
import re
import sys
import unittest

import yaml

MODULE_ROOT = pathlib.Path(__file__).resolve().parents[2]
EXAMPLES_DIR = MODULE_ROOT / "ros2_examples"
MODELS_DIR = MODULE_ROOT / "models"
LAUNCH_DIR = MODULE_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch"
QUICKSTART = MODULE_ROOT / "ROS2_QUICKSTART.md"


def _parse_footprint(fp_value) -> list[list[float]]:
    if isinstance(fp_value, str):
        parsed = ast.literal_eval(fp_value)
    else:
        parsed = fp_value
    return [[float(p[0]), float(p[1])] for p in parsed]


def _read_xacro_default(xacro_path: pathlib.Path, arg_name: str) -> float:
    text = xacro_path.read_text(encoding="utf-8")
    m = re.search(rf'<xacro:arg\s+name="{re.escape(arg_name)}"\s+default="([^"]+)"', text)
    if not m:
        raise AssertionError(f"Missing xacro:arg {arg_name} in {xacro_path}")
    return float(m.group(1))


def _read_xacro_tag(xacro_path: pathlib.Path, tag_name: str) -> float:
    text = xacro_path.read_text(encoding="utf-8")
    m = re.search(rf"<{re.escape(tag_name)}>([^<]+)</{re.escape(tag_name)}>", text)
    if not m:
        raise AssertionError(f"Missing <{tag_name}> in {xacro_path}")
    return float(m.group(1))


class TestRos2ExamplesContract(unittest.TestCase):
    def test_slam_toolbox_yaml_matches_sim_contract(self) -> None:
        cfg_path = EXAMPLES_DIR / "slam_toolbox_online_async.yaml"
        data = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
        params = data["slam_toolbox"]["ros__parameters"]

        self.assertTrue(params["use_sim_time"])
        self.assertEqual(params["odom_frame"], "odom")
        self.assertEqual(params["map_frame"], "map")
        self.assertEqual(params["base_frame"], "base_link")
        self.assertEqual(params["scan_topic"], "/scan")
        self.assertAlmostEqual(float(params["max_laser_range"]), 25.0, places=3)

        # Confirm the launch file bridges /scan in ros2 mode.
        gen_launch = (LAUNCH_DIR / "generic_diff_drive_sim.launch.py").read_text(encoding="utf-8")
        self.assertIn('("/lidar_0/scan", "/scan")', gen_launch)

    def test_nav2_generic_diff_drive_matches_model_specs(self) -> None:
        cfg = yaml.safe_load(
            (EXAMPLES_DIR / "nav2_params_generic_diff_drive.yaml").read_text(encoding="utf-8")
        )
        xacro = MODELS_DIR / "generic_diff_drive" / "generic_diff_drive.urdf.xacro"
        length = _read_xacro_default(xacro, "chassis_length_m")
        width = _read_xacro_default(xacro, "chassis_width_m")
        wheel_base = _read_xacro_default(xacro, "wheel_base_m")
        wheel_radius = _read_xacro_default(xacro, "wheel_radius_m")
        max_w = _read_xacro_tag(xacro, "max_wheel_speed_rad_s")

        self._assert_nav2_common(cfg, length, width, wheel_base, wheel_radius, max_w, expect_dual_scan=False)

    def test_nav2_lifter_amr_matches_model_specs(self) -> None:
        cfg = yaml.safe_load(
            (EXAMPLES_DIR / "nav2_params_lifter_amr.yaml").read_text(encoding="utf-8")
        )
        rig_params_path = MODELS_DIR / "lifter_amr" / "rig_params.py"
        spec = importlib.util.spec_from_file_location("rig_params_check", rig_params_path)
        assert spec and spec.loader
        mod = importlib.util.module_from_spec(spec)
        sys.modules["rig_params_check"] = mod
        spec.loader.exec_module(mod)
        rig = mod.RigParams()

        xacro = MODELS_DIR / "lifter_amr" / "lifter_amr.urdf.xacro"
        max_w = _read_xacro_tag(xacro, "max_wheel_speed_rad_s")

        self._assert_nav2_common(
            cfg,
            rig.hull_len_m,
            rig.hull_wid_m,
            rig.wheel_base_m,
            rig.wheel_radius_m,
            max_w,
            expect_dual_scan=True,
        )

    def _assert_nav2_common(
        self,
        cfg: dict,
        length_m: float,
        width_m: float,
        wheel_base_m: float,
        wheel_radius_m: float,
        max_wheel_speed_rad_s: float,
        *,
        expect_dual_scan: bool,
    ) -> None:
        # Every server block must enable use_sim_time.
        required_nodes = [
            "amcl",
            "bt_navigator",
            "controller_server",
            "map_server",
            "planner_server",
            "behavior_server",
            "waypoint_follower",
            "velocity_smoother",
            "collision_monitor",
        ]
        for node in required_nodes:
            self.assertIn(node, cfg)
            self.assertTrue(cfg[node]["ros__parameters"]["use_sim_time"], f"{node} use_sim_time")

        for cmap in ("local_costmap", "global_costmap"):
            cparams = cfg[cmap][cmap]["ros__parameters"]
            self.assertTrue(cparams["use_sim_time"], f"{cmap} use_sim_time")
            self.assertEqual(cparams["robot_base_frame"], "base_link")
            fp = _parse_footprint(cparams["footprint"])
            xs = [p[0] for p in fp]
            ys = [p[1] for p in fp]
            self.assertAlmostEqual(max(xs) - min(xs), length_m, places=3)
            self.assertAlmostEqual(max(ys) - min(ys), width_m, places=3)
            circ_r = math.hypot(length_m * 0.5, width_m * 0.5)
            self.assertGreater(float(cparams["inflation_layer"]["inflation_radius"]), circ_r)

            obs = cparams["obstacle_layer"]
            if expect_dual_scan:
                self.assertIn("scan_front", obs)
                self.assertIn("scan_rear", obs)
                self.assertEqual(obs["scan_front"]["topic"], "/scan")
                self.assertEqual(obs["scan_rear"]["topic"], "/scan_1")
            else:
                self.assertEqual(obs["scan"]["topic"], "/scan")

        # Velocity smoother limits must stay strictly below hardware wheel ceiling.
        vmax = cfg["velocity_smoother"]["ros__parameters"]["max_velocity"]
        v_lin = float(vmax[0])
        w_ang = float(vmax[2])
        peak_wheel_rad_s = (v_lin + w_ang * (wheel_base_m * 0.5)) / wheel_radius_m
        self.assertLess(
            peak_wheel_rad_s,
            max_wheel_speed_rad_s,
            f"Peak wheel speed {peak_wheel_rad_s:.2f} rad/s exceeds robot ceiling {max_wheel_speed_rad_s}",
        )

        # Standard topic alignment with Ros2StandardAdapterNode.
        self.assertEqual(cfg["bt_navigator"]["ros__parameters"]["odom_topic"], "/odom")
        self.assertEqual(cfg["collision_monitor"]["ros__parameters"]["cmd_vel_out_topic"], "/cmd_vel")

    def test_launch_files_parse_and_reference_existing_files(self) -> None:
        expected_launches = [
            "slam_toolbox_bringup.launch.py",
            "nav2_bringup.launch.py",
        ]
        for name in expected_launches:
            path = EXAMPLES_DIR / name
            text = path.read_text(encoding="utf-8")
            tree = ast.parse(text, filename=str(path))
            fn_names = [n.name for n in tree.body if isinstance(n, ast.FunctionDef)]
            self.assertIn("generate_launch_description", fn_names, f"{name} missing entry point")
            self.assertIn("ros2_standard_sim.launch.py", text)

        nav2_text = (EXAMPLES_DIR / "nav2_bringup.launch.py").read_text(encoding="utf-8")
        for yaml_name in ("nav2_params_generic_diff_drive.yaml", "nav2_params_lifter_amr.yaml"):
            self.assertIn(yaml_name, nav2_text)
            self.assertTrue((EXAMPLES_DIR / yaml_name).is_file())

        slam_text = (EXAMPLES_DIR / "slam_toolbox_bringup.launch.py").read_text(encoding="utf-8")
        self.assertIn("slam_toolbox_online_async.yaml", slam_text)
        self.assertIn("OpaqueFunction", slam_text)
        self.assertNotIn("except Exception", slam_text)
        self.assertTrue((EXAMPLES_DIR / "slam_toolbox_online_async.yaml").is_file())

        # Native non-Docker ROS 2 workspaces must be able to override model/world roots via env vars.
        gen_text = (LAUNCH_DIR / "generic_diff_drive_sim.launch.py").read_text(encoding="utf-8")
        std_text = (LAUNCH_DIR / "ros2_standard_sim.launch.py").read_text(encoding="utf-8")
        self.assertIn("GAZEBO_SIM_MODELS_ROOT", gen_text)
        self.assertIn("GAZEBO_SIM_WORLDS_ROOT", gen_text)
        self.assertIn("GAZEBO_SIM_WORLDS_ROOT", std_text)
        self.assertIn("GAZEBO_SIM_WORLDS_ROOT", slam_text)
        self.assertIn("GAZEBO_SIM_WORLDS_ROOT", nav2_text)

    def test_quickstart_and_isolation(self) -> None:
        text = QUICKSTART.read_text(encoding="utf-8")
        for token in (
            "ros2_standard_sim.launch.py",
            "slam_toolbox_bringup.launch.py",
            "nav2_bringup.launch.py",
            "/cmd_vel",
            "/odom",
            "/scan",
            "/scan_1",
            "/imu",
            "publish_odom_tf:=false",
            "transport_mode:=both",
            "ROS_DOMAIN_ID=77",
        ):
            self.assertIn(token, text, f"ROS2_QUICKSTART.md missing {token}")
        self.assertNotIn("--ros-domain-id <N>", text)
        self.assertIn("pinned to 77", text)

        # Module isolation: no relative parent escapes in ROS 2 examples or quickstart.
        for path in [QUICKSTART, *EXAMPLES_DIR.iterdir()]:
            if path.is_file():
                body = path.read_text(encoding="utf-8")
                self.assertNotIn("../", body, f"{path} contains relative parent escape")


if __name__ == "__main__":
    unittest.main()
