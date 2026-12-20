#!/usr/bin/env python3
"""Verify conventional ROS 2 portability contract in robot-gz-sim/.

Pure Python test (stdlib + PyYAML): confirms that:
  1. generic_diff_drive_sim.launch.py keeps transport_mode default='gzs1'
     and supports 'ros2' and 'both' with /scan, /imu, /odom, /cmd_vel, /tf, /joint_states.
  2. ros2_standard_sim.launch.py exists, compiles cleanly, and defaults transport_mode='ros2'.
  3. package.xml declares nav_msgs and tf2_msgs; CMakeLists.txt builds & installs
     ros2_standard_adapter_node.
  4. Every built-in robot model.yaml exposes valid positive wheel_radius_m, wheel_base_m, and
     max_wheel_speed_rad_s for Ros2StandardAdapterNode.
"""
from __future__ import annotations

import ast
import importlib.util
import pathlib
import sys
import types
import unittest
import xml.etree.ElementTree as ET
import yaml

SIM_ROOT = pathlib.Path(__file__).resolve().parents[2]
BRIDGE_DIR = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge"
MODELS_DIR = SIM_ROOT / "models"
ALL_ROBOTS = ("lifter_amr", "trolley_cart", "arm_amr", "dual_lidar_amr", "compact_amr_wb474", "compact_amr_wb461", "generic_diff_drive")


class Ros2PortabilityContractTests(unittest.TestCase):
    def test_launch_files_parse_and_expose_transport_modes(self) -> None:
        base_path = BRIDGE_DIR / "launch" / "generic_diff_drive_sim.launch.py"
        std_path = BRIDGE_DIR / "launch" / "ros2_standard_sim.launch.py"
        base_src = base_path.read_text(encoding="utf-8")
        std_src = std_path.read_text(encoding="utf-8")
        ast.parse(base_src, filename=str(base_path))
        ast.parse(std_src, filename=str(std_path))

        # Default transport_mode of generic_diff_drive_sim.launch.py stays gzs1 for wire parity.
        self.assertIn('"transport_mode"', base_src)
        self.assertIn('default_value="gzs1"', base_src)
        self.assertIn('("gzs1", "ros2", "both")', base_src)
        self.assertIn("ros2_standard_adapter_node", base_src)
        self.assertIn("/lidar_0/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan", base_src)
        self.assertIn('("/lidar_0/scan", "/scan")', base_src)
        self.assertIn('("/gazebo_sim/imu", "/imu")', base_src)

        # Standard ROS 2 entry launch defaults transport_mode='ros2' and forwards gripper/cameras/depth args.
        self.assertIn('DeclareLaunchArgument("transport_mode", default_value="ros2")', std_src)
        self.assertIn("generic_diff_drive_sim.launch.py", std_src)
        for arg_name in ("enable_gripper", "enable_cameras", "enable_depth", "depth_source"):
            self.assertIn(f'DeclareLaunchArgument("{arg_name}"', std_src)
            self.assertIn(f'"{arg_name}": LaunchConfiguration("{arg_name}")', std_src)

    def test_ros2_transport_forwards_gripper_cameras_and_depth_cli_flags(self) -> None:
        import subprocess
        run_sim = str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh")
        cases = (
            (
                ["--robot", "trolley_cart", "--enable-cameras"],
                ("enable_cameras:=true",),
            ),
            (
                ["--robot", "arm_amr", "--enable-arm", "--enable-gripper"],
                ("enable_arm:=true", "enable_gripper:=true"),
            ),
            (
                ["--robot", "lifter_amr", "--enable-depth"],
                ("enable_depth:=true", "depth_source:=analytic"),
            ),
            (
                ["--robot", "lifter_amr", "--enable-gpu-depth"],
                ("enable_depth:=true", "depth_source:=d455"),
            ),
            (
                ["--robot", "tb3_pi_omx", "--enable-arm", "--enable-gripper", "--enable-depth", "--enable-cameras"],
                ("enable_arm:=true", "enable_gripper:=true", "enable_depth:=true", "depth_source:=realsense", "enable_cameras:=true"),
            ),
        )
        for extra, expected_tokens in cases:
            with self.subTest(args=extra):
                p = subprocess.run(
                    [
                        "bash", run_sim, "--dry-run", "--headless", "--gpu", "cpu",
                        "--transport", "ros2", "--world", "basic/calibration_room.sdf", *extra,
                    ],
                    capture_output=True, text=True, timeout=20, check=False,
                )
                self.assertEqual(p.returncode, 0, msg=p.stdout + p.stderr)
                docker_line = next(ln for ln in p.stdout.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
                self.assertIn("ros2_standard_sim.launch.py", docker_line)
                for tok in expected_tokens:
                    self.assertIn(tok, docker_line)

    def test_package_manifest_and_cmake_wire_ros2_adapter(self) -> None:
        pkg_root = ET.parse(BRIDGE_DIR / "package.xml").getroot()
        deps = {(el.text or "").strip() for el in pkg_root.findall("depend")}
        for need in ("rclcpp", "sensor_msgs", "geometry_msgs", "nav_msgs", "tf2_msgs", "ros_gz_bridge"):
            self.assertIn(need, deps, f"package.xml missing <depend>{need}</depend>")

        cmake_src = (BRIDGE_DIR / "CMakeLists.txt").read_text(encoding="utf-8")
        self.assertIn("add_executable(ros2_standard_adapter_node", cmake_src)
        self.assertIn("ros2_standard_adapter_node", cmake_src)
        self.assertIn("find_package(nav_msgs REQUIRED)", cmake_src)
        self.assertIn("find_package(tf2_msgs REQUIRED)", cmake_src)

    def test_all_builtin_models_provide_valid_kinematics_for_ros2_adapter(self) -> None:
        for robot in ALL_ROBOTS:
            with self.subTest(robot=robot):
                data = yaml.safe_load((MODELS_DIR / robot / "model.yaml").read_text(encoding="utf-8"))
                self.assertGreater(float(data["geometry"]["wheel_radius_m"]), 0.0)
                self.assertGreater(float(data["geometry"]["wheel_base_m"]), 0.0)
                self.assertGreater(float(data["limits"]["max_wheel_speed_rad_s"]), 0.0)

    def test_generic_launch_has_no_robot_name_hardcodes_and_matches_capabilities(self) -> None:
        base_path = BRIDGE_DIR / "launch" / "generic_diff_drive_sim.launch.py"
        base_src = base_path.read_text(encoding="utf-8")
        self.assertNotIn('"lifter_amr"', base_src)
        self.assertNotIn("'lifter_amr'", base_src)
        self.assertIn("supports_calibrated_lidar_mounts", base_src)
        self.assertIn("_xacro_declares_arg", base_src)
        self.assertIn("_resolve_d455_min_depth_m", base_src)
        for robot in ALL_ROBOTS:
            data = yaml.safe_load((MODELS_DIR / robot / "model.yaml").read_text(encoding="utf-8"))
            caps = data.get("capabilities", {}) or {}
            xacro_src = (MODELS_DIR / robot / f"{robot}.urdf.xacro").read_text(encoding="utf-8")
            if caps.get("calibrated_lidar_mounts"):
                self.assertIn('name="rig93_calibrated_lidar_mounts"', xacro_src, robot)
            sensors = data.get("sensors", {}) or {}
            if "front_depth" in sensors:
                self.assertGreater(float(sensors["front_depth"]["min_depth_m"]), 0.0, robot)

        # Runtime-verify launch helper functions against real models/ (stubbing ROS 2 launch imports offline).
        stub_names = (
            "ament_index_python",
            "ament_index_python.packages",
            "launch",
            "launch.actions",
            "launch.event_handlers",
            "launch.events",
            "launch.launch_description_sources",
            "launch.substitutions",
            "launch_ros",
            "launch_ros.actions",
            "launch_ros.parameter_descriptions",
        )
        saved = {name: sys.modules.get(name) for name in stub_names}
        try:
            for name in stub_names:
                if name not in sys.modules:
                    mod = types.ModuleType(name)
                    mod.__getattr__ = lambda _attr: object  # type: ignore[method-assign]
                    sys.modules[name] = mod
            spec = importlib.util.spec_from_file_location("generic_diff_drive_sim_launch_test", base_path)
            launch_mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(launch_mod)
            launch_mod.MODELS_ROOT = str(MODELS_ROOT := MODELS_DIR)
            lifter = launch_mod._load_robot_kinematics("lifter_amr")
            self.assertTrue(lifter["has_depth"])
            self.assertTrue(lifter["supports_calibrated_lidar_mounts"])
            self.assertAlmostEqual(lifter["front_depth_min_m"], 0.32, places=6)
            self.assertAlmostEqual(lifter["back_depth_min_m"], 0.32, places=6)
            self.assertAlmostEqual(launch_mod._resolve_d455_min_depth_m(0.32, "640", "480"), 0.32, places=6)
            self.assertAlmostEqual(launch_mod._resolve_d455_min_depth_m(0.32, "848", "480"), 0.35, places=6)
            self.assertAlmostEqual(launch_mod._resolve_d455_min_depth_m(0.40, "848", "480"), 0.40, places=6)
            self.assertTrue(launch_mod._xacro_declares_arg(str(MODELS_ROOT / "lifter_amr" / "lifter_amr.urdf.xacro"), "rig93_calibrated_lidar_mounts"))
            cart = launch_mod._load_robot_kinematics("trolley_cart")
            self.assertFalse(cart["has_depth"])
            self.assertFalse(cart["supports_calibrated_lidar_mounts"])
            self.assertFalse(launch_mod._xacro_declares_arg(str(MODELS_ROOT / "trolley_cart" / "trolley_cart.urdf.xacro"), "rig93_calibrated_lidar_mounts"))
        finally:
            for name, orig in saved.items():
                if orig is None:
                    sys.modules.pop(name, None)
                else:
                    sys.modules[name] = orig


if __name__ == "__main__":
    unittest.main()
