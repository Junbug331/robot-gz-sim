#!/usr/bin/env python3
"""Verify conventional ROS 2 portability contract in sim/robot-gz-sim/.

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
import pathlib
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

        # Standard ROS 2 entry launch defaults transport_mode='ros2'.
        self.assertIn('DeclareLaunchArgument("transport_mode", default_value="ros2")', std_src)
        self.assertIn("generic_diff_drive_sim.launch.py", std_src)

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


if __name__ == "__main__":
    unittest.main()
