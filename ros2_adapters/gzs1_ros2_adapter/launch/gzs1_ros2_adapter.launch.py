"""Launch file for the Gazebo-free gzs1_ros2_adapter (ROS 2 Humble 22.04 / Jazzy 24.04 / Lyrical 26.04).

Connects over loopback ZeroMQ (GZS1 wire protocol, ports 26549..26583) to a running
Gazebo Jetty simulator container without any cross-distro DDS or Gazebo dependencies.
Optionally starts robot_state_publisher from the robot's URDF/xacro for /tf_static.
"""

import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _load_model_params(models_root: str, robot: str) -> dict:
    out = {
        "wheel_radius_m": 0.08,
        "wheel_separation_m": 0.50,
        "max_wheel_speed_rad_s": 25.0,
        "default_watchdog_ms": 400,
        "enable_lidar_1": False,
        "enable_arm": False,
        "enable_depth": False,
    }
    model_yaml = os.path.join(models_root, robot, "model.yaml")
    if os.path.isfile(model_yaml):
        with open(model_yaml, encoding="utf-8") as fh:
            data = yaml.safe_load(fh) or {}
        geom = data.get("geometry", {}) or {}
        limits = data.get("limits", {}) or {}
        sensors = data.get("sensors", {}) or {}
        out["wheel_radius_m"] = float(geom.get("wheel_radius_m", out["wheel_radius_m"]))
        out["wheel_separation_m"] = float(geom.get("wheel_base_m", out["wheel_separation_m"]))
        out["max_wheel_speed_rad_s"] = float(limits.get("max_wheel_speed_rad_s", out["max_wheel_speed_rad_s"]))
        out["enable_depth"] = ("front_depth" in sensors) or ("back_depth" in sensors)
    defaults_yaml = os.path.join(models_root, robot, "launch_defaults.yaml")
    if os.path.isfile(defaults_yaml):
        with open(defaults_yaml, encoding="utf-8") as fh:
            defaults = yaml.safe_load(fh) or {}
        out["default_watchdog_ms"] = int(defaults.get("watchdog_ms", out["default_watchdog_ms"]))
        out["enable_lidar_1"] = bool(defaults.get("enable_lidar_1", out["enable_lidar_1"]))
        out["enable_arm"] = bool(defaults.get("enable_arm", out["enable_arm"]))
    return out


def _resolve_bool(val: str, fallback: bool) -> bool:
    s = val.strip().lower()
    if not s or s == "auto":
        return fallback
    return s == "true"


def _build_nodes(context, *args, **kwargs):
    robot = LaunchConfiguration("robot").perform(context).strip() or "generic_diff_drive"
    models_root = LaunchConfiguration("models_root").perform(context).strip()
    connect_host = LaunchConfiguration("connect_host").perform(context).strip() or "127.0.0.1"
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).strip().lower() != "false"
    publish_odom_tf = LaunchConfiguration("publish_odom_tf").perform(context).strip().lower() != "false"
    enable_sim_clock = LaunchConfiguration("enable_sim_clock").perform(context).strip().lower() != "false"

    meta = _load_model_params(models_root, robot) if models_root else _load_model_params("", robot)
    enable_lidar_1 = _resolve_bool(LaunchConfiguration("enable_lidar_1").perform(context), meta["enable_lidar_1"])
    enable_depth = _resolve_bool(LaunchConfiguration("enable_depth").perform(context), meta["enable_depth"])
    enable_arm = _resolve_bool(LaunchConfiguration("enable_arm").perform(context), meta["enable_arm"])

    actions = []
    xacro_path = os.path.join(models_root, robot, f"{robot}.urdf.xacro") if models_root else ""
    if xacro_path and os.path.isfile(xacro_path):
        robot_description = ParameterValue(
            Command(["xacro", " ", xacro_path]),
            value_type=str,
        )
        actions.append(
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description, "use_sim_time": use_sim_time}],
                output="screen",
            )
        )

    actions.append(
        Node(
            package="gzs1_ros2_adapter",
            executable="gzs1_ros2_adapter_node",
            parameters=[
                {
                    "connect_host": connect_host,
                    "enable_sim_clock": enable_sim_clock,
                    "enable_lidar_1": enable_lidar_1,
                    "enable_depth": enable_depth,
                    "enable_arm": enable_arm,
                    "publish_tf": publish_odom_tf,
                    "wheel_radius_m": meta["wheel_radius_m"],
                    "wheel_separation_m": meta["wheel_separation_m"],
                    "max_wheel_speed_rad_s": meta["max_wheel_speed_rad_s"],
                    "default_watchdog_ms": meta["default_watchdog_ms"],
                }
            ],
            output="screen",
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot", default_value="generic_diff_drive"),
            DeclareLaunchArgument("models_root", default_value=""),
            DeclareLaunchArgument("connect_host", default_value="127.0.0.1"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("publish_odom_tf", default_value="true"),
            DeclareLaunchArgument("enable_sim_clock", default_value="true"),
            DeclareLaunchArgument("enable_lidar_1", default_value="auto"),
            DeclareLaunchArgument("enable_depth", default_value="false"),
            DeclareLaunchArgument("enable_arm", default_value="auto"),
            OpaqueFunction(function=_build_nodes),
        ]
    )
