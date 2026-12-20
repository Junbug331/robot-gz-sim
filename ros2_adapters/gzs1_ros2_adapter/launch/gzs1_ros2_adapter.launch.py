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


def _arm_profile_from_model(arm_cfg: dict, has_gripper: bool) -> dict:
    arm_model = str((arm_cfg or {}).get("model", "") or "").strip()
    if arm_model == "open_manipulator_x":
        return {
            "arm_joint_names": ["joint1", "joint2", "joint3", "joint4"],
            "arm_max_joint_vel_rad_s": 4.7997,
            "check_arm_clearance": False,
            "enable_gripper": has_gripper,
            "gripper_joint_names": ["gripper_left_joint", "gripper_right_joint"] if has_gripper else [],
            "gripper_joint_closed": -0.010,
            "gripper_joint_open": 0.019,
        }
    if arm_model == "so_arm101":
        return {
            "arm_joint_names": ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
            "arm_max_joint_vel_rad_s": 4.7124,
            "check_arm_clearance": False,
            "enable_gripper": has_gripper,
            "gripper_joint_names": ["gripper"] if has_gripper else [],
            "gripper_joint_closed": float((arm_cfg or {}).get("gripper_min_phys_rad", -0.174533)),
            "gripper_joint_open": float((arm_cfg or {}).get("gripper_max_phys_rad", 1.74533)),
        }
    return {
        "arm_joint_names": ["arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6"],
        "arm_max_joint_vel_rad_s": 1.5,
        "check_arm_clearance": True,
        "enable_gripper": has_gripper,
        "gripper_joint_names": [],
        "gripper_joint_closed": -0.010,
        "gripper_joint_open": 0.019,
    }


def _load_model_params(models_root: str, robot: str) -> dict:
    out = {
        "wheel_radius_m": 0.08,
        "wheel_separation_m": 0.50,
        "max_wheel_speed_rad_s": 25.0,
        "default_watchdog_ms": 400,
        "enable_lidar_1": False,
        "lidar0_upside_down": False,
        "lidar1_upside_down": False,
        "enable_arm": False,
        "enable_gripper": False,
        "enable_depth": False,
        "depth0_frame": "front_d455_depth_optical_frame",
        "depth1_frame": "back_d455_depth_optical_frame",
        "arm_joint_names": ["arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6"],
        "arm_max_joint_vel_rad_s": 1.5,
        "check_arm_clearance": True,
        "gripper_joint_names": [],
        "gripper_joint_closed": -0.010,
        "gripper_joint_open": 0.019,
        "lift_joint": "",
    }
    model_yaml = os.path.join(models_root, robot, "model.yaml")
    if os.path.isfile(model_yaml):
        with open(model_yaml, encoding="utf-8") as fh:
            data = yaml.safe_load(fh) or {}
        caps = data.get("capabilities", {}) or {}
        geom = data.get("geometry", {}) or {}
        limits = data.get("limits", {}) or {}
        sensors = data.get("sensors", {}) or {}
        out["wheel_radius_m"] = float(geom.get("wheel_radius_m", out["wheel_radius_m"]))
        out["wheel_separation_m"] = float(geom.get("wheel_base_m", out["wheel_separation_m"]))
        out["max_wheel_speed_rad_s"] = float(limits.get("max_wheel_speed_rad_s", out["max_wheel_speed_rad_s"]))
        out["enable_depth"] = ("front_depth" in sensors) or ("back_depth" in sensors)
        lidar_0 = sensors.get("lidar_0", {}) or {}
        lidar_1 = sensors.get("lidar_1", {}) or {}
        out["lidar0_upside_down"] = bool(lidar_0.get("upside_down", False))
        out["lidar1_upside_down"] = bool(lidar_1.get("upside_down", False))
        front_depth = sensors.get("front_depth", {}) or {}
        back_depth = sensors.get("back_depth", {}) or {}
        front_ns = str(front_depth.get("ros_ns", "front_d455") or "front_d455").strip()
        back_ns = str(back_depth.get("ros_ns", "back_d455") or "back_d455").strip()
        out["depth0_frame"] = f"{front_ns}_depth_optical_frame"
        out["depth1_frame"] = f"{back_ns}_depth_optical_frame"
        out["enable_arm"] = bool(caps.get("has_arm", out["enable_arm"]))
        has_gripper = bool(caps.get("has_gripper", False))
        out.update(_arm_profile_from_model(data.get("arm", {}) or {}, has_gripper))
        if bool(caps.get("can_lift_deck", False)):
            out["lift_joint"] = "lift_deck_joint"
    defaults_yaml = os.path.join(models_root, robot, "launch_defaults.yaml")
    if os.path.isfile(defaults_yaml):
        with open(defaults_yaml, encoding="utf-8") as fh:
            defaults = yaml.safe_load(fh) or {}
        out["default_watchdog_ms"] = int(defaults.get("watchdog_ms", out["default_watchdog_ms"]))
        out["enable_lidar_1"] = bool(defaults.get("enable_lidar_1", out["enable_lidar_1"]))
        out["enable_arm"] = bool(defaults.get("enable_arm", out["enable_arm"]))
        if "enable_gripper" in defaults:
            out["enable_gripper"] = bool(defaults["enable_gripper"])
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
    enable_gripper = _resolve_bool(LaunchConfiguration("enable_gripper").perform(context), meta["enable_gripper"])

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

    adapter_params = {
        "connect_host": connect_host,
        "enable_sim_clock": enable_sim_clock,
        "enable_lidar_1": enable_lidar_1,
        "lidar0_upside_down": meta["lidar0_upside_down"],
        "lidar1_upside_down": meta["lidar1_upside_down"],
        "enable_depth": enable_depth,
        "depth0_frame": meta["depth0_frame"],
        "depth1_frame": meta["depth1_frame"],
        "enable_arm": enable_arm,
        "arm_joint_names": meta["arm_joint_names"],
        "arm_max_joint_vel_rad_s": meta["arm_max_joint_vel_rad_s"],
        "check_arm_clearance": meta["check_arm_clearance"],
        "enable_gripper": enable_gripper,
        "gripper_joint_closed": meta["gripper_joint_closed"],
        "gripper_joint_open": meta["gripper_joint_open"],
        "lift_joint": meta["lift_joint"],
        "publish_tf": publish_odom_tf,
        "wheel_radius_m": meta["wheel_radius_m"],
        "wheel_separation_m": meta["wheel_separation_m"],
        "max_wheel_speed_rad_s": meta["max_wheel_speed_rad_s"],
        "default_watchdog_ms": meta["default_watchdog_ms"],
    }
    if meta["gripper_joint_names"]:
        adapter_params["gripper_joint_names"] = meta["gripper_joint_names"]

    actions.append(
        Node(
            package="gzs1_ros2_adapter",
            executable="gzs1_ros2_adapter_node",
            parameters=[adapter_params],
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
            DeclareLaunchArgument("enable_gripper", default_value="auto"),
            OpaqueFunction(function=_build_nodes),
        ]
    )
