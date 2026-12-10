"""Conventional ROS 2 Jazzy entry launch for sim/robot-gz-sim (Nav2, slam_toolbox, ROS 2 planners).

Starts the same Gazebo Harmonic physics & sensor simulator as generic_diff_drive_sim.launch.py
with transport_mode:=ros2 so standard REP-103/REP-105 ROS 2 topics (/clock, /cmd_vel, /odom,
/tf, /tf_static, /joint_states, /scan, /imu, and optional /scan_1, /depth_0/image, /depth_1/image)
are exposed with zero GZS1 ZeroMQ sockets opened.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory("gazebo_sim_bridge")
    base_launch = os.path.join(pkg_share, "launch", "generic_diff_drive_sim.launch.py")
    default_world = os.path.join(
        os.environ.get("GAZEBO_SIM_WORLDS_ROOT", "/opt/gazebo_sim/worlds"),
        "warehouse",
        "warehouse.sdf",
    )

    args = [
        DeclareLaunchArgument("world", default_value=default_world),
        DeclareLaunchArgument("robot", default_value="generic_diff_drive"),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("zero_slip", default_value="false"),
        DeclareLaunchArgument("publish_odom_tf", default_value="true"),
        DeclareLaunchArgument("transport_mode", default_value="ros2"),
        DeclareLaunchArgument("sim_backend", default_value="cli"),
        DeclareLaunchArgument("enable_lidar_1", default_value="auto"),
        DeclareLaunchArgument("enable_arm", default_value="auto"),
        DeclareLaunchArgument("spawn_x", default_value="auto"),
        DeclareLaunchArgument("spawn_y", default_value="auto"),
        DeclareLaunchArgument("spawn_z", default_value="auto"),
        DeclareLaunchArgument("spawn_yaw", default_value="auto"),
    ]

    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(base_launch),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "robot": LaunchConfiguration("robot"),
            "headless": LaunchConfiguration("headless"),
            "zero_slip": LaunchConfiguration("zero_slip"),
            "publish_odom_tf": LaunchConfiguration("publish_odom_tf"),
            "transport_mode": LaunchConfiguration("transport_mode"),
            "sim_backend": LaunchConfiguration("sim_backend"),
            "enable_lidar_1": LaunchConfiguration("enable_lidar_1"),
            "enable_arm": LaunchConfiguration("enable_arm"),
            "spawn_x": LaunchConfiguration("spawn_x"),
            "spawn_y": LaunchConfiguration("spawn_y"),
            "spawn_z": LaunchConfiguration("spawn_z"),
            "spawn_yaw": LaunchConfiguration("spawn_yaw"),
        }.items(),
    )

    return LaunchDescription(args + [include])
