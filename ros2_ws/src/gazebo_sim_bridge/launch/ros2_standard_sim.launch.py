"""Conventional ROS 2 Lyrical entry launch for sim/robot-gz-sim (Nav2, slam_toolbox, ROS 2 planners).

Starts the same Gazebo Jetty physics & sensor simulator as generic_diff_drive_sim.launch.py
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
        DeclareLaunchArgument("sim_seed", default_value="0"),
        DeclareLaunchArgument("enable_lidar_1", default_value="auto"),
        DeclareLaunchArgument("lidar_backend", default_value="swept"),
        DeclareLaunchArgument("gpu_lidar_sub_sweeps", default_value="10"),
        DeclareLaunchArgument("enable_bumper_contact", default_value="false"),
        DeclareLaunchArgument("enable_arm", default_value="auto"),
        DeclareLaunchArgument("spawn_x", default_value="auto"),
        DeclareLaunchArgument("spawn_y", default_value="auto"),
        DeclareLaunchArgument("spawn_z", default_value="auto"),
        DeclareLaunchArgument("spawn_yaw", default_value="auto"),
        DeclareLaunchArgument("enable_d455_full_streams", default_value="false"),
        DeclareLaunchArgument("enable_front_d455_color", default_value="false"),
        DeclareLaunchArgument("enable_front_d455_depth", default_value="false"),
        DeclareLaunchArgument("enable_front_d455_aligned_depth", default_value="false"),
        DeclareLaunchArgument("enable_front_d455_pointcloud", default_value="false"),
        DeclareLaunchArgument("enable_front_d455_infra", default_value="false"),
        DeclareLaunchArgument("enable_front_d455_imu", default_value="false"),
        DeclareLaunchArgument("enable_back_d455_color", default_value="false"),
        DeclareLaunchArgument("enable_back_d455_depth", default_value="false"),
        DeclareLaunchArgument("enable_back_d455_aligned_depth", default_value="false"),
        DeclareLaunchArgument("enable_back_d455_pointcloud", default_value="false"),
        DeclareLaunchArgument("enable_back_d455_infra", default_value="false"),
        DeclareLaunchArgument("enable_back_d455_imu", default_value="false"),
        DeclareLaunchArgument("enable_wt901_imu", default_value="true"),
        DeclareLaunchArgument("d455_depth_width", default_value="848"),
        DeclareLaunchArgument("d455_depth_height", default_value="480"),
        DeclareLaunchArgument("d455_depth_fps", default_value="30"),
        DeclareLaunchArgument("d455_color_width", default_value="848"),
        DeclareLaunchArgument("d455_color_height", default_value="480"),
        DeclareLaunchArgument("d455_color_fps", default_value="30"),
        DeclareLaunchArgument("d455_subpixel_rms_px", default_value="0.08"),
        DeclareLaunchArgument("wheel_state_rate_hz", default_value=""),
        DeclareLaunchArgument("enable_battery_discharge", default_value=""),
        DeclareLaunchArgument("hold_at_dock_torque_nm", default_value=""),
        DeclareLaunchArgument("lidar_scan_rate_hz", default_value=""),
        DeclareLaunchArgument("lidar_low_remission_max_range_m", default_value=""),
        DeclareLaunchArgument("lidar_heavy_tail_prob", default_value=""),
        DeclareLaunchArgument("lidar_burst_dropout_prob", default_value=""),
        DeclareLaunchArgument("lidar_edge_veiling_prob", default_value=""),
        DeclareLaunchArgument("lidar_normal_intensity", default_value=""),
        DeclareLaunchArgument("lidar_low_remission_intensity", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_rate_per_scan", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_min_range_m", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_max_range_m", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_min_bearing_deg", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_max_bearing_deg", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_min_sweeps", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_max_sweeps", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_open_clearance_m", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_intensity", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_world_anchored", default_value=""),
        DeclareLaunchArgument("lidar_ghost_log_path", default_value=""),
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
            "sim_seed": LaunchConfiguration("sim_seed"),
            "enable_lidar_1": LaunchConfiguration("enable_lidar_1"),
            "lidar_backend": LaunchConfiguration("lidar_backend"),
            "gpu_lidar_sub_sweeps": LaunchConfiguration("gpu_lidar_sub_sweeps"),
            "enable_bumper_contact": LaunchConfiguration("enable_bumper_contact"),
            "enable_arm": LaunchConfiguration("enable_arm"),
            "spawn_x": LaunchConfiguration("spawn_x"),
            "spawn_y": LaunchConfiguration("spawn_y"),
            "spawn_z": LaunchConfiguration("spawn_z"),
            "spawn_yaw": LaunchConfiguration("spawn_yaw"),
            "enable_d455_full_streams": LaunchConfiguration("enable_d455_full_streams"),
            "enable_front_d455_color": LaunchConfiguration("enable_front_d455_color"),
            "enable_front_d455_depth": LaunchConfiguration("enable_front_d455_depth"),
            "enable_front_d455_aligned_depth": LaunchConfiguration("enable_front_d455_aligned_depth"),
            "enable_front_d455_pointcloud": LaunchConfiguration("enable_front_d455_pointcloud"),
            "enable_front_d455_infra": LaunchConfiguration("enable_front_d455_infra"),
            "enable_front_d455_imu": LaunchConfiguration("enable_front_d455_imu"),
            "enable_back_d455_color": LaunchConfiguration("enable_back_d455_color"),
            "enable_back_d455_depth": LaunchConfiguration("enable_back_d455_depth"),
            "enable_back_d455_aligned_depth": LaunchConfiguration("enable_back_d455_aligned_depth"),
            "enable_back_d455_pointcloud": LaunchConfiguration("enable_back_d455_pointcloud"),
            "enable_back_d455_infra": LaunchConfiguration("enable_back_d455_infra"),
            "enable_back_d455_imu": LaunchConfiguration("enable_back_d455_imu"),
            "enable_wt901_imu": LaunchConfiguration("enable_wt901_imu"),
            "d455_depth_width": LaunchConfiguration("d455_depth_width"),
            "d455_depth_height": LaunchConfiguration("d455_depth_height"),
            "d455_depth_fps": LaunchConfiguration("d455_depth_fps"),
            "d455_color_width": LaunchConfiguration("d455_color_width"),
            "d455_color_height": LaunchConfiguration("d455_color_height"),
            "d455_color_fps": LaunchConfiguration("d455_color_fps"),
            "d455_subpixel_rms_px": LaunchConfiguration("d455_subpixel_rms_px"),
            "wheel_state_rate_hz": LaunchConfiguration("wheel_state_rate_hz"),
            "enable_battery_discharge": LaunchConfiguration("enable_battery_discharge"),
            "hold_at_dock_torque_nm": LaunchConfiguration("hold_at_dock_torque_nm"),
            "lidar_scan_rate_hz": LaunchConfiguration("lidar_scan_rate_hz"),
            "lidar_low_remission_max_range_m": LaunchConfiguration("lidar_low_remission_max_range_m"),
            "lidar_heavy_tail_prob": LaunchConfiguration("lidar_heavy_tail_prob"),
            "lidar_burst_dropout_prob": LaunchConfiguration("lidar_burst_dropout_prob"),
            "lidar_edge_veiling_prob": LaunchConfiguration("lidar_edge_veiling_prob"),
            "lidar_normal_intensity": LaunchConfiguration("lidar_normal_intensity"),
            "lidar_low_remission_intensity": LaunchConfiguration("lidar_low_remission_intensity"),
            "lidar_lone_ghost_rate_per_scan": LaunchConfiguration("lidar_lone_ghost_rate_per_scan"),
            "lidar_lone_ghost_min_range_m": LaunchConfiguration("lidar_lone_ghost_min_range_m"),
            "lidar_lone_ghost_max_range_m": LaunchConfiguration("lidar_lone_ghost_max_range_m"),
            "lidar_lone_ghost_min_bearing_deg": LaunchConfiguration("lidar_lone_ghost_min_bearing_deg"),
            "lidar_lone_ghost_max_bearing_deg": LaunchConfiguration("lidar_lone_ghost_max_bearing_deg"),
            "lidar_lone_ghost_min_sweeps": LaunchConfiguration("lidar_lone_ghost_min_sweeps"),
            "lidar_lone_ghost_max_sweeps": LaunchConfiguration("lidar_lone_ghost_max_sweeps"),
            "lidar_lone_ghost_open_clearance_m": LaunchConfiguration("lidar_lone_ghost_open_clearance_m"),
            "lidar_lone_ghost_intensity": LaunchConfiguration("lidar_lone_ghost_intensity"),
            "lidar_lone_ghost_world_anchored": LaunchConfiguration("lidar_lone_ghost_world_anchored"),
            "lidar_ghost_log_path": LaunchConfiguration("lidar_ghost_log_path"),
        }.items(),
    )

    return LaunchDescription(args + [include])
