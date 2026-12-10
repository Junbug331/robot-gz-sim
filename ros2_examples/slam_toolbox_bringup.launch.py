"""Sample ROS 2 Jazzy launch file running slam_toolbox against sim/robot-gz-sim.

By default (launch_sim:=false), connects to an already-running simulator launched with
`ros2 launch gazebo_sim_bridge ros2_standard_sim.launch.py`. Pass `launch_sim:=true`
when running inside a unified ROS 2 workspace containing both `gazebo_sim_bridge` and
`slam_toolbox`.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _resolve_and_launch(context):
    launch_sim = LaunchConfiguration("launch_sim").perform(context).strip().lower() == "true"
    actions = []

    if launch_sim:
        bridge_share = get_package_share_directory("gazebo_sim_bridge")
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bridge_share, "launch", "ros2_standard_sim.launch.py")
                ),
                launch_arguments={
                    "robot": LaunchConfiguration("robot"),
                    "world": LaunchConfiguration("world"),
                    "headless": LaunchConfiguration("headless"),
                    "transport_mode": "ros2",
                    "publish_odom_tf": "true",
                }.items(),
            )
        )

    slam_share = get_package_share_directory("slam_toolbox")
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_share, "launch", "online_async_launch.py")
            ),
            launch_arguments={
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "slam_params_file": LaunchConfiguration("slam_params_file"),
            }.items(),
        )
    )
    return actions


def generate_launch_description():
    examples_dir = os.path.dirname(os.path.abspath(__file__))
    default_params = os.path.join(examples_dir, "slam_toolbox_online_async.yaml")
    default_world = os.path.join(
        os.environ.get("GAZEBO_SIM_WORLDS_ROOT", "/opt/gazebo_sim/worlds"),
        "warehouse",
        "warehouse.sdf",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("slam_params_file", default_value=default_params),
            DeclareLaunchArgument("launch_sim", default_value="false"),
            DeclareLaunchArgument("robot", default_value="generic_diff_drive"),
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument("headless", default_value="true"),
            OpaqueFunction(function=_resolve_and_launch),
        ]
    )
