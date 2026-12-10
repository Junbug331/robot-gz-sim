"""Sample ROS 2 Jazzy launch file running Nav2 against sim/robot-gz-sim.

Selects the matching Nav2 parameter file for `generic_diff_drive` or `lifter_amr`
unless `params_file` is explicitly provided. Works with `slam:=true` (online mapping
with slam_toolbox) or `slam:=false map:=/path/to/map.yaml` (AMCL localization).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

_ROBOT_PARAM_FILES = {
    "generic_diff_drive": "nav2_params_generic_diff_drive.yaml",
    "lifter_amr": "nav2_params_lifter_amr.yaml",
}


def _resolve_and_launch(context):
    examples_dir = os.path.dirname(os.path.abspath(__file__))
    robot = LaunchConfiguration("robot").perform(context).strip()
    params_override = LaunchConfiguration("params_file").perform(context).strip()
    launch_sim = LaunchConfiguration("launch_sim").perform(context).strip().lower() == "true"

    if params_override and params_override != "auto":
        params_file = params_override
    else:
        if robot not in _ROBOT_PARAM_FILES:
            supported = ", ".join(sorted(_ROBOT_PARAM_FILES))
            raise RuntimeError(
                f"No default Nav2 params file for robot='{robot}'. "
                f"Supported defaults: {supported} (or pass params_file:=/path/to/nav2.yaml)."
            )
        params_file = os.path.join(examples_dir, _ROBOT_PARAM_FILES[robot])

    actions = []
    if launch_sim:
        bridge_share = get_package_share_directory("gazebo_sim_bridge")
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bridge_share, "launch", "ros2_standard_sim.launch.py")
                ),
                launch_arguments={
                    "robot": robot,
                    "world": LaunchConfiguration("world"),
                    "headless": LaunchConfiguration("headless"),
                    "transport_mode": "ros2",
                    "publish_odom_tf": "true",
                }.items(),
            )
        )

    nav2_share = get_package_share_directory("nav2_bringup")
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, "launch", "bringup_launch.py")
            ),
            launch_arguments={
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "slam": LaunchConfiguration("slam"),
                "map": LaunchConfiguration("map"),
                "params_file": params_file,
                "autostart": LaunchConfiguration("autostart"),
            }.items(),
        )
    )
    return actions


def generate_launch_description():
    default_world = os.path.join(
        os.environ.get("GAZEBO_SIM_WORLDS_ROOT", "/opt/gazebo_sim/worlds"),
        "warehouse",
        "warehouse.sdf",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot", default_value="generic_diff_drive"),
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument("headless", default_value="true"),
            DeclareLaunchArgument("launch_sim", default_value="false"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("slam", default_value="true"),
            DeclareLaunchArgument("map", default_value=""),
            DeclareLaunchArgument("params_file", default_value="auto"),
            DeclareLaunchArgument("autostart", default_value="true"),
            OpaqueFunction(function=_resolve_and_launch),
        ]
    )
