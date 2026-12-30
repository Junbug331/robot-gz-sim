"""Unified ROS 2 launch composition root for the Gazebo Jetty diff-drive simulator.

Starts one Gazebo Jetty simulation server (OGRE2 headless or GUI viewer), spawns the selected
robot from /opt/gazebo_sim/models/<robot>/, bridges /clock and /imu/raw via ros_gz_bridge, and
runs ImuNoiseDelayNode plus GZS1 ZeroMQ and/or standard ROS 2 transport nodes.
"""

import os
import sys

_LAUNCH_DIR = os.path.dirname(os.path.abspath(__file__))
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from launch_lib.model_loader import (
    CameraSensorSpec,
    EXPECTED_MODEL_SCHEMA_VERSION,
    PROFILE_MOUNT_OVERRIDE_ARGS,
    REQUIRED_DEFAULT_KEYS,
    _validate_ros_ns,
    apply_profile_mount_overrides,
    load_robot_defaults,
    load_robot_kinematics,
    resolve_d455_min_depth_m as _resolve_d455_min_depth_m,
    xacro_declares_arg as _xacro_declares_arg,
)
from launch_lib.xacro_spawn import build_rsp_shutdown_handler, build_xacro_and_spawn_actions
from launch_lib.sensor_nodes import (
    build_depth_and_camera_actions,
    build_gpu_lidar_actions,
    build_imu_node,
    build_imu_params,
    resolve_arg,
    resolve_sensor_options,
)
from launch_lib.transport_nodes import (
    build_gzs1_link_bridge_node,
    build_ros2_adapter_params,
    build_seed_env_actions,
    declare_extra_launch_arguments,
)
from launch_lib.world_setup import (
    build_gz_sim_actions,
    build_world_control_actions,
    ensure_world_plugins as _ensure_world_plugins,
    ensure_world_sensors_plugin as _ensure_world_sensors_plugin,
    read_world_pose_meta as _read_world_pose_meta,
)

MODELS_ROOT = os.environ.get("GAZEBO_SIM_MODELS_ROOT", "/opt/gazebo_sim/models")
WORLDS_ROOT = os.environ.get("GAZEBO_SIM_WORLDS_ROOT", "/opt/gazebo_sim/worlds")
SCRIPTS_ROOT = os.environ.get("GAZEBO_SIM_SCRIPTS_ROOT", "/opt/gazebo_sim/scripts")
_UINT64_MASK = 0xFFFFFFFFFFFFFFFF
_SENSOR_SEED_STREAMS = {
    "wheel": 1,
    "lidar_0": 2,
    "lidar_1": 3,
    "imu_model": 4,
    "imu_jitter": 5,
    "depth_0": 6,
    "depth_1": 7,
    "d455_front": 8,
    "d455_back": 9,
    "arm": 10,
    "camera_0": 11,
    "camera_1": 12,
}


def _splitmix64_next(state: int) -> tuple[int, int]:
    state = (state + 0x9E3779B97F4A7C15) & _UINT64_MASK
    z = state
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & _UINT64_MASK
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & _UINT64_MASK
    return state, (z ^ (z >> 31)) & _UINT64_MASK


def _derive_sensor_seed(master_seed: int, stream_index: int) -> int:
    """Derive a deterministic non-zero uint32 sensor seed matching RngSeedPolicy.h."""
    state = ((int(master_seed) << 32) ^ ((int(stream_index) * 0x9E3779B97F4A7C15) & _UINT64_MASK)) & _UINT64_MASK
    state, val = _splitmix64_next(state)
    seed = (val >> 32) & 0xFFFFFFFF
    if seed == 0:
        _, val = _splitmix64_next(state)
        seed = val & 0xFFFFFFFF
    return seed if seed != 0 else 1


def _resolve_sim_seed(raw_seed: str) -> tuple[int, str, dict[str, int]]:
    """Resolve sim_seed ('0'/'random' -> OS entropy; '1..4294967295' -> explicit) and derive sensor seeds."""
    token = (raw_seed or "").strip().lower()
    if token in ("", "0", "random"):
        master = 0
        while master == 0:
            master = int.from_bytes(os.urandom(4), "little")
        source = "entropy"
    else:
        if not token.isdigit():
            raise RuntimeError(
                f"SIM_FAIL[SEED_INVALID]: invalid sim_seed '{raw_seed}' (expected 0, random, or uint32 1..4294967295)"
            )
        master = int(token, 10)
        if master < 1 or master > 0xFFFFFFFF:
            raise RuntimeError(
                f"SIM_FAIL[SEED_INVALID]: sim_seed {master} out of range 1..4294967295"
            )
        source = "explicit"
    derived = {name: _derive_sensor_seed(master, idx) for name, idx in _SENSOR_SEED_STREAMS.items()}
    return master, source, derived


def _load_robot_defaults(robot: str) -> dict:
    return load_robot_defaults(robot, MODELS_ROOT)


def _load_robot_kinematics(robot: str) -> dict:
    return load_robot_kinematics(robot, MODELS_ROOT)


def _build_ros2_transport_nodes(kinematics: dict, sensor_opts: dict) -> list:
    ros2_adapter = Node(
        package="gazebo_sim_bridge",
        executable="ros2_standard_adapter_node",
        parameters=[
            build_ros2_adapter_params(
                kinematics,
                watchdog_ms=int(sensor_opts["watchdog_ms"]),
                publish_tf=sensor_opts["publish_odom_tf"],
                enable_arm=sensor_opts["enable_arm"].lower() == "true",
                enable_gripper=sensor_opts["enable_gripper"].lower() == "true",
                initial_lift_height_m=sensor_opts["initial_lift_h"],
                use_sim_time_clock=bool(sensor_opts.get("use_sim_time_clock", False)),
            )
        ],
        output="screen",
    )
    bridge_args = []
    bridge_remaps = []
    if not sensor_opts["use_gpu_lidar"]:
        bridge_args.append("/lidar_0/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan")
        bridge_remaps.append(("/lidar_0/scan", "/scan"))
        if sensor_opts["enable_lidar_1"].lower() == "true":
            bridge_args.append("/lidar_1/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan")
            bridge_remaps.append(("/lidar_1/scan", "/scan_1"))
    if kinematics["has_depth"]:
        if kinematics["front_depth"]["present"]:
            bridge_args.append(f"{kinematics['front_depth']['topic']}@sensor_msgs/msg/Image[gz.msgs.Image")
        if kinematics["back_depth"]["present"]:
            bridge_args.append(f"{kinematics['back_depth']['topic']}@sensor_msgs/msg/Image[gz.msgs.Image")
    if not bridge_args:
        return [ros2_adapter]
    ros2_sensor_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros2_sensor_bridge",
        arguments=bridge_args,
        remappings=bridge_remaps,
        output="screen",
    )
    return [ros2_adapter, ros2_sensor_bridge]


def _build_robot_nodes(context, *args, **kwargs):
    world_path = LaunchConfiguration("world").perform(context).strip()
    headless = LaunchConfiguration("headless").perform(context).strip().lower() != "false"
    world_name, pose_spec = _read_world_pose_meta(world_path)

    robot = LaunchConfiguration("robot").perform(context).strip() or "generic_diff_drive"
    master_seed, seed_source, derived_seeds = _resolve_sim_seed(
        LaunchConfiguration("sim_seed").perform(context).strip()
    )
    print(
        f"[gazebo_sim_launch] sim_seed={master_seed}({seed_source}) "
        f"wheel={derived_seeds['wheel']} lidar={derived_seeds['lidar_0']}/{derived_seeds['lidar_1']} "
        f"imu={derived_seeds['imu_model']}/{derived_seeds['imu_jitter']} "
        f"depth={derived_seeds['depth_0']}/{derived_seeds['depth_1']} "
        f"d455={derived_seeds['d455_front']}/{derived_seeds['d455_back']} arm={derived_seeds['arm']} "
        f"cam={derived_seeds['camera_0']}/{derived_seeds['camera_1']}",
        flush=True,
    )
    defaults = _load_robot_defaults(robot)
    kinematics = _load_robot_kinematics(robot)
    _ = kinematics["supports_calibrated_lidar_mounts"]
    raw_mount_overrides = {
        k: LaunchConfiguration(k).perform(context).strip()
        for k in PROFILE_MOUNT_OVERRIDE_ARGS
    }
    applied_mounts = apply_profile_mount_overrides(kinematics, raw_mount_overrides)
    if applied_mounts:
        summary = " ".join(f"{k}={v}" for k, v in applied_mounts.items())
        print(f"[gazebo_sim_launch] profile_mounts: {summary}", flush=True)

    transport_mode = LaunchConfiguration("transport_mode").perform(context).strip().lower() or "gzs1"
    if transport_mode not in ("gzs1", "ros2", "both"):
        raise RuntimeError(f"invalid transport_mode '{transport_mode}' (expected gzs1|ros2|both)")
    sim_backend = LaunchConfiguration("sim_backend").perform(context).strip().lower() or "cli"
    if sim_backend not in ("cli", "gzserver"):
        raise RuntimeError(f"invalid sim_backend '{sim_backend}' (expected cli|gzserver)")
    use_gzs1 = transport_mode in ("gzs1", "both")
    use_ros2 = transport_mode in ("ros2", "both")

    sensor_opts = resolve_sensor_options(
        context, robot, defaults, kinematics, pose_spec, use_gzs1, LaunchConfiguration=LaunchConfiguration
    )
    print(
        f"[gazebo_sim_launch] robot={robot} realism={sensor_opts['realism'] or 'default'}"
        f"(canonical={sensor_opts['realism_canonical']},overrides={len(sensor_opts['realism_overrides'])})",
        flush=True,
    )
    if not sensor_opts["realism"]:
        print(
            "[gazebo_sim_launch] WARNING: realism NOT GIVEN, running nominal (ideal sensors)",
            flush=True,
        )
    sensor_opts["use_ros2"] = use_ros2
    sensor_opts["world_name"] = world_name
    if sensor_opts["clock_mode"] != "wall":
        print(
            f"[gazebo_sim_launch] clock_mode={sensor_opts['clock_mode']} "
            f"use_sim_time_clock={sensor_opts['use_sim_time_clock']} "
            f"lockstep={sensor_opts['lockstep_enabled']} "
            f"target_rtf={sensor_opts['target_real_time_factor']} "
            f"step_dt_ns={sensor_opts['step_dt_ns']}",
            flush=True,
        )
    world_path = _ensure_world_plugins(
        world_path,
        need_sensors=sensor_opts["need_sensors_plugin"],
        need_contact=sensor_opts["enable_bumper_contact"],
        need_contact_monitor=True,
        real_time_factor=sensor_opts["target_real_time_factor"],
    )

    spawn_pose = {
        "x": resolve_arg(context, "spawn_x", f"{pose_spec.get('spawn_x', 0.0):.4f}", LaunchConfiguration),
        "y": resolve_arg(context, "spawn_y", f"{pose_spec.get('spawn_y', 0.0):.4f}", LaunchConfiguration),
        "z": resolve_arg(context, "spawn_z", f"{pose_spec.get('spawn_z', 0.02):.4f}", LaunchConfiguration),
        "yaw": resolve_arg(context, "spawn_yaw", f"{pose_spec.get('spawn_yaw', 0.0):.6f}", LaunchConfiguration),
    }
    xacro_path, rsp_node, spawn_entity = build_xacro_and_spawn_actions(
        context, robot, MODELS_ROOT, defaults, kinematics, derived_seeds, sensor_opts, spawn_pose,
        LaunchConfiguration=LaunchConfiguration, Command=Command, ParameterValue=ParameterValue, Node=Node,
        use_sim_time=use_ros2,
    )

    orgo_deck_on = os.environ.get("GAZEBO_SIM_ORGO_DECK", "false").lower() == "true"
    start_paused = (
        sensor_opts["use_sim_time_clock"]
        or sensor_opts.get("wait_for_unpause", False)
        or ((sensor_opts["initial_lift_h"] > 1e-6) and (not orgo_deck_on))
    )
    gz_actions = build_gz_sim_actions(
        sim_backend, headless, start_paused, world_path,
        IncludeLaunchDescription=IncludeLaunchDescription,
        PythonLaunchDescriptionSource=PythonLaunchDescriptionSource,
        ExecuteProcess=ExecuteProcess,
        get_package_share_directory=get_package_share_directory,
    )
    embed_imu_in_bridge = use_gzs1 and not use_ros2
    imu_remappings = [("/gazebo_sim/imu", "/imu")] if (use_ros2 and not use_gzs1) else []
    imu_secondary_topic = "/imu" if (use_ros2 and use_gzs1) else ""

    actions = [
        *build_seed_env_actions(derived_seeds, SetEnvironmentVariable=SetEnvironmentVariable),
    ]
    if sensor_opts["use_sim_time_clock"]:
        actions.append(SetEnvironmentVariable("GAZEBO_SIM_USE_SIM_TIME_CLOCK", "1"))
    if sensor_opts["lockstep_enabled"]:
        actions.append(SetEnvironmentVariable("GAZEBO_SIM_LOCKSTEP", "1"))
    if headless:
        actions.append(SetEnvironmentVariable("GAZEBO_SIM_HEADLESS", "1"))
    if use_ros2:
        actions.append(
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=[
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                    "/imu/raw@sensor_msgs/msg/Imu[gz.msgs.IMU",
                ],
                remappings=[("/imu/raw", "/gazebo_sim/imu_raw")],
                output="screen",
            )
        )
    actions.extend([*gz_actions, rsp_node, spawn_entity])
    if not use_ros2:
        actions.extend(
            build_rsp_shutdown_handler(
                spawn_entity,
                rsp_node,
                RegisterEventHandler=RegisterEventHandler,
                OnProcessExit=OnProcessExit,
                EmitEvent=EmitEvent,
            )
        )
    if embed_imu_in_bridge:
        embedded_imu_params = build_imu_params(
            defaults,
            derived_seeds,
            sensor_opts["imu_latency_s"],
            use_sim_time_stamp=sensor_opts["use_sim_time_clock"],
            use_sim_time_clock=sensor_opts["use_sim_time_clock"],
            raw_gz_topic="/imu/raw",
            robot=robot,
            kinematics=kinematics,
            sensor_opts=sensor_opts,
        )
        actions.append(
            build_gzs1_link_bridge_node(
                robot, kinematics, sensor_opts, Node=Node, embedded_imu_params=embedded_imu_params
            )
        )
    else:
        imu_node = build_imu_node(
            defaults,
            derived_seeds,
            sensor_opts["imu_latency_s"],
            imu_remappings,
            Node=Node,
            use_sim_time_stamp=use_ros2 or sensor_opts["use_sim_time_clock"],
            use_sim_time_clock=sensor_opts["use_sim_time_clock"],
            secondary_output_topic=imu_secondary_topic,
            robot=robot,
            kinematics=kinematics,
            sensor_opts=sensor_opts,
        )
        actions.append(imu_node)
        if use_gzs1:
            actions.append(build_gzs1_link_bridge_node(robot, kinematics, sensor_opts, Node=Node))
    if use_ros2:
        actions.extend(_build_ros2_transport_nodes(kinematics, sensor_opts))
    actions.extend(
        build_gpu_lidar_actions(
            context, kinematics, derived_seeds, sensor_opts, xacro_path, use_gzs1, use_ros2, __file__,
            LaunchConfiguration=LaunchConfiguration, Node=Node, ExecuteProcess=ExecuteProcess,
            get_package_share_directory=get_package_share_directory,
        )
    )
    actions.extend(
        build_depth_and_camera_actions(kinematics, derived_seeds, sensor_opts, use_ros2=use_ros2, Node=Node)
    )
    actions.extend(
        build_world_control_actions(
            start_paused, sensor_opts["initial_lift_h"], orgo_deck_on, world_name, spawn_entity,
            SCRIPTS_ROOT, __file__,
            lockstep_enabled=sensor_opts["lockstep_enabled"],
            wait_for_unpause=sensor_opts.get("wait_for_unpause", False),
            ExecuteProcess=ExecuteProcess, RegisterEventHandler=RegisterEventHandler,
            OnProcessExit=OnProcessExit, EmitEvent=EmitEvent, Shutdown=Shutdown,
        )
    )
    return actions


def generate_launch_description():
    transport_mode_arg = DeclareLaunchArgument(
        "transport_mode",
        default_value="gzs1",
        description="External transport front-end: gzs1 (ZeroMQ GZS1 wire protocol), ros2 (standard Nav2/SLAM topics), or both.",
    )
    return LaunchDescription(
        [
            transport_mode_arg,
            *declare_extra_launch_arguments(WORLDS_ROOT, DeclareLaunchArgument=DeclareLaunchArgument),
            OpaqueFunction(function=_build_robot_nodes),
        ]
    )
