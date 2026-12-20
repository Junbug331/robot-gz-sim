"""Multi-robot ROS 2 launch file for Gazebo Jetty fleet simulation (opt-in via --fleet <fleet.yaml>).

Starts one Gazebo server, one shared /clock bridge, and N isolated per-robot namespaces
(/<robot.name>/...) with independent GZS1 port blocks, independent noise seeds, frame_prefix TF,
and per-robot bridge fault isolation (only gz sim exiting triggers fleet shutdown).
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile

_LAUNCH_DIR = os.path.dirname(os.path.abspath(__file__))
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    GroupAction,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue

from launch_lib.model_loader import (
    load_robot_kinematics as _load_model_kinematics_from_root,
    xacro_declares_arg as _xacro_declares_arg,
)
from launch_lib.transport_nodes import build_ros2_adapter_params
from launch_lib.world_setup import resolve_bridge_script

MODELS_ROOT = os.environ.get("GAZEBO_SIM_MODELS_ROOT", "/opt/gazebo_sim/models")


def _load_robot_defaults(model: str) -> dict:
    path = os.path.join(MODELS_ROOT, model, "launch_defaults.yaml")
    with open(path, encoding="utf-8") as fh:
        data = yaml.safe_load(fh) or {}
    return {
        "imu_latency_s": float(data.get("imu_latency_s", 0.011)),
        "watchdog_ms": int(data.get("watchdog_ms", 400)),
        "lidar_noise_std_m": str(data.get("lidar_noise_std_m", "0.003")),
        "requires_body_visual_xacro": bool(data.get("requires_body_visual_xacro", False)),
        "body_visual_generator": str(data.get("body_visual_generator", "")).strip(),
        "body_visual_output": str(data.get("body_visual_output", "")).strip(),
        "imu_accel_noise_std_mps2": float(data.get("imu_accel_noise_std_mps2", 0.02)),
        "imu_gyro_noise_std_rad_s": float(data.get("imu_gyro_noise_std_rad_s", 0.002)),
        "imu_accel_bias_rw_std": float(data.get("imu_accel_bias_rw_std", 0.001)),
        "imu_gyro_bias_rw_std": float(data.get("imu_gyro_bias_rw_std", 0.0002)),
        "imu_accel_bias_init_std_mps2": float(data.get("imu_accel_bias_init_std_mps2", 0.0)),
        "imu_gyro_bias_init_std_rad_s": float(data.get("imu_gyro_bias_init_std_rad_s", 0.0)),
        "imu_orient_rp_noise_std_rad": float(data.get("imu_orient_rp_noise_std_rad", 0.0)),
        "imu_orient_yaw_noise_std_rad": float(data.get("imu_orient_yaw_noise_std_rad", 0.0)),
        "imu_orient_yaw_bias_drift": str(data.get("imu_orient_yaw_bias_drift", "false")).strip().lower() == "true",
        "imu_accel_quant_mps2": float(data.get("imu_accel_quant_mps2", 0.0)),
        "imu_gyro_quant_rad_s": float(data.get("imu_gyro_quant_rad_s", 0.0)),
        "imu_reports_orientation": str(data.get("imu_reports_orientation", "true")).strip().lower() != "false",
        "imu_latency_jitter_s": float(data.get("imu_latency_jitter_s", 0.001)),
        "imu_accel_scale": float(data.get("imu_accel_scale", 1.0)),
        "imu_gyro_scale": float(data.get("imu_gyro_scale", 1.0)),
        "imu_mount_rpy_rad": [
            float(v) for v in (data.get("mount_rpy_rad", data.get("imu_mount_rpy_rad")) or [0.0, 0.0, 0.0])
        ],
        "imu_accel_bias_m_s2": [
            float(v) for v in (data.get("imu_accel_bias_m_s2", data.get("accel_bias_m_s2")) or [0.0, 0.0, 0.0])
        ],
        "imu_gyro_bias_rad_s": [
            float(v) for v in (data.get("imu_gyro_bias_rad_s", data.get("gyro_bias_rad_s")) or [0.0, 0.0, 0.0])
        ],
        "imu_vib_accel_per_mps": float(data.get("imu_vib_accel_per_mps", 0.0)),
        "imu_vib_gyro_per_mps": float(data.get("imu_vib_gyro_per_mps", 0.0)),
        "imu_vib_lift_accel_mps2": float(data.get("imu_vib_lift_accel_mps2", 0.0)),
    }


def _ensure_world_plugins(
    world_path: str,
    *,
    need_sensors: bool = False,
    need_contact_monitor: bool = True,
) -> str:
    if (not need_sensors and not need_contact_monitor) or not world_path or not os.path.isfile(world_path):
        return world_path
    with open(world_path, encoding="utf-8") as fh:
        text = fh.read()
    add_sensors = need_sensors and ("gz-sim-sensors-system" not in text and "gz::sim::systems::Sensors" not in text)
    add_contact_monitor = need_contact_monitor and (
        "libContactMonitorPlugin.so" not in text and "gazebo_sim::ContactMonitorPlugin" not in text
    )
    if not add_sensors and not add_contact_monitor:
        return world_path
    snippets = []
    if add_sensors:
        snippets.append(
            '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">\n'
            "      <render_engine>ogre2</render_engine>\n"
            "    </plugin>\n"
        )
    if add_contact_monitor:
        snippets.append(
            '    <plugin filename="libContactMonitorPlugin.so" name="gazebo_sim::ContactMonitorPlugin"/>\n'
        )
    insert_at = text.rfind("</world>")
    if insert_at < 0:
        return world_path
    patched = text[:insert_at] + "".join(snippets) + text[insert_at:]
    tmp_dir = os.environ.get("ROS_HOME") or tempfile.gettempdir()
    os.makedirs(tmp_dir, exist_ok=True)
    fd, out_path = tempfile.mkstemp(prefix="gz_fleet_sensors_world_", suffix=".sdf", dir=tmp_dir)
    with os.fdopen(fd, "w", encoding="utf-8") as fh:
        fh.write(patched)
    return out_path


def _ensure_world_sensors_plugin(world_path: str) -> str:
    return _ensure_world_plugins(world_path, need_sensors=True, need_contact_monitor=True)


def _camera_info_topic_for(image_topic: str) -> str:
    if image_topic.endswith("/image"):
        return image_topic[: -len("/image")] + "/camera_info"
    parent, _, _ = image_topic.rpartition("/")
    return f"{parent}/camera_info" if parent else "/camera_info"


def _load_robot_kinematics(model: str) -> dict:
    kin = _load_model_kinematics_from_root(model, MODELS_ROOT)
    nom_map = kin.get("camera_nominal_exposure_absolute") or {}
    cam_dicts = [
        {
            "sensor_id": int(cam.sensor_id),
            "device_id": int(cam.device_id),
            "topic": str(cam.topic),
            "nominal_exposure_absolute": int(nom_map.get(cam.sensor_id, 157)),
        }
        for cam in kin.get("cameras", [])
    ]
    out = dict(kin)
    out["cameras"] = cam_dicts
    return out


def _build_fleet_actions(context, *args, **kwargs):
    fleet_json_path = LaunchConfiguration("fleet_json").perform(context).strip()
    world_override = LaunchConfiguration("world").perform(context).strip()
    headless = LaunchConfiguration("headless").perform(context).strip().lower() != "false"
    lidar_backend_override = LaunchConfiguration("lidar_backend").perform(context).strip().lower()
    gpu_sub_sweeps_raw = LaunchConfiguration("gpu_lidar_sub_sweeps").perform(context).strip() or "10"
    if not gpu_sub_sweeps_raw.isdigit() or int(gpu_sub_sweeps_raw, 10) < 1:
        raise RuntimeError(f"invalid gpu_lidar_sub_sweeps '{gpu_sub_sweeps_raw}'")
    gpu_lidar_sub_sweeps = int(gpu_sub_sweeps_raw, 10)

    if not fleet_json_path or not os.path.isfile(fleet_json_path):
        raise RuntimeError(f"fleet_json '{fleet_json_path}' not found")
    with open(fleet_json_path, encoding="utf-8") as fh:
        fleet = json.load(fh)

    fleet_lidar_backend = lidar_backend_override or str(fleet.get("lidar_backend", "swept")).strip().lower() or "swept"
    if fleet_lidar_backend not in ("swept", "gpu_lidar"):
        raise RuntimeError(f"invalid lidar_backend '{fleet_lidar_backend}' (expected swept|gpu_lidar)")

    def _robot_lidar_backend(r: dict) -> str:
        val = lidar_backend_override or str(r.get("lidar_backend", "") or "").strip().lower() or fleet_lidar_backend
        if val not in ("swept", "gpu_lidar"):
            raise RuntimeError(f"invalid lidar_backend '{val}' for robot '{r.get('name', '?')}'")
        return val

    world_path = world_override or fleet["world_container_path"]
    need_sensors = any(
        bool(r.get("enable_cameras", False)) or (_robot_lidar_backend(r) == "gpu_lidar")
        for r in fleet.get("robots", [])
    )
    world_path = _ensure_world_plugins(world_path, need_sensors=need_sensors, need_contact_monitor=True)
    transport_mode = fleet.get("transport_mode", "gzs1")
    use_gzs1 = transport_mode in ("gzs1", "both")
    use_ros2 = transport_mode in ("ros2", "both")
    sim_clock_cfg = fleet.get("sim_clock", {}) or {}
    sim_clock_enabled = bool(sim_clock_cfg.get("enabled", True))
    sim_clock_rate_hz = float(sim_clock_cfg.get("rate_hz", 100.0))

    gz_cmd = ["stdbuf", "-oL", "-eL", "gz", "sim", "-v", "3", "-r"]
    if headless:
        gz_cmd.extend(["-s", "--headless-rendering"])
    gz_cmd.append(world_path)
    gz_proc = ExecuteProcess(cmd=gz_cmd, output="screen")

    # Shared /clock bridge (single authoritative simulation clock for the entire fleet).
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="fleet_clock_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
        respawn=True,
        respawn_delay=1.0,
    )

    actions = [
        gz_proc,
        clock_bridge,
        # Failure isolation: ONLY gz sim server exit shuts down the fleet.
        RegisterEventHandler(
            OnProcessExit(
                target_action=gz_proc,
                on_exit=[EmitEvent(event=Shutdown(reason="Gazebo server exited"))],
            )
        ),
    ]

    # Cache generated body_visual_xacro per model stem (e.g. trolley_cart) once for the whole fleet.
    body_vis_cache: dict[str, str] = {}
    tmp_vis_root = tempfile.mkdtemp(prefix="gz_fleet_vis_", dir="/tmp")

    for robot in fleet["robots"]:
        rname = robot["name"]
        model = robot["model"]
        ns = f"/{rname}"
        defaults = _load_robot_defaults(model)
        kin = _load_robot_kinematics(model)
        seeds = robot["sensor_seeds"]
        ports = robot["ports"]
        spawn = robot["spawn"]

        xacro_path = os.path.join(MODELS_ROOT, model, f"{model}.urdf.xacro")
        xacro_args = [
            f"robot_ns:={rname}",
            f"slices_per_rev:={robot['slices_per_rev']}",
            f"watchdog_ms:={defaults['watchdog_ms']}",
            f"lidar_noise_std_m:={defaults['lidar_noise_std_m']}",
            f"enable_lidar_1:={'true' if robot['enable_lidar_1'] else 'false'}",
            f"wheel_noise_seed:={seeds['wheel']}",
            f"lidar_0_noise_seed:={seeds['lidar_0']}",
            f"lidar_1_noise_seed:={seeds['lidar_1']}",
            f"lidar_phase_offset_ns:={robot['lidar_phase_offset_ns']}",
            f"depth_0_noise_seed:={seeds['depth_0']}",
            f"depth_1_noise_seed:={seeds['depth_1']}",
            f"arm_noise_seed:={seeds['arm']}",
            f"camera_0_noise_seed:={seeds['camera_0']}",
            f"camera_1_noise_seed:={seeds['camera_1']}",
        ]
        robot_use_gpu_lidar = _robot_lidar_backend(robot) == "gpu_lidar"
        robot_gripper_on = bool(robot.get("enable_gripper", False))
        if robot["enable_arm"]:
            xacro_args.append("enable_arm:=true")
        if robot_gripper_on and _xacro_declares_arg(xacro_path, "enable_gripper"):
            xacro_args.append("enable_gripper:=true")
        if robot_use_gpu_lidar and _xacro_declares_arg(xacro_path, "lidar_backend"):
            xacro_args.append("lidar_backend:=gpu_lidar")
            if _xacro_declares_arg(xacro_path, "gpu_lidar_sub_sweeps"):
                xacro_args.append(f"gpu_lidar_sub_sweeps:={gpu_lidar_sub_sweeps}")
        robot_cameras_on = bool(robot.get("enable_cameras", False)) and kin["has_cameras"]
        if robot_cameras_on:
            xacro_args.extend(
                [
                    "enable_cameras:=true",
                    f"camera_width:={int(robot.get('camera_width', 1920))}",
                    f"camera_height:={int(robot.get('camera_height', 1080))}",
                    f"camera_fps:={int(robot.get('camera_fps', 30))}",
                ]
            )
        if defaults["requires_body_visual_xacro"]:
            if model not in body_vis_cache:
                gen_dir = os.path.join(tmp_vis_root, model)
                os.makedirs(gen_dir, exist_ok=True)
                subprocess.run(
                    ["python3", "-B", os.path.join(MODELS_ROOT, model, defaults["body_visual_generator"]), "--out-dir", gen_dir],
                    check=True,
                )
                body_vis_cache[model] = os.path.join(gen_dir, defaults["body_visual_output"])
            xacro_args.append(f"body_visual_xacro:={body_vis_cache[model]}")

        xacro_cmd = ["xacro", " ", xacro_path]
        for item in xacro_args:
            xacro_cmd.extend([" ", item])
        robot_description = ParameterValue(Command(xacro_cmd), value_type=str)

        rsp_node = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {
                    "robot_description": robot_description,
                    "use_sim_time": True,
                    "frame_prefix": f"{rname}/",
                }
            ],
            output="screen",
            respawn=True,
            respawn_delay=1.0,
        )

        spawn_node = Node(
            package="ros_gz_sim",
            executable="create",
            name=f"spawn_{rname}",
            arguments=[
                "-topic", f"{ns}/robot_description",
                "-name", rname,
                "-x", f"{spawn['x']:.4f}",
                "-y", f"{spawn['y']:.4f}",
                "-z", f"{spawn['z']:.4f}",
                "-Y", f"{spawn['yaw']:.6f}",
            ],
            output="screen",
        )

        bridge_args = [f"{ns}/imu/raw@sensor_msgs/msg/Imu[gz.msgs.IMU"]
        bridge_remaps = [(f"{ns}/imu/raw", f"{ns}/imu_raw")]
        if robot_use_gpu_lidar:
            bridge_args.extend(
                [
                    f"{ns}/lidar_0/gpu_raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                    f"{ns}/fault/lidar@std_msgs/msg/String[gz.msgs.StringMsg",
                    f"{ns}/fault/lidar_ghost@std_msgs/msg/String[gz.msgs.StringMsg",
                    f"{ns}/reset@std_msgs/msg/Empty[gz.msgs.Empty",
                    f"{ns}/ground_truth@std_msgs/msg/String[gz.msgs.StringMsg",
                ]
            )
            if robot["enable_lidar_1"]:
                bridge_args.append(f"{ns}/lidar_1/gpu_raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan")
        elif use_ros2:
            bridge_args.append(f"{ns}/lidar_0/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan")
            bridge_remaps.append((f"{ns}/lidar_0/scan", f"{ns}/scan"))
            if robot["enable_lidar_1"]:
                bridge_args.append(f"{ns}/lidar_1/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan")
                bridge_remaps.append((f"{ns}/lidar_1/scan", f"{ns}/scan_1"))
        if use_ros2:
            if kin["has_depth"]:
                if kin["front_depth"]["present"]:
                    bridge_args.append(f"{ns}{kin['front_depth']['topic']}@sensor_msgs/msg/Image[gz.msgs.Image")
                if kin["back_depth"]["present"]:
                    bridge_args.append(f"{ns}{kin['back_depth']['topic']}@sensor_msgs/msg/Image[gz.msgs.Image")
            if robot_cameras_on:
                for cam in kin["cameras"]:
                    img_t = f"{ns}{cam['topic']}"
                    info_t = f"{ns}{_camera_info_topic_for(cam['topic'])}"
                    bridge_args.append(f"{img_t}@sensor_msgs/msg/Image[gz.msgs.Image")
                    bridge_args.append(f"{info_t}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo")

        gz_sensor_bridge = Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="sensor_bridge",
            arguments=bridge_args,
            remappings=bridge_remaps,
            output="screen",
            respawn=True,
            respawn_delay=1.0,
        )

        imu_out_topic = f"{ns}/imu"
        imu_node = Node(
            package="gazebo_sim_bridge",
            executable="imu_noise_delay_node",
            parameters=[
                {
                    "raw_topic": f"{ns}/imu_raw",
                    "out_topic": imu_out_topic,
                    "frame_prefix": f"{rname}/",
                    "fault_topic": f"{ns}/fault/imu",
                    "reset_topic": f"{ns}/reset",
                    "noise_seed": int(seeds["imu_model"]),
                    "jitter_seed": int(seeds["imu_jitter"]),
                    "stamp_latency_s": defaults["imu_latency_s"],
                    "latency_jitter_s": defaults["imu_latency_jitter_s"],
                    "use_sim_time_stamp": use_ros2,
                    "host_clock_rate_scale": not use_ros2,
                    "accel_noise_std_mps2": defaults["imu_accel_noise_std_mps2"],
                    "gyro_noise_std_rad_s": defaults["imu_gyro_noise_std_rad_s"],
                    "accel_bias_rw_std": defaults["imu_accel_bias_rw_std"],
                    "gyro_bias_rw_std": defaults["imu_gyro_bias_rw_std"],
                    "accel_bias_init_std_mps2": defaults["imu_accel_bias_init_std_mps2"],
                    "gyro_bias_init_std_rad_s": defaults["imu_gyro_bias_init_std_rad_s"],
                    "accel_bias_m_s2": list(defaults["imu_accel_bias_m_s2"]),
                    "gyro_bias_rad_s": list(defaults["imu_gyro_bias_rad_s"]),
                    "orient_rp_noise_std_rad": defaults["imu_orient_rp_noise_std_rad"],
                    "orient_yaw_noise_std_rad": defaults["imu_orient_yaw_noise_std_rad"],
                    "orient_yaw_bias_drift": defaults["imu_orient_yaw_bias_drift"],
                    "accel_quant_mps2": defaults["imu_accel_quant_mps2"],
                    "gyro_quant_rad_s": defaults["imu_gyro_quant_rad_s"],
                    "reports_orientation": defaults["imu_reports_orientation"],
                    "accel_scale": defaults["imu_accel_scale"],
                    "gyro_scale": defaults["imu_gyro_scale"],
                    "mount_rpy_rad": list(defaults["imu_mount_rpy_rad"]),
                    "vib_accel_per_mps": defaults["imu_vib_accel_per_mps"],
                    "vib_gyro_per_mps": defaults["imu_vib_gyro_per_mps"],
                    "vib_lift_accel_mps2": defaults["imu_vib_lift_accel_mps2"],
                    "wheel_state_gz_topic": f"{ns}/wheel_state",
                    "wheel_radius_m": kin["wheel_radius_m"],
                    "wheel_separation_m": kin["wheel_separation_m"],
                }
            ],
            output="screen",
            respawn=True,
            respawn_delay=1.0,
        )

        group_nodes = [PushRosNamespace(rname), rsp_node, spawn_node, gz_sensor_bridge, imu_node]

        if robot_use_gpu_lidar:
            composer_script = resolve_bridge_script("gpu_lidar_swept_composer.py", __file__, get_package_share_directory)
            zero_lidar_noise = float(defaults["lidar_noise_std_m"]) <= 0.0
            lidar_slots = [(0, "lidar_0", int(ports["lidar_0"]), f"{ns}/scan", int(seeds["lidar_0"]))]
            if robot["enable_lidar_1"]:
                lidar_slots.append((1, "lidar_1", int(ports["lidar_1"]), f"{ns}/scan_1", int(seeds["lidar_1"])))
            for sid, lkey, gzs1_port, ros2_alias, lseed in lidar_slots:
                lspec = kin[lkey]
                mount_xyz = lspec.get("mount_xyz_m") or [0.0, 0.0, 0.0]
                mount_yaw = float(lspec.get("mount_yaw_rad", 0.0))
                cmd = [
                    "python3", "-B", composer_script,
                    "--sensor-id", str(sid),
                    "--frame-id", f"{rname}/{lkey}_link",
                    "--raw-topic", f"{ns}/{lkey}/gpu_raw",
                    "--out-topic", f"{ns}/{lkey}/scan",
                    "--fault-topic", f"{ns}/fault/lidar",
                    "--ghost-topic", f"{ns}/fault/lidar_ghost",
                    "--reset-topic", f"{ns}/reset",
                    "--ground-truth-topic", f"{ns}/ground_truth",
                    "--bind-host", "127.0.0.1",
                    "--gzs1-port", str(gzs1_port if use_gzs1 else 0),
                    "--num-beams", str(lspec["beams"]),
                    "--fov-min-deg", str(lspec["fov_min_deg"]),
                    "--fov-max-deg", str(lspec["fov_max_deg"]),
                    "--scan-rate-hz", str(lspec["rate_hz"]),
                    "--sweep-direction", str(lspec["sweep_direction"]),
                    "--min-range-m", str(lspec["min_range_m"]),
                    "--max-range-m", str(lspec["max_range_m"]),
                    "--sub-sweeps-per-rev", str(gpu_lidar_sub_sweeps),
                    "--mount-x", str(float(mount_xyz[0])),
                    "--mount-y", str(float(mount_xyz[1])),
                    "--mount-yaw-rad", str(mount_yaw),
                    "--range-noise-std-m", str(defaults["lidar_noise_std_m"]),
                    "--range-noise-per-m", "0.0" if zero_lidar_noise else str(lspec["range_noise_per_m"]),
                    "--range-bias-rw-std", "0.0" if zero_lidar_noise else str(lspec["range_bias_rw_std"]),
                    "--dropout-prob", "0.0" if zero_lidar_noise else str(lspec["dropout_prob"]),
                    "--heavy-tail-prob", "0.0" if zero_lidar_noise else str(lspec["heavy_tail_prob"]),
                    "--burst-dropout-prob", "0.0" if zero_lidar_noise else str(lspec["burst_dropout_prob"]),
                    "--normal-intensity", str(lspec.get("normal_intensity", 200.0)),
                    "--seed", str(lseed),
                ]
                if lspec["upside_down"]:
                    cmd.append("--upside-down")
                if lspec["sim_view_deg"]:
                    cmd.extend(["--sim-view-deg", lspec["sim_view_deg"]])
                if use_ros2:
                    cmd.extend(["--ros2-alias-topic", ros2_alias])
                group_nodes.append(ExecuteProcess(cmd=cmd, output="screen"))

        if use_gzs1:
            gripper_state_port = int(ports.get("gripper_state", int(ports["wheel_state"]) + 34))
            gripper_cmd_port = int(ports.get("gripper_cmd", int(ports["wheel_state"]) + 35))
            link_params = {
                "bind_host": "127.0.0.1",
                "topic_prefix": ns,
                "sim_clock_port": int(ports["sim_clock"]),
                "clock_sync_port": int(ports["clock_sync"]),
                "wheel_state_port": int(ports["wheel_state"]),
                "wheel_cmd_port": int(ports["wheel_cmd"]),
                "lidar0_port": int(ports["lidar_0"]),
                "lidar1_port": int(ports["lidar_1"]),
                "imu_port": int(ports["imu"]),
                "depth0_port": int(ports["depth_0"]),
                "depth1_port": int(ports["depth_1"]),
                "arm_state_port": int(ports["arm_state"]),
                "arm_cmd_port": int(ports["arm_cmd"]),
                "gripper_state_port": gripper_state_port,
                "gripper_cmd_port": gripper_cmd_port,
                "ground_truth_port": int(ports["ground_truth"]),
                "enable_lidar_0": not robot_use_gpu_lidar,
                "enable_lidar_1": (not robot_use_gpu_lidar) and bool(robot["enable_lidar_1"]),
                "imu_uses_sim_time_stamp": use_ros2,
                "imu_rate_scaled_upstream": not use_ros2,
                "enable_arm": bool(robot["enable_arm"]),
                "enable_gripper": robot_gripper_on,
                "enable_sim_clock": sim_clock_enabled,
                "sim_clock_rate_hz": sim_clock_rate_hz,
                "enable_depth": bool(robot["enable_depth"]),
                "enable_depth_0": kin["front_depth"]["present"],
                "enable_depth_1": kin["back_depth"]["present"],
                "enable_cameras": robot_cameras_on,
                "enable_camera_0": robot_cameras_on and len(kin["cameras"]) >= 1,
                "enable_camera_1": robot_cameras_on and len(kin["cameras"]) >= 2,
                "camera_width_px": int(robot.get("camera_width", 1920)),
                "camera_height_px": int(robot.get("camera_height", 1080)),
                "camera_rate_hz": float(robot.get("camera_fps", 30)),
                "default_watchdog_ms": defaults["watchdog_ms"],
            }
            if kin["front_depth"]["present"]:
                link_params["depth0_ros_ns"] = kin["front_depth"]["ros_ns"]
                link_params["depth0_gz_topic"] = kin["front_depth"]["topic"]
            if kin["back_depth"]["present"]:
                link_params["depth1_ros_ns"] = kin["back_depth"]["ros_ns"]
                link_params["depth1_gz_topic"] = kin["back_depth"]["topic"]
            if robot_cameras_on:
                link_params["camera0_port"] = int(ports["camera_0"])
                link_params["camera1_port"] = int(ports["camera_1"])
                link_params["camera_control_port"] = int(ports["camera_control"])
                cam0 = kin["cameras"][0]
                link_params["camera0_device_id"] = int(cam0["device_id"])
                link_params["camera0_topic"] = cam0["topic"]
                link_params["camera0_nominal_exposure_absolute"] = int(cam0["nominal_exposure_absolute"])
                if len(kin["cameras"]) >= 2:
                    cam1 = kin["cameras"][1]
                    link_params["camera1_device_id"] = int(cam1["device_id"])
                    link_params["camera1_topic"] = cam1["topic"]
                    link_params["camera1_nominal_exposure_absolute"] = int(cam1["nominal_exposure_absolute"])
            link_bridge = Node(
                package="gazebo_sim_bridge",
                executable="gazebo_sim_link_bridge_node",
                parameters=[link_params],
                output="screen",
                respawn=True,
                respawn_delay=1.0,
            )
            group_nodes.append(link_bridge)

        if use_ros2:
            ros2_adapter = Node(
                package="gazebo_sim_bridge",
                executable="ros2_standard_adapter_node",
                parameters=[
                    build_ros2_adapter_params(
                        kin,
                        watchdog_ms=defaults["watchdog_ms"],
                        publish_tf=True,
                        enable_arm=bool(robot["enable_arm"]),
                        enable_gripper=robot_gripper_on,
                        topic_prefix=ns,
                        frame_prefix=f"{rname}/",
                        odom_frame=f"{rname}/odom",
                        base_frame=f"{rname}/base_link",
                        entity_name=rname,
                    )
                ],
                output="screen",
                respawn=True,
                respawn_delay=1.0,
            )
            group_nodes.append(ros2_adapter)

        actions.append(GroupAction(group_nodes))

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("fleet_json", default_value="/run/gazebo_sim_fleet.json"),
            DeclareLaunchArgument("world", default_value=""),
            DeclareLaunchArgument("headless", default_value="true"),
            DeclareLaunchArgument("lidar_backend", default_value=""),
            DeclareLaunchArgument("gpu_lidar_sub_sweeps", default_value="10"),
            OpaqueFunction(function=_build_fleet_actions),
        ]
    )
