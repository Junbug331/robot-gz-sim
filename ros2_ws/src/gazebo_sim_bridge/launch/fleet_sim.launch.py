"""Multi-robot ROS 2 launch file for Gazebo Jetty fleet simulation (opt-in via --fleet <fleet.yaml>).

Starts one Gazebo server, one shared /clock bridge, and N isolated per-robot namespaces
(/<robot.name>/...) with independent GZS1 port blocks, independent noise seeds, frame_prefix TF,
and per-robot bridge fault isolation (only gz sim exiting triggers fleet shutdown).
"""

from __future__ import annotations

import json
import math
import os
import shlex
import subprocess
import sys
import tempfile

_LAUNCH_DIR = os.path.dirname(os.path.abspath(__file__))
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    GroupAction,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue

from launch_lib.model_loader import (
    PROFILE_MOUNT_OVERRIDE_ARGS,
    apply_profile_mount_overrides,
    camera_info_topic_for as _camera_info_topic_for,
    load_robot_defaults as _load_model_defaults_from_root,
    load_robot_kinematics as _load_model_kinematics_from_root,
    xacro_declares_arg as _xacro_declares_arg,
)
from launch_lib.sensor_nodes import (
    _resolve_realism_spec,
    build_imu_params,
)
from launch_lib.transport_nodes import build_ros2_adapter_params
from launch_lib.xacro_spawn import (
    OPTIONAL_XACRO_ARGS,
    build_rsp_shutdown_handler,
    resolve_lidar_turn_seam_deg,
)
from launch_lib.world_setup import (
    ensure_world_plugins as _ensure_world_plugins,
    ensure_world_sensors_plugin as _ensure_world_sensors_plugin,
    read_world_pose_meta as _read_world_pose_meta,
    resolve_bridge_script,
)

MODELS_ROOT = os.environ.get("GAZEBO_SIM_MODELS_ROOT", "/opt/gazebo_sim/models")


def _load_robot_defaults(model: str) -> dict:
    return _load_model_defaults_from_root(model, MODELS_ROOT)


def _load_robot_kinematics(model: str) -> dict:
    return _load_model_kinematics_from_root(model, MODELS_ROOT)


def _build_fleet_actions(context, *args, **kwargs):
    fleet_json_path = LaunchConfiguration("fleet_json").perform(context).strip()
    world_override = LaunchConfiguration("world").perform(context).strip()
    headless = LaunchConfiguration("headless").perform(context).strip().lower() != "false"
    lidar_backend_override = LaunchConfiguration("lidar_backend").perform(context).strip().lower()
    clock_mode = LaunchConfiguration("clock_mode").perform(context).strip().lower() or "wall"
    if clock_mode not in ("wall", "fast_forward", "lockstep"):
        raise RuntimeError(f"invalid clock_mode '{clock_mode}' (expected wall|fast_forward|lockstep)")
    sim_speed_raw = LaunchConfiguration("sim_speed").perform(context).strip()
    max_allowed_rtf_raw = LaunchConfiguration("max_allowed_rtf").perform(context).strip()
    max_allowed_rtf = 0.0
    if max_allowed_rtf_raw:
        try:
            max_allowed_rtf = float(max_allowed_rtf_raw)
        except ValueError as exc:
            raise RuntimeError(f"invalid max_allowed_rtf '{max_allowed_rtf_raw}' (must be >= 0)") from exc
    if not math.isfinite(max_allowed_rtf) or max_allowed_rtf < 0.0:
        raise RuntimeError(f"invalid max_allowed_rtf '{max_allowed_rtf_raw}' (must be >= 0)")
    wait_for_unpause = LaunchConfiguration("wait_for_unpause").perform(context).strip().lower() == "true"
    realism_arg = LaunchConfiguration("realism").perform(context).strip().lower()
    use_sim_time_clock = clock_mode != "wall"
    lockstep_enabled = clock_mode == "lockstep"
    target_rtf: float | None = None
    if use_sim_time_clock:
        target_rtf = float(sim_speed_raw) if sim_speed_raw else 0.0
        if target_rtf < 0.0:
            raise RuntimeError(f"invalid sim_speed '{sim_speed_raw}' (must be >= 0)")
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
    world_path = _ensure_world_plugins(
        world_path,
        need_sensors=need_sensors,
        need_contact_monitor=True,
        real_time_factor=target_rtf,
    )
    world_name, _ = _read_world_pose_meta(world_path)
    transport_mode = fleet.get("transport_mode", "gzs1")
    use_gzs1 = transport_mode in ("gzs1", "both")
    use_ros2 = transport_mode in ("ros2", "both")
    sim_clock_cfg = fleet.get("sim_clock", {}) or {}
    sim_clock_enabled = bool(sim_clock_cfg.get("enabled", True)) or use_sim_time_clock or wait_for_unpause
    sim_clock_rate_hz = float(sim_clock_cfg.get("rate_hz", 100.0))
    if use_sim_time_clock and clock_mode == "fast_forward" and sim_clock_rate_hz < 500.0:
        sim_clock_rate_hz = 500.0

    start_paused = wait_for_unpause or (clock_mode == "lockstep")
    gz_cmd = ["stdbuf", "-oL", "-eL", "gz", "sim", "-v", "3"]
    if not start_paused:
        gz_cmd.append("-r")
    if headless:
        gz_cmd.extend(["-s", "--headless-rendering"])
    gz_cmd.append(world_path)
    gz_proc = ExecuteProcess(cmd=gz_cmd, output="screen")

    actions = []
    if use_sim_time_clock:
        actions.append(SetEnvironmentVariable("GAZEBO_SIM_USE_SIM_TIME_CLOCK", "1"))
    if lockstep_enabled:
        actions.append(SetEnvironmentVariable("GAZEBO_SIM_LOCKSTEP", "1"))
    if headless:
        actions.append(SetEnvironmentVariable("GAZEBO_SIM_HEADLESS", "1"))
    actions.append(gz_proc)
    if use_ros2:
        # Shared /clock bridge (single authoritative simulation clock for ROS 2 fleet nodes).
        clock_bridge = Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="fleet_clock_bridge",
            arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
            output="screen",
            respawn=True,
            respawn_delay=1.0,
        )
        actions.append(clock_bridge)
    actions.append(
        # Failure isolation: ONLY gz sim server exit shuts down the fleet.
        RegisterEventHandler(
            OnProcessExit(
                target_action=gz_proc,
                on_exit=[EmitEvent(event=Shutdown(reason="Gazebo server exited"))],
            )
        )
    )

    # Cache generated body_visual_xacro per model stem (e.g. trolley_cart) once for the whole fleet.
    body_vis_cache: dict[str, str] = {}
    tmp_vis_root = tempfile.mkdtemp(prefix="gz_fleet_vis_", dir="/tmp")
    raw_mount_overrides = {
        k: LaunchConfiguration(k).perform(context).strip()
        for k in PROFILE_MOUNT_OVERRIDE_ARGS
    }

    for robot in fleet["robots"]:
        rname = robot["name"]
        model = robot["model"]
        ns = f"/{rname}"
        defaults = _load_robot_defaults(model)
        kin = _load_robot_kinematics(model)
        realism_canonical, realism_ov = _resolve_realism_spec(realism_arg, model) if realism_arg else ("ideal", {})
        if realism_arg:
            print(
                f"[gazebo_sim_fleet] {rname} realism={realism_arg}"
                f"(canonical={realism_canonical},overrides={len(realism_ov)})",
                flush=True,
            )
        xacro_path = os.path.join(MODELS_ROOT, model, f"{model}.urdf.xacro")
        robot_mount_raw = {
            k: v for k, v in raw_mount_overrides.items()
            if v and _xacro_declares_arg(xacro_path, k)
        }
        applied_mounts = apply_profile_mount_overrides(kin, robot_mount_raw)
        if applied_mounts:
            summary = " ".join(f"{k}={v}" for k, v in applied_mounts.items())
            print(f"[gazebo_sim_fleet] {rname} profile_mounts: {summary}", flush=True)
        seeds = robot["sensor_seeds"]
        ports = robot["ports"]
        spawn = robot["spawn"]

        eff_lidar_noise_std = str(realism_ov.get("lidar_noise_std_m") or defaults["lidar_noise_std_m"])
        xacro_args = [
            f"robot_ns:={rname}",
            f"slices_per_rev:={robot['slices_per_rev']}",
            f"watchdog_ms:={defaults['watchdog_ms']}",
            f"lidar_noise_std_m:={eff_lidar_noise_std}",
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
        if realism_ov:
            for opt_arg in OPTIONAL_XACRO_ARGS:
                val = str(realism_ov.get(opt_arg, "") or "").strip()
                if val and opt_arg not in applied_mounts and _xacro_declares_arg(xacro_path, opt_arg):
                    xacro_args.append(f"{opt_arg}:={val}")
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
        disable_cam0 = bool(robot.get("disable_camera_0", False))
        if robot_cameras_on:
            xacro_args.extend(
                [
                    "enable_cameras:=true",
                    f"camera_width:={int(robot.get('camera_width', 1920))}",
                    f"camera_height:={int(robot.get('camera_height', 1080))}",
                    f"camera_fps:={int(robot.get('camera_fps', 30))}",
                ]
            )
            if disable_cam0 and _xacro_declares_arg(xacro_path, "enable_camera_0"):
                xacro_args.append("enable_camera_0:=false")
            c4_lens = str(robot.get("camera_4_lens", "")).strip()
            if c4_lens and _xacro_declares_arg(xacro_path, "camera_4_lens"):
                if c4_lens.lower() not in ("default", "measured_1230", "measured_1231"):
                    raise ValueError(
                        f"unsupported camera_4_lens {c4_lens!r} for robot {rname!r} "
                        "(expected default|measured_1230|measured_1231)"
                    )
                xacro_args.append(f"camera_4_lens:={c4_lens.lower()}")
            c4_tilt = str(robot.get("camera_4_tilt_deg", "")).strip()
            if c4_tilt and _xacro_declares_arg(xacro_path, "camera_4_tilt_deg"):
                try:
                    c4_tilt_val = float(c4_tilt)
                except ValueError as exc:
                    raise ValueError(f"invalid camera_4_tilt_deg {c4_tilt!r} for robot {rname!r}") from exc
                if not math.isfinite(c4_tilt_val) or c4_tilt_val < -10.0 or c4_tilt_val > 85.0:
                    raise ValueError(f"camera_4_tilt_deg {c4_tilt!r} out of range [-10, 85] for robot {rname!r}")
                xacro_args.append(f"camera_4_tilt_deg:={c4_tilt}")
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
        for k, v in applied_mounts.items():
            xacro_args.append(f"{k}:={v}")
        if _xacro_declares_arg(xacro_path, "lidar_0_turn_seam_deg"):
            r_seam_mode = str(robot.get("lidar_turn_seam", robot.get("lidar_0_turn_seam_deg", ""))).strip()
            r_is_cart = model == "trolley_cart"
            r_l0 = kin.get("lidar_0") or {}
            r_cut_l = float(robot.get("lidar_cut_left_deg", 24.0 if r_is_cart else 0.0))
            r_cut_r = float(robot.get("lidar_cut_right_deg", 0.0))
            r_preset_seam = str(realism_ov.get("lidar_0_turn_seam_deg", "")).strip()
            r_seam_deg, r_seam_label = resolve_lidar_turn_seam_deg(
                r_seam_mode,
                preset_seam_deg=r_preset_seam,
                cut_left_deg=r_cut_l,
                cut_right_deg=r_cut_r,
                upside_down=bool(r_l0.get("upside_down", r_is_cart)),
                num_beams=int(r_l0.get("beams", 2160 if r_is_cart else 360)),
            )
            if not r_is_cart and not r_seam_deg:
                r_seam_label = "default"
            print(f"[gazebo_sim_fleet] {rname} lidar_0_turn_seam={r_seam_label}", flush=True)
            if r_seam_deg:
                xacro_args = [a for a in xacro_args if not a.startswith("lidar_0_turn_seam_deg:=")]
                xacro_args.append(f"lidar_0_turn_seam_deg:={r_seam_deg}")
            else:
                xacro_args = [a for a in xacro_args if not a.startswith("lidar_0_turn_seam_deg:=")]

        xacro_cmd = ["xacro", " ", xacro_path]
        for item in xacro_args:
            xacro_cmd.extend([" ", shlex.quote(item) if any(c.isspace() for c in item) else item])
        robot_description = ParameterValue(Command(xacro_cmd), value_type=str)

        rsp_node = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {
                    "robot_description": robot_description,
                    "use_sim_time": use_ros2,
                    "frame_prefix": f"{rname}/",
                }
            ],
            output="screen",
            respawn=use_ros2,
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

        embed_imu_in_bridge = use_gzs1 and not use_ros2
        bridge_args = []
        bridge_remaps = []
        if not embed_imu_in_bridge:
            bridge_args.append(f"{ns}/imu/raw@sensor_msgs/msg/Imu[gz.msgs.IMU")
            bridge_remaps.append((f"{ns}/imu/raw", f"{ns}/imu_raw"))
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
                    img_t = f"{ns}{cam.topic}"
                    info_t = f"{ns}{_camera_info_topic_for(cam.topic)}"
                    bridge_args.append(f"{img_t}@sensor_msgs/msg/Image[gz.msgs.Image")
                    bridge_args.append(f"{info_t}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo")

        imu_out_topic = f"{ns}/imu"
        imu_params = build_imu_params(
            defaults,
            seeds,
            str(defaults["imu_latency_s"]),
            use_sim_time_stamp=use_ros2 or use_sim_time_clock,
            use_sim_time_clock=use_sim_time_clock,
            frame_prefix=f"{rname}/",
            robot=model,
            kinematics=kin,
            sensor_opts=realism_ov if realism_ov else None,
        )
        imu_params.update(
            {
                "raw_topic": f"{ns}/imu_raw",
                "out_topic": imu_out_topic,
                "fault_topic": f"{ns}/fault/imu",
                "reset_topic": f"{ns}/reset",
                "wheel_state_gz_topic": f"{ns}/wheel_state",
            }
        )
        if kin.get("gz_lift_state_topic"):
            imu_params["lift_state_gz_topic"] = f"/model/{rname}/lift_joint_state"

        group_nodes = [PushRosNamespace(rname), rsp_node, spawn_node]
        if bridge_args:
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
            group_nodes.append(gz_sensor_bridge)
        if not embed_imu_in_bridge:
            imu_node = Node(
                package="gazebo_sim_bridge",
                executable="imu_noise_delay_node",
                parameters=[imu_params],
                output="screen",
                respawn=True,
                respawn_delay=1.0,
            )
            group_nodes.append(imu_node)
        if not use_ros2:
            actions.extend(
                build_rsp_shutdown_handler(
                    spawn_node,
                    rsp_node,
                    RegisterEventHandler=RegisterEventHandler,
                    OnProcessExit=OnProcessExit,
                    EmitEvent=EmitEvent,
                )
            )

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
                    "--range-sweep-jitter-std-m", "0.0" if zero_lidar_noise else str(lspec.get("range_sweep_jitter_std_m", 0.0)),
                    "--range-bias-rw-std", "0.0" if zero_lidar_noise else str(lspec["range_bias_rw_std"]),
                    "--range-bias-corr-time-s", str(lspec.get("range_bias_corr_time_s", 120.0)),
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
                if use_sim_time_clock:
                    cmd.append("--use-sim-time-clock")
                if use_ros2:
                    cmd.extend(["--ros2-alias-topic", ros2_alias])
                group_nodes.append(ExecuteProcess(cmd=cmd, output="screen"))

        if use_gzs1:
            gripper_state_port = int(ports.get("gripper_state", int(ports["wheel_state"]) + 34))
            gripper_cmd_port = int(ports.get("gripper_cmd", int(ports["wheel_state"]) + 35))
            lidar_rate_hz = float(
                kin.get("lidar_scan_rate_hz")
                or (kin.get("lidar_0") or {}).get("rate_hz")
                or (15.0 if model == "lifter_amr" else (9.895 if model == "trolley_cart" else 5.0))
            )
            lidar_nom_period_s = 1.0 / max(1.0, lidar_rate_hz)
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
                "imu_uses_sim_time_stamp": use_ros2 or use_sim_time_clock,
                "imu_rate_scaled_upstream": not (use_ros2 or use_sim_time_clock),
                "use_sim_time_clock": use_sim_time_clock,
                "lockstep_enabled": lockstep_enabled and (int(robot.get("index", 0)) == 0),
                "wait_for_unpause": wait_for_unpause and (int(robot.get("index", 0)) == 0),
                "target_real_time_factor": float(target_rtf) if target_rtf is not None else 1.0,
                "max_allowed_rtf": max_allowed_rtf,
                "lidar_nominal_period_s": lidar_nom_period_s,
                "step_dt_ns": 1000000,
                "world_name": world_name,
                "enable_arm": bool(robot["enable_arm"]),
                "enable_gripper": robot_gripper_on,
                "enable_sim_clock": sim_clock_enabled,
                "sim_clock_rate_hz": sim_clock_rate_hz,
                "enable_depth": bool(robot["enable_depth"]),
                "enable_depth_0": kin["front_depth"]["present"],
                "enable_depth_1": kin["back_depth"]["present"],
                "enable_cameras": robot_cameras_on,
                "enable_camera_0": robot_cameras_on and len(kin["cameras"]) >= 1 and (not (disable_cam0 and int(kin["cameras"][0].device_id) == 0)),
                "enable_camera_1": robot_cameras_on and len(kin["cameras"]) >= 2,
                "camera_width_px": int(robot.get("camera_width", 1920)),
                "camera_height_px": int(robot.get("camera_height", 1080)),
                "camera_rate_hz": float(robot.get("camera_fps", 30)),
                "default_watchdog_ms": int(defaults["watchdog_ms"]),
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
                nom_map = kin.get("camera_nominal_exposure_absolute") or {}
                lat_map = kin.get("camera_delivery_latency_s") or {}
                cam0 = kin["cameras"][0]
                link_params["camera0_device_id"] = int(cam0.device_id)
                link_params["camera0_topic"] = cam0.topic
                link_params["camera0_nominal_exposure_absolute"] = int(nom_map.get(cam0.sensor_id, 157))
                link_params["camera0_delivery_latency_s"] = float(lat_map.get(cam0.sensor_id, 0.0))
                if realism_ov:
                    link_params["camera0_rate_min_hz"] = float(realism_ov.get("camera0_rate_min_hz", 0.0) or 0.0)
                    link_params["camera0_rate_max_hz"] = float(realism_ov.get("camera0_rate_max_hz", 0.0) or 0.0)
                    link_params["camera0_extra_latency_min_s"] = float(realism_ov.get("camera0_extra_latency_min_s", 0.0) or 0.0)
                    link_params["camera0_extra_latency_max_s"] = float(realism_ov.get("camera0_extra_latency_max_s", 0.0) or 0.0)
                    link_params["camera_delivery_seed"] = int(seeds["camera_0"])
                if len(kin["cameras"]) >= 2:
                    cam1 = kin["cameras"][1]
                    link_params["camera1_device_id"] = int(cam1.device_id)
                    link_params["camera1_topic"] = cam1.topic
                    link_params["camera1_nominal_exposure_absolute"] = int(nom_map.get(cam1.sensor_id, 157))
                    link_params["camera1_delivery_latency_s"] = float(lat_map.get(cam1.sensor_id, 0.0))
                    if realism_ov:
                        link_params["camera1_rate_min_hz"] = float(realism_ov.get("camera1_rate_min_hz", 0.0) or 0.0)
                        link_params["camera1_rate_max_hz"] = float(realism_ov.get("camera1_rate_max_hz", 0.0) or 0.0)
                        link_params["camera1_extra_latency_min_s"] = float(realism_ov.get("camera1_extra_latency_min_s", 0.0) or 0.0)
                        link_params["camera1_extra_latency_max_s"] = float(realism_ov.get("camera1_extra_latency_max_s", 0.0) or 0.0)
            if embed_imu_in_bridge:
                link_params["embed_imu"] = True
                link_params.update(imu_params)
                link_params["raw_gz_topic"] = f"{ns}/imu/raw"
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
                        watchdog_ms=int(defaults["watchdog_ms"]),
                        publish_tf=True,
                        enable_arm=bool(robot["enable_arm"]),
                        enable_gripper=robot_gripper_on,
                        use_sim_time_clock=use_sim_time_clock,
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
            DeclareLaunchArgument("clock_mode", default_value="wall"),
            DeclareLaunchArgument("sim_speed", default_value=""),
            DeclareLaunchArgument("max_allowed_rtf", default_value="0.0"),
            DeclareLaunchArgument("wait_for_unpause", default_value="false"),
            DeclareLaunchArgument("realism", default_value=""),
            *(DeclareLaunchArgument(k, default_value="") for k in PROFILE_MOUNT_OVERRIDE_ARGS),
            OpaqueFunction(function=_build_fleet_actions),
        ]
    )
