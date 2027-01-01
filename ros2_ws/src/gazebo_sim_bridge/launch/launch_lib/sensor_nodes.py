"""Sensor option resolution and ROS 2 node builders for IMU, GPU LiDAR, depth, and cameras."""

import math
import os
import re

import yaml

from launch_lib.model_loader import (
    camera_info_topic_for,
    resolve_d455_min_depth_m,
    xacro_arg_default,
    xacro_declares_arg,
)
from launch_lib.sensor_registry import (
    get_depth_camera_display_name,
    get_swappable_lidar_presets,
    get_swappable_wrist_camera_presets,
    is_gpu_only_depth_camera,
    normalize_wrist_camera_model,
    resolve_depth_camera,
)
from launch_lib.world_setup import resolve_bridge_script
from launch_lib.xacro_spawn import resolve_lidar_turn_seam_deg

_ASCII_DIGITS_RE = re.compile(r"^[0-9]+$")
_MAX_DEPTH_WIDTH = 4096
_MAX_DEPTH_HEIGHT = 2048
_MAX_DEPTH_PIXELS = 4194304


def resolve_arg(context, name: str, fallback: str, LaunchConfiguration) -> str:
    val = LaunchConfiguration(name).perform(context).strip()
    return fallback if (not val or val == "auto") else val


def _read_optional_arg(context, name: str, LaunchConfiguration) -> str:
    try:
        return LaunchConfiguration(name).perform(context).strip()
    except KeyError:
        return ""


def _resolve_bool_alias(context, neutral: str, legacy: str, LaunchConfiguration) -> bool:
    n_val = _read_optional_arg(context, neutral, LaunchConfiguration).lower()
    if n_val in ("true", "false"):
        return n_val == "true"
    return LaunchConfiguration(legacy).perform(context).strip().lower() == "true"


def _resolve_str_alias(context, neutral: str, legacy: str, fallback: str, LaunchConfiguration) -> str:
    n_val = _read_optional_arg(context, neutral, LaunchConfiguration)
    if n_val:
        return n_val
    return LaunchConfiguration(legacy).perform(context).strip() or fallback


def _resolve_realism_alias(
    context, neutral: str, legacy: str, fallback: str, realism_overrides: dict[str, str], LaunchConfiguration
) -> str:
    n_val = _read_optional_arg(context, neutral, LaunchConfiguration)
    if n_val and n_val != "auto":
        return n_val
    return _resolve_with_realism(context, legacy, fallback, realism_overrides, LaunchConfiguration)


def _resolve_realism_spec(level: str, robot: str) -> tuple[str, dict[str, str]]:
    token = (level or "").strip().lower()
    if not token:
        return "ideal", {}
    candidates = (
        os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "config", "realism_presets.yaml")),
        "/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/config/realism_presets.yaml",
    )
    yaml_path = next((p for p in candidates if os.path.isfile(p)), None)
    if yaml_path is None:
        raise RuntimeError(f"realism_presets.yaml not found for realism='{level}'")
    with open(yaml_path, encoding="utf-8") as fh:
        doc = yaml.safe_load(fh)
    if not isinstance(doc, dict) or "presets" not in doc:
        raise RuntimeError(f"invalid realism_presets.yaml at '{yaml_path}'")
    aliases = doc.get("aliases") or {}
    canonical = str(aliases.get(token, token))
    if canonical not in doc["presets"]:
        valid = sorted(set(doc["presets"].keys()) | set(aliases.keys()))
        raise RuntimeError(f"invalid realism '{level}' (expected: {', '.join(valid)})")
    spec = doc["presets"][canonical]
    merged: dict[str, str] = {}
    for section in ("lidar", "imu", "depth"):
        for k, v in (spec.get(section) or {}).items():
            merged[str(k)] = str(v)
    for k, v in ((spec.get("robot_overrides") or {}).get(robot) or {}).items():
        merged[str(k)] = str(v)
    return canonical, merged


def _load_realism_overrides(level: str, robot: str) -> dict[str, str]:
    _, merged = _resolve_realism_spec(level, robot)
    return merged


def _resolve_with_realism(context, name: str, fallback: str, realism_ov: dict[str, str], LaunchConfiguration) -> str:
    val = LaunchConfiguration(name).perform(context).strip()
    if val and val != "auto":
        return val
    if name in realism_ov and realism_ov[name]:
        return realism_ov[name]
    return fallback


def resolve_sensor_options(
    context,
    robot: str,
    defaults: dict,
    kinematics: dict,
    pose_spec: dict[str, float],
    use_gzs1: bool,
    *,
    LaunchConfiguration,
) -> dict:
    """Resolve and validate depth, camera, LiDAR, IMU, and spawn-related launch arguments."""
    enable_sim_clock = LaunchConfiguration("enable_sim_clock").perform(context).strip().lower() == "true"
    wait_for_unpause = _read_optional_arg(context, "wait_for_unpause", LaunchConfiguration).strip().lower() == "true"
    clock_mode = (_read_optional_arg(context, "clock_mode", LaunchConfiguration) or "wall").strip().lower()
    if clock_mode not in ("wall", "fast_forward", "lockstep"):
        raise RuntimeError(f"invalid clock_mode '{clock_mode}' (expected wall|fast_forward|lockstep)")
    sim_speed_raw = _read_optional_arg(context, "sim_speed", LaunchConfiguration).strip()
    max_allowed_rtf_raw = _read_optional_arg(context, "max_allowed_rtf", LaunchConfiguration).strip()
    max_allowed_rtf = 0.0
    if max_allowed_rtf_raw:
        try:
            max_allowed_rtf = float(max_allowed_rtf_raw)
        except ValueError as exc:
            raise RuntimeError(f"invalid max_allowed_rtf '{max_allowed_rtf_raw}' (expected finite float >= 0)") from exc
        if not math.isfinite(max_allowed_rtf) or max_allowed_rtf < 0.0:
            raise RuntimeError(f"invalid max_allowed_rtf '{max_allowed_rtf_raw}' (expected finite float >= 0)")
    step_dt_ns_raw = _read_optional_arg(context, "step_dt_ns", LaunchConfiguration).strip() or "1000000"
    if not _ASCII_DIGITS_RE.fullmatch(step_dt_ns_raw) or int(step_dt_ns_raw, 10) <= 0:
        raise RuntimeError(f"invalid step_dt_ns '{step_dt_ns_raw}' (expected positive integer)")
    step_dt_ns = int(step_dt_ns_raw, 10)
    use_sim_time_clock = clock_mode in ("fast_forward", "lockstep")
    lockstep_enabled = clock_mode == "lockstep"
    if use_sim_time_clock or wait_for_unpause:
        enable_sim_clock = True
    target_real_time_factor: float | None = None
    if clock_mode == "lockstep":
        target_real_time_factor = 0.0
    elif clock_mode == "fast_forward":
        if not sim_speed_raw:
            target_real_time_factor = 0.0
        else:
            try:
                target_real_time_factor = float(sim_speed_raw)
            except ValueError as exc:
                raise RuntimeError(f"invalid sim_speed '{sim_speed_raw}' (expected finite float >= 0)") from exc
            if not math.isfinite(target_real_time_factor) or target_real_time_factor < 0.0:
                raise RuntimeError(f"invalid sim_speed '{sim_speed_raw}' (expected finite float >= 0)")
    elif sim_speed_raw:
        try:
            wall_spd = float(sim_speed_raw)
        except ValueError as exc:
            raise RuntimeError(f"invalid sim_speed '{sim_speed_raw}' (expected finite float >= 0)") from exc
        if not math.isfinite(wall_spd) or wall_spd < 0.0:
            raise RuntimeError(f"invalid sim_speed '{sim_speed_raw}' (expected finite float >= 0)")
        if abs(wall_spd - 1.0) > 1e-9:
            raise RuntimeError("sim_speed != 1.0 requires clock_mode:=fast_forward")
    enable_depth = LaunchConfiguration("enable_depth").perform(context).strip().lower() == "true"
    enable_gpu_depth_raw = LaunchConfiguration("enable_gpu_depth").perform(context).strip().lower()
    if enable_gpu_depth_raw not in ("", "false", "true"):
        raise RuntimeError(f"invalid enable_gpu_depth '{enable_gpu_depth_raw}' (expected true|false)")
    enable_gpu_depth = enable_gpu_depth_raw == "true"
    depth_mode = LaunchConfiguration("depth_mode").perform(context).strip().lower() or "auto"
    if depth_mode not in ("auto", "cpu", "gpu"):
        raise RuntimeError(f"invalid depth_mode '{depth_mode}' (expected cpu|gpu|auto)")
    if enable_gpu_depth and depth_mode == "cpu":
        raise RuntimeError("enable_gpu_depth:=true conflicts with depth_mode:=cpu")

    enable_cameras = LaunchConfiguration("enable_cameras").perform(context).strip().lower() == "true"
    enable_camera_0 = _read_optional_arg(context, "enable_camera_0", LaunchConfiguration).lower() != "false"
    enable_camera_4 = _read_optional_arg(context, "enable_camera_4", LaunchConfiguration).lower() != "false"
    camera_width = resolve_arg(context, "camera_width", str(kinematics["default_camera_width"]), LaunchConfiguration)
    camera_height = resolve_arg(context, "camera_height", str(kinematics["default_camera_height"]), LaunchConfiguration)
    camera_fps = LaunchConfiguration("camera_fps").perform(context).strip() or "30"
    publish_odom_tf = LaunchConfiguration("publish_odom_tf").perform(context).strip().lower() != "false"

    enable_d455_full = _resolve_bool_alias(context, "enable_rgbd_full_streams", "enable_d455_full_streams", LaunchConfiguration)
    f_color = enable_d455_full or _resolve_bool_alias(context, "enable_front_rgbd_color", "enable_front_d455_color", LaunchConfiguration)
    f_depth = enable_d455_full or _resolve_bool_alias(context, "enable_front_rgbd_depth", "enable_front_d455_depth", LaunchConfiguration)
    f_aligned = enable_d455_full or _resolve_bool_alias(context, "enable_front_rgbd_aligned_depth", "enable_front_d455_aligned_depth", LaunchConfiguration)
    f_pc = enable_d455_full or _resolve_bool_alias(context, "enable_front_rgbd_pointcloud", "enable_front_d455_pointcloud", LaunchConfiguration)
    f_infra = enable_d455_full or _resolve_bool_alias(context, "enable_front_rgbd_infra", "enable_front_d455_infra", LaunchConfiguration)
    f_imu = _resolve_bool_alias(context, "enable_front_rgbd_imu", "enable_front_d455_imu", LaunchConfiguration)

    b_color = enable_d455_full or _resolve_bool_alias(context, "enable_back_rgbd_color", "enable_back_d455_color", LaunchConfiguration)
    b_depth = enable_d455_full or _resolve_bool_alias(context, "enable_back_rgbd_depth", "enable_back_d455_depth", LaunchConfiguration)
    b_aligned = enable_d455_full or _resolve_bool_alias(context, "enable_back_rgbd_aligned_depth", "enable_back_d455_aligned_depth", LaunchConfiguration)
    b_pc = enable_d455_full or _resolve_bool_alias(context, "enable_back_rgbd_pointcloud", "enable_back_d455_pointcloud", LaunchConfiguration)
    b_infra = enable_d455_full or _resolve_bool_alias(context, "enable_back_rgbd_infra", "enable_back_d455_infra", LaunchConfiguration)
    b_imu = _resolve_bool_alias(context, "enable_back_rgbd_imu", "enable_back_d455_imu", LaunchConfiguration)
    enable_wt901_imu = LaunchConfiguration("enable_wt901_imu").perform(context).strip().lower() != "false"

    d455_depth_w_raw = _resolve_str_alias(context, "rgbd_depth_width", "d455_depth_width", "848", LaunchConfiguration)
    d455_depth_h_raw = _resolve_str_alias(context, "rgbd_depth_height", "d455_depth_height", "480", LaunchConfiguration)
    if not _ASCII_DIGITS_RE.fullmatch(d455_depth_w_raw) or not _ASCII_DIGITS_RE.fullmatch(d455_depth_h_raw):
        raise RuntimeError(f"invalid depth dimensions {d455_depth_w_raw!r}x{d455_depth_h_raw!r}")
    d455_depth_w_int = int(d455_depth_w_raw, 10)
    d455_depth_h_int = int(d455_depth_h_raw, 10)
    if (
        d455_depth_w_int <= 0
        or d455_depth_w_int > _MAX_DEPTH_WIDTH
        or d455_depth_h_int <= 0
        or d455_depth_h_int > _MAX_DEPTH_HEIGHT
        or d455_depth_w_int * d455_depth_h_int > _MAX_DEPTH_PIXELS
    ):
        raise RuntimeError(
            f"unsupported depth dimensions {d455_depth_w_int}x{d455_depth_h_int} "
            f"(expected 1..{_MAX_DEPTH_WIDTH} x 1..{_MAX_DEPTH_HEIGHT} with pixels <= {_MAX_DEPTH_PIXELS})"
        )

    depth_source = LaunchConfiguration("depth_source").perform(context).strip().lower() or "analytic"
    if depth_source not in ("analytic", "rgbd", "stereo_depth", "d455", "realsense"):
        raise RuntimeError("depth_source must be analytic, rgbd, stereo_depth, d455, or realsense")
    is_rendered_depth = depth_source in ("rgbd", "stereo_depth", "d455", "realsense")
    if depth_mode == "cpu" and is_rendered_depth:
        raise RuntimeError(f"depth_mode:=cpu conflicts with depth_source:={depth_source}")
    if enable_gpu_depth:
        enable_depth = True
        if not is_rendered_depth:
            depth_source = "d455"
            is_rendered_depth = True
    elif depth_mode == "gpu" and enable_depth and not is_rendered_depth:
        depth_source = "d455"
        is_rendered_depth = True

    wrist_camera_model = normalize_wrist_camera_model(
        LaunchConfiguration("wrist_camera_model").perform(context)
    )
    front_depth_cfg = kinematics["front_depth"]
    back_depth_cfg = kinematics["back_depth"]
    if enable_depth and not kinematics["has_depth"]:
        raise RuntimeError(f"enable_depth:=true requires a depth-capable robot model (robot '{robot}' has no depth sensors)")
    eff_front_model = wrist_camera_model or front_depth_cfg.get("model")
    is_gpu_only_depth = bool(kinematics.get("gpu_only_depth", False)) or (
        front_depth_cfg["present"]
        and not back_depth_cfg["present"]
        and is_gpu_only_depth_camera(eff_front_model)
    )
    if enable_depth and is_gpu_only_depth and not is_rendered_depth:
        if depth_mode == "cpu":
            cam_label = get_depth_camera_display_name(eff_front_model)
            raise RuntimeError(
                f"robot '{robot}' uses {cam_label} GPU depth only (no analytic CPU depth); omit depth_mode:=cpu"
            )
        depth_source = "realsense"
        is_rendered_depth = True
    if is_rendered_depth:
        if not (enable_depth and kinematics["has_depth"]):
            raise RuntimeError(f"depth_source:={depth_source} requires enable_depth:=true and a depth-capable robot model")
        f_depth = f_depth or front_depth_cfg["present"]
        b_depth = b_depth or back_depth_cfg["present"]
    if f_aligned:
        f_depth = True
        f_color = True
    if f_pc:
        f_depth = True
    if b_aligned:
        b_depth = True
        b_color = True
    if b_pc:
        b_depth = True

    lidar_backend = LaunchConfiguration("lidar_backend").perform(context).strip().lower() or "swept"
    if lidar_backend not in ("swept", "gpu_lidar"):
        raise RuntimeError(f"invalid lidar_backend '{lidar_backend}' (expected swept|gpu_lidar)")
    gpu_lidar_sub_sweeps_raw = LaunchConfiguration("gpu_lidar_sub_sweeps").perform(context).strip() or "10"
    if not _ASCII_DIGITS_RE.fullmatch(gpu_lidar_sub_sweeps_raw) or int(gpu_lidar_sub_sweeps_raw, 10) < 1:
        raise RuntimeError(f"invalid gpu_lidar_sub_sweeps '{gpu_lidar_sub_sweeps_raw}' (expected integer >= 1)")

    lift_h_str = resolve_arg(context, "initial_lift_height_m", f"{pose_spec.get('lift_height_m', 0.0):.4f}", LaunchConfiguration)
    initial_lift_h = float(lift_h_str)
    if not math.isfinite(initial_lift_h) or initial_lift_h < 0.0:
        raise RuntimeError(f"invalid initial_lift_height_m '{lift_h_str}'")

    any_d455_gpu_stream = kinematics["has_depth"] and (f_color or f_depth or f_infra or b_color or b_depth or b_infra)
    enabled_robot_cameras = [
        cam
        for cam in kinematics["cameras"]
        if (cam.device_id != 0 or enable_camera_0) and (cam.device_id != 4 or enable_camera_4)
    ]
    any_robot_camera_stream = kinematics["has_cameras"] and enable_cameras and bool(enabled_robot_cameras)
    use_gpu_lidar = lidar_backend == "gpu_lidar"
    enable_bumper_contact = LaunchConfiguration("enable_bumper_contact").perform(context).strip().lower() == "true"
    realism = LaunchConfiguration("realism").perform(context).strip().lower()
    realism_canonical, realism_ov = _resolve_realism_spec(realism, robot)

    return {
        "realism": realism,
        "realism_canonical": realism_canonical,
        "realism_overrides": realism_ov,
        "wrist_camera_model": wrist_camera_model,
        "enable_sim_clock": enable_sim_clock,
        "wait_for_unpause": wait_for_unpause,
        "clock_mode": clock_mode,
        "use_sim_time_clock": use_sim_time_clock,
        "lockstep_enabled": lockstep_enabled,
        "target_real_time_factor": target_real_time_factor,
        "max_allowed_rtf": max_allowed_rtf,
        "step_dt_ns": step_dt_ns,
        "enable_depth": enable_depth,
        "depth_source": depth_source,
        "is_rendered_depth": is_rendered_depth,
        "enable_cameras": enable_cameras,
        "enable_camera_0": enable_camera_0,
        "enable_camera_4": enable_camera_4,
        "camera_width": camera_width,
        "camera_height": camera_height,
        "camera_fps": camera_fps,
        "camera0_rate_min_hz": float(_resolve_with_realism(context, "camera0_rate_min_hz", "0.0", realism_ov, LaunchConfiguration)),
        "camera0_rate_max_hz": float(_resolve_with_realism(context, "camera0_rate_max_hz", "0.0", realism_ov, LaunchConfiguration)),
        "camera0_extra_latency_min_s": float(_resolve_with_realism(context, "camera0_extra_latency_min_s", "0.0", realism_ov, LaunchConfiguration)),
        "camera0_extra_latency_max_s": float(_resolve_with_realism(context, "camera0_extra_latency_max_s", "0.0", realism_ov, LaunchConfiguration)),
        "camera1_rate_min_hz": float(_resolve_with_realism(context, "camera1_rate_min_hz", "0.0", realism_ov, LaunchConfiguration)),
        "camera1_rate_max_hz": float(_resolve_with_realism(context, "camera1_rate_max_hz", "0.0", realism_ov, LaunchConfiguration)),
        "camera1_extra_latency_min_s": float(_resolve_with_realism(context, "camera1_extra_latency_min_s", "0.0", realism_ov, LaunchConfiguration)),
        "camera1_extra_latency_max_s": float(_resolve_with_realism(context, "camera1_extra_latency_max_s", "0.0", realism_ov, LaunchConfiguration)),
        "camera_delivery_seed": int(_read_optional_arg(context, "sim_seed", LaunchConfiguration) or "0"),
        "publish_odom_tf": publish_odom_tf,
        "f_color": f_color,
        "f_depth": f_depth,
        "f_aligned": f_aligned,
        "f_pc": f_pc,
        "f_infra": f_infra,
        "f_imu": f_imu,
        "b_color": b_color,
        "b_depth": b_depth,
        "b_aligned": b_aligned,
        "b_pc": b_pc,
        "b_infra": b_infra,
        "b_imu": b_imu,
        "enable_wt901_imu": enable_wt901_imu,
        "d455_depth_w_int": d455_depth_w_int,
        "d455_depth_h_int": d455_depth_h_int,
        "d455_depth_w": str(d455_depth_w_int),
        "d455_depth_h": str(d455_depth_h_int),
        "d455_depth_fps": _resolve_str_alias(context, "rgbd_depth_fps", "d455_depth_fps", "30", LaunchConfiguration),
        "d455_color_w": _resolve_str_alias(context, "rgbd_color_width", "d455_color_width", "848", LaunchConfiguration),
        "d455_color_h": _resolve_str_alias(context, "rgbd_color_height", "d455_color_height", "480", LaunchConfiguration),
        "d455_color_fps": _resolve_str_alias(context, "rgbd_color_fps", "d455_color_fps", "30", LaunchConfiguration),
        "d455_subpixel_rms_px": float(
            _resolve_realism_alias(
                context,
                "rgbd_subpixel_rms_px",
                "d455_subpixel_rms_px",
                str((resolve_depth_camera(eff_front_model) or {}).get("default_subpixel_rms_px", 0.08)),
                realism_ov,
                LaunchConfiguration,
            )
        ),
        "d455_edge_dropout_prob": float(
            _resolve_realism_alias(context, "rgbd_edge_dropout_prob", "d455_edge_dropout_prob", "0.0", realism_ov, LaunchConfiguration)
        ),
        "d455_edge_flying_pixel_prob": float(
            _resolve_realism_alias(context, "rgbd_edge_flying_pixel_prob", "d455_edge_flying_pixel_prob", "0.0", realism_ov, LaunchConfiguration)
        ),
        "d455_edge_jump_m": float(
            _resolve_realism_alias(context, "rgbd_edge_jump_m", "d455_edge_jump_m", "0.15", realism_ov, LaunchConfiguration)
        ),
        "d455_edge_noise_std_m": float(
            _resolve_realism_alias(context, "rgbd_edge_noise_std_m", "d455_edge_noise_std_m", "0.0", realism_ov, LaunchConfiguration)
        ),
        "d455_glare_dropout_prob": float(
            _resolve_realism_alias(context, "rgbd_glare_dropout_prob", "d455_glare_dropout_prob", "0.0", realism_ov, LaunchConfiguration)
        ),
        "d455_far_dropout_prob": float(
            _resolve_realism_alias(context, "rgbd_far_dropout_prob", "d455_far_dropout_prob", "0.0", realism_ov, LaunchConfiguration)
        ),
        "any_d455_gpu_stream": any_d455_gpu_stream,
        "any_robot_camera_stream": any_robot_camera_stream,
        "use_gpu_lidar": use_gpu_lidar,
        "gpu_lidar_sub_sweeps": int(gpu_lidar_sub_sweeps_raw, 10),
        "enable_bumper_contact": enable_bumper_contact,
        "need_sensors_plugin": any_d455_gpu_stream or any_robot_camera_stream or use_gpu_lidar,
        "enable_lidar_1": resolve_arg(context, "enable_lidar_1", defaults["enable_lidar_1"], LaunchConfiguration),
        "enable_arm": resolve_arg(context, "enable_arm", defaults["enable_arm"], LaunchConfiguration),
        "enable_gripper": resolve_arg(context, "enable_gripper", defaults["enable_gripper"], LaunchConfiguration),
        "imu_latency_s": resolve_arg(context, "imu_latency_s", defaults["imu_latency_s"], LaunchConfiguration),
        "imu_vib_accel_per_mps": float(
            _resolve_with_realism(context, "imu_vib_accel_per_mps", str(defaults.get("imu_vib_accel_per_mps", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_vib_gyro_per_mps": float(
            _resolve_with_realism(context, "imu_vib_gyro_per_mps", str(defaults.get("imu_vib_gyro_per_mps", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_vib_accel_axis_scale": _resolve_with_realism(
            context, "imu_vib_accel_axis_scale", str(defaults.get("imu_vib_accel_axis_scale", "1.0,1.0,1.0")), realism_ov, LaunchConfiguration
        ),
        "imu_vib_gyro_axis_scale": _resolve_with_realism(
            context, "imu_vib_gyro_axis_scale", str(defaults.get("imu_vib_gyro_axis_scale", "1.0,1.0,1.0")), realism_ov, LaunchConfiguration
        ),
        "imu_vib_accel_ar1_rho": float(
            _resolve_with_realism(context, "imu_vib_accel_ar1_rho", str(defaults.get("imu_vib_accel_ar1_rho", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_vib_gyro_ar1_rho": float(
            _resolve_with_realism(context, "imu_vib_gyro_ar1_rho", str(defaults.get("imu_vib_gyro_ar1_rho", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_vib_lift_accel_mps2": float(
            _resolve_with_realism(context, "imu_vib_lift_accel_mps2", str(defaults.get("imu_vib_lift_accel_mps2", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_vib_lift_accel_axis_scale": _resolve_with_realism(
            context, "imu_vib_lift_accel_axis_scale", str(defaults.get("imu_vib_lift_accel_axis_scale", "1.0,1.0,1.0")), realism_ov, LaunchConfiguration
        ),
        "imu_vib_lift_accel_ar1_rho": float(
            _resolve_with_realism(context, "imu_vib_lift_accel_ar1_rho", str(defaults.get("imu_vib_lift_accel_ar1_rho", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_gyro_bias_zupt_tau_s": float(
            _resolve_with_realism(context, "imu_gyro_bias_zupt_tau_s", str(defaults.get("imu_gyro_bias_zupt_tau_s", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_accel_quant_mps2": float(
            _resolve_with_realism(context, "imu_accel_quant_mps2", str(defaults.get("imu_accel_quant_mps2", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_gyro_quant_rad_s": float(
            _resolve_with_realism(context, "imu_gyro_quant_rad_s", str(defaults.get("imu_gyro_quant_rad_s", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_accel_bias_rw_std": float(
            _resolve_with_realism(context, "imu_accel_bias_rw_std", str(defaults.get("imu_accel_bias_rw_std", 0.001)), realism_ov, LaunchConfiguration)
        ),
        "imu_gyro_bias_rw_std": float(
            _resolve_with_realism(context, "imu_gyro_bias_rw_std", str(defaults.get("imu_gyro_bias_rw_std", 0.0002)), realism_ov, LaunchConfiguration)
        ),
        "imu_accel_bias_rw_bound_mps2": float(
            _resolve_with_realism(context, "imu_accel_bias_rw_bound_mps2", str(defaults.get("imu_accel_bias_rw_bound_mps2", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_gyro_bias_rw_bound_rad_s": float(
            _resolve_with_realism(context, "imu_gyro_bias_rw_bound_rad_s", str(defaults.get("imu_gyro_bias_rw_bound_rad_s", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_accel_bias_init_std_mps2": float(
            _resolve_with_realism(context, "imu_accel_bias_init_std_mps2", str(defaults.get("imu_accel_bias_init_std_mps2", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_gyro_bias_init_std_rad_s": float(
            _resolve_with_realism(context, "imu_gyro_bias_init_std_rad_s", str(defaults.get("imu_gyro_bias_init_std_rad_s", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_delivery_jitter_std_s": float(
            _resolve_with_realism(context, "imu_delivery_jitter_std_s", str(defaults.get("imu_delivery_jitter_std_s", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_dropout_rate_hz": float(
            _resolve_with_realism(context, "imu_dropout_rate_hz", str(defaults.get("imu_dropout_rate_hz", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_dropout_min_s": float(
            _resolve_with_realism(context, "imu_dropout_min_s", str(defaults.get("imu_dropout_min_s", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_dropout_max_s": float(
            _resolve_with_realism(context, "imu_dropout_max_s", str(defaults.get("imu_dropout_max_s", 0.0)), realism_ov, LaunchConfiguration)
        ),
        "imu_accel_noise_std_mps2": float(
            _resolve_with_realism(context, "imu_accel_noise_std_mps2", str(defaults["imu_accel_noise_std_mps2"]), realism_ov, LaunchConfiguration)
        ),
        "imu_gyro_noise_std_rad_s": float(
            _resolve_with_realism(context, "imu_gyro_noise_std_rad_s", str(defaults["imu_gyro_noise_std_rad_s"]), realism_ov, LaunchConfiguration)
        ),
        "watchdog_ms": resolve_arg(context, "watchdog_ms", defaults["watchdog_ms"], LaunchConfiguration),
        "lidar_noise_std_m": _resolve_with_realism(context, "lidar_noise_std_m", defaults["lidar_noise_std_m"], realism_ov, LaunchConfiguration),
        "lidar_noise_per_m": _resolve_with_realism(context, "lidar_noise_per_m", "", realism_ov, LaunchConfiguration),
        "lidar_scan_z_m": LaunchConfiguration("lidar_scan_z_m").perform(context).strip(),
        "slices_per_rev": LaunchConfiguration("slices_per_rev").perform(context),
        "zero_slip": LaunchConfiguration("zero_slip").perform(context),
        "use_slip_map": LaunchConfiguration("use_slip_map").perform(context).strip(),
        "slip_map_uri": LaunchConfiguration("slip_map_uri").perform(context).strip(),
        "unsafe_wd": LaunchConfiguration("unsafe_disable_watchdog_for_red_test").perform(context),
        "bind_host": LaunchConfiguration("bind_host").perform(context),
        "lidar0_ipc_endpoint": LaunchConfiguration("lidar0_ipc_endpoint").perform(context).strip(),
        "lidar1_ipc_endpoint": LaunchConfiguration("lidar1_ipc_endpoint").perform(context).strip(),
        "sim_slot": int(LaunchConfiguration("sim_slot").perform(context).strip() or "0"),
        "camera_advertise_host_slot_ports": (
            LaunchConfiguration("camera_advertise_host_slot_ports").perform(context).strip().lower()
            not in ("false", "0", "no", "off")
        ),
        "wheel_cmd_trace_path": LaunchConfiguration("wheel_cmd_trace_path").perform(context).strip(),
        "initial_lift_h": initial_lift_h,
        "body_visual_xacro": LaunchConfiguration("body_visual_xacro").perform(context).strip(),
    }


def build_imu_params(
    defaults: dict,
    derived_seeds: dict[str, int],
    imu_latency_s: str,
    *,
    use_sim_time_stamp: bool = False,
    use_sim_time_clock: bool = False,
    secondary_output_topic: str = "",
    frame_prefix: str = "",
    raw_gz_topic: str = "",
    robot: str = "",
    kinematics: dict | None = None,
    sensor_opts: dict | None = None,
) -> dict:
    """Build ImuNoiseDelayNode parameter dictionary for standalone or embedded GZS1 hosting."""
    def _opt_float(key: str, default_val: float) -> float:
        if sensor_opts and key in sensor_opts:
            return float(sensor_opts[key])
        return float(defaults.get(key, default_val))

    def _opt_vec3(key: str, default_vec: list[float]) -> list[float]:
        raw = sensor_opts.get(key) if (sensor_opts and key in sensor_opts) else defaults.get(key)
        if isinstance(raw, (list, tuple)) and len(raw) == 3:
            return [float(raw[0]), float(raw[1]), float(raw[2])]
        if isinstance(raw, str) and raw.strip():
            toks = [t for t in re.split(r"[\s,]+", raw.strip()) if t]
            if len(toks) == 3:
                return [float(toks[0]), float(toks[1]), float(toks[2])]
            raise RuntimeError(f"invalid {key}={raw!r} (expected 3 comma/space-separated floats)")
        return list(default_vec)

    vib_accel = _opt_float("imu_vib_accel_per_mps", 0.0)
    vib_gyro = _opt_float("imu_vib_gyro_per_mps", 0.0)
    vib_accel_axis = _opt_vec3("imu_vib_accel_axis_scale", [1.0, 1.0, 1.0])
    vib_gyro_axis = _opt_vec3("imu_vib_gyro_axis_scale", [1.0, 1.0, 1.0])
    vib_accel_ar1_rho = _opt_float("imu_vib_accel_ar1_rho", 0.0)
    vib_gyro_ar1_rho = _opt_float("imu_vib_gyro_ar1_rho", 0.0)
    vib_lift = _opt_float("imu_vib_lift_accel_mps2", 0.0)
    vib_lift_axis = _opt_vec3("imu_vib_lift_accel_axis_scale", [1.0, 1.0, 1.0])
    vib_lift_ar1_rho = _opt_float("imu_vib_lift_accel_ar1_rho", 0.0)
    gyro_bias_zupt_tau_s = _opt_float("imu_gyro_bias_zupt_tau_s", 0.0)
    accel_quant = _opt_float("imu_accel_quant_mps2", defaults["imu_accel_quant_mps2"])
    gyro_quant = _opt_float("imu_gyro_quant_rad_s", defaults["imu_gyro_quant_rad_s"])
    accel_rw = _opt_float("imu_accel_bias_rw_std", defaults["imu_accel_bias_rw_std"])
    gyro_rw = _opt_float("imu_gyro_bias_rw_std", defaults["imu_gyro_bias_rw_std"])
    accel_rw_bound = _opt_float("imu_accel_bias_rw_bound_mps2", defaults.get("imu_accel_bias_rw_bound_mps2", 0.0))
    gyro_rw_bound = _opt_float("imu_gyro_bias_rw_bound_rad_s", defaults.get("imu_gyro_bias_rw_bound_rad_s", 0.0))
    accel_bias_init_std = _opt_float("imu_accel_bias_init_std_mps2", defaults["imu_accel_bias_init_std_mps2"])
    gyro_bias_init_std = _opt_float("imu_gyro_bias_init_std_rad_s", defaults["imu_gyro_bias_init_std_rad_s"])
    delivery_jitter = _opt_float("imu_delivery_jitter_std_s", 0.0)
    dropout_rate_hz = _opt_float("imu_dropout_rate_hz", 0.0)
    dropout_min_s = _opt_float("imu_dropout_min_s", 0.0)
    dropout_max_s = _opt_float("imu_dropout_max_s", 0.0)
    wheel_radius_m = float(kinematics["wheel_radius_m"]) if kinematics else 0.08
    wheel_separation_m = float(kinematics["wheel_separation_m"]) if kinematics else 0.50
    lift_topic = str(kinematics.get("gz_lift_state_topic", "")) if kinematics else ""
    eff_sim_stamp = bool(use_sim_time_stamp) or bool(use_sim_time_clock)
    imu_params = {
        "noise_seed": int(derived_seeds["imu_model"]),
        "jitter_seed": int(derived_seeds["imu_jitter"]),
        "stamp_latency_s": float(imu_latency_s),
        "latency_jitter_s": defaults["imu_latency_jitter_s"],
        "delivery_jitter_std_s": delivery_jitter,
        "dropout_rate_hz": dropout_rate_hz,
        "dropout_min_s": dropout_min_s,
        "dropout_max_s": dropout_max_s,
        "use_sim_time_stamp": eff_sim_stamp,
        "use_sim_time_clock": bool(use_sim_time_clock),
        "host_clock_rate_scale": not eff_sim_stamp,
        "accel_noise_std_mps2": _opt_float("imu_accel_noise_std_mps2", defaults["imu_accel_noise_std_mps2"]),
        "gyro_noise_std_rad_s": _opt_float("imu_gyro_noise_std_rad_s", defaults["imu_gyro_noise_std_rad_s"]),
        "accel_bias_rw_std": accel_rw,
        "gyro_bias_rw_std": gyro_rw,
        "accel_bias_rw_bound_mps2": accel_rw_bound,
        "gyro_bias_rw_bound_rad_s": gyro_rw_bound,
        "accel_bias_init_std_mps2": accel_bias_init_std,
        "gyro_bias_init_std_rad_s": gyro_bias_init_std,
        "accel_bias_m_s2": list(defaults.get("imu_accel_bias_m_s2", [0.0, 0.0, 0.0])),
        "gyro_bias_rad_s": list(defaults.get("imu_gyro_bias_rad_s", [0.0, 0.0, 0.0])),
        "orient_rp_noise_std_rad": defaults["imu_orient_rp_noise_std_rad"],
        "orient_yaw_noise_std_rad": defaults["imu_orient_yaw_noise_std_rad"],
        "orient_yaw_bias_drift": defaults["imu_orient_yaw_bias_drift"],
        "accel_quant_mps2": accel_quant,
        "gyro_quant_rad_s": gyro_quant,
        "reports_orientation": defaults["imu_reports_orientation"],
        "accel_scale": defaults["imu_accel_scale"],
        "gyro_scale": defaults["imu_gyro_scale"],
        "mount_rpy_rad": list(defaults.get("imu_mount_rpy_rad", [0.0, 0.0, 0.0])),
        "vib_accel_per_mps": vib_accel,
        "vib_gyro_per_mps": vib_gyro,
        "vib_accel_axis_scale": vib_accel_axis,
        "vib_gyro_axis_scale": vib_gyro_axis,
        "vib_accel_ar1_rho": vib_accel_ar1_rho,
        "vib_gyro_ar1_rho": vib_gyro_ar1_rho,
        "vib_lift_accel_mps2": vib_lift,
        "vib_lift_accel_axis_scale": vib_lift_axis,
        "vib_lift_accel_ar1_rho": vib_lift_ar1_rho,
        "gyro_bias_zupt_tau_s": gyro_bias_zupt_tau_s,
        "wheel_state_gz_topic": "/gazebo_sim/wheel_state",
        "lift_state_gz_topic": lift_topic,
        "wheel_radius_m": wheel_radius_m,
        "wheel_separation_m": wheel_separation_m,
    }
    if raw_gz_topic:
        imu_params["raw_gz_topic"] = raw_gz_topic
    if secondary_output_topic:
        imu_params["secondary_output_topic"] = secondary_output_topic
    if frame_prefix:
        imu_params["frame_prefix"] = frame_prefix
    return imu_params


def build_imu_node(
    defaults: dict,
    derived_seeds: dict[str, int],
    imu_latency_s: str,
    imu_remappings: list,
    *,
    Node,
    use_sim_time_stamp: bool = False,
    use_sim_time_clock: bool = False,
    secondary_output_topic: str = "",
    frame_prefix: str = "",
    raw_gz_topic: str = "",
    robot: str = "",
    kinematics: dict | None = None,
    sensor_opts: dict | None = None,
):
    """Build standalone ImuNoiseDelayNode for simulated IMU latency, bias, vibration, mount rotation, and noise."""
    imu_params = build_imu_params(
        defaults,
        derived_seeds,
        imu_latency_s,
        use_sim_time_stamp=use_sim_time_stamp,
        use_sim_time_clock=use_sim_time_clock,
        secondary_output_topic=secondary_output_topic,
        frame_prefix=frame_prefix,
        raw_gz_topic=raw_gz_topic,
        robot=robot,
        kinematics=kinematics,
        sensor_opts=sensor_opts,
    )
    return Node(
        package="gazebo_sim_bridge",
        executable="imu_noise_delay_node",
        parameters=[imu_params],
        remappings=imu_remappings,
        output="screen",
    )


def build_gpu_lidar_actions(
    context,
    kinematics: dict,
    derived_seeds: dict[str, int],
    sensor_opts: dict,
    xacro_path: str,
    use_gzs1: bool,
    use_ros2: bool,
    launch_file: str,
    *,
    LaunchConfiguration,
    Node,
    ExecuteProcess,
    get_package_share_directory,
) -> list:
    """Wire Gazebo OGRE2 gpu_lidar raw bridges and swept rolling-shutter composers."""
    if not sensor_opts["use_gpu_lidar"]:
        return []
    actions = []
    gpu_lidar_bridge_args = [
        "/lidar_0/gpu_raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        "/gazebo_sim/fault/lidar@std_msgs/msg/String[gz.msgs.StringMsg",
        "/gazebo_sim/fault/lidar_ghost@std_msgs/msg/String[gz.msgs.StringMsg",
        "/gazebo_sim/reset@std_msgs/msg/Empty[gz.msgs.Empty",
        "/gazebo_sim/ground_truth@std_msgs/msg/String[gz.msgs.StringMsg",
    ]
    enable_lidar_1 = sensor_opts["enable_lidar_1"].lower() == "true"
    if enable_lidar_1:
        gpu_lidar_bridge_args.append("/lidar_1/gpu_raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan")
    actions.append(
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="gpu_lidar_raw_bridge",
            arguments=gpu_lidar_bridge_args,
            output="screen",
        )
    )
    composer_script = resolve_bridge_script("gpu_lidar_swept_composer.py", launch_file, get_package_share_directory)
    realism_ov = sensor_opts.get("realism_overrides") or {}
    lidar_model_val = _resolve_with_realism(context, "lidar_model", "", realism_ov, LaunchConfiguration).strip().lower()
    lidar_slots = [(0, "lidar_0", 26560, "/scan", derived_seeds["lidar_0"])]
    if enable_lidar_1:
        lidar_slots.append((1, "lidar_1", 26561, "/scan_1", derived_seeds["lidar_1"]))
    zero_lidar_noise = float(sensor_opts["lidar_noise_std_m"]) <= 0.0

    def _lval(name: str, fallback: str) -> str:
        return _resolve_with_realism(context, name, fallback, realism_ov, LaunchConfiguration)

    swappable_lidars = get_swappable_lidar_presets()
    for sid, lkey, gzs1_port, ros2_alias, lseed in lidar_slots:
        lspec = dict(kinematics[lkey])
        if sid == 0 and lidar_model_val in swappable_lidars and xacro_declares_arg(xacro_path, "lidar_model"):
            lspec.update(swappable_lidars[lidar_model_val])
        eff_rate_hz = _lval("lidar_scan_rate_hz", str(lspec["rate_hz"]))
        eff_sweep_dir = _lval("lidar_sweep_direction", str(lspec["sweep_direction"])) if sid == 0 else str(lspec["sweep_direction"])
        if eff_sweep_dir not in ("1", "-1"):
            raise RuntimeError(f"lidar_sweep_direction must be 1 or -1, got '{eff_sweep_dir}'")
        eff_noise_per_m = "0.0" if zero_lidar_noise else _lval("lidar_noise_per_m", str(lspec["range_noise_per_m"]))
        eff_sweep_jitter = "0.0" if zero_lidar_noise else str(lspec.get("range_sweep_jitter_std_m", 0.0))
        eff_bias_rw = "0.0" if zero_lidar_noise else str(lspec["range_bias_rw_std"])
        eff_bias_corr_time = str(lspec.get("range_bias_corr_time_s", 120.0))
        eff_dropout = "0.0" if zero_lidar_noise else str(lspec["dropout_prob"])
        eff_baseline_drop = "0.0" if zero_lidar_noise else _lval("lidar_baseline_dropout_prob", "0.0")
        eff_heavy_tail = "0.0" if zero_lidar_noise else _lval("lidar_heavy_tail_prob", str(lspec["heavy_tail_prob"]))
        eff_burst_drop = "0.0" if zero_lidar_noise else _lval("lidar_burst_dropout_prob", str(lspec["burst_dropout_prob"]))
        eff_edge_veiling = "0.0" if zero_lidar_noise else _lval("lidar_edge_veiling_prob", "0.0")
        eff_edge_jump = _lval("lidar_edge_jump_m", "0.25")
        eff_edge_stray = "0.0" if zero_lidar_noise else _lval("lidar_edge_stray_prob", "0.0")
        eff_edge_stray_jump = _lval("lidar_edge_stray_jump_m", "0.25")
        eff_edge_stray_min = _lval("lidar_edge_stray_offset_min_m", "0.13")
        eff_edge_stray_max = _lval("lidar_edge_stray_offset_max_m", "0.45")
        eff_stray_min_range = _lval("lidar_stray_min_range_m", "0.0")
        eff_wall_tex_std = "0.0" if zero_lidar_noise else _lval("lidar_wall_texture_std_m", "0.0")
        eff_wall_tex_corr = _lval("lidar_wall_texture_corr_len_m", "0.25")
        robot_dir = os.path.basename(os.path.dirname(str(xacro_path)))
        is_tb3_lidar = robot_dir.startswith("tb3_") and xacro_declares_arg(str(xacro_path), "lidar_model")
        default_edge_spot = xacro_arg_default(str(xacro_path), "lidar_edge_spot_enabled", "false").strip().lower() or "false"
        per_scanner_edge_spot = _lval(f"lidar_{sid}_edge_spot_enabled", "").strip().lower()
        global_edge_spot = _lval("lidar_edge_spot_enabled", default_edge_spot).strip().lower()
        eff_edge_spot_on = (
            False
            if zero_lidar_noise
            else ((per_scanner_edge_spot == "true") if per_scanner_edge_spot else (global_edge_spot == "true"))
        )

        def _opt_lval(name: str, fallback: str) -> str:
            val = _read_optional_arg(context, name, LaunchConfiguration)
            if val and val != "auto":
                return val
            ov = str(realism_ov.get(name, "")).strip()
            return ov if ov else fallback

        eff_edge_spot_half_div = _lval("lidar_edge_spot_half_div_rad", "0.0175" if is_tb3_lidar else "0.0072")
        eff_edge_spot_half_ap = _lval("lidar_edge_spot_half_aperture_m", "0.0040" if is_tb3_lidar else "0.0035")
        eff_edge_spot_jump = _lval("lidar_edge_spot_jump_m", "0.30" if is_tb3_lidar else "0.25")
        eff_edge_spot_u_cut = _lval("lidar_edge_spot_u_cutoff", "2.10" if is_tb3_lidar else "1.25")
        eff_edge_spot_peak = _lval("lidar_edge_spot_peak_prob", "0.175" if is_tb3_lidar else "0.70")
        eff_edge_spot_sig_u = _lval("lidar_edge_spot_sigma_u", "1.60" if is_tb3_lidar else "0.50")
        eff_edge_spot_temp_corr = _opt_lval("lidar_edge_spot_temporal_corr", "0.10" if is_tb3_lidar else "0.88")
        eff_edge_spot_val_temp_corr = _opt_lval("lidar_edge_spot_val_temporal_corr", "0.15" if is_tb3_lidar else "0.96")
        eff_range_hump_on = (
            False
            if zero_lidar_noise
            else (_lval("lidar_range_scatter_hump_enabled", "false").strip().lower() == "true")
        )
        eff_range_hump_peak = _lval("lidar_range_scatter_hump_peak_std_m", "0.036")
        eff_range_hump_peak_r = _lval("lidar_range_scatter_hump_peak_range_m", "1.14")
        eff_range_hump_log_w = _lval("lidar_range_scatter_hump_log_width", "0.24")
        eff_range_hump_floor = _lval("lidar_range_scatter_hump_floor_std_m", "0.0008")
        eff_range_hump_r2 = _lval("lidar_range_scatter_hump_r2_coeff", "0.0033")
        eff_range_hump_patch_std = _lval("lidar_range_scatter_hump_patch_log_std", "0.78")
        eff_range_hump_spatial_corr = _lval("lidar_range_scatter_hump_spatial_corr", "0.90")
        eff_edge_spot_short = _lval("lidar_edge_spot_short_prob_near", "0.032" if is_tb3_lidar else "0.43")
        eff_edge_spot_walk_min = _opt_lval("lidar_edge_spot_short_walk_min_m", "0.10" if is_tb3_lidar else "0.05")
        eff_edge_spot_walk_max = _opt_lval("lidar_edge_spot_short_walk_max_m", "0.28" if is_tb3_lidar else "0.40")
        eff_edge_spot_refl_mean = _opt_lval("lidar_edge_spot_refl_log_mean", "0.75" if is_tb3_lidar else "-0.8")
        eff_edge_spot_refl_std = _opt_lval("lidar_edge_spot_refl_log_std", "1.95" if is_tb3_lidar else "1.2")
        eff_edge_spot_motion_v = _opt_lval("lidar_edge_spot_short_motion_v_mps", "0.05" if is_tb3_lidar else "0.0")
        eff_edge_spot_motion_w = _opt_lval("lidar_edge_spot_short_motion_w_radps", "0.15" if is_tb3_lidar else "0.0")
        eff_edge_spot_stat_scale = _opt_lval("lidar_edge_spot_stationary_prob_scale", "1.0")
        eff_edge_spot_beam_corr = _opt_lval("lidar_edge_spot_beam_corr", "0.0")
        eff_edge_spot_val_beam_corr = _opt_lval("lidar_edge_spot_val_beam_corr", "-1.0")
        eff_edge_spot_beam_corr_ratio_mid = _opt_lval("lidar_edge_spot_beam_corr_ratio_mid", "0.0")
        eff_edge_spot_beam_corr_ratio_width = _opt_lval("lidar_edge_spot_beam_corr_ratio_width", "0.20")
        eff_edge_spot_range_power = _opt_lval("lidar_edge_spot_range_power", "2.0")
        eff_edge_spot_short_step_peak = _opt_lval("lidar_edge_spot_short_step_peak_m", "0.0")
        eff_edge_spot_short_step_sigma = _opt_lval("lidar_edge_spot_short_step_sigma_m", "0.65")
        eff_mp_behind_prob = "0.0" if zero_lidar_noise else _lval("lidar_multipath_behind_prob", "0.0")
        eff_mp_behind_min = _lval("lidar_multipath_behind_min_m", "0.60")
        eff_mp_behind_max = _lval("lidar_multipath_behind_max_m", "2.60")
        eff_mp_int_scale = _lval("lidar_multipath_intensity_scale", "0.72")
        eff_grazing_noise = "0.0" if zero_lidar_noise else _lval("lidar_grazing_noise_scale_m", "0.0")
        eff_grazing_drop = "0.0" if zero_lidar_noise else _lval("lidar_grazing_dropout_prob", "0.0")
        eff_stray_clutter_prob = "0.0" if zero_lidar_noise else _lval("lidar_stray_clutter_prob", "0.0")
        eff_stray_clutter_min = _lval("lidar_stray_clutter_min_range_m", "0.25")
        eff_stray_clutter_max = _lval("lidar_stray_clutter_max_range_m", "4.0")
        eff_beam_jitter = "0.0" if zero_lidar_noise else _lval("lidar_beam_angle_jitter_rad", "0.0")
        eff_bearing_scale = "0.0" if zero_lidar_noise else _lval("lidar_bearing_scale_error", "0.0")
        eff_bearing_knots = "" if zero_lidar_noise else _lval("lidar_beam_bearing_bias_deg", "")
        eff_period_jitter = "0.0" if zero_lidar_noise else _lval("lidar_period_jitter_std_s", "0.0")
        eff_bounded_jitter = _lval("lidar_bounded_period_jitter", "false").strip().lower() == "true"
        eff_phys_int = _lval("lidar_physical_intensity_scaling", "false").strip().lower() == "true"
        eff_normal_int = _lval("lidar_normal_intensity", str(lspec.get("normal_intensity", 200.0)))
        eff_cos_floor = _lval("lidar_intensity_cos_floor", "0.15")
        eff_atten_k = _lval("lidar_intensity_range_atten_k", "0.04")
        eff_low_rem_drop = "0.0" if zero_lidar_noise else _lval("lidar_low_remission_dropout_prob", "0.0")
        eff_low_rem_max_r = _lval("lidar_low_remission_max_range_m", str(lspec.get("low_remission_max_range_m", 0.0)))
        eff_low_rem_int = _lval("lidar_low_remission_intensity", "40.0")
        eff_phase_offset_ns = _lval("lidar_1_extra_phase_offset_ns", "0") if sid == 1 else "0"
        eff_ghost_rate = _lval("lidar_lone_ghost_rate_per_scan", "0.0")
        eff_ghost_min_r = _lval("lidar_lone_ghost_min_range_m", "0.25")
        eff_ghost_max_r = _lval("lidar_lone_ghost_max_range_m", "4.0")
        eff_ghost_min_b = _lval("lidar_lone_ghost_min_bearing_deg", "-180.0")
        eff_ghost_max_b = _lval("lidar_lone_ghost_max_bearing_deg", "180.0")
        eff_ghost_min_sw = _lval("lidar_lone_ghost_min_sweeps", "1")
        eff_ghost_max_sw = _lval("lidar_lone_ghost_max_sweeps", "2")
        eff_ghost_clr = _lval("lidar_lone_ghost_open_clearance_m", "0.30")
        eff_ghost_int = _lval("lidar_lone_ghost_intensity", "46500.0")
        eff_ghost_wa = _lval("lidar_lone_ghost_world_anchored", "true").strip().lower() != "false"
        eff_ghost_log = _lval("lidar_ghost_log_path", "")
        mount_xyz = lspec.get("mount_xyz_m") or [0.0, 0.0, 0.0]
        mount_yaw = float(lspec.get("mount_yaw_rad", 0.0))
        cmd = [
            "python3", "-B", composer_script,
            "--sensor-id", str(sid),
            "--frame-id", f"{lkey}_link",
            "--raw-topic", f"/{lkey}/gpu_raw",
            "--out-topic", f"/{lkey}/scan",
            "--bind-host", sensor_opts["bind_host"],
            "--gzs1-port", str(gzs1_port if use_gzs1 else 0),
            "--num-beams", str(lspec["beams"]),
            "--fov-min-deg", str(lspec["fov_min_deg"]),
            "--fov-max-deg", str(lspec["fov_max_deg"]),
            "--scan-rate-hz", str(eff_rate_hz),
            "--sweep-direction", str(eff_sweep_dir),
            "--min-range-m", str(lspec["min_range_m"]),
            "--max-range-m", str(lspec["max_range_m"]),
            "--sub-sweeps-per-rev", str(sensor_opts["gpu_lidar_sub_sweeps"]),
            "--mount-x", str(float(mount_xyz[0])),
            "--mount-y", str(float(mount_xyz[1])),
            "--mount-yaw-rad", str(mount_yaw),
            "--range-noise-std-m", str(sensor_opts["lidar_noise_std_m"]),
            "--range-noise-per-m", str(eff_noise_per_m),
            "--range-sweep-jitter-std-m", str(eff_sweep_jitter),
            "--range-bias-rw-std", str(eff_bias_rw),
            "--range-bias-corr-time-s", str(eff_bias_corr_time),
            "--dropout-prob", str(eff_dropout),
            "--baseline-dropout-prob", str(eff_baseline_drop),
            "--heavy-tail-prob", str(eff_heavy_tail),
            "--burst-dropout-prob", str(eff_burst_drop),
            "--edge-veiling-prob", str(eff_edge_veiling),
            "--edge-jump-m", str(eff_edge_jump),
            "--edge-stray-prob", str(eff_edge_stray),
            "--edge-stray-jump-m", str(eff_edge_stray_jump),
            "--edge-stray-offset-min-m", str(eff_edge_stray_min),
            "--edge-stray-offset-max-m", str(eff_edge_stray_max),
            "--stray-min-range-m", str(eff_stray_min_range),
            "--wall-texture-std-m", str(eff_wall_tex_std),
            "--wall-texture-corr-len-m", str(eff_wall_tex_corr),
            "--edge-spot-half-div-rad", str(eff_edge_spot_half_div),
            "--edge-spot-half-aperture-m", str(eff_edge_spot_half_ap),
            "--edge-spot-jump-m", str(eff_edge_spot_jump),
            "--edge-spot-u-cutoff", str(eff_edge_spot_u_cut),
            "--edge-spot-peak-prob", str(eff_edge_spot_peak),
            "--edge-spot-sigma-u", str(eff_edge_spot_sig_u),
            "--edge-spot-temporal-corr", str(eff_edge_spot_temp_corr),
            "--edge-spot-val-temporal-corr", str(eff_edge_spot_val_temp_corr),
            "--range-scatter-hump-enabled", "true" if eff_range_hump_on else "false",
            "--range-scatter-hump-peak-std-m", str(eff_range_hump_peak),
            "--range-scatter-hump-peak-range-m", str(eff_range_hump_peak_r),
            "--range-scatter-hump-log-width", str(eff_range_hump_log_w),
            "--range-scatter-hump-floor-std-m", str(eff_range_hump_floor),
            "--range-scatter-hump-r2-coeff", str(eff_range_hump_r2),
            "--range-scatter-hump-patch-log-std", str(eff_range_hump_patch_std),
            "--range-scatter-hump-spatial-corr", str(eff_range_hump_spatial_corr),
            "--edge-spot-short-prob-near", str(eff_edge_spot_short),
            "--edge-spot-short-walk-min-m", str(eff_edge_spot_walk_min),
            "--edge-spot-short-walk-max-m", str(eff_edge_spot_walk_max),
            "--edge-spot-refl-log-mean", str(eff_edge_spot_refl_mean),
            "--edge-spot-refl-log-std", str(eff_edge_spot_refl_std),
            "--edge-spot-short-motion-v-mps", str(eff_edge_spot_motion_v),
            "--edge-spot-short-motion-w-radps", str(eff_edge_spot_motion_w),
            "--edge-spot-stationary-prob-scale", str(eff_edge_spot_stat_scale),
            "--edge-spot-beam-corr", str(eff_edge_spot_beam_corr),
            "--edge-spot-val-beam-corr", str(eff_edge_spot_val_beam_corr),
            "--edge-spot-beam-corr-ratio-mid", str(eff_edge_spot_beam_corr_ratio_mid),
            "--edge-spot-beam-corr-ratio-width", str(eff_edge_spot_beam_corr_ratio_width),
            "--edge-spot-range-power", str(eff_edge_spot_range_power),
            "--edge-spot-short-step-peak-m", str(eff_edge_spot_short_step_peak),
            "--edge-spot-short-step-sigma-m", str(eff_edge_spot_short_step_sigma),
            "--multipath-behind-prob", str(eff_mp_behind_prob),
            "--multipath-behind-min-m", str(eff_mp_behind_min),
            "--multipath-behind-max-m", str(eff_mp_behind_max),
            "--multipath-intensity-scale", str(eff_mp_int_scale),
            "--grazing-noise-scale-m", str(eff_grazing_noise),
            "--grazing-dropout-prob", str(eff_grazing_drop),
            "--stray-clutter-prob", str(eff_stray_clutter_prob),
            "--stray-clutter-min-range-m", str(eff_stray_clutter_min),
            "--stray-clutter-max-range-m", str(eff_stray_clutter_max),
            "--beam-angle-jitter-rad", str(eff_beam_jitter),
            "--bearing-scale-error", str(eff_bearing_scale),
            "--beam-bearing-bias-deg", str(eff_bearing_knots),
            "--period-jitter-std-s", str(eff_period_jitter),
            "--normal-intensity", str(eff_normal_int),
            "--intensity-cos-floor", str(eff_cos_floor),
            "--intensity-range-atten-k", str(eff_atten_k),
            "--low-remission-dropout-prob", str(eff_low_rem_drop),
            "--low-remission-max-range-m", str(eff_low_rem_max_r),
            "--low-remission-intensity", str(eff_low_rem_int),
            "--scan-phase-offset-ns", str(eff_phase_offset_ns),
            "--lone-ghost-rate-per-scan", str(eff_ghost_rate),
            "--lone-ghost-min-range-m", str(eff_ghost_min_r),
            "--lone-ghost-max-range-m", str(eff_ghost_max_r),
            "--lone-ghost-min-bearing-deg", str(eff_ghost_min_b),
            "--lone-ghost-max-bearing-deg", str(eff_ghost_max_b),
            "--lone-ghost-min-sweeps", str(eff_ghost_min_sw),
            "--lone-ghost-max-sweeps", str(eff_ghost_max_sw),
            "--lone-ghost-open-clearance-m", str(eff_ghost_clr),
            "--lone-ghost-intensity", str(eff_ghost_int),
            "--seed", str(lseed),
        ]
        if sid == 0 and int(eff_sweep_dir) < 0 and abs(float(lspec["fov_max_deg"]) - float(lspec["fov_min_deg"])) >= 359.5:
            seam_mode = _read_optional_arg(context, "lidar_turn_seam", LaunchConfiguration)
            explicit_seam = _read_optional_arg(context, "lidar_0_turn_seam_deg", LaunchConfiguration)
            cut_l_raw = _read_optional_arg(context, "lidar_cut_left_deg", LaunchConfiguration)
            cut_r_raw = _read_optional_arg(context, "lidar_cut_right_deg", LaunchConfiguration)
            is_upside_down = bool(lspec.get("upside_down", False))
            cut_l = float(cut_l_raw) if cut_l_raw else (24.0 if is_upside_down else 0.0)
            cut_r = float(cut_r_raw) if cut_r_raw else 0.0
            preset_seam = str(realism_ov.get("lidar_0_turn_seam_deg", "")).strip()
            resolved_seam, _ = resolve_lidar_turn_seam_deg(
                seam_mode or explicit_seam,
                preset_seam_deg=preset_seam,
                cut_left_deg=cut_l,
                cut_right_deg=cut_r,
                upside_down=is_upside_down,
                num_beams=int(lspec["beams"]),
            )
            if resolved_seam:
                cmd.extend(["--scan-start-device-deg", resolved_seam])
        if eff_phys_int:
            cmd.append("--physical-intensity-scaling")
        if eff_bounded_jitter:
            cmd.append("--bounded-period-jitter")
        if eff_edge_spot_on:
            cmd.append("--edge-spot-enabled")
        if not eff_ghost_wa:
            cmd.append("--no-lone-ghost-world-anchored")
        if eff_ghost_log:
            cmd.extend(["--ghost-log-path", eff_ghost_log])
        if sensor_opts.get("use_sim_time_clock", False):
            cmd.append("--use-sim-time-clock")
        if lspec["upside_down"]:
            cmd.append("--upside-down")
        if lspec["sim_view_deg"]:
            cmd.extend(["--sim-view-deg", lspec["sim_view_deg"]])
        if use_ros2:
            cmd.extend(["--ros2-alias-topic", ros2_alias])
        actions.append(ExecuteProcess(cmd=cmd, output="screen"))
    return actions


def build_depth_and_camera_actions(
    kinematics: dict, derived_seeds: dict[str, int], sensor_opts: dict, *, use_ros2: bool = True, Node
) -> list:
    """Wire OGRE2 depth camera processors/bridges and robot RGB/fisheye camera bridges."""
    actions = []
    if kinematics["has_depth"]:
        front_cfg = dict(kinematics["front_depth"])
        back_cfg = kinematics["back_depth"]
        front_t_opt = list(kinematics["front_depth_t_color_from_depth_opt_m"])
        wrist_cam_model = sensor_opts.get("wrist_camera_model", "")
        wrist_preset = get_swappable_wrist_camera_presets().get(wrist_cam_model)
        if front_cfg["present"] and wrist_preset:
            front_cfg["model"] = wrist_preset["model"]
            front_cfg["baseline_m"] = wrist_preset["baseline_m"]
            front_cfg["min_depth_m"] = wrist_preset["min_depth_m"]
            front_cfg["max_depth_m"] = wrist_preset["max_depth_m"]
            front_t_opt = list(wrist_preset["t_color_from_depth_opt_m"])
        d455_bridge_args = []
        cam_specs = (
            (front_cfg["present"], front_cfg["model"], front_cfg["ros_ns"],
             sensor_opts["f_color"], sensor_opts["f_depth"], sensor_opts["f_aligned"],
             sensor_opts["f_pc"], sensor_opts["f_infra"], sensor_opts["f_imu"],
             int(derived_seeds["d455_front"]), front_cfg["baseline_m"],
             front_cfg["min_depth_m"], front_cfg["max_depth_m"],
             front_t_opt),
            (back_cfg["present"], back_cfg["model"], back_cfg["ros_ns"],
             sensor_opts["b_color"], sensor_opts["b_depth"], sensor_opts["b_aligned"],
             sensor_opts["b_pc"], sensor_opts["b_infra"], sensor_opts["b_imu"],
             int(derived_seeds["d455_back"]), back_cfg["baseline_m"],
             back_cfg["min_depth_m"], back_cfg["max_depth_m"],
             kinematics["back_depth_t_color_from_depth_opt_m"]),
        )
        for (
            c_present, c_model, cname, c_col, c_dep, c_al, c_pc, c_ir, c_imu,
            c_seed, c_baseline_m, c_min_m, c_max_m, c_t_opt,
        ) in cam_specs:
            if not c_present:
                continue
            ns = f"/{cname}"
            if c_col:
                d455_bridge_args.extend([
                    f"{ns}/color/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                    f"{ns}/color/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                ])
            if c_dep:
                d455_bridge_args.extend([
                    f"{ns}/gz_depth_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                    f"{ns}/gz_depth_raw/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                ])
                actions.append(
                    Node(
                        package="gazebo_sim_bridge",
                        executable="d455_depth_processor_node",
                        name=f"{cname}_depth_processor",
                        parameters=[
                            {
                                "topic_ns": ns,
                                "depth_optical_frame": f"{cname}_depth_optical_frame",
                                "color_optical_frame": f"{cname}_color_optical_frame",
                                "enable_aligned_depth": c_al,
                                "enable_pointcloud": c_pc,
                                "enable_color": c_col,
                                "baseline_m": c_baseline_m,
                                "t_color_from_depth_opt_m": c_t_opt,
                                "subpixel_rms_px": sensor_opts["d455_subpixel_rms_px"],
                                "edge_dropout_prob": sensor_opts["d455_edge_dropout_prob"],
                                "edge_flying_pixel_prob": sensor_opts["d455_edge_flying_pixel_prob"],
                                "edge_jump_m": sensor_opts["d455_edge_jump_m"],
                                "edge_noise_std_m": sensor_opts["d455_edge_noise_std_m"],
                                "glare_dropout_prob": sensor_opts["d455_glare_dropout_prob"],
                                "far_dropout_prob": sensor_opts["d455_far_dropout_prob"],
                                "min_depth_m": resolve_d455_min_depth_m(
                                    c_min_m, sensor_opts["d455_depth_w"], sensor_opts["d455_depth_h"], c_model, cname
                                ),
                                "require_depth_info": sensor_opts["is_rendered_depth"],
                                "max_depth_m": c_max_m,
                                "rng_seed": c_seed,
                            }
                        ],
                        output="screen",
                    )
                )
            if c_ir:
                d455_bridge_args.extend([
                    f"{ns}/infra1/image_rect_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                    f"{ns}/infra1/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                    f"{ns}/infra2/image_rect_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                    f"{ns}/infra2/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                ])
            if c_imu:
                d455_bridge_args.append(f"{ns}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU")
        if d455_bridge_args:
            actions.append(
                Node(
                    package="ros_gz_bridge",
                    executable="parameter_bridge",
                    name="d455_sensor_bridge",
                    arguments=d455_bridge_args,
                    output="screen",
                )
            )

    if use_ros2 and sensor_opts["any_robot_camera_stream"]:
        en_c0 = sensor_opts.get("enable_camera_0", True)
        en_c4 = sensor_opts.get("enable_camera_4", True)
        cam_bridge_args = []
        for cam in kinematics["cameras"]:
            if (cam.device_id == 0 and not en_c0) or (cam.device_id == 4 and not en_c4):
                continue
            info_topic = camera_info_topic_for(cam.topic)
            cam_bridge_args.extend([
                f"{cam.topic}@sensor_msgs/msg/Image[gz.msgs.Image",
                f"{info_topic}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            ])
        if cam_bridge_args:
            actions.append(
                Node(
                    package="ros_gz_bridge",
                    executable="parameter_bridge",
                    name="robot_camera_bridge",
                    arguments=cam_bridge_args,
                    output="screen",
                )
            )
    return actions
