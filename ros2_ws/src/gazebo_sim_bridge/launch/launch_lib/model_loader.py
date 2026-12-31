"""Robot model YAML/defaults loading, sensor spec validation, xacro expansion, and spawning."""

import math
import os
import re
from typing import NamedTuple

import yaml

from launch_lib.sensor_registry import resolve_depth_camera, resolve_depth_camera_min_depth_m

REQUIRED_DEFAULT_KEYS = ("enable_lidar_1", "imu_latency_s", "watchdog_ms", "lidar_noise_std_m")
EXPECTED_MODEL_SCHEMA_VERSION = 1
_ROS_NS_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
_MAX_DEPTH_RANGE_M = 65.0


class CameraSensorSpec(NamedTuple):
    sensor_id: int
    device_id: int
    topic: str


def yaml_scalar_to_arg(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def _parse_vec3(data: dict, keys: tuple[str, ...], robot: str) -> list[float]:
    raw = None
    found_key = keys[0]
    for k in keys:
        if k in data:
            raw = data[k]
            found_key = k
            break
    if raw is None:
        return [0.0, 0.0, 0.0]
    if not isinstance(raw, (list, tuple)) or len(raw) != 3:
        raise RuntimeError(f"invalid {found_key}={raw!r} in launch_defaults.yaml for '{robot}': expected 3 floats")
    out = []
    for item in raw:
        if isinstance(item, bool):
            raise RuntimeError(f"invalid {found_key}={raw!r} in launch_defaults.yaml for '{robot}'")
        fv = float(item)
        if not math.isfinite(fv):
            raise RuntimeError(f"non-finite {found_key}={raw!r} in launch_defaults.yaml for '{robot}'")
        out.append(fv)
    return out


def _parse_mount_rpy_rad(data: dict, robot: str) -> list[float]:
    return _parse_vec3(data, ("mount_rpy_rad", "imu_mount_rpy_rad"), robot)


def load_robot_defaults(robot: str, models_root: str) -> dict:
    if not robot or "/" in robot or "\\" in robot or robot in (".", ".."):
        raise RuntimeError(f"invalid robot stem '{robot}'")
    defaults_path = os.path.join(models_root, robot, "launch_defaults.yaml")
    if not os.path.isfile(defaults_path):
        available = sorted(
            d for d in os.listdir(models_root)
            if os.path.isfile(os.path.join(models_root, d, "launch_defaults.yaml"))
        ) if os.path.isdir(models_root) else []
        raise RuntimeError(
            f"unsupported robot '{robot}': missing '{defaults_path}' (available: {', '.join(available)})"
        )
    with open(defaults_path, encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict):
        raise RuntimeError(f"invalid launch_defaults.yaml for robot '{robot}': expected mapping")
    missing = [k for k in REQUIRED_DEFAULT_KEYS if k not in data]
    if missing:
        raise RuntimeError(f"launch_defaults.yaml for '{robot}' missing required keys: {', '.join(missing)}")
    return {k: yaml_scalar_to_arg(data[k]) for k in REQUIRED_DEFAULT_KEYS} | {
        "requires_body_visual_xacro": bool(data.get("requires_body_visual_xacro", False)),
        "body_visual_generator": str(data.get("body_visual_generator", "")).strip(),
        "body_visual_output": str(data.get("body_visual_output", "")).strip(),
        "enable_arm": yaml_scalar_to_arg(data.get("enable_arm", False)),
        "enable_gripper": yaml_scalar_to_arg(data.get("enable_gripper", False)),
        "imu_accel_noise_std_mps2": float(data.get("imu_accel_noise_std_mps2", 0.02)),
        "imu_gyro_noise_std_rad_s": float(data.get("imu_gyro_noise_std_rad_s", 0.002)),
        "imu_accel_bias_rw_std": float(data.get("imu_accel_bias_rw_std", 0.001)),
        "imu_gyro_bias_rw_std": float(data.get("imu_gyro_bias_rw_std", 0.0002)),
        "imu_accel_bias_rw_bound_mps2": float(data.get("imu_accel_bias_rw_bound_mps2", 0.0)),
        "imu_gyro_bias_rw_bound_rad_s": float(data.get("imu_gyro_bias_rw_bound_rad_s", 0.0)),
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
        "imu_mount_rpy_rad": _parse_mount_rpy_rad(data, robot),
        "imu_accel_bias_m_s2": _parse_vec3(data, ("imu_accel_bias_m_s2", "accel_bias_m_s2"), robot),
        "imu_gyro_bias_rad_s": _parse_vec3(data, ("imu_gyro_bias_rad_s", "gyro_bias_rad_s"), robot),
        "imu_vib_accel_per_mps": float(data.get("imu_vib_accel_per_mps", 0.0)),
        "imu_vib_gyro_per_mps": float(data.get("imu_vib_gyro_per_mps", 0.0)),
        "imu_vib_lift_accel_mps2": float(data.get("imu_vib_lift_accel_mps2", 0.0)),
        "imu_vib_lift_accel_axis_scale": str(data.get("imu_vib_lift_accel_axis_scale", "1.0,1.0,1.0")),
        "imu_vib_lift_accel_ar1_rho": float(data.get("imu_vib_lift_accel_ar1_rho", 0.0)),
        "imu_gyro_bias_zupt_tau_s": float(data.get("imu_gyro_bias_zupt_tau_s", 0.0)),
    }


def _validate_ros_ns(value, field_name: str, model_path: str) -> str:
    if not isinstance(value, str) or not _ROS_NS_RE.fullmatch(value):
        raise RuntimeError(f"invalid {field_name}={value!r} in '{model_path}'")
    return value


def _validate_gz_topic(value, field_name: str, model_path: str) -> str:
    if (
        not isinstance(value, str)
        or len(value) < 2
        or not value.startswith("/")
        or value.endswith("/")
        or "//" in value
        or any(ord(ch) <= 0x20 or ord(ch) >= 0x7F for ch in value)
    ):
        raise RuntimeError(f"invalid {field_name}={value!r} in '{model_path}'")
    return value


def _validate_positive_float(value, field_name: str, model_path: str) -> float:
    if isinstance(value, bool):
        raise RuntimeError(f"invalid {field_name}={value!r} in '{model_path}'")
    try:
        out = float(value)
    except (TypeError, ValueError) as exc:
        raise RuntimeError(f"invalid {field_name}={value!r} in '{model_path}'") from exc
    if not math.isfinite(out) or out <= 0.0:
        raise RuntimeError(f"invalid {field_name}={value!r} in '{model_path}'")
    return out


def _validate_non_negative_int(value, field_name: str, model_path: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise RuntimeError(f"invalid {field_name}={value!r} in '{model_path}'")
    return value


def camera_info_topic_for(image_topic: str) -> str:
    if image_topic.endswith("/image"):
        return image_topic[: -len("/image")] + "/camera_info"
    parent, _, _ = image_topic.rpartition("/")
    return f"{parent}/camera_info" if parent else "/camera_info"


def _parse_depth_sensor(
    sensors: dict,
    key: str,
    default_ros_ns: str,
    default_topic: str,
    default_min_m: float,
    default_max_m: float,
    model_path: str,
) -> dict:
    present = key in sensors and sensors[key] is not None
    raw = sensors.get(key)
    if raw is None:
        cfg = {}
    elif isinstance(raw, dict):
        cfg = raw
    else:
        raise RuntimeError(f"invalid sensors.{key} in '{model_path}': expected mapping")
    raw_model = cfg.get("model")
    if raw_model is None:
        sensor_model = None
    elif isinstance(raw_model, str) and raw_model.strip():
        sensor_model = raw_model.strip()
    else:
        raise RuntimeError(f"invalid sensors.{key}.model={raw_model!r} in '{model_path}'")
    ros_ns = _validate_ros_ns(cfg.get("ros_ns", default_ros_ns), f"sensors.{key}.ros_ns", model_path)
    topic = _validate_gz_topic(cfg.get("topic", default_topic), f"sensors.{key}.topic", model_path)
    baseline_m = _validate_positive_float(cfg.get("baseline_m", 0.095), f"sensors.{key}.baseline_m", model_path)
    min_depth_m = _validate_positive_float(cfg.get("min_depth_m", default_min_m), f"sensors.{key}.min_depth_m", model_path)
    max_depth_m = _validate_positive_float(cfg.get("max_depth_m", default_max_m), f"sensors.{key}.max_depth_m", model_path)
    if min_depth_m >= max_depth_m or max_depth_m > _MAX_DEPTH_RANGE_M:
        raise RuntimeError(
            f"invalid sensors.{key} depth range [{min_depth_m}, {max_depth_m}] in '{model_path}' "
            f"(expected 0 < min_depth_m < max_depth_m <= {_MAX_DEPTH_RANGE_M})"
        )
    return {
        "present": present,
        "model": sensor_model,
        "ros_ns": ros_ns,
        "topic": topic,
        "baseline_m": baseline_m,
        "min_depth_m": min_depth_m,
        "max_depth_m": max_depth_m,
    }


def _parse_depth_t_color_from_depth_opt_m(
    sensors: dict,
    key: str,
    sensor_model: str | None,
    model_path: str,
) -> list[float]:
    raw = sensors.get(key)
    cfg = raw if isinstance(raw, dict) else {}
    val = cfg.get("t_color_from_depth_opt_m")
    if val is None:
        spec = resolve_depth_camera(sensor_model)
        if spec and "t_color_from_depth_opt_m" in spec:
            return [float(v) for v in spec["t_color_from_depth_opt_m"]]
        return [-0.059, 0.0, 0.0]
    if not isinstance(val, (list, tuple)) or len(val) != 3:
        raise RuntimeError(f"invalid sensors.{key}.t_color_from_depth_opt_m={val!r} in '{model_path}': expected 3 floats")
    out = []
    for item in val:
        if isinstance(item, bool):
            raise RuntimeError(f"invalid sensors.{key}.t_color_from_depth_opt_m={val!r} in '{model_path}'")
        fv = float(item)
        if not math.isfinite(fv):
            raise RuntimeError(f"non-finite sensors.{key}.t_color_from_depth_opt_m={val!r} in '{model_path}'")
        out.append(fv)
    return out


def _parse_camera_sensors(sensors: dict, model_path: str) -> list[CameraSensorSpec]:
    cameras: list[CameraSensorSpec] = []
    seen_sensor_ids: set[int] = set()
    seen_device_ids: set[int] = set()
    seen_topics: set[str] = set()
    seen_info_topics: set[str] = set()
    for key, raw in sensors.items():
        key_str = str(key)
        is_camera = key_str.startswith("camera_") or (
            isinstance(raw, dict) and "device_id" in raw and "sensor_id" in raw
        )
        if not is_camera:
            continue
        if not isinstance(raw, dict):
            raise RuntimeError(f"invalid sensors.{key_str} in '{model_path}': expected mapping")
        sensor_id = _validate_non_negative_int(raw.get("sensor_id"), f"sensors.{key_str}.sensor_id", model_path)
        device_id = _validate_non_negative_int(raw.get("device_id"), f"sensors.{key_str}.device_id", model_path)
        if sensor_id in seen_sensor_ids:
            raise RuntimeError(f"duplicate camera sensor_id={sensor_id} in '{model_path}'")
        if device_id in seen_device_ids:
            raise RuntimeError(f"duplicate camera device_id={device_id} in '{model_path}'")
        topic = _validate_gz_topic(raw.get("topic", f"/{key_str}/image"), f"sensors.{key_str}.topic", model_path)
        info_topic = camera_info_topic_for(topic)
        if topic == info_topic:
            raise RuntimeError(f"camera topic={topic!r} collides with its own camera_info topic in '{model_path}'")
        if topic in seen_topics or topic in seen_info_topics:
            raise RuntimeError(f"duplicate camera topic={topic!r} in '{model_path}'")
        if info_topic in seen_info_topics or info_topic in seen_topics:
            raise RuntimeError(
                f"duplicate derived camera_info topic={info_topic!r} (from topic={topic!r}) in '{model_path}'"
            )
        seen_sensor_ids.add(sensor_id)
        seen_device_ids.add(device_id)
        seen_topics.add(topic)
        seen_info_topics.add(info_topic)
        cameras.append(CameraSensorSpec(sensor_id=sensor_id, device_id=device_id, topic=topic))
    cameras.sort(key=lambda item: item.sensor_id)
    return cameras


def _parse_camera_nominal_exposures(sensors: dict, model_path: str) -> dict[int, int]:
    out: dict[int, int] = {}
    for key, raw in sensors.items():
        key_str = str(key)
        is_camera = key_str.startswith("camera_") or (
            isinstance(raw, dict) and "device_id" in raw and "sensor_id" in raw
        )
        if not is_camera or not isinstance(raw, dict):
            continue
        sensor_id = _validate_non_negative_int(raw.get("sensor_id"), f"sensors.{key_str}.sensor_id", model_path)
        raw_nom = raw.get("nominal_exposure_absolute", 157)
        if isinstance(raw_nom, bool) or not isinstance(raw_nom, int) or raw_nom <= 0:
            raise RuntimeError(
                f"invalid sensors.{key_str}.nominal_exposure_absolute={raw_nom!r} in '{model_path}': expected positive int"
            )
        out[sensor_id] = raw_nom
    return out


def _parse_camera_delivery_latencies(sensors: dict, model_path: str) -> dict[int, float]:
    out: dict[int, float] = {}
    for key, raw in sensors.items():
        key_str = str(key)
        is_camera = key_str.startswith("camera_") or (
            isinstance(raw, dict) and "device_id" in raw and "sensor_id" in raw
        )
        if not is_camera or not isinstance(raw, dict):
            continue
        sensor_id = _validate_non_negative_int(raw.get("sensor_id"), f"sensors.{key_str}.sensor_id", model_path)
        raw_lat = raw.get("delivery_latency_s", 0.0)
        if isinstance(raw_lat, bool):
            raise RuntimeError(
                f"invalid sensors.{key_str}.delivery_latency_s={raw_lat!r} in '{model_path}': expected float in [0.0, 0.25]"
            )
        try:
            lat_s = float(raw_lat)
        except (TypeError, ValueError) as exc:
            raise RuntimeError(
                f"invalid sensors.{key_str}.delivery_latency_s={raw_lat!r} in '{model_path}': expected float in [0.0, 0.25]"
            ) from exc
        if not math.isfinite(lat_s) or lat_s < 0.0 or lat_s > 0.25:
            raise RuntimeError(
                f"invalid sensors.{key_str}.delivery_latency_s={raw_lat!r} in '{model_path}': expected float in [0.0, 0.25]"
            )
        out[sensor_id] = lat_s
    return out


def _parse_camera_default_resolution(sensors: dict, model_path: str) -> tuple[int, int]:
    candidates: list[tuple[int, int, int]] = []
    for key, raw in sensors.items():
        key_str = str(key)
        is_camera = key_str.startswith("camera_") or (
            isinstance(raw, dict) and "device_id" in raw and "sensor_id" in raw
        )
        if not is_camera or not isinstance(raw, dict):
            continue
        res = raw.get("calib_resolution")
        if res is None:
            continue
        if (
            not isinstance(res, (list, tuple))
            or len(res) != 2
            or any(isinstance(v, bool) or not isinstance(v, int) or v <= 0 for v in res)
        ):
            raise RuntimeError(
                f"invalid sensors.{key_str}.calib_resolution={res!r} in '{model_path}': expected [width, height] positive ints"
            )
        sensor_id = _validate_non_negative_int(raw.get("sensor_id"), f"sensors.{key_str}.sensor_id", model_path)
        candidates.append((sensor_id, int(res[0]), int(res[1])))
    if not candidates:
        return (640, 360)
    candidates.sort(key=lambda item: item[0])
    return (candidates[0][1], candidates[0][2])


def _arm_profile_from_model(arm_cfg: dict, has_gripper: bool) -> dict:
    arm_model = str((arm_cfg or {}).get("model", "") or "").strip()
    if arm_model == "open_manipulator_x":
        return {
            "arm_joint_names": ["joint1", "joint2", "joint3", "joint4"],
            "arm_max_joint_vel_rad_s": 4.7997,
            "check_arm_clearance": False,
            "gripper_joint_names": ["gripper_left_joint", "gripper_right_joint"] if has_gripper else [],
            "gripper_joint_closed": -0.010,
            "gripper_joint_open": 0.019,
        }
    if arm_model == "so_arm101":
        return {
            "arm_joint_names": ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
            "arm_max_joint_vel_rad_s": 4.7124,
            "check_arm_clearance": False,
            "gripper_joint_names": ["gripper"] if has_gripper else [],
            "gripper_joint_closed": float((arm_cfg or {}).get("gripper_min_phys_rad", -0.174533)),
            "gripper_joint_open": float((arm_cfg or {}).get("gripper_max_phys_rad", 1.74533)),
        }
    return {
        "arm_joint_names": ["arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6"],
        "arm_max_joint_vel_rad_s": 1.5,
        "check_arm_clearance": True,
        "gripper_joint_names": [],
        "gripper_joint_closed": -0.010,
        "gripper_joint_open": 0.019,
    }


def load_robot_kinematics(robot: str, models_root: str) -> dict:
    model_path = os.path.join(models_root, robot, "model.yaml")
    if not os.path.isfile(model_path):
        raise RuntimeError(f"missing model spec '{model_path}'")
    with open(model_path, encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict):
        raise RuntimeError(f"invalid model.yaml for robot '{robot}': expected mapping")
    schema_ver = data.get("model_schema_version")
    if schema_ver != EXPECTED_MODEL_SCHEMA_VERSION or isinstance(schema_ver, bool):
        raise RuntimeError(
            f"unsupported model_schema_version={schema_ver!r} in '{model_path}' "
            f"(required {EXPECTED_MODEL_SCHEMA_VERSION})"
        )
    geom = data.get("geometry", {}) or {}
    limits = data.get("limits", {}) or {}
    raw_sensors = data.get("sensors")
    if raw_sensors is None:
        sensors = {}
    elif isinstance(raw_sensors, dict):
        sensors = raw_sensors
    else:
        raise RuntimeError(f"invalid sensors section in '{model_path}': expected mapping")
    capabilities = data.get("capabilities", {}) or {}
    front_depth = _parse_depth_sensor(
        sensors, "front_depth", "front_d455", "/depth_0/image", 0.35, 6.0, model_path
    )
    back_depth = _parse_depth_sensor(
        sensors, "back_depth", "back_d455", "/depth_1/image",
        front_depth["min_depth_m"], front_depth["max_depth_m"], model_path,
    )
    if front_depth["present"] and back_depth["present"]:
        if front_depth["ros_ns"] == back_depth["ros_ns"]:
            raise RuntimeError(
                f"duplicate depth ros_ns={front_depth['ros_ns']!r} between front_depth and back_depth in '{model_path}'"
            )
        if front_depth["topic"] == back_depth["topic"]:
            raise RuntimeError(
                f"duplicate depth topic={front_depth['topic']!r} between front_depth and back_depth in '{model_path}'"
            )
    cameras = _parse_camera_sensors(sensors, model_path)
    camera_nominal_exposures = _parse_camera_nominal_exposures(sensors, model_path)
    camera_delivery_latencies = _parse_camera_delivery_latencies(sensors, model_path)
    default_cam_w, default_cam_h = _parse_camera_default_resolution(sensors, model_path)

    def _lidar_spec(key: str) -> dict:
        raw_l = sensors.get(key)
        lcfg = raw_l if isinstance(raw_l, dict) else {}
        fov_deg = float(lcfg.get("fov_deg", 270.0))
        full_circle = abs(fov_deg) >= 359.5
        fov_min_deg = -180.0 if full_circle else -45.0
        fov_max_deg = 180.0 if full_circle else (fov_min_deg + fov_deg)
        beams = int(lcfg.get("sim_beams", lcfg.get("beams", 811)))
        rate_hz = float(lcfg.get("rate_hz", 10.0 if full_circle else 15.0))
        sweep_dir = int(lcfg.get("sweep_direction", 1))
        min_range_m = float(lcfg.get("min_range_m", 0.05))
        max_range_m = float(lcfg.get("max_range_m", 25.0))
        upside_down = bool(lcfg.get("upside_down", False))
        raw_sv = lcfg.get("sim_view_deg")
        sim_view_str = ""
        if isinstance(raw_sv, (list, tuple)) and len(raw_sv) == 2:
            sim_view_str = f"{float(raw_sv[0])} {float(raw_sv[1])}"
        raw_mxyz = lcfg.get("mount_xyz_m")
        if isinstance(raw_mxyz, (list, tuple)) and len(raw_mxyz) == 3:
            mount_xyz_m = [float(raw_mxyz[0]), float(raw_mxyz[1]), float(raw_mxyz[2])]
        else:
            mount_xyz_m = [0.0, 0.0, 0.0]
        mount_yaw_rad = float(lcfg.get("mount_yaw_rad", 0.0))
        return {
            "beams": beams,
            "fov_min_deg": fov_min_deg,
            "fov_max_deg": fov_max_deg,
            "rate_hz": rate_hz,
            "sweep_direction": sweep_dir,
            "min_range_m": min_range_m,
            "max_range_m": max_range_m,
            "upside_down": upside_down,
            "sim_view_deg": sim_view_str,
            "mount_xyz_m": mount_xyz_m,
            "mount_yaw_rad": mount_yaw_rad,
            "range_noise_per_m": float(lcfg.get("range_noise_per_m", 0.0004)),
            "range_sweep_jitter_std_m": float(lcfg.get("range_sweep_jitter_std_m", 0.0)),
            "range_bias_rw_std": float(lcfg.get("range_bias_rw_std", 0.0005)),
            "range_bias_corr_time_s": float(lcfg.get("range_bias_corr_time_s", 120.0)),
            "dropout_prob": float(lcfg.get("dropout_prob", 0.0)),
            "heavy_tail_prob": float(lcfg.get("heavy_tail_prob", 0.0 if full_circle else 0.005)),
            "burst_dropout_prob": float(lcfg.get("burst_dropout_prob", 0.0 if full_circle else 0.001)),
            "low_remission_max_range_m": float(lcfg.get("low_remission_max_range_m", 0.0)),
            "normal_intensity": float(lcfg.get("normal_intensity", 200.0)),
        }

    has_arm = bool(capabilities.get("has_arm", False))
    has_gripper = bool(capabilities.get("has_gripper", False))
    can_lift_deck = bool(capabilities.get("can_lift_deck", False))
    gpu_only_depth = bool(capabilities.get("gpu_only_depth", False))
    arm_profile = _arm_profile_from_model(data.get("arm", {}) or {}, has_gripper)

    return {
        "wheel_radius_m": float(geom.get("wheel_radius_m", 0.08)),
        "wheel_separation_m": float(geom.get("wheel_base_m", 0.50)),
        "max_wheel_speed_rad_s": float(limits.get("max_wheel_speed_rad_s", 25.0)),
        "has_depth": front_depth["present"] or back_depth["present"],
        "has_cameras": bool(cameras),
        "has_arm": has_arm,
        "has_gripper": has_gripper,
        "can_lift_deck": can_lift_deck,
        "gpu_only_depth": gpu_only_depth,
        "lift_joint": "lift_deck_joint" if can_lift_deck else "",
        "gz_lift_state_topic": f"/model/{robot}/lift_joint_state" if can_lift_deck else "",
        "depth0_frame": f"{front_depth['ros_ns']}_depth_optical_frame",
        "depth1_frame": f"{back_depth['ros_ns']}_depth_optical_frame",
        "supports_calibrated_lidar_mounts": bool(capabilities.get("calibrated_lidar_mounts", False)),
        **arm_profile,
        "cameras": cameras,
        "camera_nominal_exposure_absolute": camera_nominal_exposures,
        "camera_delivery_latency_s": camera_delivery_latencies,
        "default_camera_width": default_cam_w,
        "default_camera_height": default_cam_h,
        "lidar_0": _lidar_spec("lidar_0"),
        "lidar_1": _lidar_spec("lidar_1"),
        "front_depth": front_depth,
        "back_depth": back_depth,
        "front_depth_min_m": front_depth["min_depth_m"],
        "back_depth_min_m": back_depth["min_depth_m"],
        "front_depth_max_m": front_depth["max_depth_m"],
        "back_depth_max_m": back_depth["max_depth_m"],
        "front_depth_t_color_from_depth_opt_m": _parse_depth_t_color_from_depth_opt_m(
            sensors, "front_depth", front_depth["model"], model_path
        ),
        "back_depth_t_color_from_depth_opt_m": _parse_depth_t_color_from_depth_opt_m(
            sensors, "back_depth", back_depth["model"], model_path
        ),
    }


def xacro_declares_arg(xacro_path: str, arg_name: str) -> bool:
    try:
        with open(xacro_path, encoding="utf-8") as fh:
            text = fh.read()
    except OSError:
        return False
    stripped = re.sub(r"<!--.*?-->", "", text, flags=re.DOTALL)
    return bool(re.search(rf"""<xacro:arg\s+[^>]*name=["']{re.escape(arg_name)}["']""", stripped))


def xacro_arg_default(xacro_path: str, arg_name: str, default: str = "") -> str:
    try:
        with open(xacro_path, encoding="utf-8") as fh:
            text = fh.read()
    except OSError:
        return default
    stripped = re.sub(r"<!--.*?-->", "", text, flags=re.DOTALL)
    for m in re.finditer(r"<xacro:arg\b([^/>]*)/?>", stripped):
        attrs = m.group(1)
        nm = re.search(r"""\bname=["']([^"']+)["']""", attrs)
        if not nm or nm.group(1) != arg_name:
            continue
        dm = re.search(r"""\bdefault=["']([^"']*)["']""", attrs)
        return dm.group(1) if dm else default
    return default


def resolve_d455_min_depth_m(
    model_min_depth_m: float,
    width: str,
    height: str,
    sensor_model: str | None = "realsense_d455",
    ros_ns: str | None = None,
) -> float:
    min_m = float(model_min_depth_m)
    if sensor_model:
        spec = resolve_depth_camera(sensor_model)
        if spec and isinstance(spec.get("min_depth_by_resolution_m"), dict):
            return resolve_depth_camera_min_depth_m(sensor_model, width, height, min_m)
    if (str(width), str(height)) == ("640", "480"):
        return min_m
    if sensor_model == "realsense_d455":
        return max(min_m, 0.35)
    if sensor_model is None and (str(width), str(height)) == ("848", "480") and ros_ns in (None, "front_d455", "back_d455"):
        return max(min_m, 0.35)
    return min_m


PROFILE_MOUNT_OVERRIDE_ARGS = (
    "wheel_base_m",
    "gear_ratio",
    "lidar_0_mount_xyz",
    "lidar_0_mount_yaw_rad",
    "camera_0_mount_xyz",
    "camera_0_mount_rpy",
    "camera_0_fx",
    "camera_0_fy",
    "camera_0_cx",
    "camera_0_cy",
    "camera_0_k1",
    "camera_0_k2",
)


def _parse_finite_floats(raw: str, expected_len: int, label: str) -> list[float]:
    parts = raw.strip().split()
    if len(parts) != expected_len:
        raise RuntimeError(f"invalid {label}={raw!r}: expected {expected_len} space-separated floats")
    out: list[float] = []
    for tok in parts:
        try:
            fv = float(tok)
        except ValueError as exc:
            raise RuntimeError(f"invalid {label}={raw!r}: non-numeric token {tok!r}") from exc
        if not math.isfinite(fv):
            raise RuntimeError(f"invalid {label}={raw!r}: non-finite value")
        out.append(fv)
    return out


def apply_profile_mount_overrides(kinematics: dict, raw_overrides: dict[str, str]) -> dict[str, str]:
    """Validate optional launch-time mount/wheel overrides and update kinematics in place.

    Returns a mapping of normalized non-empty override strings suitable for forwarding to xacro.
    """
    normalized: dict[str, str] = {}
    wb_raw = str(raw_overrides.get("wheel_base_m", "") or "").strip()
    if wb_raw:
        wb = _parse_finite_floats(wb_raw, 1, "wheel_base_m")[0]
        if not (0.05 <= wb <= 3.0):
            raise RuntimeError(f"invalid wheel_base_m={wb}: expected in [0.05, 3.0]")
        kinematics["wheel_separation_m"] = wb
        normalized["wheel_base_m"] = f"{wb:.6f}"

    gr_raw = str(raw_overrides.get("gear_ratio", "") or "").strip()
    if gr_raw:
        gr = _parse_finite_floats(gr_raw, 1, "gear_ratio")[0]
        if not (0.05 <= gr <= 100.0):
            raise RuntimeError(f"invalid gear_ratio={gr}: expected in [0.05, 100.0]")
        normalized["gear_ratio"] = f"{gr:.6f}"

    l0_xyz_raw = str(raw_overrides.get("lidar_0_mount_xyz", "") or "").strip()
    if l0_xyz_raw:
        xyz = _parse_finite_floats(l0_xyz_raw, 3, "lidar_0_mount_xyz")
        if isinstance(kinematics.get("lidar_0"), dict):
            kinematics["lidar_0"]["mount_xyz_m"] = xyz
        normalized["lidar_0_mount_xyz"] = f"{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f}"

    l0_yaw_raw = str(raw_overrides.get("lidar_0_mount_yaw_rad", "") or "").strip()
    if l0_yaw_raw:
        yaw = _parse_finite_floats(l0_yaw_raw, 1, "lidar_0_mount_yaw_rad")[0]
        if isinstance(kinematics.get("lidar_0"), dict):
            kinematics["lidar_0"]["mount_yaw_rad"] = yaw
        normalized["lidar_0_mount_yaw_rad"] = f"{yaw:.6f}"

    c0_xyz_raw = str(raw_overrides.get("camera_0_mount_xyz", "") or "").strip()
    if c0_xyz_raw:
        cxyz = _parse_finite_floats(c0_xyz_raw, 3, "camera_0_mount_xyz")
        normalized["camera_0_mount_xyz"] = f"{cxyz[0]:.6f} {cxyz[1]:.6f} {cxyz[2]:.6f}"

    c0_rpy_raw = str(raw_overrides.get("camera_0_mount_rpy", "") or "").strip()
    if c0_rpy_raw:
        crpy = _parse_finite_floats(c0_rpy_raw, 3, "camera_0_mount_rpy")
        normalized["camera_0_mount_rpy"] = f"{crpy[0]:.6f} {crpy[1]:.6f} {crpy[2]:.6f}"

    for key, lo, hi in (
        ("camera_0_fx", 10.0, 20000.0),
        ("camera_0_fy", 10.0, 20000.0),
        ("camera_0_cx", 0.0, 10000.0),
        ("camera_0_cy", 0.0, 10000.0),
        ("camera_0_k1", -5.0, 5.0),
        ("camera_0_k2", -5.0, 5.0),
    ):
        raw_v = str(raw_overrides.get(key, "") or "").strip()
        if raw_v:
            fv = _parse_finite_floats(raw_v, 1, key)[0]
            if not (lo <= fv <= hi):
                raise RuntimeError(f"invalid {key}={fv}: expected in [{lo}, {hi}]")
            normalized[key] = f"{fv:.6f}"

    return normalized

