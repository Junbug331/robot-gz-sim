"""Unified ROS 2 launch file for the Gazebo Jetty diff-drive simulator.

Starts one Gazebo Jetty simulation server (headless default or GUI viewer attached to the
same server), spawns the selected robot from /opt/gazebo_sim/models/<robot>/ (reading per-robot
defaults from launch_defaults.yaml), bridges /clock and /imu/raw via ros_gz_bridge, and runs
ImuNoiseDelayNode + GazeboSimLinkBridge (GZS1 ZeroMQ on 127.0.0.1:26550..26595).
"""

import math
import os
import re
import tempfile
from typing import NamedTuple

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess,
    IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

MODELS_ROOT = os.environ.get("GAZEBO_SIM_MODELS_ROOT", "/opt/gazebo_sim/models")
WORLDS_ROOT = os.environ.get("GAZEBO_SIM_WORLDS_ROOT", "/opt/gazebo_sim/worlds")
SCRIPTS_ROOT = os.environ.get("GAZEBO_SIM_SCRIPTS_ROOT", "/opt/gazebo_sim/scripts")
REQUIRED_DEFAULT_KEYS = ("enable_lidar_1", "imu_latency_s", "watchdog_ms", "lidar_noise_std_m")
EXPECTED_MODEL_SCHEMA_VERSION = 1
_POSE_SPEC_RE = re.compile(r"<!--\s*rig_pose_spec:\s*(.*?)\s*-->", re.DOTALL)
_WORLD_NAME_RE = re.compile(r'<world\s+name="([^"]+)"')
_ROS_NS_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
_ASCII_DIGITS_RE = re.compile(r"^[0-9]+$")
_MAX_DEPTH_WIDTH = 4096
_MAX_DEPTH_HEIGHT = 2048
_MAX_DEPTH_PIXELS = 4194304
_MAX_DEPTH_RANGE_M = 65.0
_UINT64_MASK = 0xFFFFFFFFFFFFFFFF


class CameraSensorSpec(NamedTuple):
    sensor_id: int
    device_id: int
    topic: str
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


def _resolve_can_lift_auto_raise_script() -> str:
    candidates = [
        os.path.join(SCRIPTS_ROOT, "can_lift_auto_raise.py"),
        os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "scripts", "can_lift_auto_raise.py")),
    ]
    for cand in candidates:
        if os.path.isfile(cand):
            return cand
    raise RuntimeError(f"can_lift_auto_raise.py not found (checked: {', '.join(candidates)})")


def _resolve_bridge_script(filename: str) -> str:
    candidates = [
        os.path.join(get_package_share_directory("gazebo_sim_bridge"), "scripts", filename),
        os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "scripts", filename)),
    ]
    for cand in candidates:
        if os.path.isfile(cand):
            return cand
    raise RuntimeError(f"{filename} not found (checked: {', '.join(candidates)})")


def _ensure_world_plugins(world_path: str, *, need_sensors: bool = False, need_contact: bool = False) -> str:
    """Return a world SDF path with requested Gazebo system plugins (ogre2 Sensors and/or Contact) present."""
    if (not need_sensors and not need_contact) or not world_path or not os.path.isfile(world_path):
        return world_path
    with open(world_path, encoding="utf-8") as fh:
        text = fh.read()
    add_sensors = need_sensors and ("gz-sim-sensors-system" not in text and "gz::sim::systems::Sensors" not in text)
    add_contact = need_contact and ("gz-sim-contact-system" not in text and "gz::sim::systems::Contact" not in text)
    if not add_sensors and not add_contact:
        return world_path
    snippets = []
    if add_sensors:
        snippets.append(
            '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">\n'
            "      <render_engine>ogre2</render_engine>\n"
            "    </plugin>\n"
        )
    if add_contact:
        snippets.append(
            '    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>\n'
        )
    insert_at = text.rfind("</world>")
    if insert_at >= 0:
        patched = text[:insert_at] + "".join(snippets) + text[insert_at:]
    else:
        m = _WORLD_NAME_RE.search(text)
        if not m:
            return world_path
        close_idx = text.find("/>", m.start())
        if close_idx < 0:
            return world_path
        patched = text[:close_idx] + ">\n" + "".join(snippets) + "  </world>" + text[close_idx + 2 :]
    tmp_dir = os.environ.get("ROS_HOME") or tempfile.gettempdir()
    os.makedirs(tmp_dir, exist_ok=True)
    fd, out_path = tempfile.mkstemp(prefix="gz_sensors_world_", suffix=".sdf", dir=tmp_dir)
    with os.fdopen(fd, "w", encoding="utf-8") as fh:
        fh.write(patched)
    return out_path


def _ensure_world_sensors_plugin(world_path: str) -> str:
    """Return a world SDF path with gz-sim-sensors-system (ogre2) present when GPU sensors are opted in."""
    return _ensure_world_plugins(world_path, need_sensors=True)


def _read_world_pose_meta(world_path: str) -> tuple[str, dict[str, float]]:
    """Read <world name='...'> and optional <!-- rig_pose_spec: ... --> from a world SDF."""
    if not world_path or not os.path.isfile(world_path):
        return ("default", {})
    with open(world_path, encoding="utf-8") as fh:
        text = fh.read()
    wm = _WORLD_NAME_RE.search(text)
    world_name = wm.group(1) if wm else "default"
    pm = _POSE_SPEC_RE.search(text)
    if not pm:
        if "rig_pose_spec:" in text:
            raise RuntimeError(f"malformed rig_pose_spec comment in {world_path}")
        return (world_name, {})
    body = pm.group(1).strip()
    if not body:
        raise RuntimeError(f"empty rig_pose_spec comment in {world_path}")
    spec: dict[str, float] = {}
    for tok in body.split():
        k, sep, v = tok.partition("=")
        if not sep:
            raise RuntimeError(f"invalid rig_pose_spec token '{tok}' in {world_path}")
        fv = float(v)
        if not math.isfinite(fv):
            raise RuntimeError(f"non-finite rig_pose_spec {k}={v!r} in {world_path}")
        spec[k] = fv
    return (world_name, spec)


def _yaml_scalar_to_arg(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def _load_robot_defaults(robot: str) -> dict:
    if not robot or "/" in robot or "\\" in robot or robot in (".", ".."):
        raise RuntimeError(f"invalid robot stem '{robot}'")
    defaults_path = os.path.join(MODELS_ROOT, robot, "launch_defaults.yaml")
    if not os.path.isfile(defaults_path):
        available = sorted(
            d for d in os.listdir(MODELS_ROOT)
            if os.path.isfile(os.path.join(MODELS_ROOT, d, "launch_defaults.yaml"))
        ) if os.path.isdir(MODELS_ROOT) else []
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
    return {k: _yaml_scalar_to_arg(data[k]) for k in REQUIRED_DEFAULT_KEYS} | {
        "requires_body_visual_xacro": bool(data.get("requires_body_visual_xacro", False)),
        "enable_arm": _yaml_scalar_to_arg(data.get("enable_arm", False)),
        "enable_gripper": _yaml_scalar_to_arg(data.get("enable_gripper", False)),
        "imu_accel_noise_std_mps2": float(data.get("imu_accel_noise_std_mps2", 0.02)),
        "imu_gyro_noise_std_rad_s": float(data.get("imu_gyro_noise_std_rad_s", 0.002)),
        "imu_accel_bias_rw_std": float(data.get("imu_accel_bias_rw_std", 0.001)),
        "imu_gyro_bias_rw_std": float(data.get("imu_gyro_bias_rw_std", 0.0002)),
        "imu_accel_bias_init_std_mps2": float(data.get("imu_accel_bias_init_std_mps2", 0.0)),
        "imu_gyro_bias_init_std_rad_s": float(data.get("imu_gyro_bias_init_std_rad_s", 0.0)),
        "imu_orient_rp_noise_std_rad": float(data.get("imu_orient_rp_noise_std_rad", 0.0)),
        "imu_orient_yaw_noise_std_rad": float(data.get("imu_orient_yaw_noise_std_rad", 0.0)),
        "imu_orient_yaw_bias_drift": str(data.get("imu_orient_yaw_bias_drift", "false")).strip().lower() == "true",
        "imu_latency_jitter_s": float(data.get("imu_latency_jitter_s", 0.001)),
        "imu_accel_scale": float(data.get("imu_accel_scale", 1.0)),
        "imu_gyro_scale": float(data.get("imu_gyro_scale", 1.0)),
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


def _camera_info_topic_for(image_topic: str) -> str:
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
        if sensor_model == "realsense_d435":
            return [0.015, 0.0, 0.0]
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
        info_topic = _camera_info_topic_for(topic)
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


def _load_robot_kinematics(robot: str) -> dict:
    model_path = os.path.join(MODELS_ROOT, robot, "model.yaml")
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
        sensors,
        "back_depth",
        "back_d455",
        "/depth_1/image",
        front_depth["min_depth_m"],
        front_depth["max_depth_m"],
        model_path,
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
    default_cam_w, default_cam_h = _parse_camera_default_resolution(sensors, model_path)

    def _lidar_spec(key: str) -> dict:
        raw_l = sensors.get(key)
        lcfg = raw_l if isinstance(raw_l, dict) else {}
        fov_deg = float(lcfg.get("fov_deg", 360.0 if robot in ("trolley_cart", "generic_diff_drive") else 270.0))
        full_circle = abs(fov_deg) >= 359.5
        fov_min_deg = -180.0 if full_circle else -45.0
        fov_max_deg = 180.0 if full_circle else (fov_min_deg + fov_deg)
        default_beams = 720 if robot == "generic_diff_drive" else (2160 if robot == "trolley_cart" else 811)
        beams = default_beams if robot == "generic_diff_drive" else int(lcfg.get("beams", default_beams))
        rate_hz = float(lcfg.get("rate_hz", 10.0 if full_circle else 15.0))
        sweep_dir = -1 if robot == "trolley_cart" else int(lcfg.get("sweep_direction", 1))
        min_range_m = 0.03 if robot == "trolley_cart" else float(lcfg.get("min_range_m", 0.05))
        max_range_m = float(lcfg.get("max_range_m", 25.0))
        upside_down = bool(lcfg.get("upside_down", False))
        raw_sv = lcfg.get("sim_view_deg")
        sim_view_str = ""
        if isinstance(raw_sv, (list, tuple)) and len(raw_sv) == 2:
            sim_view_str = f"{float(raw_sv[0])} {float(raw_sv[1])}"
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
            "range_noise_per_m": float(lcfg.get("range_noise_per_m", 0.0004)),
            "range_bias_rw_std": float(lcfg.get("range_bias_rw_std", 0.0005)),
            "dropout_prob": float(lcfg.get("dropout_prob", 0.0)),
            "heavy_tail_prob": 0.0 if full_circle else 0.005,
            "burst_dropout_prob": 0.0 if full_circle else 0.001,
        }

    return {
        "wheel_radius_m": float(geom.get("wheel_radius_m", 0.08)),
        "wheel_separation_m": float(geom.get("wheel_base_m", 0.50)),
        "max_wheel_speed_rad_s": float(limits.get("max_wheel_speed_rad_s", 25.0)),
        "has_depth": front_depth["present"] or back_depth["present"],
        "has_cameras": bool(cameras),
        "supports_calibrated_lidar_mounts": bool(capabilities.get("calibrated_lidar_mounts", False)),
        "cameras": cameras,
        "camera_nominal_exposure_absolute": camera_nominal_exposures,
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


def _xacro_declares_arg(xacro_path: str, arg_name: str) -> bool:
    try:
        with open(xacro_path, encoding="utf-8") as fh:
            text = fh.read()
    except OSError:
        return False
    stripped = re.sub(r"<!--.*?-->", "", text, flags=re.DOTALL)
    return bool(re.search(rf"""<xacro:arg\s+[^>]*name=["']{re.escape(arg_name)}["']""", stripped))


def _resolve_d455_min_depth_m(
    model_min_depth_m: float,
    width: str,
    height: str,
    sensor_model: str | None = "realsense_d455",
    ros_ns: str | None = None,
) -> float:
    min_m = float(model_min_depth_m)
    if (width, height) == ("640", "480"):
        return min_m
    if sensor_model == "realsense_d455":
        return max(min_m, 0.35)
    if sensor_model is None and (width, height) == ("848", "480") and ros_ns in (None, "front_d455", "back_d455"):
        return max(min_m, 0.35)
    return min_m


def _resolve_arg(context, name: str, fallback: str) -> str:
    val = LaunchConfiguration(name).perform(context).strip()
    return fallback if (not val or val == "auto") else val


def _build_robot_nodes(context, *args, **kwargs):
    world_path = LaunchConfiguration("world").perform(context).strip()
    headless = LaunchConfiguration("headless").perform(context).strip().lower() != "false"
    world_name, pose_spec = _read_world_pose_meta(world_path)

    robot = LaunchConfiguration("robot").perform(context).strip() or "generic_diff_drive"
    sim_seed_raw = LaunchConfiguration("sim_seed").perform(context).strip()
    master_seed, seed_source, derived_seeds = _resolve_sim_seed(sim_seed_raw)
    print(
        f"[gazebo_sim_launch] sim_seed={master_seed}({seed_source}) "
        f"wheel={derived_seeds['wheel']} lidar={derived_seeds['lidar_0']}/{derived_seeds['lidar_1']} "
        f"imu={derived_seeds['imu_model']}/{derived_seeds['imu_jitter']} "
        f"depth={derived_seeds['depth_0']}/{derived_seeds['depth_1']} "
        f"d455={derived_seeds['d455_front']}/{derived_seeds['d455_back']} arm={derived_seeds['arm']}",
        flush=True,
    )
    defaults = _load_robot_defaults(robot)
    kinematics = _load_robot_kinematics(robot)
    transport_mode = LaunchConfiguration("transport_mode").perform(context).strip().lower() or "gzs1"
    if transport_mode not in ("gzs1", "ros2", "both"):
        raise RuntimeError(f"invalid transport_mode '{transport_mode}' (expected gzs1|ros2|both)")
    sim_backend = LaunchConfiguration("sim_backend").perform(context).strip().lower() or "cli"
    if sim_backend not in ("cli", "gzserver"):
        raise RuntimeError(f"invalid sim_backend '{sim_backend}' (expected cli|gzserver)")
    use_gzs1 = transport_mode in ("gzs1", "both")
    use_ros2 = transport_mode in ("ros2", "both")
    enable_sim_clock = LaunchConfiguration("enable_sim_clock").perform(context).strip().lower() == "true"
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
    camera_width = _resolve_arg(context, "camera_width", str(kinematics["default_camera_width"]))
    camera_height = _resolve_arg(context, "camera_height", str(kinematics["default_camera_height"]))
    camera_fps = LaunchConfiguration("camera_fps").perform(context).strip() or "30"
    publish_odom_tf = LaunchConfiguration("publish_odom_tf").perform(context).strip().lower() != "false"
    enable_d455_full = LaunchConfiguration("enable_d455_full_streams").perform(context).strip().lower() == "true"
    f_color = enable_d455_full or (LaunchConfiguration("enable_front_d455_color").perform(context).strip().lower() == "true")
    f_depth = enable_d455_full or (LaunchConfiguration("enable_front_d455_depth").perform(context).strip().lower() == "true")
    f_aligned = enable_d455_full or (LaunchConfiguration("enable_front_d455_aligned_depth").perform(context).strip().lower() == "true")
    f_pc = enable_d455_full or (LaunchConfiguration("enable_front_d455_pointcloud").perform(context).strip().lower() == "true")
    f_infra = enable_d455_full or (LaunchConfiguration("enable_front_d455_infra").perform(context).strip().lower() == "true")
    f_imu = LaunchConfiguration("enable_front_d455_imu").perform(context).strip().lower() == "true"
    b_color = enable_d455_full or (LaunchConfiguration("enable_back_d455_color").perform(context).strip().lower() == "true")
    b_depth = enable_d455_full or (LaunchConfiguration("enable_back_d455_depth").perform(context).strip().lower() == "true")
    b_aligned = enable_d455_full or (LaunchConfiguration("enable_back_d455_aligned_depth").perform(context).strip().lower() == "true")
    b_pc = enable_d455_full or (LaunchConfiguration("enable_back_d455_pointcloud").perform(context).strip().lower() == "true")
    b_infra = enable_d455_full or (LaunchConfiguration("enable_back_d455_infra").perform(context).strip().lower() == "true")
    b_imu = LaunchConfiguration("enable_back_d455_imu").perform(context).strip().lower() == "true"
    enable_wt901_imu = LaunchConfiguration("enable_wt901_imu").perform(context).strip().lower() != "false"
    d455_depth_w_raw = LaunchConfiguration("d455_depth_width").perform(context).strip() or "848"
    d455_depth_h_raw = LaunchConfiguration("d455_depth_height").perform(context).strip() or "480"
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
    d455_depth_w = str(d455_depth_w_int)
    d455_depth_h = str(d455_depth_h_int)
    d455_depth_fps = LaunchConfiguration("d455_depth_fps").perform(context).strip() or "30"
    d455_color_w = LaunchConfiguration("d455_color_width").perform(context).strip() or "848"
    d455_color_h = LaunchConfiguration("d455_color_height").perform(context).strip() or "480"
    d455_color_fps = LaunchConfiguration("d455_color_fps").perform(context).strip() or "30"
    d455_subpixel_rms_px = float(LaunchConfiguration("d455_subpixel_rms_px").perform(context).strip() or "0.08")
    depth_source = LaunchConfiguration("depth_source").perform(context).strip().lower() or "analytic"
    if depth_source not in ("analytic", "d455", "realsense"):
        raise RuntimeError("depth_source must be analytic, d455, or realsense")
    is_rendered_depth = depth_source in ("d455", "realsense")
    if depth_mode == "cpu" and is_rendered_depth:
        raise RuntimeError(f"depth_mode:=cpu conflicts with depth_source:={depth_source}")
    if enable_gpu_depth:
        enable_depth = True
        if not is_rendered_depth:
            depth_source = "d455"
            is_rendered_depth = True
    elif depth_mode == "gpu" and enable_depth:
        if not is_rendered_depth:
            depth_source = "d455"
            is_rendered_depth = True
    front_depth_cfg = kinematics["front_depth"]
    back_depth_cfg = kinematics["back_depth"]
    if enable_depth and not kinematics["has_depth"]:
        raise RuntimeError(f"enable_depth:=true requires a depth-capable robot model (robot '{robot}' has no depth sensors)")
    if is_rendered_depth:
        if not (use_gzs1 and enable_depth and kinematics["has_depth"]):
            raise RuntimeError(f"depth_source:={depth_source} requires a depth-capable robot model and GZS1 depth relay")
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
    any_d455_gpu_stream = kinematics["has_depth"] and (f_color or f_depth or f_infra or b_color or b_depth or b_infra)
    any_robot_camera_stream = kinematics["has_cameras"] and enable_cameras
    lidar_backend = LaunchConfiguration("lidar_backend").perform(context).strip().lower() or "swept"
    if lidar_backend not in ("swept", "gpu_lidar"):
        raise RuntimeError(f"invalid lidar_backend '{lidar_backend}' (expected swept|gpu_lidar)")
    gpu_lidar_sub_sweeps_raw = LaunchConfiguration("gpu_lidar_sub_sweeps").perform(context).strip() or "10"
    if not _ASCII_DIGITS_RE.fullmatch(gpu_lidar_sub_sweeps_raw) or int(gpu_lidar_sub_sweeps_raw, 10) < 1:
        raise RuntimeError(f"invalid gpu_lidar_sub_sweeps '{gpu_lidar_sub_sweeps_raw}' (expected integer >= 1)")
    gpu_lidar_sub_sweeps = int(gpu_lidar_sub_sweeps_raw, 10)
    enable_bumper_contact = LaunchConfiguration("enable_bumper_contact").perform(context).strip().lower() == "true"
    use_gpu_lidar = lidar_backend == "gpu_lidar"
    need_sensors_plugin = any_d455_gpu_stream or any_robot_camera_stream or use_gpu_lidar
    if need_sensors_plugin or enable_bumper_contact:
        world_path = _ensure_world_plugins(
            world_path, need_sensors=need_sensors_plugin, need_contact=enable_bumper_contact
        )
    enable_lidar_1 = _resolve_arg(context, "enable_lidar_1", defaults["enable_lidar_1"])
    enable_arm = _resolve_arg(context, "enable_arm", defaults["enable_arm"])
    enable_gripper = _resolve_arg(context, "enable_gripper", defaults["enable_gripper"])
    imu_latency_s = _resolve_arg(context, "imu_latency_s", defaults["imu_latency_s"])
    watchdog_ms = _resolve_arg(context, "watchdog_ms", defaults["watchdog_ms"])
    lidar_noise_std_m = _resolve_arg(context, "lidar_noise_std_m", defaults["lidar_noise_std_m"])
    lidar_scan_z_m = LaunchConfiguration("lidar_scan_z_m").perform(context).strip()
    slices_per_rev = LaunchConfiguration("slices_per_rev").perform(context)
    zero_slip = LaunchConfiguration("zero_slip").perform(context)
    use_slip_map = LaunchConfiguration("use_slip_map").perform(context).strip()
    slip_map_uri = LaunchConfiguration("slip_map_uri").perform(context).strip()
    unsafe_wd = LaunchConfiguration("unsafe_disable_watchdog_for_red_test").perform(context)
    bind_host = LaunchConfiguration("bind_host").perform(context)
    spawn_x = _resolve_arg(context, "spawn_x", f"{pose_spec.get('spawn_x', 0.0):.4f}")
    spawn_y = _resolve_arg(context, "spawn_y", f"{pose_spec.get('spawn_y', 0.0):.4f}")
    spawn_z = _resolve_arg(context, "spawn_z", f"{pose_spec.get('spawn_z', 0.02):.4f}")
    spawn_yaw = _resolve_arg(context, "spawn_yaw", f"{pose_spec.get('spawn_yaw', 0.0):.6f}")
    lift_h_str = _resolve_arg(context, "initial_lift_height_m", f"{pose_spec.get('lift_height_m', 0.0):.4f}")
    initial_lift_h = float(lift_h_str)
    if not math.isfinite(initial_lift_h) or initial_lift_h < 0.0:
        raise RuntimeError(f"invalid initial_lift_height_m '{lift_h_str}'")
    body_visual_xacro = LaunchConfiguration("body_visual_xacro").perform(context).strip()

    xacro_path = os.path.join(MODELS_ROOT, robot, f"{robot}.urdf.xacro")
    if not os.path.isfile(xacro_path):
        raise RuntimeError(f"robot xacro not found: '{xacro_path}'")

    xacro_args = [
        f"slices_per_rev:={slices_per_rev}",
        f"zero_slip:={zero_slip}",
        f"watchdog_ms:={watchdog_ms}",
        f"unsafe_disable_watchdog_for_red_test:={unsafe_wd}",
        f"lidar_noise_std_m:={lidar_noise_std_m}",
        f"enable_lidar_1:={enable_lidar_1}",
        f"wheel_noise_seed:={derived_seeds['wheel']}",
        f"lidar_0_noise_seed:={derived_seeds['lidar_0']}",
        f"lidar_1_noise_seed:={derived_seeds['lidar_1']}",
        f"depth_0_noise_seed:={derived_seeds['depth_0']}",
        f"depth_1_noise_seed:={derived_seeds['depth_1']}",
        f"arm_noise_seed:={derived_seeds['arm']}",
    ]
    calibrated = LaunchConfiguration("rig93_calibrated_lidar_mounts").perform(context).strip().lower()
    if calibrated not in ("true", "false"):
        raise RuntimeError("rig93_calibrated_lidar_mounts must be true or false")
    if calibrated == "true":
        if not (
            kinematics["supports_calibrated_lidar_mounts"]
            and _xacro_declares_arg(xacro_path, "rig93_calibrated_lidar_mounts")
        ):
            raise RuntimeError(f"rig93_calibrated_lidar_mounts is not supported by robot '{robot}'")
        xacro_args.append("rig93_calibrated_lidar_mounts:=true")
    if lidar_scan_z_m and lidar_scan_z_m != "auto":
        xacro_args.append(f"lidar_scan_z_m:={lidar_scan_z_m}")
    if use_gpu_lidar:
        xacro_args.extend([
            "lidar_backend:=gpu_lidar",
            f"gpu_lidar_sub_sweeps:={gpu_lidar_sub_sweeps}",
        ])
    if enable_bumper_contact:
        xacro_args.append("enable_bumper_contact:=true")
    if enable_arm.lower() == "true":
        xacro_args.append("enable_arm:=true")
    if enable_gripper.lower() == "true" and _xacro_declares_arg(xacro_path, "enable_gripper"):
        xacro_args.append("enable_gripper:=true")
    if use_slip_map.lower() == "true":
        xacro_args.append("use_slip_map:=true")
        if slip_map_uri:
            xacro_args.append(f"slip_map_uri:={slip_map_uri}")
    if initial_lift_h > 1e-6:
        xacro_args.append(f"initial_lift_height_m:={initial_lift_h:.4f}")
    if kinematics["has_depth"]:
        xacro_args.extend([
            f"enable_front_d455_color:={'true' if f_color else 'false'}",
            f"enable_front_d455_depth:={'true' if f_depth else 'false'}",
            f"enable_front_d455_infra:={'true' if f_infra else 'false'}",
            f"enable_front_d455_imu:={'true' if f_imu else 'false'}",
            f"enable_back_d455_color:={'true' if b_color else 'false'}",
            f"enable_back_d455_depth:={'true' if b_depth else 'false'}",
            f"enable_back_d455_infra:={'true' if b_infra else 'false'}",
            f"enable_back_d455_imu:={'true' if b_imu else 'false'}",
            f"d455_depth_width:={d455_depth_w}",
            f"d455_depth_height:={d455_depth_h}",
            f"d455_depth_fps:={d455_depth_fps}",
            f"d455_color_width:={d455_color_w}",
            f"d455_color_height:={d455_color_h}",
            f"d455_color_fps:={d455_color_fps}",
            f"enable_wt901_imu:={'true' if enable_wt901_imu else 'false'}",
        ])
    if any_robot_camera_stream:
        xacro_args.extend([
            "enable_cameras:=true",
            f"camera_width:={camera_width}",
            f"camera_height:={camera_height}",
            f"camera_fps:={camera_fps}",
        ])
    if defaults["requires_body_visual_xacro"]:
        if not body_visual_xacro or not os.path.isfile(body_visual_xacro):
            raise RuntimeError(
                f"robot '{robot}' requires generated body_visual_xacro file (got '{body_visual_xacro}')"
            )
        xacro_args.append(f"body_visual_xacro:={body_visual_xacro}")

    # Optional realism & model-specific overrides: forward only when explicitly set AND declared by this robot's xacro.
    for opt_arg in (
        "wheel_state_rate_hz",
        "enable_battery_discharge",
        "hold_at_dock_torque_nm",
        "lidar_scan_rate_hz",
        "lidar_low_remission_max_range_m",
        "lidar_heavy_tail_prob",
        "lidar_burst_dropout_prob",
        "lidar_model",
        "stock_unballasted",
        "enable_front_anti_tip_caster",
        "rear_ballast_mass_kg",
        "wrist_d435_pitch_rad",
        "arm_init_pose",
    ):
        opt_val = LaunchConfiguration(opt_arg).perform(context).strip()
        if opt_val and _xacro_declares_arg(xacro_path, opt_arg):
            xacro_args.append(f"{opt_arg}:={opt_val}")

    xacro_cmd = ["xacro", " ", xacro_path]
    for item in xacro_args:
        xacro_cmd.extend([" ", item])
    robot_description = ParameterValue(Command(xacro_cmd), value_type=str)

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    orgo_deck_on = os.environ.get("GAZEBO_SIM_ORGO_DECK", "false").lower() == "true"
    start_paused = (initial_lift_h > 1e-6) and (not orgo_deck_on)
    if sim_backend == "gzserver":
        gz_actions = [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_server.launch.py")
                ),
                launch_arguments={"world_sdf_file": world_path, "verbosity_level": "3"}.items(),
            )
        ]
        if not headless:
            gz_actions.append(ExecuteProcess(cmd=["stdbuf", "-oL", "-eL", "gz", "sim", "-g", "-v", "3"], output="screen"))
    else:
        gz_cmd = ["stdbuf", "-oL", "-eL", "gz", "sim", "-v", "3"]
        if not start_paused:
            gz_cmd.append("-r")
        if headless:
            gz_cmd.extend(["-s", "--headless-rendering"])
        gz_cmd.append(world_path)
        gz_actions = [ExecuteProcess(cmd=gz_cmd, output="screen")]

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-name", robot,
            "-x", spawn_x,
            "-y", spawn_y,
            "-z", spawn_z,
            "-Y", spawn_yaw,
        ],
        output="screen",
    )

    imu_remappings = [("/gazebo_sim/imu", "/imu")] if (use_ros2 and not use_gzs1) else []
    imu_node = Node(
        package="gazebo_sim_bridge",
        executable="imu_noise_delay_node",
        parameters=[
            {
                "noise_seed": int(derived_seeds["imu_model"]),
                "jitter_seed": int(derived_seeds["imu_jitter"]),
                "stamp_latency_s": float(imu_latency_s),
                "latency_jitter_s": defaults["imu_latency_jitter_s"],
                "accel_noise_std_mps2": defaults["imu_accel_noise_std_mps2"],
                "gyro_noise_std_rad_s": defaults["imu_gyro_noise_std_rad_s"],
                "accel_bias_rw_std": defaults["imu_accel_bias_rw_std"],
                "gyro_bias_rw_std": defaults["imu_gyro_bias_rw_std"],
                "accel_bias_init_std_mps2": defaults["imu_accel_bias_init_std_mps2"],
                "gyro_bias_init_std_rad_s": defaults["imu_gyro_bias_init_std_rad_s"],
                "orient_rp_noise_std_rad": defaults["imu_orient_rp_noise_std_rad"],
                "orient_yaw_noise_std_rad": defaults["imu_orient_yaw_noise_std_rad"],
                "orient_yaw_bias_drift": defaults["imu_orient_yaw_bias_drift"],
                "accel_scale": defaults["imu_accel_scale"],
                "gyro_scale": defaults["imu_gyro_scale"],
            }
        ],
        remappings=imu_remappings,
        output="screen",
    )

    seed_env_actions = [
        SetEnvironmentVariable("GAZEBO_SIM_SEED_WHEEL", str(derived_seeds["wheel"])),
        SetEnvironmentVariable("GAZEBO_SIM_SEED_LIDAR_0", str(derived_seeds["lidar_0"])),
        SetEnvironmentVariable("GAZEBO_SIM_SEED_LIDAR_1", str(derived_seeds["lidar_1"])),
        SetEnvironmentVariable("GAZEBO_SIM_SEED_ARM", str(derived_seeds["arm"])),
    ]
    actions = [*seed_env_actions, *gz_actions, rsp_node, spawn_entity, imu_node]
    if use_gzs1:
        if any_robot_camera_stream and len(kinematics["cameras"]) > 2:
            raise RuntimeError(
                f"GZS1 link bridge supports at most 2 camera streams; robot '{robot}' defines "
                f"{len(kinematics['cameras'])}"
            )
        link_bridge_params = {
            "bind_host": bind_host,
            "enable_lidar_1": enable_lidar_1.lower() == "true",
            "enable_arm": enable_arm.lower() == "true",
            "enable_gripper": enable_gripper.lower() == "true",
            "enable_sim_clock": enable_sim_clock,
            "enable_depth": enable_depth,
            "enable_depth_0": front_depth_cfg["present"],
            "enable_depth_1": back_depth_cfg["present"],
            "depth_source": depth_source,
            "depth_width": d455_depth_w_int,
            "depth_height": d455_depth_h_int,
            "require_depth_stamp": kinematics["has_depth"] and depth_source == "analytic",
            "enable_cameras": any_robot_camera_stream,
            "enable_camera_0": any_robot_camera_stream and len(kinematics["cameras"]) >= 1,
            "enable_camera_1": any_robot_camera_stream and len(kinematics["cameras"]) >= 2,
            "camera_width_px": int(camera_width),
            "camera_height_px": int(camera_height),
            "camera_rate_hz": float(camera_fps),
            "default_watchdog_ms": int(watchdog_ms),
        }
        if front_depth_cfg["present"]:
            link_bridge_params["depth0_ros_ns"] = front_depth_cfg["ros_ns"]
            link_bridge_params["depth0_gz_topic"] = front_depth_cfg["topic"]
        if back_depth_cfg["present"]:
            link_bridge_params["depth1_ros_ns"] = back_depth_cfg["ros_ns"]
            link_bridge_params["depth1_gz_topic"] = back_depth_cfg["topic"]
        if any_robot_camera_stream:
            nom_map = kinematics.get("camera_nominal_exposure_absolute") or {}
            cam0 = kinematics["cameras"][0]
            link_bridge_params["camera0_device_id"] = cam0.device_id
            link_bridge_params["camera0_topic"] = cam0.topic
            link_bridge_params["camera0_nominal_exposure_absolute"] = int(nom_map.get(cam0.sensor_id, 157))
            if len(kinematics["cameras"]) > 1:
                cam1 = kinematics["cameras"][1]
                link_bridge_params["camera1_device_id"] = cam1.device_id
                link_bridge_params["camera1_topic"] = cam1.topic
                link_bridge_params["camera1_nominal_exposure_absolute"] = int(nom_map.get(cam1.sensor_id, 157))
        if use_gpu_lidar:
            # gpu_lidar_swept_composer.py binds the real GZS1 lidar ports 26560/26561; move
            # gazebo_sim_link_bridge_node's unused SweptLidar ports to private container ports.
            link_bridge_params["lidar0_port"] = 26562
            link_bridge_params["lidar1_port"] = 26563
        link_bridge = Node(
            package="gazebo_sim_bridge",
            executable="gazebo_sim_link_bridge_node",
            parameters=[link_bridge_params],
            output="screen",
        )
        actions.append(link_bridge)

    if use_ros2:
        ros2_adapter = Node(
            package="gazebo_sim_bridge",
            executable="ros2_standard_adapter_node",
            parameters=[
                {
                    "use_sim_time": True,
                    "wheel_radius_m": kinematics["wheel_radius_m"],
                    "wheel_separation_m": kinematics["wheel_separation_m"],
                    "max_wheel_speed_rad_s": kinematics["max_wheel_speed_rad_s"],
                    "default_watchdog_ms": int(watchdog_ms),
                    "publish_tf": publish_odom_tf,
                    "enable_arm": enable_arm.lower() == "true",
                    "has_depth": kinematics["has_depth"],
                }
            ],
            output="screen",
        )
        bridge_args = []
        bridge_remaps = []
        if not use_gpu_lidar:
            bridge_args.append("/lidar_0/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan")
            bridge_remaps.append(("/lidar_0/scan", "/scan"))
            if enable_lidar_1.lower() == "true":
                bridge_args.append("/lidar_1/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan")
                bridge_remaps.append(("/lidar_1/scan", "/scan_1"))
        if kinematics["has_depth"]:
            if front_depth_cfg["present"]:
                bridge_args.append(f"{front_depth_cfg['topic']}@sensor_msgs/msg/Image[gz.msgs.Image")
            if back_depth_cfg["present"]:
                bridge_args.append(f"{back_depth_cfg['topic']}@sensor_msgs/msg/Image[gz.msgs.Image")
        if bridge_args:
            ros2_sensor_bridge = Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="ros2_sensor_bridge",
                arguments=bridge_args,
                remappings=bridge_remaps,
                output="screen",
            )
            actions.extend([ros2_adapter, ros2_sensor_bridge])
        else:
            actions.append(ros2_adapter)

    if use_gpu_lidar:
        gpu_lidar_bridge_args = [
            "/lidar_0/gpu_raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/gazebo_sim/fault/lidar@std_msgs/msg/String[gz.msgs.StringMsg",
        ]
        if enable_lidar_1.lower() == "true":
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
        composer_script = _resolve_bridge_script("gpu_lidar_swept_composer.py")
        lidar_model_val = LaunchConfiguration("lidar_model").perform(context).strip().lower()
        swappable_presets = {
            "lds_02": {"beams": 360, "rate_hz": 5.0, "min_range_m": 0.16, "max_range_m": 8.0, "range_noise_per_m": 0.010},
            "ydlidar_tg50": {"beams": 2857, "rate_hz": 7.0, "min_range_m": 0.05, "max_range_m": 50.0, "range_noise_per_m": 0.005},
            "ydlidar_tg15": {"beams": 2857, "rate_hz": 7.0, "min_range_m": 0.05, "max_range_m": 15.0, "range_noise_per_m": 0.004},
            "rplidar_s3": {"beams": 3200, "rate_hz": 10.0, "min_range_m": 0.05, "max_range_m": 40.0, "range_noise_per_m": 0.001},
        }
        lidar_slots = [(0, "lidar_0", 26560, "/scan", derived_seeds["lidar_0"])]
        if enable_lidar_1.lower() == "true":
            lidar_slots.append((1, "lidar_1", 26561, "/scan_1", derived_seeds["lidar_1"]))
        zero_lidar_noise = float(lidar_noise_std_m) <= 0.0
        for sid, lkey, gzs1_port, ros2_alias, lseed in lidar_slots:
            lspec = dict(kinematics[lkey])
            if sid == 0 and lidar_model_val in swappable_presets and _xacro_declares_arg(xacro_path, "lidar_model"):
                lspec.update(swappable_presets[lidar_model_val])
            cmd = [
                "python3", "-B", composer_script,
                "--sensor-id", str(sid),
                "--frame-id", f"{lkey}_link",
                "--raw-topic", f"/{lkey}/gpu_raw",
                "--out-topic", f"/{lkey}/scan",
                "--bind-host", bind_host,
                "--gzs1-port", str(gzs1_port if use_gzs1 else 0),
                "--num-beams", str(lspec["beams"]),
                "--fov-min-deg", str(lspec["fov_min_deg"]),
                "--fov-max-deg", str(lspec["fov_max_deg"]),
                "--scan-rate-hz", str(lspec["rate_hz"]),
                "--sweep-direction", str(lspec["sweep_direction"]),
                "--min-range-m", str(lspec["min_range_m"]),
                "--max-range-m", str(lspec["max_range_m"]),
                "--sub-sweeps-per-rev", str(gpu_lidar_sub_sweeps),
                "--range-noise-per-m", str(0.0 if zero_lidar_noise else lspec["range_noise_per_m"]),
                "--range-bias-rw-std", str(0.0 if zero_lidar_noise else lspec["range_bias_rw_std"]),
                "--dropout-prob", str(0.0 if zero_lidar_noise else lspec["dropout_prob"]),
                "--heavy-tail-prob", str(0.0 if zero_lidar_noise else lspec["heavy_tail_prob"]),
                "--burst-dropout-prob", str(0.0 if zero_lidar_noise else lspec["burst_dropout_prob"]),
                "--seed", str(lseed),
            ]
            if lspec["upside_down"]:
                cmd.append("--upside-down")
            if lspec["sim_view_deg"]:
                cmd.extend(["--sim-view-deg", lspec["sim_view_deg"]])
            if use_ros2:
                cmd.extend(["--ros2-alias-topic", ros2_alias])
            actions.append(ExecuteProcess(cmd=cmd, output="screen"))

    if kinematics["has_depth"]:
        d455_bridge_args = []
        cam_specs = (
            (front_depth_cfg["present"], front_depth_cfg["model"], front_depth_cfg["ros_ns"], f_color, f_depth,
             f_aligned, f_pc, f_infra, f_imu, int(derived_seeds["d455_front"]), front_depth_cfg["baseline_m"],
             front_depth_cfg["min_depth_m"], front_depth_cfg["max_depth_m"],
             kinematics["front_depth_t_color_from_depth_opt_m"]),
            (back_depth_cfg["present"], back_depth_cfg["model"], back_depth_cfg["ros_ns"], b_color, b_depth,
             b_aligned, b_pc, b_infra, b_imu, int(derived_seeds["d455_back"]), back_depth_cfg["baseline_m"],
             back_depth_cfg["min_depth_m"], back_depth_cfg["max_depth_m"],
             kinematics["back_depth_t_color_from_depth_opt_m"]),
        )
        for c_present, c_model, cname, c_col, c_dep, c_al, c_pc, c_ir, c_imu, c_seed, c_baseline_m, c_min_m, c_max_m, c_t_opt in cam_specs:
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
                                "subpixel_rms_px": d455_subpixel_rms_px,
                                "min_depth_m": _resolve_d455_min_depth_m(
                                    c_min_m, d455_depth_w, d455_depth_h, c_model, cname
                                ),
                                "require_depth_info": is_rendered_depth,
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
    if any_robot_camera_stream:
        cam_bridge_args = []
        for cam in kinematics["cameras"]:
            info_topic = _camera_info_topic_for(cam.topic)
            cam_bridge_args.extend([
                f"{cam.topic}@sensor_msgs/msg/Image[gz.msgs.Image",
                f"{info_topic}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            ])
        actions.append(
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="robot_camera_bridge",
                arguments=cam_bridge_args,
                output="screen",
            )
        )
    if start_paused:
        unpause_proc = ExecuteProcess(
            cmd=[
                "gz", "service", "-s", f"/world/{world_name}/control",
                "--reqtype", "gz.msgs.WorldControl",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000",
                "--req", "pause: false",
            ],
            output="screen",
        )
        actions.append(RegisterEventHandler(OnProcessExit(target_action=spawn_entity, on_exit=[unpause_proc])))
    elif initial_lift_h > 1e-6 and orgo_deck_on:
        auto_raise_script = _resolve_can_lift_auto_raise_script()
        auto_raise_proc = ExecuteProcess(cmd=["python3", "-B", auto_raise_script], output="screen")
        actions.append(RegisterEventHandler(OnProcessExit(target_action=spawn_entity, on_exit=[auto_raise_proc])))

        def _on_auto_raise_exit(event, _context):
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(reason="ORGO_AUTO_RAISE: FAILED -- can2 auto-raise failed"))]
            return []

        actions.append(RegisterEventHandler(OnProcessExit(target_action=auto_raise_proc, on_exit=_on_auto_raise_exit)))
    return actions


def generate_launch_description():
    world_arg = DeclareLaunchArgument(
        "world",
        default_value=os.path.join(WORLDS_ROOT, "basic", "calibration_room.sdf"),
        description="Path to Gazebo Jetty SDF world file.",
    )
    robot_arg = DeclareLaunchArgument(
        "robot",
        default_value="generic_diff_drive",
        description="Robot model stem under /opt/gazebo_sim/models/<robot>/.",
    )
    body_visual_arg = DeclareLaunchArgument(
        "body_visual_xacro",
        default_value="",
        description="Generated body visual xacro fragment path (when requires_body_visual_xacro is true).",
    )
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="true",
        description="Run gz sim server headless (--headless-rendering); false attaches GUI viewer.",
    )
    slices_arg = DeclareLaunchArgument(
        "slices_per_rev",
        default_value="20",
        description="Angular sub-sectors per LiDAR revolution (1 = snapshot control, 15..30 = swept).",
    )
    lidar_backend_arg = DeclareLaunchArgument(
        "lidar_backend",
        default_value="swept",
        description="2D LiDAR backend: swept (CPU rolling-sweep plugin default) or gpu_lidar (OGRE2 GPU LiDAR + rolling-shutter composer).",
    )
    gpu_lidar_sub_sweeps_arg = DeclareLaunchArgument(
        "gpu_lidar_sub_sweeps",
        default_value="10",
        description="GPU sub-sweeps per revolution for lidar_backend:=gpu_lidar motion distortion (1 = snapshot, 8..16 = swept).",
    )
    enable_bumper_contact_arg = DeclareLaunchArgument(
        "enable_bumper_contact",
        default_value="false",
        description="Enable opt-in front bumper contact sensor (<sensor type='contact'> + gz-sim-contact-system).",
    )
    zero_slip_arg = DeclareLaunchArgument(
        "zero_slip",
        default_value="false",
        description="Disable wheel asymmetry, scrub, slip noise, and encoder quantization.",
    )
    use_slip_map_arg = DeclareLaunchArgument(
        "use_slip_map",
        default_value="false",
        description="Attach WheelSlip + LookupWheelSlip and zero synthetic floor-slip noise (opt-in).",
    )
    slip_map_uri_arg = DeclareLaunchArgument(
        "slip_map_uri",
        default_value="",
        description="Optional override path to square 8-bit RGB slip-map PNG when use_slip_map=true.",
    )
    watchdog_arg = DeclareLaunchArgument(
        "watchdog_ms",
        default_value="auto",
        description="Default wheel watchdog timeout ms (auto = robot default; clamped to 50..2000).",
    )
    unsafe_wd_arg = DeclareLaunchArgument(
        "unsafe_disable_watchdog_for_red_test",
        default_value="false",
        description="Test-only flag disabling the wheel watchdog for RED verification.",
    )
    imu_latency_arg = DeclareLaunchArgument(
        "imu_latency_s",
        default_value="auto",
        description="Configured IMU transport delay in seconds (auto = robot default).",
    )
    lidar_noise_arg = DeclareLaunchArgument(
        "lidar_noise_std_m",
        default_value="auto",
        description="Per-beam Gaussian range noise std in metres (auto = robot default).",
    )
    enable_lidar1_arg = DeclareLaunchArgument(
        "enable_lidar_1",
        default_value="auto",
        description="Enable second swept LiDAR on port 26561 (auto = robot default).",
    )
    enable_arm_arg = DeclareLaunchArgument(
        "enable_arm",
        default_value="auto",
        description="Enable physics manipulator arm on ports 26582/26583 (auto = robot default, false).",
    )
    enable_gripper_arg = DeclareLaunchArgument(
        "enable_gripper",
        default_value="auto",
        description="Enable physics gripper on ports 26584/26585 (auto = robot default, false).",
    )
    bind_host_arg = DeclareLaunchArgument(
        "bind_host",
        default_value="127.0.0.1",
        description="Bind address for GZS1 ZeroMQ sockets (127.0.0.1 default; never 0.0.0.0).",
    )
    spawn_x_arg = DeclareLaunchArgument("spawn_x", default_value="auto")
    spawn_y_arg = DeclareLaunchArgument("spawn_y", default_value="auto")
    spawn_z_arg = DeclareLaunchArgument("spawn_z", default_value="auto")
    spawn_yaw_arg = DeclareLaunchArgument("spawn_yaw", default_value="auto")
    initial_lift_arg = DeclareLaunchArgument("initial_lift_height_m", default_value="auto")
    calibrated_lidar_arg = DeclareLaunchArgument(
        "rig93_calibrated_lidar_mounts", default_value="false",
        description="Models with capabilities.calibrated_lidar_mounts only. Use calibrated LiDAR mounts with matching consumer transforms.",
    )
    lidar_scan_z_arg = DeclareLaunchArgument("lidar_scan_z_m", default_value="auto")
    transport_mode_arg = DeclareLaunchArgument(
        "transport_mode",
        default_value="gzs1",
        description="External transport front-end: gzs1 (ZeroMQ GZS1 wire protocol), ros2 (standard Nav2/SLAM topics), or both.",
    )
    sim_backend_arg = DeclareLaunchArgument("sim_backend", default_value="cli")
    sim_seed_arg = DeclareLaunchArgument(
        "sim_seed",
        default_value="0",
        description="Master RNG seed: 0 or random = fresh OS entropy; 1..4294967295 = deterministic replay.",
    )
    enable_sim_clock_arg = DeclareLaunchArgument("enable_sim_clock", default_value="false")
    enable_depth_arg = DeclareLaunchArgument("enable_depth", default_value="false")
    enable_gpu_depth_arg = DeclareLaunchArgument(
        "enable_gpu_depth",
        default_value="false",
        description="Enable full 848x480 OGRE2 GPU stereo depth + noisy stereo processor (implies enable_depth:=true and depth_source:=d455).",
    )
    depth_mode_arg = DeclareLaunchArgument(
        "depth_mode",
        default_value="auto",
        description="Depth camera backend mode when depth is enabled: cpu (fast 64x48 analytic hook), gpu (full 848x480 OGRE2 stereo depth), or auto (resolved by launcher).",
    )
    enable_cameras_arg = DeclareLaunchArgument("enable_cameras", default_value="false")
    camera_width_arg = DeclareLaunchArgument("camera_width", default_value="auto")
    camera_height_arg = DeclareLaunchArgument("camera_height", default_value="auto")
    camera_fps_arg = DeclareLaunchArgument("camera_fps", default_value="30")
    publish_odom_tf_arg = DeclareLaunchArgument(
        "publish_odom_tf",
        default_value="true",
        description="Publish dynamic odom -> base_link TF from ros2_standard_adapter_node (false when external EKF publishes it).",
    )
    d455_extra_args = [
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
        DeclareLaunchArgument("lidar_model", default_value=""),
        DeclareLaunchArgument("stock_unballasted", default_value=""),
        DeclareLaunchArgument("enable_front_anti_tip_caster", default_value=""),
        DeclareLaunchArgument("rear_ballast_mass_kg", default_value=""),
        DeclareLaunchArgument("wrist_d435_pitch_rad", default_value=""),
        DeclareLaunchArgument("arm_init_pose", default_value=""),
    ]

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/imu/raw@sensor_msgs/msg/Imu[gz.msgs.IMU",
        ],
        remappings=[("/imu/raw", "/gazebo_sim/imu_raw")],
        output="screen",
    )

    return LaunchDescription(
        [
            world_arg, robot_arg, body_visual_arg, headless_arg, slices_arg,
            lidar_backend_arg, gpu_lidar_sub_sweeps_arg, enable_bumper_contact_arg,
            zero_slip_arg, use_slip_map_arg, slip_map_uri_arg, watchdog_arg, unsafe_wd_arg,
            imu_latency_arg, lidar_noise_arg, enable_lidar1_arg, enable_arm_arg, enable_gripper_arg, bind_host_arg,
            spawn_x_arg, spawn_y_arg, spawn_z_arg, spawn_yaw_arg, initial_lift_arg,
            calibrated_lidar_arg, lidar_scan_z_arg, transport_mode_arg, sim_backend_arg, sim_seed_arg,
            enable_sim_clock_arg,
            DeclareLaunchArgument("depth_source", default_value="analytic"),
            enable_depth_arg, enable_gpu_depth_arg, depth_mode_arg, enable_cameras_arg, camera_width_arg, camera_height_arg, camera_fps_arg,
            publish_odom_tf_arg, *d455_extra_args, gz_bridge,
            OpaqueFunction(function=_build_robot_nodes),
        ]
    )
