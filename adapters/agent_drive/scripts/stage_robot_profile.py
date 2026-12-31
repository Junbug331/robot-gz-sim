#!/usr/bin/env python3
"""Stage a per-run hardware-mode agent_drive profile without editing adapters/agent_drive/config/.

For profiles with a checked-in directory under adapters/agent_drive/config/<profile>/, copies that
directory into --out-dir and places models/<sim_model>/model.stl alongside main.yaml.

For descriptors that declare `base_profile` (e.g. leadshine2, leadshine3, kt_cart), copies ONLY the
Gazebo transport template from adapters/agent_drive/config/<base_profile>/ and overwrites every
robot-specific parameter from adapters/agent_drive/robots/<robot>.robot.yaml.

Applies capability staging toggles (--can-lift-deck, --enable-cameras, --enable-depth,
--enable-arm, --enable-imu/--disable-imu, --enable-worker-track, --enable-io-board) uniformly
across ALL direct and base_profile robots, and always sets explicit `camera_devices: []` when
cameras and depth are both disabled so hardware-mode agent_drive never probes host /dev/video nodes.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import yaml


_MOTOR_TYPE_TO_VENDOR: dict[str, str] = {
    "leadshine": "leadshine",
    "leadshine_can": "leadshine",
    "zlac": "zlac",
    "zlac_can": "zlac",
    "moons": "moons",
    "moons_can": "moons",
    "vesc": "vesc",
    "vesc_can": "vesc",
}

_VENDOR_MOTOR_FIELDS: dict[str, dict[str, type]] = {
    "leadshine": {
        "counts_per_motor_rev": int,
        "cmd_units_per_motor_rev": int,
        "profile_acceleration": int,
        "profile_deceleration": int,
    },
    "moons": {
        "counts_per_motor_rev": int,
        "cmd_units_per_motor_rev": int,
        "profile_acceleration": int,
        "profile_deceleration": int,
    },
    "zlac": {
        "counts_per_motor_rev": int,
        "cmd_units_per_motor_rev": int,
        "max_cmd_vel": int,
        "use_drive_velocity": bool,
        "feedback_stale_ms": int,
    },
    "vesc": {
        "pole_pairs": int,
        "max_erpm": int,
        "min_erpm": int,
        "hold_current_a": float,
        "stale_ms": int,
    },
}

_GAZEBO_MOTOR_FIELDS: dict[str, type] = {
    "drive_bus_voltage_v": float,
    "watchdog_ms": int,
    "pdo_cyclic": bool,
    "sync_hz": int,
    "pdo_stale_ms": int,
}

_VALID_STEM_RE = re.compile(r"^[A-Za-z0-9_.-]+$")
_CALIB_JSON_RE = re.compile(r"^camera[0-9]+_calibration\.json$")
_DEFAULT_D455_CAMERA_IDS = [-5, -6]
_DEFAULT_D455_SERIALS = ["gz-d455-front", "gz-d455-back"]
_DEFAULT_WORKER_TRACK_MODEL = "yolov8n.onnx"
_DEFAULT_WORKER_TRACK_BACKEND = "auto"
_DEFAULT_WORKER_TRACK_IMGSZ = 416
_DEFAULT_SLAM_CAMERA_EXPOSURE = 60
_DEFAULT_CAMERA_CONTROL_ENDPOINT = "tcp://127.0.0.1:26590"
_DEFAULT_FOLLOW_MOTOR_PARAMS: dict[str, float] = {
    "distance_m": 1.5,
    "max_v": 0.8,
    "braking_mps2": 1.5,
}
_VALID_FUSION_MODES: tuple[str, ...] = ("lidar", "vision_lidar", "vision_only")


def resolve_motor_vendor(motor_type: str) -> str | None:
    """Map motor_type string to its vendor YAML block name (leadshine/zlac/moons/vesc)."""
    return _MOTOR_TYPE_TO_VENDOR.get(str(motor_type or "").strip().lower())


def _read_yaml_dict(path: Path, label: str) -> dict:
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
        raise SystemExit(f"[stage_robot_profile] REFUSED: cannot read {label} '{path}': {exc}") from exc
    return data if isinstance(data, dict) else {}


def _profile_description(main_yaml: Path) -> str:
    data = _read_yaml_dict(main_yaml, f"profile '{main_yaml.parent.name}'")
    robot = data.get("robot") if isinstance(data, dict) else None
    desc = robot.get("description") if isinstance(robot, dict) else None
    return desc.strip() if isinstance(desc, str) else ""


def resolve_source_profile_dir(agent_drive_root: Path, robot_cfg: dict) -> Path | None:
    """Resolve a robot descriptor's source_profile directory under agent_drive_root.

    Returns the existing directory for `source_profile` (e.g. `config/Smart-Cart`), or None.
    """
    primary = str(robot_cfg.get("source_profile", "")).strip()
    if not primary:
        return None
    cand = agent_drive_root / primary
    return cand if cand.is_dir() else None


def resolve_profile_and_robot(gazebo_dir: Path, requested: str) -> tuple[str, str, str | None]:
    """Dynamically resolve a profile name, robot stem, or sim_model stem to (profile, robot_stem, note)."""
    config_root = gazebo_dir / "config"
    robots_dir = gazebo_dir / "robots"
    profiles = sorted(config_root.glob("*/main.yaml")) if config_root.is_dir() else []

    def refuse(message: str) -> None:
        raise SystemExit(f"[stage_robot_profile] REFUSED: {message}")

    # 1. Exact direct profile directory under config/<requested>/main.yaml.
    selected = config_root / requested / "main.yaml"
    if selected.is_file():
        desc = _profile_description(selected)
        if not desc:
            refuse(f"profile '{requested}' is missing robot.description")
        if not _VALID_STEM_RE.fullmatch(desc) or desc in (".", ".."):
            refuse(f"profile '{requested}' has invalid robot.description '{desc}'")
        return requested, desc, None

    # 2. Exact base_profile robot descriptor robots/<requested>.robot.yaml.
    staged_yaml = robots_dir / f"{requested}.robot.yaml"
    if staged_yaml.is_file():
        rdata = _read_yaml_dict(staged_yaml, "robot descriptor")
        base_prof = str(rdata.get("base_profile", "")).strip()
        if base_prof and (config_root / base_prof / "main.yaml").is_file():
            return requested, requested, None

    # 3. Match robot.description in config/*/main.yaml (e.g. generic_diff_drive -> gazebo_generic).
    desc_matches = [p.parent.name for p in profiles if _profile_description(p) == requested]
    if desc_matches:
        if len(desc_matches) > 1:
            refuse(f"model '{requested}' matches multiple profiles: {' '.join(desc_matches)}")
        return desc_matches[0], requested, None

    # 4. Match sim_model across all robots/*.robot.yaml descriptors.
    sim_matches: list[str] = []
    if robots_dir.is_dir():
        for r_yaml in sorted(robots_dir.glob("*.robot.yaml")):
            r_data = _read_yaml_dict(r_yaml, "robot descriptor")
            if r_data.get("sim_model") == requested:
                sim_matches.append(r_yaml.name[: -len(".robot.yaml")])

    note: str | None = None
    if len(sim_matches) > 1:
        direct_matches = [m for m in sim_matches if (config_root / m / "main.yaml").is_file()]
        if len(direct_matches) == 1:
            others = [m for m in sim_matches if m != direct_matches[0]]
            note = (
                f"model '{requested}' resolved to default profile '{direct_matches[0]}' "
                f"(pass --robot {others[0]} for non-default variant)"
            )
            sim_matches = direct_matches
        else:
            refuse(f"model '{requested}' matches multiple profiles: {' '.join(sim_matches)}")

    if sim_matches:
        stem = sim_matches[0]
        if (config_root / stem / "main.yaml").is_file():
            return stem, stem, note
        stem_yaml = robots_dir / f"{stem}.robot.yaml"
        sdata = _read_yaml_dict(stem_yaml, "robot descriptor")
        if str(sdata.get("base_profile", "")).strip():
            return stem, stem, note
        cfg_for_stem = [p.parent.name for p in profiles if _profile_description(p) == stem]
        if len(cfg_for_stem) == 1:
            return cfg_for_stem[0], stem, note
        return stem, stem, note

    all_names = sorted(
        {p.parent.name for p in profiles}
        | (
            {p.name[: -len(".robot.yaml")] for p in robots_dir.glob("*.robot.yaml")}
            if robots_dir.is_dir()
            else set()
        )
    )
    refuse(f"unknown profile or model '{requested}' (available: {' '.join(all_names)})")
    raise AssertionError("unreachable")


def _stage_overrides(out_dir: Path, robot_cfg: dict) -> None:
    robot_name = str(robot_cfg["robot"])
    geom = robot_cfg.get("geometry", {}) or {}
    limits = robot_cfg.get("limits", {}) or {}
    motor = robot_cfg.get("motor", {}) or {}
    sensors = robot_cfg.get("sensors", {}) or {}
    extrinsics = sensors.get("extrinsics", {}) or {}
    imu_spec = sensors.get("imu", {}) or {}

    main_path = out_dir / "main.yaml"
    if main_path.is_file():
        main_cfg = yaml.safe_load(main_path.read_text(encoding="utf-8")) or {}
        main_cfg["simulation_enabled"] = False
        main_cfg["robot"] = {"name": robot_name, "description": robot_name}
        main_cfg["wheel_base"] = float(geom["wheel_base_m"])
        main_cfg["wheel_radius"] = float(geom["wheel_radius_m"])
        main_cfg["gear_ratio"] = float(geom["gear_ratio"])
        if "motor_type" in motor:
            main_cfg["motor_type"] = str(motor["motor_type"])
        if "robot_footprint" in geom:
            main_cfg["robot_footprint"] = geom["robot_footprint"]
        if "surge_robot_radius_m" in geom:
            main_cfg["surge_robot_radius_m"] = float(geom["surge_robot_radius_m"])
        if "stamp_latency_s" in imu_spec:
            main_cfg["deskew_imu_time_offset_s"] = float(imu_spec["stamp_latency_s"])
        if "hold_gyro_p99_dps_max" in imu_spec:
            main_cfg["imu_mount_hold_gyro_p99_dps_max"] = float(imu_spec["hold_gyro_p99_dps_max"])
        slam_overrides = robot_cfg.get("slam_overrides")
        if isinstance(slam_overrides, dict):
            for k, v in slam_overrides.items():
                main_cfg[k] = v

        lidar_blk = main_cfg.get("lidar")
        if isinstance(lidar_blk, dict):
            for idx in (0, 1):
                lkey = f"lidar_{idx}"
                if lkey in sensors and isinstance(lidar_blk.get(lkey), dict):
                    lspec = sensors[lkey]
                    dst_l = lidar_blk[lkey]
                    if "min_range_m" in lspec:
                        dst_l["min_range_m"] = float(lspec["min_range_m"])
                    if "max_range_m" in lspec:
                        dst_l["max_range_m"] = float(lspec["max_range_m"])
                    if "fov_crop_deg" in lspec:
                        crop = float(lspec["fov_crop_deg"])
                        dst_l["cut_left_deg"] = crop
                        dst_l["cut_right_deg"] = crop
                    if "upside_down" in lspec:
                        dst_l["upside_down"] = bool(lspec["upside_down"])

        if "b_T_l0" in extrinsics or "l0_T_l1" in extrinsics:
            se = main_cfg.setdefault("sensor_extrinsics", {})
            if "b_T_l0" in extrinsics:
                se["b_T_l0"] = [float(v) for v in extrinsics["b_T_l0"]]
            if "l0_T_l1" in extrinsics:
                se["l0_T_l1"] = [float(v) for v in extrinsics["l0_T_l1"]]

        if "mount_xyz_m" in imu_spec and isinstance(main_cfg.get("imu"), dict):
            gz_imu = main_cfg["imu"].get("gazebo")
            if isinstance(gz_imu, dict):
                ix, iy, iz = (float(v) for v in imu_spec["mount_xyz_m"])
                gz_imu["b_T_imu"] = [
                    1.0, 0.0, 0.0, ix,
                    0.0, 1.0, 0.0, iy,
                    0.0, 0.0, 1.0, iz,
                    0.0, 0.0, 0.0, 1.0,
                ]
        main_path.write_text(yaml.safe_dump(main_cfg, sort_keys=False), encoding="utf-8")

    motor_path = out_dir / "motor.yaml"
    if motor_path.is_file():
        motor_cfg = yaml.safe_load(motor_path.read_text(encoding="utf-8")) or {}
        prev_vendor = resolve_motor_vendor(str(motor_cfg.get("motor_type", "")))
        if "motor_type" in motor:
            motor_cfg["motor_type"] = str(motor["motor_type"])
        target_vendor = resolve_motor_vendor(str(motor_cfg.get("motor_type", "")))
        motor_cfg["wheel_radius_m"] = float(geom["wheel_radius_m"])
        motor_cfg["wheel_base_m"] = float(geom["wheel_base_m"])
        motor_cfg["gear_ratio"] = float(geom["gear_ratio"])
        motor_cfg["calibration"] = {
            "invert_left": bool(motor.get("sim_invert_left", False)),
            "invert_right": bool(motor.get("sim_invert_right", False)),
        }
        joy = motor_cfg.setdefault("joystick", {})
        if "joystick_max_v" in motor:
            joy["max_v"] = float(motor["joystick_max_v"])
        if "joystick_max_w" in motor:
            joy["max_w"] = float(motor["joystick_max_w"])
        ctrl = motor_cfg.setdefault("control", {})
        if "control_loop_hz" in motor:
            ctrl["loop_hz"] = int(motor["control_loop_hz"])
        if target_vendor is not None:
            if prev_vendor != target_vendor:
                for other_vendor in _VENDOR_MOTOR_FIELDS:
                    if other_vendor != target_vendor:
                        motor_cfg.pop(other_vendor, None)
            field_specs = _VENDOR_MOTOR_FIELDS[target_vendor]
            nested = motor.get(target_vendor) if isinstance(motor.get(target_vendor), dict) else {}
            merged_overrides = {
                k: nested[k] if k in nested else motor[k]
                for k in field_specs
                if k in nested or k in motor
            }
            if merged_overrides or (prev_vendor != target_vendor):
                vendor_blk = motor_cfg.setdefault(target_vendor, {})
                for k, val in merged_overrides.items():
                    cast = field_specs[k]
                    if cast is bool:
                        if isinstance(val, bool):
                            vendor_blk[k] = val
                        elif isinstance(val, str) and val.strip().lower() in ("true", "false", "1", "0"):
                            vendor_blk[k] = val.strip().lower() in ("true", "1")
                        else:
                            raise ValueError(f"invalid boolean for motor.{target_vendor}.{k}: {val!r}")
                    else:
                        vendor_blk[k] = cast(val)
        gz = motor_cfg.setdefault("gazebo", {})
        if "max_wheel_speed_rad_s" in limits:
            gz["max_wheel_speed_rad_s"] = float(limits["max_wheel_speed_rad_s"])
        for k, cast in _GAZEBO_MOTOR_FIELDS.items():
            if k in motor:
                val = motor[k]
                if cast is bool:
                    if isinstance(val, bool):
                        gz[k] = val
                    elif isinstance(val, str) and val.strip().lower() in ("true", "false", "1", "0"):
                        gz[k] = val.strip().lower() in ("true", "1")
                    else:
                        raise ValueError(f"invalid boolean for motor.gazebo.{k}: {val!r}")
                else:
                    gz[k] = cast(val)
        motor_path.write_text(yaml.safe_dump(motor_cfg, sort_keys=False), encoding="utf-8")


def _rgb_camera_device_ids(robot_cfg: dict, sim_dir: Path, sim_model: str) -> list[int]:
    ids: list[int] = []
    for source in (robot_cfg,):
        sensors = source.get("sensors", {}) or {}
        if isinstance(sensors, dict):
            for key, spec in sorted(sensors.items()):
                if key.startswith("camera_") and isinstance(spec, dict) and "device_id" in spec:
                    ids.append(int(spec["device_id"]))
    if ids:
        return sorted(set(ids))
    model_yaml = sim_dir / "models" / sim_model / "model.yaml"
    if model_yaml.is_file():
        mdata = _read_yaml_dict(model_yaml, "model spec")
        msensors = mdata.get("sensors", {}) or {}
        if isinstance(msensors, dict):
            for key, spec in sorted(msensors.items()):
                if key.startswith("camera_") and isinstance(spec, dict) and "device_id" in spec:
                    ids.append(int(spec["device_id"]))
    return sorted(set(ids)) if ids else [0, 4]


def _camera_nominal_exposure(
    robot_cfg: dict,
    sim_dir: Path,
    sim_model: str,
    device_id: int,
    main_cfg: dict,
) -> int:
    """Resolve manual exposure_absolute yielding gain=1.0 for the given camera device_id."""
    def _lookup_sensors(sensors: object) -> int | None:
        if not isinstance(sensors, dict):
            return None
        for key, spec in sorted(sensors.items()):
            if not key.startswith("camera_") or not isinstance(spec, dict):
                continue
            if int(spec.get("device_id", -1)) != device_id:
                continue
            val = spec.get("nominal_exposure_absolute")
            if isinstance(val, int) and not isinstance(val, bool) and val >= 1:
                return val
        return None

    found = _lookup_sensors(robot_cfg.get("sensors") if isinstance(robot_cfg, dict) else None)
    if found is not None:
        return found
    model_yaml = sim_dir / "models" / sim_model / "model.yaml"
    if model_yaml.is_file():
        mdata = _read_yaml_dict(model_yaml, "model spec")
        found = _lookup_sensors(mdata.get("sensors"))
        if found is not None:
            return found
    vs = main_cfg.get("vision_startup")
    if isinstance(vs, dict):
        ir_exp = vs.get("ir_exposure")
        if isinstance(ir_exp, int) and not isinstance(ir_exp, bool) and ir_exp >= 1:
            return ir_exp
    return _DEFAULT_SLAM_CAMERA_EXPOSURE


def _stage_worker_track_model_file(model_ref: str, out_dir: Path) -> str:
    """Copy an existing host ONNX file into out_dir/<basename> so ProfileFilePath resolves it in all modes."""
    src = Path(model_ref)
    if src.is_dir():
        raise SystemExit(
            f"[stage_robot_profile] REFUSED: --worker-track-model '{model_ref}' is a directory, expected an ONNX file"
        )
    if src.is_file():
        dst = out_dir / src.name
        try:
            same_file = dst.exists() and src.resolve() == dst.resolve()
        except OSError:
            same_file = False
        if not same_file:
            shutil.copy2(src, dst)
        return src.name
    return model_ref


def camera_control_endpoint_for_slot(robot_cfg: dict, slot: int) -> str:
    """Compute the slot-shifted GZS1 camera control REP endpoint (26590 + slot*100)."""
    if isinstance(slot, bool) or not isinstance(slot, int) or not (0 <= slot <= 9):
        print(f"[stage_robot_profile] REFUSED: --slot must be an integer in 0..9 (got {slot!r})", file=sys.stderr)
        raise SystemExit(2)
    link_blk = robot_cfg.get("link", {}) if isinstance(robot_cfg, dict) else {}
    base_ep = (
        str(link_blk.get("camera_control_endpoint", "")).strip()
        if isinstance(link_blk, dict)
        else ""
    ) or _DEFAULT_CAMERA_CONTROL_ENDPOINT
    return _shift_endpoint_port(base_ep, slot * 100)


def _stage_camera_calibrations(camera_calib_dir: Path, out_dir: Path) -> list[str]:
    if not camera_calib_dir.is_dir():
        raise SystemExit(
            f"[stage_robot_profile] REFUSED: --camera-calib-dir '{camera_calib_dir}' does not exist or is not a directory"
        )
    copied: list[str] = []
    for entry in sorted(camera_calib_dir.iterdir(), key=lambda p: p.name):
        if not _CALIB_JSON_RE.fullmatch(entry.name):
            continue
        if not entry.is_file():
            continue
        shutil.copy2(entry, out_dir / entry.name)
        copied.append(entry.name)
    if not copied:
        raise SystemExit(
            f"[stage_robot_profile] REFUSED: no camera*_calibration.json files found in '{camera_calib_dir}'"
        )
    return copied


def _prune_removed_sensor_ids(obj: object, removed_ids: set[str]) -> bool:
    """Remove any string matching removed_ids from every list in a collision_prevention document."""
    changed = False
    if isinstance(obj, dict):
        for val in obj.values():
            if _prune_removed_sensor_ids(val, removed_ids):
                changed = True
    elif isinstance(obj, list):
        filtered = [item for item in obj if not (isinstance(item, str) and item in removed_ids)]
        if len(filtered) != len(obj):
            obj[:] = filtered
            changed = True
        for item in obj:
            if isinstance(item, (dict, list)) and _prune_removed_sensor_ids(item, removed_ids):
                changed = True
    return changed


def remove_collision_sensors_by_kind(cp_cfg: dict, kind: str) -> set[str]:
    """Remove all sensors of `kind` from cp_cfg['sensors'] and drop their IDs from every list in cp_cfg."""
    sensors_list = cp_cfg.get("sensors")
    if not isinstance(sensors_list, list):
        return set()
    removed_ids: set[str] = set()
    kept: list = []
    removed_any = False
    for sensor in sensors_list:
        if isinstance(sensor, dict) and sensor.get("kind") == kind:
            removed_any = True
            sid = sensor.get("id")
            if isinstance(sid, str) and sid:
                removed_ids.add(sid)
        else:
            kept.append(sensor)
    if not removed_any:
        return set()
    cp_cfg["sensors"] = kept
    if removed_ids:
        for key, val in cp_cfg.items():
            if key == "sensors":
                continue
            _prune_removed_sensor_ids(val, removed_ids)
    return removed_ids


def _depth_ids_and_serials(robot_cfg: dict) -> tuple[list[int], list[str]]:
    sensors = robot_cfg.get("sensors")
    if isinstance(sensors, dict) and "front_depth" in sensors and not (
        "rear_depth" in sensors or "back_depth" in sensors
    ):
        return ([-5], [_DEFAULT_D455_SERIALS[0]])
    return (list(_DEFAULT_D455_CAMERA_IDS), list(_DEFAULT_D455_SERIALS))


def _apply_capability_toggles(
    out_dir: Path,
    sim_dir: Path,
    sim_model: str,
    robot_cfg: dict,
    *,
    enable_cameras: bool = False,
    enable_depth: bool = False,
    enable_arm: bool = False,
    enable_gripper: bool = False,
    can_lift_deck: bool = False,
    allow_lift_motion: bool = False,
    enable_imu: bool = False,
    disable_imu: bool = False,
    enable_worker_track: bool = False,
    worker_track_model: str | None = None,
    worker_track_camera: int | None = None,
    camera_calib_dir: Path | None = None,
    enable_io_board: bool = False,
    enable_blob_tracker: bool = False,
    fusion_mode: str | None = None,
    gazebo_dir: Path | None = None,
    agent_drive_root: Path | None = None,
) -> None:
    if fusion_mode is not None and fusion_mode not in _VALID_FUSION_MODES:
        raise SystemExit(
            f"[stage_robot_profile] REFUSED: --fusion-mode must be one of {_VALID_FUSION_MODES} (got {fusion_mode!r})"
        )
    if worker_track_model is not None:
        if not enable_worker_track:
            raise SystemExit("[stage_robot_profile] REFUSED: --worker-track-model requires --enable-worker-track")
        worker_track_model = str(worker_track_model).strip()
        if not worker_track_model:
            raise SystemExit("[stage_robot_profile] REFUSED: --worker-track-model requires a non-empty path")
    if worker_track_camera is not None:
        if not enable_worker_track:
            raise SystemExit("[stage_robot_profile] REFUSED: --worker-track-camera requires --enable-worker-track")
        if isinstance(worker_track_camera, bool) or not isinstance(worker_track_camera, int) or worker_track_camera < 0:
            raise SystemExit(
                f"[stage_robot_profile] REFUSED: --worker-track-camera must be a non-negative integer (got {worker_track_camera!r})"
            )

    effective_blob_tracker = enable_blob_tracker or (fusion_mode is not None and fusion_mode != "lidar")
    effective_cameras = enable_cameras or enable_worker_track or effective_blob_tracker
    main_path = out_dir / "main.yaml"
    if main_path.is_file():
        main_cfg = yaml.safe_load(main_path.read_text(encoding="utf-8")) or {}
        tool_caps = main_cfg.get("tool_capabilities")
        if not isinstance(tool_caps, dict):
            tool_caps = {}
            main_cfg["tool_capabilities"] = tool_caps

        cam_ids: list[int] = []
        if effective_cameras or enable_depth:
            if effective_cameras:
                cam_ids.extend(_rgb_camera_device_ids(robot_cfg, sim_dir, sim_model))
                if worker_track_camera is not None and worker_track_camera not in cam_ids:
                    cam_ids.append(worker_track_camera)
            if enable_depth:
                depth_ids, depth_serials = _depth_ids_and_serials(robot_cfg)
                for did in depth_ids:
                    if did not in cam_ids:
                        cam_ids.append(did)
                main_cfg["realsense_serials"] = depth_serials
            else:
                main_cfg.pop("realsense_serials", None)
            main_cfg["camera_source"] = "gazebo"
            main_cfg["camera_devices"] = cam_ids
            tool_caps["camera"] = True

            # Under camera_source: gazebo, agent_drive refuses text USB paths in
            # vision.camera.device and vision.worker_track.camera even when blob
            # tracking or worker tracking is not explicitly enabled.
            vision_blk_existing = main_cfg.get("vision")
            if isinstance(vision_blk_existing, dict):
                rgb_ids_for_paths = [cid for cid in cam_ids if cid >= 0]
                slam_cam_id = 0 if 0 in rgb_ids_for_paths else (rgb_ids_for_paths[0] if rgb_ids_for_paths else 0)
                cam_blk_existing = vision_blk_existing.get("camera")
                if isinstance(cam_blk_existing, dict) and isinstance(cam_blk_existing.get("device"), str):
                    cam_blk_existing["device"] = slam_cam_id
                wt_blk_existing = vision_blk_existing.get("worker_track")
                if isinstance(wt_blk_existing, dict) and isinstance(wt_blk_existing.get("camera"), str):
                    if worker_track_camera is not None:
                        wt_blk_existing["camera"] = worker_track_camera
                    elif 4 in rgb_ids_for_paths:
                        wt_blk_existing["camera"] = 4
                    elif rgb_ids_for_paths:
                        wt_blk_existing["camera"] = rgb_ids_for_paths[0]
                    else:
                        wt_blk_existing["camera"] = 0
        else:
            main_cfg["camera_devices"] = []
            main_cfg.pop("camera_source", None)
            main_cfg.pop("realsense_serials", None)
            tool_caps["camera"] = False

        if enable_arm:
            tool_caps["arm"] = True
        if enable_gripper:
            tool_caps["gripper"] = True
        if enable_io_board:
            tool_caps["io_board"] = True

        if enable_worker_track:
            rgb_ids = [cid for cid in cam_ids if cid >= 0]
            if worker_track_camera is not None:
                wt_cam = worker_track_camera
            elif 4 in rgb_ids:
                wt_cam = 4
            elif rgb_ids:
                wt_cam = rgb_ids[0]
            else:
                wt_cam = 0
            vision_blk = main_cfg.get("vision")
            if not isinstance(vision_blk, dict):
                vision_blk = {}
                main_cfg["vision"] = vision_blk
            wt_blk = vision_blk.get("worker_track")
            if not isinstance(wt_blk, dict):
                wt_blk = {}
                vision_blk["worker_track"] = wt_blk
            existing_model = str(wt_blk.get("model", "")).strip()
            wt_model = worker_track_model or existing_model or _DEFAULT_WORKER_TRACK_MODEL
            wt_model = _stage_worker_track_model_file(wt_model, out_dir)
            wt_blk["enabled"] = True
            wt_blk["camera"] = wt_cam
            wt_blk["model"] = wt_model
            wt_blk["backend"] = str(wt_blk.get("backend", "")).strip() or _DEFAULT_WORKER_TRACK_BACKEND
            wt_blk["imgsz"] = int(wt_blk.get("imgsz") or _DEFAULT_WORKER_TRACK_IMGSZ)
            if not isinstance(main_cfg.get("person_track"), dict):
                main_cfg["person_track"] = {"enabled": True, "camera_role": "follower"}
            if "local_follow" not in main_cfg:
                main_cfg["local_follow"] = {}

        if effective_blob_tracker:
            rgb_ids = [cid for cid in cam_ids if cid >= 0]
            slam_cam = 0 if 0 in rgb_ids else (rgb_ids[0] if rgb_ids else 0)
            vision_blk = main_cfg.get("vision")
            if not isinstance(vision_blk, dict):
                vision_blk = {}
                main_cfg["vision"] = vision_blk
            cam_blk = vision_blk.get("camera")
            if not isinstance(cam_blk, dict):
                cam_blk = {}
                vision_blk["camera"] = cam_blk
            cam_blk["device"] = slam_cam
            cam_blk["exposure"] = _camera_nominal_exposure(robot_cfg, sim_dir, sim_model, slam_cam, main_cfg)
            bt_blk = vision_blk.get("blob_tracker")
            if not isinstance(bt_blk, dict):
                bt_blk = {}
                vision_blk["blob_tracker"] = bt_blk
            bt_blk["enabled"] = True
            bt_blk.setdefault("detect_scale", 0.5)
            fusion_blk = vision_blk.get("fusion")
            if not isinstance(fusion_blk, dict):
                fusion_blk = {}
                vision_blk["fusion"] = fusion_blk
            if fusion_mode is not None:
                fusion_blk["mode"] = fusion_mode
                fusion_blk["enabled"] = fusion_mode in ("vision_lidar", "vision_only")
                fusion_blk["vision_only"] = fusion_mode == "vision_only"
            else:
                fusion_blk.setdefault("mode", "lidar")
                fusion_blk.setdefault("enabled", fusion_blk["mode"] in ("vision_lidar", "vision_only"))
                fusion_blk.setdefault("vision_only", fusion_blk["mode"] == "vision_only")
            fusion_blk.setdefault("lag_compensation", True)
            fusion_blk.setdefault("lag_extra_ms", 10)
            fusion_blk.setdefault("w_cam_with_lidar", 0.1)

            sensors = robot_cfg.get("sensors", {}) if isinstance(robot_cfg, dict) else {}
            l0_spec = sensors.get("lidar_0", {}) if isinstance(sensors, dict) else {}
            l0_xyz = l0_spec.get("mount_xyz_m") if isinstance(l0_spec, dict) else None
            lidar_height_m = (
                float(l0_xyz[2])
                if isinstance(l0_xyz, (list, tuple)) and len(l0_xyz) >= 3
                else 0.135
            )
            map_gen_blk = main_cfg.get("map_generation")
            if not isinstance(map_gen_blk, dict):
                map_gen_blk = {}
                main_cfg["map_generation"] = map_gen_blk
            map_gen_blk.setdefault("lidar_height_m", lidar_height_m)
            map_gen_blk.setdefault("slice_half_thickness_m", 0.08)

        if disable_imu:
            main_cfg["odom_mode"] = "wheel"
            main_cfg["imu"] = {"vendor": "none"}
        else:
            sensors = robot_cfg.get("sensors", {}) or {}
            imu_spec = sensors.get("imu", {}) if isinstance(sensors, dict) else {}
            imu_blk = main_cfg.get("imu") if isinstance(main_cfg.get("imu"), dict) else {}
            need_imu_wire = enable_imu or (
                isinstance(imu_spec, dict)
                and bool(imu_spec)
                and str(imu_blk.get("vendor", "")).strip().lower() in ("", "none")
            )
            if need_imu_wire:
                link_blk = robot_cfg.get("link", {}) if isinstance(robot_cfg.get("link"), dict) else {}
                endpoint = str(link_blk.get("imu_endpoint", "tcp://127.0.0.1:26570"))
                existing_gz = imu_blk.get("gazebo") if isinstance(imu_blk.get("gazebo"), dict) else {}
                b_t_imu = existing_gz.get("b_T_imu")
                if not (isinstance(b_t_imu, list) and len(b_t_imu) == 16):
                    xyz = imu_spec.get("mount_xyz_m", [0.0, 0.0, 0.0]) if isinstance(imu_spec, dict) else [0.0, 0.0, 0.0]
                    ix, iy, iz = (float(v) for v in xyz)
                    b_t_imu = [
                        1.0, 0.0, 0.0, ix,
                        0.0, 1.0, 0.0, iy,
                        0.0, 0.0, 1.0, iz,
                        0.0, 0.0, 0.0, 1.0,
                    ]
                main_cfg["imu"] = {
                    "vendor": "gazebo",
                    "gazebo": {
                        "endpoint": endpoint,
                        "stamp_path": str(existing_gz.get("stamp_path", "sample_clock")),
                        "b_T_imu": b_t_imu,
                    },
                }
                if str(main_cfg.get("odom_mode", "")).strip().lower() in ("", "wheel"):
                    main_cfg["odom_mode"] = "fuse"
                main_cfg.setdefault("imu_yaw_source", "preintegrated")
                main_cfg.setdefault("deskew_mode", "piecewise")
                if isinstance(imu_spec, dict) and "stamp_latency_s" in imu_spec:
                    main_cfg.setdefault("deskew_imu_time_offset_s", float(imu_spec["stamp_latency_s"]))

        main_path.write_text(yaml.safe_dump(main_cfg, sort_keys=False), encoding="utf-8")

    if enable_worker_track:
        motor_path = out_dir / "motor.yaml"
        if motor_path.is_file():
            motor_cfg = yaml.safe_load(motor_path.read_text(encoding="utf-8")) or {}
            follow_blk = motor_cfg.get("follow")
            if not isinstance(follow_blk, dict):
                follow_blk = {}
                motor_cfg["follow"] = follow_blk
            for key, default_val in _DEFAULT_FOLLOW_MOTOR_PARAMS.items():
                follow_blk.setdefault(key, default_val)
            motor_path.write_text(yaml.safe_dump(motor_cfg, sort_keys=False), encoding="utf-8")

    if camera_calib_dir is not None:
        _stage_camera_calibrations(camera_calib_dir, out_dir)
    elif effective_cameras:
        for calib_name in ("camera0_calibration.json", "camera4_calibration.json"):
            if (out_dir / calib_name).is_file():
                continue
            copied_from_source = False
            if agent_drive_root is not None:
                src_profile_dir = resolve_source_profile_dir(agent_drive_root, robot_cfg)
                if src_profile_dir is not None and (src_profile_dir / calib_name).is_file():
                    shutil.copy2(src_profile_dir / calib_name, out_dir / calib_name)
                    copied_from_source = True
            if not copied_from_source and gazebo_dir is not None and sim_model == "trolley_cart":
                fallback_calib = gazebo_dir / "config" / "smart_cart" / calib_name
                if fallback_calib.is_file():
                    shutil.copy2(fallback_calib, out_dir / calib_name)

    if enable_arm or enable_gripper:
        link_blk = robot_cfg.get("link", {}) if isinstance(robot_cfg.get("link"), dict) else {}
        arm_blk = robot_cfg.get("arm", {}) if isinstance(robot_cfg.get("arm"), dict) else {}
        arm_ep = str(link_blk.get("arm_state_endpoint", "tcp://127.0.0.1:26582")).strip()
        if arm_ep.startswith("tcp://"):
            arm_ep = arm_ep[len("tcp://"):]
        arm_model = str(arm_blk.get("model", "fr5")).strip() or "fr5"
        wire_model_id = str(arm_blk.get("wire_model_id", "")).strip()
        arm_dir = out_dir / "tools" / "robot_manipulator"
        arm_dir.mkdir(parents=True, exist_ok=True)
        arm_cfg_path = arm_dir / "config.yaml"
        if arm_cfg_path.is_file():
            # Preserve every real robot setting (poll_hz, safety.max_speed_pct, jaw.*, etc.) from
            # the generated/checked-in tools/robot_manipulator/config.yaml; only ensure Gazebo
            # transport endpoints and allow_motion are wired for simulation.
            loaded = yaml.safe_load(arm_cfg_path.read_text(encoding="utf-8"))
            arm_cfg: dict = loaded if isinstance(loaded, dict) else {}
            arm_cfg["driver"] = "gazebo"
            arm_cfg["address"] = arm_ep
            arm_cfg.setdefault("model", arm_model)
            if wire_model_id:
                arm_cfg["wire_model_id"] = wire_model_id
            if enable_gripper or arm_blk.get("gripper_kind"):
                arm_cfg["gripper_state_endpoint"] = str(
                    link_blk.get("gripper_state_endpoint", "tcp://127.0.0.1:26584")
                ).strip()
                arm_cfg["gripper_command_endpoint"] = str(
                    link_blk.get("gripper_command_endpoint", "tcp://127.0.0.1:26585")
                ).strip()
            safety_blk = arm_cfg.get("safety")
            if not isinstance(safety_blk, dict):
                safety_blk = {}
                arm_cfg["safety"] = safety_blk
            safety_blk["allow_motion"] = True
        else:
            # Fallback template only for synthetic sim-only robots (e.g. arm_amr) with no real
            # agent_drive tools/robot_manipulator/config.yaml.
            arm_cfg = {
                "driver": "gazebo",
                "address": arm_ep,
                "model": arm_model,
            }
            if wire_model_id:
                arm_cfg["wire_model_id"] = wire_model_id
            if enable_gripper or arm_blk.get("gripper_kind"):
                arm_cfg["gripper_state_endpoint"] = str(
                    link_blk.get("gripper_state_endpoint", "tcp://127.0.0.1:26584")
                ).strip()
                arm_cfg["gripper_command_endpoint"] = str(
                    link_blk.get("gripper_command_endpoint", "tcp://127.0.0.1:26585")
                ).strip()
            arm_cfg["poll_hz"] = 50
            arm_cfg["safety"] = {
                "allow_motion": True,
                "max_speed_pct": 30.0,
                "max_joint_step_deg": 30.0,
                "state_timeout_s": 0.5,
                "arm_timeout_s": 300.0,
            }
        arm_cfg_path.write_text(
            "# Gazebo physics manipulator over loopback GZS1 (state 26582, cmd 26583).\n"
            + yaml.safe_dump(arm_cfg, sort_keys=False),
            encoding="utf-8",
        )

    if can_lift_deck:
        orgo_dir = out_dir / "tools" / "orgo_lift"
        orgo_dir.mkdir(parents=True, exist_ok=True)
        orgo_cfg_path = orgo_dir / "config.yaml"
        loaded_orgo = (
            yaml.safe_load(orgo_cfg_path.read_text(encoding="utf-8"))
            if orgo_cfg_path.is_file()
            else None
        )
        orgo_cfg: dict = loaded_orgo if isinstance(loaded_orgo, dict) else {}
        orgo_cfg["interface"] = "can2"
        orgo_cfg["allow_motion"] = bool(allow_lift_motion)
        orgo_cfg.setdefault("model", "ORGO-30")
        orgo_cfg.setdefault("move_timeout_s", 30)
        orgo_cfg["start_at_boot"] = True
        orgo_cfg_path.write_text(
            "# Gazebo ORGO-30 physics lift controller over simulator-private SocketCAN can2.\n"
            + yaml.safe_dump(orgo_cfg, sort_keys=False),
            encoding="utf-8",
        )

    cp_path = out_dir / "collision_prevention.json"
    if not enable_depth and cp_path.is_file():
        cp_cfg = json.loads(cp_path.read_text(encoding="utf-8"))
        orig_sensors = cp_cfg.get("sensors")
        orig_len = len(orig_sensors) if isinstance(orig_sensors, list) else 0
        removed_ids = remove_collision_sensors_by_kind(cp_cfg, "depth")
        cur_sensors = cp_cfg.get("sensors")
        cur_len = len(cur_sensors) if isinstance(cur_sensors, list) else 0
        if removed_ids or cur_len != orig_len:
            cp_path.write_text(json.dumps(cp_cfg, indent=2) + "\n", encoding="utf-8")

    if enable_depth:
        sensors_cfg = robot_cfg.get("sensors") if isinstance(robot_cfg, dict) else {}
        front_depth_cfg = sensors_cfg.get("front_depth") if isinstance(sensors_cfg, dict) else {}
        front_mount_parent = (
            str(front_depth_cfg.get("mount_parent_link", "")).strip()
            if isinstance(front_depth_cfg, dict)
            else ""
        )
        # Wrist/arm-mounted depth cameras (e.g. TB3 D435/Gemini on link5/gripper_link) move with the arm
        # and are NOT fixed base collision-prevention sensors; only base-mounted depth cameras belong in CP.
        front_is_arm_mounted = bool(front_mount_parent) and front_mount_parent != "base_link"
        if cp_path.is_file() and not front_is_arm_mounted:
            cp_cfg = json.loads(cp_path.read_text(encoding="utf-8"))
            sensors_list = cp_cfg.get("sensors")
            if isinstance(sensors_list, list) and not any(
                isinstance(s, dict) and s.get("kind") == "depth" for s in sensors_list
            ):
                depth_ids, _ = _depth_ids_and_serials(robot_cfg)
                if -5 in depth_ids:
                    sensors_list.append({
                        "enabled": True,
                        "frame_rate_hz": 30.0,
                        "id": "front_depth",
                        "kind": "depth",
                        "mount": {"pitch_deg": -1.9, "roll_deg": 0.0, "x": 0.562, "y": 0.059, "yaw_deg": 0.0, "z": 0.045},
                        "name": "Front D455 depth (realsense, lens 4.5 cm)",
                        "rules": {
                            "angle_deg": [-180.0, 180.0], "feeds": "all", "height_m": [0.04, 2.0],
                            "ignore_self": True, "isolated_neighbours": 1, "isolated_radius_m": 0.05,
                            "min_points": 8, "multiple_sampling": 2, "range_m": [0.35, 3.0],
                            "required": True,
                            "self_returns": {"bin_deg": 0.25, "bins": [], "taught_at": "", "tolerance_m": 0.03},
                            "stride": 4, "timeout_s": 0.3, "valid_status": [5, 9], "veiling_jump_m": 0.1,
                        },
                        "source": {"camera_id": -5, "cols": 64, "fov_h_deg": 75.0, "fov_v_deg": 62.0, "model": "realsense_d455", "rows": 48},
                    })
                if -6 in depth_ids:
                    sensors_list.append({
                        "enabled": True,
                        "frame_rate_hz": 30.0,
                        "id": "back_depth",
                        "kind": "depth",
                        "mount": {"pitch_deg": 0.5, "roll_deg": 0.0, "x": -0.562, "y": -0.059, "yaw_deg": 180.0, "z": 0.207},
                        "name": "Back D455 depth (realsense_back, lens 20.7 cm)",
                        "rules": {
                            "angle_deg": [-180.0, 180.0], "feeds": "all", "height_m": [0.05, 2.0],
                            "ignore_self": True, "isolated_neighbours": 1, "isolated_radius_m": 0.05,
                            "min_points": 8, "multiple_sampling": 2, "range_m": [0.35, 2.0],
                            "required": True,
                            "self_returns": {"bin_deg": 0.25, "bins": [], "taught_at": "", "tolerance_m": 0.03},
                            "stride": 4, "timeout_s": 0.3, "valid_status": [5, 9], "veiling_jump_m": 0.1,
                        },
                        "source": {"camera_id": -6, "cols": 64, "fov_h_deg": 75.0, "fov_v_deg": 62.0, "model": "realsense_d455", "rows": 48},
                    })
                cp_path.write_text(json.dumps(cp_cfg, indent=2) + "\n", encoding="utf-8")


def _shift_endpoint_port(endpoint: str, offset: int) -> str:
    """Shift the numeric TCP port in 'tcp://host:port' or 'host:port' by offset."""
    s = str(endpoint).strip()
    if not s or offset == 0:
        return s
    m = re.fullmatch(r"(tcp://)?(\[[^\]]+\]|[^:\s]+):([0-9]+)", s)
    if not m:
        return s
    scheme, host, port_s = m.group(1) or "", m.group(2), m.group(3)
    new_port = int(port_s) + offset
    if not (1 <= new_port <= 65535):
        raise SystemExit(
            f"[stage_robot_profile] REFUSED: slot-shifted port {new_port} out of range 1..65535 for '{endpoint}'"
        )
    return f"{scheme}{host}:{new_port}"


def _apply_slot_port_shift(out_dir: Path, slot: int, *, can_lift_deck: bool = False) -> None:
    if isinstance(slot, bool) or not isinstance(slot, int) or not (0 <= slot <= 9):
        print(f"[stage_robot_profile] REFUSED: --slot must be an integer in 0..9 (got {slot!r})", file=sys.stderr)
        raise SystemExit(2)
    if slot == 0:
        return
    offset = slot * 100

    main_path = out_dir / "main.yaml"
    if main_path.is_file():
        main_cfg = yaml.safe_load(main_path.read_text(encoding="utf-8")) or {}
        lidar_blk = main_cfg.get("lidar")
        if isinstance(lidar_blk, dict):
            for lkey in ("lidar_0", "lidar_1"):
                lcfg = lidar_blk.get(lkey)
                if isinstance(lcfg, dict) and isinstance(lcfg.get("lidar_port"), int):
                    new_port = int(lcfg["lidar_port"]) + offset
                    if not (1 <= new_port <= 65535):
                        raise SystemExit(
                            f"[stage_robot_profile] REFUSED: slot-shifted {lkey}.lidar_port {new_port} out of range"
                        )
                    lcfg["lidar_port"] = new_port
        imu_blk = main_cfg.get("imu")
        if isinstance(imu_blk, dict) and isinstance(imu_blk.get("gazebo"), dict):
            gz_imu = imu_blk["gazebo"]
            if isinstance(gz_imu.get("endpoint"), str):
                gz_imu["endpoint"] = _shift_endpoint_port(gz_imu["endpoint"], offset)
        main_path.write_text(yaml.safe_dump(main_cfg, sort_keys=False), encoding="utf-8")

    motor_path = out_dir / "motor.yaml"
    if motor_path.is_file():
        motor_cfg = yaml.safe_load(motor_path.read_text(encoding="utf-8")) or {}
        gz_mot = motor_cfg.get("gazebo")
        if isinstance(gz_mot, dict):
            for key in ("state_endpoint", "command_endpoint"):
                if isinstance(gz_mot.get(key), str):
                    gz_mot[key] = _shift_endpoint_port(gz_mot[key], offset)
        motor_path.write_text(yaml.safe_dump(motor_cfg, sort_keys=False), encoding="utf-8")

    arm_path = out_dir / "tools" / "robot_manipulator" / "config.yaml"
    if arm_path.is_file():
        arm_cfg = yaml.safe_load(arm_path.read_text(encoding="utf-8")) or {}
        if isinstance(arm_cfg, dict):
            for key in ("address", "gripper_state_endpoint", "gripper_command_endpoint"):
                if isinstance(arm_cfg.get(key), str):
                    arm_cfg[key] = _shift_endpoint_port(arm_cfg[key], offset)
            arm_path.write_text(yaml.safe_dump(arm_cfg, sort_keys=False), encoding="utf-8")

    # When web_live runs on the host network (can_lift_deck=False), shift loopback RGR link ports
    # so parallel slots do not collide on 5610/5611. Under --can-lift-deck, web_live runs inside
    # the isolated simulator network namespace and keeps container 5610/5611 while the host relay shifts.
    if not can_lift_deck:
        for tool_name in ("rgr_node_link", "rgr_action_link"):
            tpath = out_dir / "tools" / tool_name / "config.yaml"
            if not tpath.is_file():
                continue
            tcfg = yaml.safe_load(tpath.read_text(encoding="utf-8")) or {}
            if isinstance(tcfg, dict) and isinstance(tcfg.get("port"), int) and not isinstance(tcfg.get("port"), bool):
                new_port = int(tcfg["port"]) + offset
                if not (1 <= new_port <= 65535):
                    raise SystemExit(
                        f"[stage_robot_profile] REFUSED: slot-shifted {tool_name}.port {new_port} out of range"
                    )
                tcfg["port"] = new_port
                tpath.write_text(yaml.safe_dump(tcfg, sort_keys=False), encoding="utf-8")


def _is_agent_drive_tree(path: Path) -> bool:
    if not path.is_dir() or not (path / "config").is_dir():
        return False
    return ((path / "CMakeLists.txt").is_file() and (path / "app").is_dir()) or (path / "GIT_SHA.txt").is_file()


def _has_any_profile_main_yaml(root: Path) -> bool:
    cfg = root / "config"
    if not cfg.is_dir():
        return False
    return any(cfg.glob("*/main.yaml"))


def _is_relative_to(path: Path, base: Path) -> bool:
    try:
        path.resolve().relative_to(base.resolve())
        return True
    except ValueError:
        return False


def _path_in_non_sim_worktree(path: Path, sim_dir: Path) -> bool:
    """True if path sits inside a git worktree other than sim_dir itself."""
    res = path.resolve()
    if _is_relative_to(res, sim_dir):
        return False
    if "worktrees" in res.parts:
        return True
    for anc in (res, *res.parents):
        if (anc / ".git").is_file():
            return True
    return False


def _git_tree_revision(root: Path | None) -> tuple[str, str, bool, str]:
    """Return (full_sha, short_sha_10, is_dirty, display_label) for a git tree or SDK bundle, or ('', '', False, 'no-git')."""
    if root is None or not root.is_dir():
        return "", "", False, "no-git"
    if not (root / ".git").exists():
        sha_file = root / "GIT_SHA.txt"
        if sha_file.is_file():
            raw_sha = sha_file.read_text(encoding="utf-8", errors="ignore").strip().splitlines()[0].strip() if sha_file.stat().st_size > 0 else ""
            if re.fullmatch(r"[0-9a-fA-F]{7,40}", raw_sha):
                full_sha = raw_sha.lower()
                return full_sha, full_sha[:10], False, full_sha[:10]
        return "", "", False, "no-git"
    try:
        head = subprocess.run(
            ["git", "-C", str(root), "rev-parse", "HEAD"],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )
        full_sha = head.stdout.strip() if head.returncode == 0 else ""
        if not re.fullmatch(r"[0-9a-fA-F]{7,40}", full_sha):
            return "", "", False, "no-git"
        full_sha = full_sha.lower()
        short_sha = full_sha[:10]
        st = subprocess.run(
            ["git", "-C", str(root), "status", "--porcelain", "--untracked-files=no"],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )
        is_dirty = bool(st.returncode == 0 and st.stdout.strip())
        label = f"{short_sha}+dirty" if is_dirty else short_sha
        return full_sha, short_sha, is_dirty, label
    except (OSError, subprocess.SubprocessError):
        return "", "", False, "no-git"


def _auto_resolve_agent_drive_root(
    sim_dir: Path,
    out_dir: Path,
    explicit: Path | None,
) -> tuple[Path | None, str]:
    """Resolve the active agent_drive checkout deterministically without silent cross-worktree fallback.

    Returns (resolved_path_or_None, resolution_source).

    Precedence:
      1. Explicit --agent-drive-root when it contains config/*/main.yaml or is a git checkout
         (synthetic mock-binary dry-run stubs with neither .git nor config/*/main.yaml fall through)
      2. AGENT_DRIVE_ROOT environment variable (when it contains config/*/main.yaml or is a git checkout)
      3. Ancestor of cwd that is a real agent_drive checkout (picks worktree under test)
      4. Ancestor of out_dir that is a real agent_drive checkout
      5. Worktree guard: if cwd or out_dir is inside a non-sim git worktree and did not match above,
         refuse (None) instead of falling back to another checkout.
      6. Nested parent (sim_dir/../.. when parent dir is 'sim')
      7. Sibling/workspace checkout (agent_drive beside sim_dir or up to 3 ancestor levels)

    NOTE: Never falls back to a hardcoded /root/workspace/agent_drive path.
    """
    if explicit is not None:
        exp_res = explicit.resolve()
        if _has_any_profile_main_yaml(exp_res) or (exp_res / ".git").exists():
            return exp_res, "explicit"

    env_val = os.environ.get("AGENT_DRIVE_ROOT", "").strip()
    if env_val:
        cand = Path(os.path.abspath(env_val))
        if _has_any_profile_main_yaml(cand) or (cand / ".git").exists():
            return cand, "env"

    cwd_res = Path.cwd().resolve()
    out_res = out_dir.resolve()
    for label, base in (("cwd", cwd_res), ("out_dir", out_res)):
        for cand in (base, *base.parents):
            if _is_agent_drive_tree(cand):
                return cand, label

    # Never fall back silently to another checkout when invoked from inside a worktree.
    if _path_in_non_sim_worktree(cwd_res, sim_dir) or _path_in_non_sim_worktree(out_res, sim_dir):
        return None, "refused_worktree_fallback"

    sim_res = sim_dir.resolve()
    if sim_res.parent.name == "sim":
        nested = sim_res.parent.parent
        if _is_agent_drive_tree(nested):
            return nested, "nested"

    for anc in sim_res.parents[:4]:
        sibling = anc / "agent_drive"
        if _is_agent_drive_tree(sibling):
            return sibling, "sibling"

    if explicit is not None:
        return explicit.resolve(), "explicit"
    return None, "none"


def stage_profile(
    gazebo_dir: Path,
    sim_dir: Path,
    profile_name: str,
    robot_stem: str,
    out_dir: Path,
    *,
    enable_cameras: bool = False,
    enable_depth: bool = False,
    enable_arm: bool = False,
    enable_gripper: bool = False,
    can_lift_deck: bool = False,
    allow_lift_motion: bool = False,
    enable_imu: bool = False,
    disable_imu: bool = False,
    enable_worker_track: bool = False,
    worker_track_model: str | None = None,
    worker_track_camera: int | None = None,
    camera_calib_dir: Path | None = None,
    enable_io_board: bool = False,
    enable_blob_tracker: bool = False,
    fusion_mode: str | None = None,
    agent_drive_root: Path | None = None,
    allow_static_fallback: bool = False,
    slot: int = 0,
    closed_web_network: bool = False,
) -> None:
    if profile_name == robot_stem:
        profile_name, robot_stem, note = resolve_profile_and_robot(gazebo_dir, profile_name)
        if note:
            print(f"[stage_robot_profile] NOTE: {note}", file=sys.stderr)
    else:
        if not (gazebo_dir / "config" / profile_name / "main.yaml").is_file() and not (
            gazebo_dir / "robots" / f"{profile_name}.robot.yaml"
        ).is_file():
            profile_name, resolved_robot, note = resolve_profile_and_robot(gazebo_dir, profile_name)
            if note:
                print(f"[stage_robot_profile] NOTE: {note}", file=sys.stderr)
            if not (gazebo_dir / "robots" / f"{robot_stem}.robot.yaml").is_file():
                robot_stem = resolved_robot
        elif not (gazebo_dir / "robots" / f"{robot_stem}.robot.yaml").is_file():
            _, robot_stem, note = resolve_profile_and_robot(gazebo_dir, robot_stem)
            if note:
                print(f"[stage_robot_profile] NOTE: {note}", file=sys.stderr)

    robot_yaml_path = gazebo_dir / "robots" / f"{robot_stem}.robot.yaml"
    if not robot_yaml_path.is_file():
        raise SystemExit(f"[stage_robot_profile] REFUSED: missing robot descriptor '{robot_yaml_path}'")
    robot_cfg = _read_yaml_dict(robot_yaml_path, "robot descriptor")
    sim_model = str(robot_cfg.get("sim_model", "")).strip()
    if not sim_model:
        raise SystemExit(f"[stage_robot_profile] REFUSED: missing sim_model in '{robot_yaml_path}'")

    direct_src = gazebo_dir / "config" / profile_name
    base_profile = str(robot_cfg.get("base_profile", "")).strip()

    resolved_ad_root, ad_resolution = _auto_resolve_agent_drive_root(sim_dir, out_dir, agent_drive_root)
    generated_from_agent_drive = False
    generated_source_profile = str(robot_cfg.get("source_profile", "")).strip()
    footprint_overlaid = False
    overlay_path = gazebo_dir / "profile_overlays.yaml"
    if overlay_path.is_file():
        script_dir_str = str(Path(__file__).resolve().parent)
        if script_dir_str not in sys.path:
            sys.path.insert(0, script_dir_str)
        import generate_sim_profile as _gsp

        registry = _gsp.load_overlay_registry(gazebo_dir)
        if profile_name in (registry.get("profiles") or {}):
            spec = _gsp.resolve_profile_overlay(registry, profile_name)
            src_rel = str(spec.get("source_profile", "")).strip()
            footprint_overlaid = any(
                k == "robot_footprint" or k.startswith("robot_footprint.")
                for k in (spec.get("main_yaml", {}).get("set") or {})
            )
            if src_rel:
                if resolved_ad_root is not None and (resolved_ad_root / src_rel / "main.yaml").is_file():
                    _gsp.generate_profile(
                        gazebo_dir,
                        sim_dir,
                        resolved_ad_root,
                        profile_name,
                        out_dir,
                        existing_sim_dir=direct_src if direct_src.is_dir() else None,
                    )
                    generated_from_agent_drive = True
                    generated_source_profile = src_rel
                    # Keep staged motor.yaml gear_ratio in lockstep with main.yaml when main.yaml changes.
                    _m_main_p = out_dir / "main.yaml"
                    _m_mot_p = out_dir / "motor.yaml"
                    if _m_main_p.is_file() and _m_mot_p.is_file():
                        _m_main = yaml.safe_load(_m_main_p.read_text(encoding="utf-8")) or {}
                        _m_mot = yaml.safe_load(_m_mot_p.read_text(encoding="utf-8")) or {}
                        if (
                            isinstance(_m_main, dict)
                            and isinstance(_m_mot, dict)
                            and "gear_ratio" in _m_main
                            and "gear_ratio" in _m_mot
                            and not math.isclose(float(_m_main["gear_ratio"]), float(_m_mot["gear_ratio"]), abs_tol=1e-9)
                        ):
                            _m_mot["gear_ratio"] = float(_m_main["gear_ratio"])
                            _m_mot_p.write_text(yaml.safe_dump(_m_mot, sort_keys=False), encoding="utf-8")
                elif not allow_static_fallback:
                    wt_hint = (
                        " (refused fallback to another checkout from inside a worktree)"
                        if ad_resolution == "refused_worktree_fallback"
                        else ""
                    )
                    raise SystemExit(
                        f"[stage_robot_profile] REFUSED: profile '{profile_name}' is backed by real profile "
                        f"'{src_rel}' in profile_overlays.yaml, but no agent_drive checkout containing "
                        f"'{src_rel}/main.yaml' was found{wt_hint} "
                        f"(resolved_ad_root={resolved_ad_root!r}, via={ad_resolution}). "
                        "Pass --agent-drive-root <path> or set AGENT_DRIVE_ROOT=<path> (or pass "
                        "--allow-static-fallback only in isolated robot-gz-sim tests without agent_drive)."
                    )

    if not generated_from_agent_drive:
        if direct_src.is_dir():
            src_dir = direct_src
            apply_overrides = False
        elif base_profile and (gazebo_dir / "config" / base_profile).is_dir():
            src_dir = gazebo_dir / "config" / base_profile
            apply_overrides = True
        else:
            raise SystemExit(
                f"[stage_robot_profile] REFUSED: neither config/{profile_name} nor base_profile '{base_profile}' exists under {gazebo_dir}/config/"
            )

        out_dir.mkdir(parents=True, exist_ok=True)
        for item in src_dir.iterdir():
            dst = out_dir / item.name
            if item.is_dir():
                shutil.copytree(item, dst, dirs_exist_ok=True)
            else:
                shutil.copy2(item, dst)

        if apply_overrides:
            _stage_overrides(out_dir, robot_cfg)

    _apply_capability_toggles(
        out_dir,
        sim_dir,
        sim_model,
        robot_cfg,
        enable_cameras=enable_cameras,
        enable_depth=enable_depth,
        enable_arm=enable_arm,
        enable_gripper=enable_gripper,
        can_lift_deck=can_lift_deck,
        allow_lift_motion=allow_lift_motion,
        enable_imu=enable_imu,
        disable_imu=disable_imu,
        enable_worker_track=enable_worker_track,
        worker_track_model=worker_track_model,
        worker_track_camera=worker_track_camera,
        camera_calib_dir=camera_calib_dir,
        enable_io_board=enable_io_board,
        enable_blob_tracker=enable_blob_tracker,
        fusion_mode=fusion_mode,
        gazebo_dir=gazebo_dir,
        agent_drive_root=resolved_ad_root,
    )

    # Under --can-lift-deck or --closed-web-network, agent_drive_web_live joins --network container:<sim_cid> (--network=none),
    # where Gazebo and web_live share container-internal unshifted ports (26550..26590, 5610, 5611),
    # while run_gazebo_sim.sh shifts only the host-side loopback relay by +slot*100.
    in_closed_net = can_lift_deck or closed_web_network
    effective_client_slot = 0 if in_closed_net else slot
    _apply_slot_port_shift(out_dir, effective_client_slot, can_lift_deck=in_closed_net)

    source_main_str = ""
    if generated_from_agent_drive and resolved_ad_root is not None and generated_source_profile:
        source_main_str = str((resolved_ad_root / generated_source_profile / "main.yaml").resolve())

    git_rev_full, git_rev_short, git_dirty, git_label = (
        _git_tree_revision(resolved_ad_root) if generated_from_agent_drive else ("", "", False, "static_fallback")
    )
    effective_resolution = ad_resolution if generated_from_agent_drive else "static_fallback"

    staged_meta = {
        "profile": profile_name,
        "robot": robot_stem,
        "slot": int(slot),
        "camera_control_endpoint": camera_control_endpoint_for_slot(robot_cfg, effective_client_slot),
        "generated_from_agent_drive": generated_from_agent_drive,
        "agent_drive_root": str(resolved_ad_root) if resolved_ad_root is not None else "",
        "agent_drive_resolution": effective_resolution,
        "agent_drive_git_rev": git_rev_full,
        "agent_drive_git_rev_short": git_rev_short,
        "agent_drive_git_dirty": git_dirty,
        "agent_drive_git_label": git_label,
        "source_profile": generated_source_profile,
        "source_profile_main_yaml": source_main_str,
        "footprint_overlaid": footprint_overlaid,
    }
    (out_dir / "staged_meta.json").write_text(json.dumps(staged_meta, indent=2) + "\n", encoding="utf-8")

    if generated_from_agent_drive:
        rev_detail = f"{git_label} ({git_rev_full})" if git_rev_full else git_label
        print(
            f"[stage_robot_profile] profile={profile_name} agent_drive_root={resolved_ad_root} "
            f"rev={rev_detail} via={effective_resolution}",
            file=sys.stderr,
        )
    else:
        print(
            f"[stage_robot_profile] profile={profile_name} source=static_fallback (no live agent_drive tree)",
            file=sys.stderr,
        )

    stl_rel = str(robot_cfg.get("profile_model_stl", "")).strip() or f"models/{sim_model}/model.stl"
    stl_src = sim_dir / stl_rel
    if stl_src.is_file():
        shutil.copy2(stl_src, out_dir / "model.stl")


def extract_sim_mount_launch_args(profile_dir: Path, sim_dir: Path, sim_model: str) -> list[str]:
    """Extract launch-time mount/wheel overrides from a staged profile for models that declare them.

    Returns key:=value launch arguments (wheel_base_m, gear_ratio, lidar_0_mount_xyz,
    lidar_0_mount_yaw_rad, camera_0_mount_xyz, camera_0_mount_rpy). Returns [] for models whose
    xacro does not declare lidar_0_mount_xyz (non-trolley models stay untouched).
    """
    xacro_path = sim_dir / "models" / sim_model / f"{sim_model}.urdf.xacro"
    if not xacro_path.is_file():
        return []
    xacro_text = xacro_path.read_text(encoding="utf-8")
    if 'name="lidar_0_mount_xyz"' not in xacro_text and "name='lidar_0_mount_xyz'" not in xacro_text:
        return []

    main_path = profile_dir / "main.yaml"
    if not main_path.is_file():
        return []
    main_cfg = yaml.safe_load(main_path.read_text(encoding="utf-8")) or {}
    if not isinstance(main_cfg, dict):
        return []

    default_l0_z = 0.135
    model_yaml_path = sim_dir / "models" / sim_model / "model.yaml"
    if model_yaml_path.is_file():
        try:
            mdata = yaml.safe_load(model_yaml_path.read_text(encoding="utf-8")) or {}
            mxyz = (((mdata.get("sensors") or {}).get("lidar_0") or {}).get("mount_xyz_m"))
            if isinstance(mxyz, (list, tuple)) and len(mxyz) == 3:
                default_l0_z = float(mxyz[2])
        except Exception:
            pass

    out: list[str] = []
    wb = main_cfg.get("wheel_base")
    if isinstance(wb, (int, float)) and not isinstance(wb, bool) and math.isfinite(float(wb)) and float(wb) > 0.0:
        out.append(f"wheel_base_m:={float(wb):.6f}")
    gr = main_cfg.get("gear_ratio")
    if isinstance(gr, (int, float)) and not isinstance(gr, bool) and math.isfinite(float(gr)) and float(gr) > 0.0:
        out.append(f"gear_ratio:={float(gr):.6f}")

    b_t_l0 = (main_cfg.get("sensor_extrinsics") or {}).get("b_T_l0")
    if isinstance(b_t_l0, (list, tuple)) and len(b_t_l0) == 16:
        try:
            vals = [float(v) for v in b_t_l0]
            if all(math.isfinite(v) for v in vals):
                tx, ty, tz = vals[3], vals[7], vals[11]
                eff_z = default_l0_z if abs(tz) <= 1e-6 else tz
                yaw = math.atan2(vals[4], vals[0])
                out.append(f"lidar_0_mount_xyz:={tx:.6f} {ty:.6f} {eff_z:.6f}")
                out.append(f"lidar_0_mount_yaw_rad:={yaw:.6f}")
        except (TypeError, ValueError):
            pass

    cam0_path = profile_dir / "camera0_calibration.json"
    if cam0_path.is_file():
        try:
            cam0_doc = json.loads(cam0_path.read_text(encoding="utf-8"))
            b_t_c = ((cam0_doc.get("mount") or {}).get("b_T_c")) if isinstance(cam0_doc, dict) else None
            if isinstance(b_t_c, (list, tuple)) and len(b_t_c) == 16:
                vals = [float(v) for v in b_t_c]
                if all(math.isfinite(v) for v in vals):
                    # Convert optical frame R_opt to URDF link frame R_link = R_opt * R_link_opt^T.
                    # camera_0_optical_joint has rpy=(-pi/2, 0, -pi/2), so R_link_opt = [[0,0,1],[-1,0,0],[0,-1,0]],
                    # and R_link = [[r02, -r00, -r01], [r12, -r10, -r11], [r22, -r20, -r21]].
                    r00, r01, r02, cx = vals[0], vals[1], vals[2], vals[3]
                    r10, r11, r12, cy = vals[4], vals[5], vals[6], vals[7]
                    r20, r21, r22, cz = vals[8], vals[9], vals[10], vals[11]
                    rl00, rl10, rl20 = r02, r12, r22
                    rl21, rl22 = -r20, -r21
                    pitch = math.asin(max(-1.0, min(1.0, -rl20)))
                    roll = math.atan2(rl21, rl22)
                    yaw = math.atan2(rl10, rl00)
                    out.append(f"camera_0_mount_xyz:={cx:.6f} {cy:.6f} {cz:.6f}")
                    out.append(f"camera_0_mount_rpy:={roll:.6f} {pitch:.6f} {yaw:.6f}")
            lens = cam0_doc.get("lens") if isinstance(cam0_doc, dict) else None
            if (
                isinstance(lens, dict)
                and str(lens.get("model", "")).strip().lower() == "standard"
                and ('name="camera_0_fx"' in xacro_text or "name='camera_0_fx'" in xacro_text)
            ):
                fx = float(lens["fx"])
                fy = float(lens["fy"])
                lcx = float(lens["cx"])
                lcy = float(lens["cy"])
                dist = lens.get("dist") or []
                k1 = float(dist[0]) if len(dist) > 0 else 0.0
                k2 = float(dist[1]) if len(dist) > 1 else 0.0
                if all(math.isfinite(v) for v in (fx, fy, lcx, lcy, k1, k2)) and fx > 0.0 and fy > 0.0:
                    out.append(f"camera_0_fx:={fx:.6f}")
                    out.append(f"camera_0_fy:={fy:.6f}")
                    out.append(f"camera_0_cx:={lcx:.6f}")
                    out.append(f"camera_0_cy:={lcy:.6f}")
                    out.append(f"camera_0_k1:={k1:.6f}")
                    out.append(f"camera_0_k2:={k2:.6f}")
        except Exception:
            pass

    return out


def _default_slot_from_env() -> int:
    raw = os.environ.get("GAZEBO_SIM_SLOT") or os.environ.get("BUILDPOOL_SIM_SLOT") or "0"
    try:
        val = int(raw)
    except ValueError:
        print(
            f"[stage_robot_profile] REFUSED: invalid GAZEBO_SIM_SLOT/BUILDPOOL_SIM_SLOT={raw!r} (expected integer 0..9)",
            file=sys.stderr,
        )
        sys.exit(2)
    if not (0 <= val <= 9):
        print(f"[stage_robot_profile] REFUSED: slot={val} out of range 0..9", file=sys.stderr)
        sys.exit(2)
    return val


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--gazebo-dir", required=True)
    parser.add_argument("--sim-dir", required=True)
    parser.add_argument("--profile", required=True)
    parser.add_argument("--robot", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--enable-cameras", action="store_true", help="Stage camera_source: gazebo and RGB/fisheye camera_devices")
    parser.add_argument("--enable-depth", action="store_true", help="Stage camera_source: gazebo, D455 depth IDs [-5, -6], and realsense_serials")
    parser.add_argument("--enable-arm", action="store_true", help="Enable tool_capabilities.arm in staged main.yaml")
    parser.add_argument("--enable-gripper", action="store_true", help="Enable tool_capabilities.gripper and gripper endpoints")
    parser.add_argument("--can-lift-deck", action="store_true", help="Stage tools/orgo_lift/config.yaml with interface: can2")
    parser.add_argument("--allow-lift-motion", action="store_true", help="Set allow_motion: true in staged can2 orgo_lift/config.yaml")
    parser.add_argument("--enable-worker-track", action="store_true", help="Stage vision.worker_track, follow motor params, and Gazebo RGB/fisheye cameras")
    parser.add_argument("--worker-track-model", default=None, help="Detector model path for vision.worker_track.model (requires --enable-worker-track)")
    parser.add_argument("--worker-track-camera", type=int, default=None, help="Camera device_id for vision.worker_track.camera (requires --enable-worker-track)")
    parser.add_argument("--camera-calib-dir", default=None, help="Host directory containing camera0_calibration.json / camera4_calibration.json to copy into staged profile")
    parser.add_argument("--agent-drive-root", default=None, help="Optional agent_drive checkout root (auto-resolved from AGENT_DRIVE_ROOT, cwd, out-dir, or sibling if omitted)")
    parser.add_argument(
        "--allow-static-fallback",
        action="store_true",
        help="Allow falling back to checked-in adapters/agent_drive/config/<profile> when no agent_drive checkout exists (standalone tests only)",
    )
    parser.add_argument("--enable-io-board", action="store_true", help="Set tool_capabilities.io_board: true in staged main.yaml")
    parser.add_argument("--enable-blob-tracker", action="store_true", help="Stage vision.camera, vision.blob_tracker, vision.fusion, and map_generation settings")
    parser.add_argument(
        "--slot",
        type=int,
        default=None,
        help="Parallel simulation slot 0..9 (default: $GAZEBO_SIM_SLOT / $BUILDPOOL_SIM_SLOT / 0; shifts staged GZS1 endpoints by slot*100)",
    )
    parser.add_argument(
        "--closed-web-network",
        action="store_true",
        help="Keep staged client endpoints unshifted (slot 0) because web_live shares the simulator's closed container network",
    )
    parser.add_argument(
        "--fusion-mode",
        choices=_VALID_FUSION_MODES,
        default=None,
        help="Vision/LiDAR localization fusion mode override (preserves real profile value when omitted)",
    )
    imu_grp = parser.add_mutually_exclusive_group()
    imu_grp.add_argument("--enable-imu", action="store_true", help="Ensure Gazebo IMU source and fuse odometry in staged main.yaml")
    imu_grp.add_argument("--disable-imu", action="store_true", help="Disable IMU (imu.vendor: none, odom_mode: wheel) in staged main.yaml")
    args = parser.parse_args(argv)
    effective_slot = _default_slot_from_env() if args.slot is None else args.slot
    leased_raw = os.environ.get("BUILDPOOL_SIM_SLOT", "").strip()
    if leased_raw and str(effective_slot) != leased_raw:
        print(
            f"[stage_robot_profile] REFUSED: slot={effective_slot} conflicts with leased BUILDPOOL_SIM_SLOT={leased_raw!r}",
            file=sys.stderr,
        )
        sys.exit(2)
    stage_profile(
        Path(args.gazebo_dir).resolve(),
        Path(args.sim_dir).resolve(),
        args.profile,
        args.robot,
        Path(args.out_dir).resolve(),
        enable_cameras=args.enable_cameras,
        enable_depth=args.enable_depth,
        enable_arm=args.enable_arm,
        enable_gripper=args.enable_gripper,
        can_lift_deck=args.can_lift_deck,
        allow_lift_motion=args.allow_lift_motion,
        enable_imu=args.enable_imu,
        disable_imu=args.disable_imu,
        enable_worker_track=args.enable_worker_track,
        worker_track_model=args.worker_track_model,
        worker_track_camera=args.worker_track_camera,
        camera_calib_dir=Path(args.camera_calib_dir).resolve() if args.camera_calib_dir else None,
        enable_io_board=args.enable_io_board,
        enable_blob_tracker=args.enable_blob_tracker,
        fusion_mode=args.fusion_mode,
        agent_drive_root=Path(args.agent_drive_root).resolve() if args.agent_drive_root else None,
        allow_static_fallback=args.allow_static_fallback,
        slot=effective_slot,
        closed_web_network=args.closed_web_network,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
