#!/usr/bin/env python3
"""Stage a per-run hardware-mode agent_drive profile without editing adapters/agent_drive/config/.

For profiles with a checked-in directory under adapters/agent_drive/config/<profile>/, copies that
directory into --out-dir and places models/<sim_model>/model.stl alongside main.yaml.

For descriptors that declare `base_profile` (e.g. leadshine2, leadshine3), copies ONLY the Gazebo
transport template from adapters/agent_drive/config/<base_profile>/ and overwrites every
robot-specific parameter (wheel_base, wheel_radius, gear_ratio, footprint, LiDAR mounts/models/
crop/extrinsics, IMU mount/latency/hold limit, motor/encoder/ramp/joystick/limit settings) from
adapters/agent_drive/robots/<robot>.robot.yaml.
"""
from __future__ import annotations

import argparse
import shutil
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


def resolve_motor_vendor(motor_type: str) -> str | None:
    """Map motor_type string to its vendor YAML block name (leadshine/zlac/moons/vesc)."""
    return _MOTOR_TYPE_TO_VENDOR.get(str(motor_type or "").strip().lower())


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


PROFILE_ALIASES = {
    "trolley_cart": "kt_cart_oci",
    "lifter_amr": "ulamr_a600_vesc",
    "dual_lidar_amr": "leadshine1",
}

def stage_profile(gazebo_dir: Path, sim_dir: Path, profile_name: str, robot_stem: str, out_dir: Path) -> None:
    profile_name = PROFILE_ALIASES.get(profile_name, profile_name)
    robot_stem = PROFILE_ALIASES.get(robot_stem, robot_stem)
    robot_yaml_path = gazebo_dir / "robots" / f"{robot_stem}.robot.yaml"
    if not robot_yaml_path.is_file():
        raise SystemExit(f"[stage_robot_profile] REFUSED: missing robot descriptor '{robot_yaml_path}'")
    robot_cfg = yaml.safe_load(robot_yaml_path.read_text(encoding="utf-8")) or {}
    sim_model = str(robot_cfg.get("sim_model", "")).strip()
    if not sim_model:
        raise SystemExit(f"[stage_robot_profile] REFUSED: missing sim_model in '{robot_yaml_path}'")

    direct_src = gazebo_dir / "config" / profile_name
    base_profile = str(robot_cfg.get("base_profile", "")).strip()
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

    stl_rel = str(robot_cfg.get("profile_model_stl", "")).strip() or f"models/{sim_model}/model.stl"
    stl_src = sim_dir / stl_rel
    if stl_src.is_file():
        shutil.copy2(stl_src, out_dir / "model.stl")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--gazebo-dir", required=True)
    parser.add_argument("--sim-dir", required=True)
    parser.add_argument("--profile", required=True)
    parser.add_argument("--robot", required=True)
    parser.add_argument("--out-dir", required=True)
    args = parser.parse_args(argv)
    stage_profile(
        Path(args.gazebo_dir).resolve(),
        Path(args.sim_dir).resolve(),
        args.profile,
        args.robot,
        Path(args.out_dir).resolve(),
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
