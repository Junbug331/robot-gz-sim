#!/usr/bin/env python3
"""Stage paired hardware-mode agent_drive_slam_only + client_dev_mock profiles per run.

Creates BOTH:
  - <out-dir>/profile_slam_only/       (LiDAR + IMU + optional D455 depth; NO motor_config, joystick_type: none)
  - <out-dir>/profile_client_dev_mock/ (hardware_mock: true + Gazebo motor.yaml + optional joystick_type: usb)

Supports --slot <0..9> (shifting BOTH GZS1 265xx ports AND ZMQ 5556/5560 ports by slot*100),
--joystick (ONLY on client_dev_mock), --enable-depth (ONLY on slam_only), and --cp on|off.
Never mutates adapters/agent_drive/config/.
"""
from __future__ import annotations

import argparse
import json
import re
import shutil
import os
import sys
from pathlib import Path

import yaml

_VALID_STEM_RE = re.compile(r"^[A-Za-z0-9_.-]+$")
_DEFAULT_D455_CAMERA_IDS = [-5, -6]
_DEFAULT_D455_SERIALS = ["gz-d455-front", "gz-d455-back"]


def _refuse(message: str) -> None:
    print(f"[stage_slam_only_pair] REFUSED: {message}", file=sys.stderr)
    raise SystemExit(2)


def _read_yaml(path: Path, label: str) -> dict:
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
        _refuse(f"cannot read {label} '{path}': {exc}")
    if not isinstance(data, dict):
        _refuse(f"{label} '{path}' must be a YAML mapping")
    return data


def _shift_endpoint_port(endpoint: str, offset: int) -> str:
    s = str(endpoint).strip()
    if not s or offset == 0:
        return s
    m = re.fullmatch(r"(tcp://)?(\[[^\]]+\]|[^:\s]+):([0-9]+)", s)
    if not m:
        return s
    scheme, host, port_s = m.group(1) or "", m.group(2), m.group(3)
    new_port = int(port_s) + offset
    if not (1 <= new_port <= 65535):
        _refuse(f"slot-shifted port {new_port} out of range 1..65535 for '{endpoint}'")
    return f"{scheme}{host}:{new_port}"


def _shift_port_int(port: int, offset: int, label: str) -> int:
    new_port = int(port) + offset
    if not (1 <= new_port <= 65535):
        _refuse(f"slot-shifted port {new_port} out of range 1..65535 for {label}")
    return new_port


def _copy_profile_dir(src_dir: Path, dst_dir: Path, model_stl: Path | None) -> None:
    if dst_dir.exists():
        shutil.rmtree(dst_dir)
    shutil.copytree(src_dir, dst_dir)
    if model_stl is not None and model_stl.is_file():
        shutil.copy2(model_stl, dst_dir / "model.stl")


def _update_cp_json(profile_dir: Path, cp_mode: str) -> None:
    cp_path = profile_dir / "collision_prevention.json"
    if not cp_path.is_file():
        return
    try:
        data = json.loads(cp_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        _refuse(f"cannot read '{cp_path}': {exc}")
    data["enabled"] = cp_mode == "on"
    cp_path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def _validate_pair_invariants(slam_main: dict, mock_main: dict, mock_motor: dict) -> None:
    if slam_main.get("simulation_enabled") is not False:
        _refuse("slam_only profile must have simulation_enabled: false")
    if "motor_config" in slam_main:
        _refuse("slam_only profile must NOT declare motor_config")
    if str(slam_main.get("joystick_type", "")).strip().lower() != "none":
        _refuse("slam_only profile must keep joystick_type: none")

    if mock_main.get("simulation_enabled") is not False:
        _refuse("client_dev_mock profile must have simulation_enabled: false")
    if mock_main.get("hardware_mock") is not True:
        _refuse("client_dev_mock profile must have hardware_mock: true")
    if not mock_main.get("motor_config"):
        _refuse("client_dev_mock profile must declare motor_config")
    if not isinstance(mock_motor.get("gazebo"), dict):
        _refuse("client_dev_mock motor.yaml must contain a gazebo: block")

    s_zmq = slam_main.get("zmq") if isinstance(slam_main.get("zmq"), dict) else {}
    m_zmq = mock_main.get("zmq") if isinstance(mock_main.get("zmq"), dict) else {}
    s_pub = str(s_zmq.get("pub_endpoint", "")).strip()
    s_sub = str(s_zmq.get("sub_endpoint", "")).strip()
    m_pub = str(m_zmq.get("pub_endpoint", "")).strip()
    m_sub = str(m_zmq.get("sub_endpoint", "")).strip()
    if not (s_pub and s_sub and m_pub and m_sub):
        _refuse("both profiles must declare non-empty zmq.pub_endpoint and zmq.sub_endpoint")
    if s_pub == s_sub:
        _refuse(f"slam_only zmq.pub_endpoint and zmq.sub_endpoint collide on '{s_pub}'")
    if s_pub != m_sub or s_sub != m_pub:
        _refuse(
            f"ZMQ mirror mismatch: slam_only(pub={s_pub}, sub={s_sub}) vs "
            f"client_dev_mock(pub={m_pub}, sub={m_sub})"
        )


def stage_pair(
    gazebo_dir: Path,
    sim_dir: Path,
    robot: str,
    out_dir: Path,
    *,
    slam_only_profile: str = "",
    mock_profile: str = "",
    slot: int = 0,
    joystick: bool = False,
    enable_depth: bool = False,
    cp_mode: str = "on",
) -> tuple[Path, Path]:
    if not _VALID_STEM_RE.fullmatch(robot) or robot in (".", ".."):
        _refuse(f"invalid --robot '{robot}'")
    if isinstance(slot, bool) or not isinstance(slot, int) or not (0 <= slot <= 9):
        _refuse(f"--slot must be an integer in 0..9 (got {slot!r})")
    if cp_mode not in ("on", "off"):
        _refuse(f"--cp must be 'on' or 'off' (got {cp_mode!r})")

    s_prof = slam_only_profile.strip() or f"slam_only_{robot}"
    m_prof = mock_profile.strip() or f"client_dev_mock_{robot}"
    for label, name in (("slam_only_profile", s_prof), ("mock_profile", m_prof)):
        if not _VALID_STEM_RE.fullmatch(name) or name in (".", ".."):
            _refuse(f"invalid {label} '{name}'")

    s_src = gazebo_dir / "config" / s_prof
    m_src = gazebo_dir / "config" / m_prof
    if not (s_src / "main.yaml").is_file():
        _refuse(f"missing slam_only profile '{s_src / 'main.yaml'}'")
    if not (m_src / "main.yaml").is_file() or not (m_src / "motor.yaml").is_file():
        _refuse(f"missing client_dev_mock profile '{m_src}' (needs main.yaml and motor.yaml)")

    model_stl: Path | None = None
    robot_yaml = gazebo_dir / "robots" / f"{robot}.robot.yaml"
    if robot_yaml.is_file():
        rdata = _read_yaml(robot_yaml, "robot descriptor")
        sim_model = str(rdata.get("sim_model", "")).strip()
        if sim_model:
            cand_stl = sim_dir / "models" / sim_model / "model.stl"
            if cand_stl.is_file():
                model_stl = cand_stl

    out_dir.mkdir(parents=True, exist_ok=True)
    slam_out = out_dir / "profile_slam_only"
    mock_out = out_dir / "profile_client_dev_mock"
    _copy_profile_dir(s_src, slam_out, model_stl)
    _copy_profile_dir(m_src, mock_out, model_stl)

    s_main_path = slam_out / "main.yaml"
    m_main_path = mock_out / "main.yaml"
    m_motor_path = mock_out / "motor.yaml"

    s_main = _read_yaml(s_main_path, "slam_only main.yaml")
    m_main = _read_yaml(m_main_path, "client_dev_mock main.yaml")
    m_motor = _read_yaml(m_motor_path, "client_dev_mock motor.yaml")

    # Apply joystick ONLY on client_dev_mock (disjoint ownership).
    s_main["joystick_type"] = "none"
    m_main["joystick_type"] = "usb" if joystick else "none"

    # Apply optional D455 depth ONLY on slam_only.
    tool_caps = s_main.get("tool_capabilities")
    if not isinstance(tool_caps, dict):
        tool_caps = {}
        s_main["tool_capabilities"] = tool_caps
    if enable_depth:
        s_main["camera_source"] = "gazebo"
        s_main["camera_devices"] = list(_DEFAULT_D455_CAMERA_IDS)
        s_main["realsense_serials"] = list(_DEFAULT_D455_SERIALS)
        tool_caps["camera"] = True
    else:
        s_main["camera_devices"] = []
        s_main.pop("camera_source", None)
        s_main.pop("realsense_serials", None)
        tool_caps["camera"] = False

    # Shift BOTH GZS1 265xx ports AND ZMQ 5556/5560 ports by slot * 100.
    offset = slot * 100
    if offset != 0:
        lidar_blk = s_main.get("lidar")
        if isinstance(lidar_blk, dict):
            for lkey in ("lidar_0", "lidar_1"):
                lcfg = lidar_blk.get(lkey)
                if isinstance(lcfg, dict) and isinstance(lcfg.get("lidar_port"), int):
                    lcfg["lidar_port"] = _shift_port_int(lcfg["lidar_port"], offset, f"lidar.{lkey}.lidar_port")
        imu_blk = s_main.get("imu")
        if isinstance(imu_blk, dict) and isinstance(imu_blk.get("gazebo"), dict):
            if "endpoint" in imu_blk["gazebo"]:
                imu_blk["gazebo"]["endpoint"] = _shift_endpoint_port(imu_blk["gazebo"]["endpoint"], offset)
        for cfg in (s_main, m_main):
            zblk = cfg.get("zmq")
            if isinstance(zblk, dict):
                for zkey in ("pub_endpoint", "sub_endpoint"):
                    if zkey in zblk:
                        zblk[zkey] = _shift_endpoint_port(zblk[zkey], offset)
        gz_motor = m_motor.get("gazebo")
        if isinstance(gz_motor, dict):
            for mkey in ("state_endpoint", "command_endpoint"):
                if mkey in gz_motor:
                    gz_motor[mkey] = _shift_endpoint_port(gz_motor[mkey], offset)

    _validate_pair_invariants(s_main, m_main, m_motor)

    s_main_path.write_text(yaml.safe_dump(s_main, sort_keys=False), encoding="utf-8")
    m_main_path.write_text(yaml.safe_dump(m_main, sort_keys=False), encoding="utf-8")
    m_motor_path.write_text(yaml.safe_dump(m_motor, sort_keys=False), encoding="utf-8")
    _update_cp_json(slam_out, cp_mode)
    _update_cp_json(mock_out, cp_mode)
    return slam_out, mock_out


def _default_slot_from_env() -> int:
    raw = os.environ.get("GAZEBO_SIM_SLOT") or os.environ.get("BUILDPOOL_SIM_SLOT") or "0"
    try:
        val = int(raw)
    except ValueError:
        _refuse(f"invalid GAZEBO_SIM_SLOT/BUILDPOOL_SIM_SLOT={raw!r} (expected integer 0..9)")
    if not (0 <= val <= 9):
        _refuse(f"slot={val} out of range 0..9")
    return val


def main(argv: list[str] | None = None) -> int:
    default_gazebo = Path(__file__).resolve().parents[1]
    default_sim = default_gazebo.parents[1]
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--gazebo-dir", default=str(default_gazebo))
    parser.add_argument("--sim-dir", default=str(default_sim))
    parser.add_argument("--robot", required=True, help="Robot stem (e.g. leadshine1, leadshine2, leadshine3)")
    parser.add_argument("--slam-only-profile", default="", help="Override checked-in slam_only profile name")
    parser.add_argument("--mock-profile", default="", help="Override checked-in client_dev_mock profile name")
    parser.add_argument("--out-dir", required=True, help="Output run directory receiving profile_slam_only/ & profile_client_dev_mock/")
    parser.add_argument("--slot", type=int, default=None, help="Parallel simulation slot 0..9 (default: $GAZEBO_SIM_SLOT / $BUILDPOOL_SIM_SLOT / 0; shifts GZS1 & ZMQ ports by slot*100)")
    parser.add_argument("--joystick", action="store_true", help="Enable joystick_type: usb ONLY on client_dev_mock")
    parser.add_argument("--enable-depth", action="store_true", help="Enable Gazebo D455 depth ONLY on slam_only")
    parser.add_argument("--cp", choices=("on", "off"), default="on", help="Collision prevention toggle in both staged profiles")
    args = parser.parse_args(argv)
    effective_slot = _default_slot_from_env() if args.slot is None else args.slot
    leased_raw = os.environ.get("BUILDPOOL_SIM_SLOT", "").strip()
    if leased_raw and str(effective_slot) != leased_raw:
        _refuse(f"slot={effective_slot} conflicts with leased BUILDPOOL_SIM_SLOT={leased_raw!r}")

    slam_out, mock_out = stage_pair(
        Path(args.gazebo_dir).resolve(),
        Path(args.sim_dir).resolve(),
        args.robot,
        Path(args.out_dir).resolve(),
        slam_only_profile=args.slam_only_profile,
        mock_profile=args.mock_profile,
        slot=effective_slot,
        joystick=args.joystick,
        enable_depth=args.enable_depth,
        cp_mode=args.cp,
    )
    print(f"STAGED_PAIR: slam_only={slam_out} client_dev_mock={mock_out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
