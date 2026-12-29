#!/usr/bin/env python3
"""Fail-closed validator and port/seed resolver for multi-robot fleet.yaml files (schema v1)."""

from __future__ import annotations

import argparse
import ipaddress
import json
import math
import os
import re
import sys

import yaml

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_P1 = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
_P2 = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
SIM_DIR = _P1 if os.path.isdir(os.path.join(_P1, "models")) else _P2
RUNTIME_DIR = os.path.join(SIM_DIR, "scripts", "runtime")
for _p in (SCRIPT_DIR, RUNTIME_DIR):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

from fleet_seed import derive_d2d_seed, derive_robot_seed, derive_sensor_seeds  # noqa: E402

EXPECTED_FLEET_SCHEMA_VERSION = 1
EXPECTED_MODEL_SCHEMA_VERSION = 1
DEFAULT_BASE_PORT = 26550
DEFAULT_PORT_STRIDE = 100
MIN_PORT_STRIDE = 50
BLOCK_LOW_OFFSET = -1   # base - 1 = SimClock
BLOCK_HIGH_OFFSET = 45  # base + 45 = Ground truth
MAX_FLEET_ROBOTS = 32
MIN_ALLOWED_PORT = 1024
MAX_ALLOWED_PORT = 32767  # Stay strictly below Linux default ephemeral range 32768..60999
DEFAULT_MIN_SPAWN_SEP_M = 0.80

ROBOT_NAME_RE = re.compile(r"^[a-z][a-z0-9_]{0,31}$")
CART_PEERS_NAME_RE = re.compile(r"^[A-Za-z0-9-]{1,32}$")
RESERVED_ROBOT_NAMES = frozenset({"world", "clock", "tf", "tf_static", "gazebo_sim", "fleet"})
ALLOWED_TRANSPORT_MODES = frozenset({"gzs1", "ros2", "both"})
ALLOWED_D2D_MODES = frozenset({"passthrough", "impaired"})
ALLOWED_D2D_TIME_BASES = frozenset({"wall", "sim"})
ALLOWED_LOOPBACK_HOSTS = frozenset({"127.0.0.1", "::1", "[::1]"})


def _default_d2d_link_port(idx: int) -> int:
    """Default per-robot cart_peers TCP listen port, disjoint from d2d_pub/sub and tool ports for N<=32."""
    return (5570 + idx) if idx < 6 else (5970 + idx)


def _default_cart_peers_name(robot_name: str) -> str:
    sanitized = re.sub(r"[^A-Za-z0-9-]+", "-", robot_name).strip("-")[:32]
    if not sanitized or not CART_PEERS_NAME_RE.match(sanitized):
        raise ValueError(f"cannot derive valid cart_peers_name from robot name '{robot_name}'")
    return sanitized

RFC1918_NETWORKS = (
    ipaddress.IPv4Network("10.0.0.0/8"),
    ipaddress.IPv4Network("172.16.0.0/12"),
    ipaddress.IPv4Network("192.168.0.0/16"),
)


def validate_bind_host(host: str, *, allow_rfc1918_lan: bool) -> str:
    """Validate bind address: strictly loopback unless allow_rfc1918_lan=True (explicit RFC1918 IPv4 only)."""
    if not isinstance(host, str) or not host.strip():
        raise ValueError("bind_host must be a non-empty IP literal")
    raw = host.strip()
    if raw in ALLOWED_LOOPBACK_HOSTS:
        return "::1" if raw == "[::1]" else raw
    if not allow_rfc1918_lan:
        raise ValueError(
            f"non-loopback bind_host '{raw}' is forbidden (allowed: 127.0.0.1, ::1, [::1])"
        )
    # Refuse wildcards, hostnames, IPv6 non-loopback, link-local, and public addresses.
    if raw in ("0.0.0.0", "::", "[::]", "*", "localhost"):
        raise ValueError(f"wildcard or hostname bind_host '{raw}' is forbidden")
    try:
        addr = ipaddress.ip_address(raw)
    except ValueError as exc:
        raise ValueError(f"hostname or malformed bind_host '{raw}' is forbidden (must be IP literal)") from exc
    if not isinstance(addr, ipaddress.IPv4Address):
        raise ValueError(f"non-loopback IPv6 bind_host '{raw}' is forbidden (use loopback or RFC1918 IPv4)")
    if addr.is_unspecified or addr.is_multicast or addr.is_link_local:
        raise ValueError(f"unspecified/multicast/link-local bind_host '{raw}' is forbidden")
    if any(addr in net for net in RFC1918_NETWORKS):
        return str(addr)
    raise ValueError(
        f"public or non-RFC1918 bind_host '{raw}' is forbidden "
        "(allowed in fleet mode: 127.0.0.1, ::1, or RFC1918 10/8, 172.16/12, 192.168/16)"
    )


def _load_model_info(sim_dir: str, model: str) -> tuple[dict, dict]:
    if not isinstance(model, str) or not re.match(r"^[A-Za-z0-9_.-]+$", model) or model in (".", ".."):
        raise ValueError(f"invalid model stem '{model}'")
    model_dir = os.path.join(sim_dir, "models", model)
    model_yaml = os.path.join(model_dir, "model.yaml")
    defaults_yaml = os.path.join(model_dir, "launch_defaults.yaml")
    xacro_path = os.path.join(model_dir, f"{model}.urdf.xacro")
    for path in (model_yaml, defaults_yaml, xacro_path):
        if not os.path.isfile(path):
            raise ValueError(f"model '{model}' missing required file '{path}'")
    with open(model_yaml, encoding="utf-8") as fh:
        spec = yaml.safe_load(fh)
    if not isinstance(spec, dict) or spec.get("model_schema_version") != EXPECTED_MODEL_SCHEMA_VERSION or isinstance(
        spec.get("model_schema_version"), bool
    ):
        raise ValueError(f"model '{model}' has unsupported model_schema_version in '{model_yaml}'")
    with open(defaults_yaml, encoding="utf-8") as fh:
        defaults = yaml.safe_load(fh)
    if not isinstance(defaults, dict):
        raise ValueError(f"model '{model}' launch_defaults.yaml must be a mapping")
    return spec, defaults


def _parse_bool_auto(val, default_bool: bool, field_name: str) -> bool:
    if val is None or (isinstance(val, str) and val.strip().lower() == "auto"):
        return default_bool
    if isinstance(val, bool):
        return val
    if isinstance(val, str):
        low = val.strip().lower()
        if low in ("true", "1", "yes"):
            return True
        if low in ("false", "0", "no"):
            return False
    raise ValueError(f"{field_name} must be bool or 'auto', got {val!r}")


def resolve_world_path(sim_dir: str, world_arg: str) -> tuple[str, str]:
    """Resolve world string to (host_path_or_empty, container_path)."""
    if not isinstance(world_arg, str) or not world_arg.strip():
        raise ValueError("world must be a non-empty string")
    w = world_arg.strip()
    if w in ("jetty_demo.sdf", "warehouse/jetty_demo.sdf"):
        return ("", "/opt/gazebo_sim/worlds/warehouse/jetty_demo.sdf")
    worlds_root = os.path.join(sim_dir, "worlds")
    direct = os.path.join(worlds_root, w)
    if os.path.isfile(direct):
        rel = os.path.relpath(direct, worlds_root)
        return (os.path.abspath(direct), f"/opt/gazebo_sim/worlds/{rel}")
    matches = []
    for root, _, files in os.walk(worlds_root):
        if w in files:
            matches.append(os.path.join(root, w))
    if len(matches) == 1:
        rel = os.path.relpath(matches[0], worlds_root)
        return (os.path.abspath(matches[0]), f"/opt/gazebo_sim/worlds/{rel}")
    if len(matches) > 1:
        raise ValueError(f"ambiguous world short name '{w}': {matches}")
    if os.path.isfile(w):
        abs_p = os.path.abspath(w)
        if abs_p.startswith(os.path.abspath(worlds_root) + os.sep):
            rel = os.path.relpath(abs_p, worlds_root)
            return (abs_p, f"/opt/gazebo_sim/worlds/{rel}")
        return (abs_p, "/run/gazebo_sim_world.sdf")
    raise ValueError(f"world SDF '{w}' not found")


def validate_and_resolve_fleet(
    raw: dict,
    sim_dir: str = SIM_DIR,
    *,
    allow_single: bool = False,
    bind_host_override: str | None = None,
) -> dict:
    """Validate parsed fleet.yaml dict and return canonical resolved fleet dict."""
    if not isinstance(raw, dict):
        raise ValueError("fleet.yaml root must be a YAML mapping")

    ver = raw.get("fleet_schema_version")
    if ver != EXPECTED_FLEET_SCHEMA_VERSION or isinstance(ver, bool):
        raise ValueError(
            f"unsupported fleet_schema_version={ver!r} (required {EXPECTED_FLEET_SCHEMA_VERSION})"
        )

    world_arg = raw.get("world", "basic/calibration_room.sdf")
    world_host, world_cont = resolve_world_path(sim_dir, world_arg)

    fleet_seed = raw.get("fleet_seed", 1)
    if isinstance(fleet_seed, bool) or not isinstance(fleet_seed, int) or fleet_seed < 1 or fleet_seed > 0xFFFFFFFF:
        raise ValueError(f"fleet_seed must be an integer in 1..4294967295, got {fleet_seed!r}")

    transport_mode = str(raw.get("transport_mode", "gzs1")).strip().lower()
    if transport_mode not in ALLOWED_TRANSPORT_MODES:
        raise ValueError(f"invalid transport_mode '{transport_mode}' (allowed: gzs1|ros2|both)")

    min_sep_m = float(raw.get("min_spawn_separation_m", DEFAULT_MIN_SPAWN_SEP_M))
    if not math.isfinite(min_sep_m) or min_sep_m < 0.0:
        raise ValueError(f"invalid min_spawn_separation_m={min_sep_m!r}")

    sim_clock_raw = raw.get("sim_clock", {}) or {}
    if not isinstance(sim_clock_raw, dict):
        raise ValueError("sim_clock must be a mapping")
    sim_clock_enabled = _parse_bool_auto(sim_clock_raw.get("enabled", True), True, "sim_clock.enabled")
    sim_clock_rate_hz = float(sim_clock_raw.get("rate_hz", 100.0))
    if not math.isfinite(sim_clock_rate_hz) or sim_clock_rate_hz < 1.0 or sim_clock_rate_hz > 1000.0:
        raise ValueError(f"sim_clock.rate_hz must be in [1, 1000], got {sim_clock_rate_hz!r}")
    sim_clock_stale_ms = int(sim_clock_raw.get("stale_timeout_ms", 100))
    if sim_clock_stale_ms < 20 or sim_clock_stale_ms > 5000:
        raise ValueError(f"sim_clock.stale_timeout_ms must be in [20, 5000], got {sim_clock_stale_ms!r}")

    net_raw = raw.get("network", {}) or {}
    if not isinstance(net_raw, dict):
        raise ValueError("network must be a mapping")
    bind_host_raw = bind_host_override if bind_host_override is not None else net_raw.get("bind_host", "127.0.0.1")
    bind_host = validate_bind_host(str(bind_host_raw), allow_rfc1918_lan=True)
    port_stride = net_raw.get("port_stride", DEFAULT_PORT_STRIDE)
    if isinstance(port_stride, bool) or not isinstance(port_stride, int) or port_stride < MIN_PORT_STRIDE:
        raise ValueError(f"network.port_stride must be an integer >= {MIN_PORT_STRIDE}, got {port_stride!r}")

    d2d_raw_in = raw.get("d2d")
    d2d_has_block = isinstance(d2d_raw_in, dict) and len(d2d_raw_in) > 0
    d2d_raw = d2d_raw_in or {}
    if not isinstance(d2d_raw, dict):
        raise ValueError("d2d must be a mapping")
    d2d_enabled = _parse_bool_auto(d2d_raw.get("enabled", d2d_has_block), d2d_has_block, "d2d.enabled")
    d2d_mode = str(d2d_raw.get("mode", "passthrough")).strip().lower()
    if d2d_mode not in ALLOWED_D2D_MODES:
        raise ValueError(f"d2d.mode must be passthrough|impaired, got '{d2d_mode}'")
    d2d_time_base = str(d2d_raw.get("time_base", "wall")).strip().lower()
    if d2d_time_base not in ALLOWED_D2D_TIME_BASES:
        raise ValueError(f"d2d.time_base must be wall|sim, got '{d2d_time_base}'")
    d2d_stage_cart_peers = _parse_bool_auto(
        d2d_raw.get("stage_cart_peers", False), False, "d2d.stage_cart_peers"
    )
    d2d_port_base = d2d_raw.get("port_base", 19000)
    if isinstance(d2d_port_base, bool) or not isinstance(d2d_port_base, int):
        raise ValueError(f"d2d.port_base must be an integer, got {d2d_port_base!r}")
    d2d_cfg = {
        "enabled": d2d_enabled,
        "mode": d2d_mode,
        "time_base": d2d_time_base,
        "stage_cart_peers": d2d_stage_cart_peers,
        "port_base": d2d_port_base,
        "latency_ms": float(d2d_raw.get("latency_ms", 15.0)),
        "jitter_ms": float(d2d_raw.get("jitter_ms", 5.0)),
        "loss_prob": float(d2d_raw.get("loss_prob", 0.0)),
        "burst_prob": float(d2d_raw.get("burst_prob", 0.0)),
        "burst_duration_ms": float(d2d_raw.get("burst_duration_ms", 250.0)),
        "tcp_rto_base_ms": float(d2d_raw.get("tcp_rto_base_ms", 200.0)),
        "tcp_rto_max_ms": float(d2d_raw.get("tcp_rto_max_ms", 4000.0)),
        "max_range_m": float(d2d_raw.get("max_range_m", 0.0)),
        "range_fade_start_m": float(d2d_raw.get("range_fade_start_m", 0.0)),
        "latency_ms_per_m": float(d2d_raw.get("latency_ms_per_m", 0.0)),
        "seed": derive_d2d_seed(fleet_seed),
        "mesh": None,
    }
    if d2d_cfg["latency_ms"] < 0.0 or d2d_cfg["jitter_ms"] < 0.0 or d2d_cfg["latency_ms_per_m"] < 0.0:
        raise ValueError("d2d latency_ms, jitter_ms, and latency_ms_per_m must be >= 0")
    if not (0.0 <= d2d_cfg["loss_prob"] <= 1.0) or not (0.0 <= d2d_cfg["burst_prob"] <= 1.0):
        raise ValueError("d2d loss_prob and burst_prob must be in [0, 1]")
    if d2d_cfg["burst_duration_ms"] < 0.0 or d2d_cfg["max_range_m"] < 0.0 or d2d_cfg["range_fade_start_m"] < 0.0:
        raise ValueError("d2d burst_duration_ms, max_range_m, and range_fade_start_m must be >= 0")
    if not math.isfinite(d2d_cfg["tcp_rto_base_ms"]) or not (0.0 <= d2d_cfg["tcp_rto_base_ms"] <= 10000.0):
        raise ValueError("d2d.tcp_rto_base_ms must be finite and in [0, 10000]")
    if not math.isfinite(d2d_cfg["tcp_rto_max_ms"]) or d2d_cfg["tcp_rto_max_ms"] < d2d_cfg["tcp_rto_base_ms"] or d2d_cfg["tcp_rto_max_ms"] > 30000.0:
        raise ValueError("d2d.tcp_rto_max_ms must be finite, >= tcp_rto_base_ms, and <= 30000")
    if d2d_cfg["max_range_m"] > 0.0 and d2d_cfg["range_fade_start_m"] > d2d_cfg["max_range_m"]:
        raise ValueError("d2d.range_fade_start_m must be <= d2d.max_range_m")

    robots_raw = raw.get("robots")
    if not isinstance(robots_raw, list) or not robots_raw:
        raise ValueError("robots must be a non-empty list")
    min_robots = 1 if allow_single else 2
    if len(robots_raw) < min_robots:
        raise ValueError(f"fleet mode requires at least {min_robots} robots (got {len(robots_raw)})")
    if len(robots_raw) > MAX_FLEET_ROBOTS:
        raise ValueError(f"fleet exceeds max {MAX_FLEET_ROBOTS} robots (got {len(robots_raw)})")

    seen_names: set[str] = set()
    seen_cart_peers_names: set[str] = set()
    seen_seeds: set[int] = set()
    reserved_intervals: list[tuple[int, int, str]] = []
    used_aux_ports: dict[int, str] = {}
    spawns: list[tuple[float, float, str]] = []
    resolved_robots: list[dict] = []

    n_robots = len(robots_raw)
    for idx, entry in enumerate(robots_raw):
        if not isinstance(entry, dict):
            raise ValueError(f"robots[{idx}] must be a mapping")
        name = str(entry.get("name", "")).strip()
        if not ROBOT_NAME_RE.match(name) or name in RESERVED_ROBOT_NAMES:
            raise ValueError(f"robots[{idx}] invalid or reserved name '{name}'")
        if name in seen_names:
            raise ValueError(f"duplicate robot name '{name}'")
        seen_names.add(name)

        raw_cp_name = entry.get("cart_peers_name")
        if raw_cp_name is None or not str(raw_cp_name).strip():
            cart_peers_name = _default_cart_peers_name(name)
        else:
            cart_peers_name = str(raw_cp_name).strip()
            if not CART_PEERS_NAME_RE.match(cart_peers_name):
                raise ValueError(
                    f"robot '{name}' invalid cart_peers_name '{cart_peers_name}' (allowed: [A-Za-z0-9-]{{1,32}}, no underscore)"
                )
        if cart_peers_name in seen_cart_peers_names:
            raise ValueError(f"duplicate cart_peers_name '{cart_peers_name}'")
        seen_cart_peers_names.add(cart_peers_name)

        model = str(entry.get("model", "")).strip()
        spec, defaults = _load_model_info(sim_dir, model)
        sensors_spec = spec.get("sensors", {}) or {}
        lidar0_rate_hz = float((sensors_spec.get("lidar_0", {}) or {}).get("rate_hz", 10.0))

        profile = str(entry.get("profile", "")).strip()
        role = str(entry.get("role", "peer")).strip()
        host = str(entry.get("host", "local")).strip() or "local"

        spawn_raw = entry.get("spawn")
        if not isinstance(spawn_raw, dict):
            raise ValueError(f"robot '{name}' missing spawn mapping {{x, y, z, yaw}}")
        sx = float(spawn_raw.get("x", 0.0))
        sy = float(spawn_raw.get("y", 0.0))
        sz = float(spawn_raw.get("z", 0.02))
        syaw = float(spawn_raw.get("yaw", 0.0))
        if not all(math.isfinite(v) for v in (sx, sy, sz, syaw)):
            raise ValueError(f"robot '{name}' has non-finite spawn pose")
        for ox, oy, oname in spawns:
            dist = math.hypot(sx - ox, sy - oy)
            if dist < min_sep_m:
                raise ValueError(
                    f"robot '{name}' spawn ({sx:.2f},{sy:.2f}) is only {dist:.2f} m from '{oname}' "
                    f"(min_spawn_separation_m={min_sep_m:.2f})"
                )
        spawns.append((sx, sy, name))

        port_base_val = entry.get("port_base", DEFAULT_BASE_PORT + idx * port_stride)
        if isinstance(port_base_val, bool) or not isinstance(port_base_val, int):
            raise ValueError(f"robot '{name}' port_base must be an integer")
        lo = port_base_val + BLOCK_LOW_OFFSET
        hi = port_base_val + BLOCK_HIGH_OFFSET
        if lo < MIN_ALLOWED_PORT or hi > MAX_ALLOWED_PORT:
            raise ValueError(
                f"robot '{name}' port block [{lo}..{hi}] outside allowed range [{MIN_ALLOWED_PORT}..{MAX_ALLOWED_PORT}]"
            )
        for rlo, rhi, rname in reserved_intervals:
            if not (hi < rlo or lo > rhi):
                raise ValueError(
                    f"robot '{name}' port block [{lo}..{hi}] overlaps robot '{rname}' [{rlo}..{rhi}]"
                )
        reserved_intervals.append((lo, hi, name))

        def_l1 = str(defaults.get("enable_lidar_1", "false")).strip().lower() == "true"
        def_arm = str(defaults.get("enable_arm", "false")).strip().lower() == "true"
        en_l1 = _parse_bool_auto(entry.get("enable_lidar_1", "auto"), def_l1, f"{name}.enable_lidar_1")
        en_arm = _parse_bool_auto(entry.get("enable_arm", "auto"), def_arm, f"{name}.enable_arm")
        en_depth = _parse_bool_auto(entry.get("enable_depth", False), False, f"{name}.enable_depth")
        fusion_mode = str(entry.get("fusion_mode", "lidar")).strip().lower()
        if fusion_mode not in ("lidar", "vision_lidar", "vision_only"):
            raise ValueError(
                f"robot '{name}' invalid fusion_mode '{fusion_mode}' (allowed: lidar|vision_lidar|vision_only)"
            )
        en_blob_tracker = _parse_bool_auto(
            entry.get("enable_blob_tracker", False), False, f"{name}.enable_blob_tracker"
        ) or (fusion_mode != "lidar")
        en_cameras = _parse_bool_auto(
            entry.get("enable_cameras", False), False, f"{name}.enable_cameras"
        ) or en_blob_tracker
        disable_cam0 = _parse_bool_auto(
            entry.get("disable_camera_0", False), False, f"{name}.disable_camera_0"
        )
        cam_entries = [
            (k, v)
            for k, v in sensors_spec.items()
            if isinstance(v, dict) and (str(k).startswith("camera_") or ("device_id" in v and "sensor_id" in v))
        ]
        if en_cameras and not cam_entries:
            raise ValueError(f"robot '{name}' enables cameras, but model '{model}' defines no camera sensors")
        def_cam_w, def_cam_h = 640, 360
        for _, cspec in sorted(cam_entries, key=lambda kv: int(kv[1].get("sensor_id", 0))):
            cres = cspec.get("calib_resolution")
            if isinstance(cres, (list, tuple)) and len(cres) == 2:
                def_cam_w, def_cam_h = int(cres[0]), int(cres[1])
                break
        cam_w = entry.get("camera_width", def_cam_w)
        cam_h = entry.get("camera_height", def_cam_h)
        cam_fps = entry.get("camera_fps", 30)
        for cname, cval in (("camera_width", cam_w), ("camera_height", cam_h), ("camera_fps", cam_fps)):
            if isinstance(cval, bool) or not isinstance(cval, int) or cval <= 0:
                raise ValueError(f"robot '{name}' {cname} must be a positive integer, got {cval!r}")
        exp_gt = _parse_bool_auto(entry.get("expose_ground_truth", False), False, f"{name}.expose_ground_truth")
        if (d2d_mode == "impaired" and d2d_cfg["max_range_m"] > 0.0) or (d2d_enabled and d2d_mode == "impaired"):
            exp_gt = True

        explicit_seed = entry.get("noise_seed", None)
        robot_seed = derive_robot_seed(fleet_seed, name, explicit_seed)
        if robot_seed in seen_seeds:
            raise ValueError(f"robot '{name}' noise_seed={robot_seed} collides with another robot")
        seen_seeds.add(robot_seed)
        sensor_seeds = derive_sensor_seeds(robot_seed)

        # Phase stagger applies in fleet mode only, and robot 0 keeps offset 0.
        slices_per_rev = int(entry.get("slices_per_rev", 20))
        if slices_per_rev < 1 or slices_per_rev > 200:
            raise ValueError(f"robot '{name}' slices_per_rev out of range 1..200")
        slice_period_ns = int(round(1e9 / max(lidar0_rate_hz, 1.0) / slices_per_rev))
        phase_offset_ns = 0 if idx == 0 else int((idx * slice_period_ns) // n_robots)

        ports = {
            "sim_clock": port_base_val - 1,
            "wheel_state": port_base_val + 0,
            "wheel_cmd": port_base_val + 1,
            "lidar_0": port_base_val + 10,
            "lidar_1": port_base_val + 11,
            "imu": port_base_val + 20,
            "depth_0": port_base_val + 25,
            "depth_1": port_base_val + 26,
            "arm_state": port_base_val + 32,
            "arm_cmd": port_base_val + 33,
            "camera_0": port_base_val + 36,
            "camera_1": port_base_val + 37,
            "camera_control": port_base_val + 40,
            "clock_sync": port_base_val + 44,
            "ground_truth": port_base_val + 45,
        }
        active_ports = [
            ports["wheel_state"],
            ports["wheel_cmd"],
            ports["lidar_0"],
            ports["imu"],
        ]
        if en_l1:
            active_ports.append(ports["lidar_1"])
        if sim_clock_enabled:
            active_ports.extend([ports["sim_clock"], ports["clock_sync"]])
        if en_depth:
            active_ports.extend([ports["depth_0"], ports["depth_1"]])
        if en_arm:
            active_ports.extend([ports["arm_state"], ports["arm_cmd"]])
        if en_cameras:
            active_ports.extend([ports["camera_0"], ports["camera_1"], ports["camera_control"]])
        if exp_gt:
            active_ports.append(ports["ground_truth"])

        web_port = int(entry.get("web_port", 9090 + idx))
        d2d_pub_port = int(entry.get("d2d_pub_port", 5556 + idx * 10))
        d2d_sub_port = int(entry.get("d2d_sub_port", 5557 + idx * 10))
        raw_link_port = entry.get("d2d_link_port", _default_d2d_link_port(idx))
        if isinstance(raw_link_port, bool) or not isinstance(raw_link_port, int):
            raise ValueError(f"robot '{name}' d2d_link_port must be an integer, got {raw_link_port!r}")
        d2d_link_port = int(raw_link_port)
        for label, aport in (
            ("web_port", web_port),
            ("d2d_pub_port", d2d_pub_port),
            ("d2d_sub_port", d2d_sub_port),
            ("d2d_link_port", d2d_link_port),
        ):
            if aport < MIN_ALLOWED_PORT or aport > MAX_ALLOWED_PORT:
                raise ValueError(f"robot '{name}' {label}={aport} outside [{MIN_ALLOWED_PORT}..{MAX_ALLOWED_PORT}]")
            if aport in used_aux_ports:
                raise ValueError(f"robot '{name}' {label}={aport} collides with {used_aux_ports[aport]}")
            for rlo, rhi, rname in reserved_intervals:
                if rlo <= aport <= rhi:
                    raise ValueError(f"robot '{name}' {label}={aport} collides with GZS1 block of '{rname}'")
            used_aux_ports[aport] = f"{name}.{label}"

        resolved_robots.append(
            {
                "index": idx,
                "name": name,
                "cart_peers_name": cart_peers_name,
                "role": role,
                "model": model,
                "profile": profile,
                "host": host,
                "spawn": {"x": sx, "y": sy, "z": sz, "yaw": syaw},
                "port_base": port_base_val,
                "ports": ports,
                "active_ports": sorted(set(active_ports)),
                "noise_seed": robot_seed,
                "sensor_seeds": sensor_seeds,
                "slices_per_rev": slices_per_rev,
                "lidar_phase_offset_ns": phase_offset_ns,
                "enable_lidar_1": en_l1,
                "enable_arm": en_arm,
                "enable_depth": en_depth,
                "enable_cameras": en_cameras,
                "disable_camera_0": disable_cam0,
                "camera_width": int(cam_w),
                "camera_height": int(cam_h),
                "camera_fps": int(cam_fps),
                "enable_blob_tracker": en_blob_tracker,
                "fusion_mode": fusion_mode,
                "expose_ground_truth": exp_gt,
                "web_port": web_port,
                "d2d_pub_port": d2d_pub_port,
                "d2d_sub_port": d2d_sub_port,
                "d2d_link_port": d2d_link_port,
            }
        )

    if d2d_enabled and len(resolved_robots) >= 2:
        def _reserve_d2d_port(port: int, label: str) -> int:
            if port < MIN_ALLOWED_PORT or port > MAX_ALLOWED_PORT:
                raise ValueError(f"d2d {label}={port} outside [{MIN_ALLOWED_PORT}..{MAX_ALLOWED_PORT}]")
            if port in used_aux_ports:
                raise ValueError(f"d2d {label}={port} collides with {used_aux_ports[port]}")
            for rlo, rhi, rname in reserved_intervals:
                if rlo <= port <= rhi:
                    raise ValueError(f"d2d {label}={port} collides with GZS1 block of '{rname}'")
            used_aux_ports[port] = f"d2d.{label}"
            return port

        ctl_port = _reserve_d2d_port(d2d_port_base, "control_port")
        daemon_bind_ports = [ctl_port]
        mesh_robots: dict[str, dict] = {}
        for idx, r in enumerate(resolved_robots):
            rname = r["name"]
            rx_p = _reserve_d2d_port(d2d_port_base + 1 + 2 * idx, f"{rname}.udp_rx_port")
            bcast_p = _reserve_d2d_port(d2d_port_base + 2 + 2 * idx, f"{rname}.udp_bcast_tx_port")
            daemon_bind_ports.append(bcast_p)
            mesh_robots[rname] = {
                "udp_rx_port": rx_p,
                "udp_bcast_tx_port": bcast_p,
                "peers": {},
            }
        pair_count = n_robots * (n_robots - 1)
        udp_pair_cursor = d2d_port_base + 100
        tcp_pair_cursor = d2d_port_base + 100 + pair_count
        for r_src in resolved_robots:
            src_name = r_src["name"]
            for r_dst in resolved_robots:
                dst_name = r_dst["name"]
                if src_name == dst_name:
                    continue
                u_port = _reserve_d2d_port(udp_pair_cursor, f"{src_name}->{dst_name}.udp_tx_port")
                t_port = _reserve_d2d_port(tcp_pair_cursor, f"{src_name}->{dst_name}.tcp_proxy_port")
                udp_pair_cursor += 1
                tcp_pair_cursor += 1
                daemon_bind_ports.extend([u_port, t_port])
                mesh_robots[src_name]["peers"][dst_name] = {
                    "udp_tx_port": u_port,
                    "tcp_proxy_port": t_port,
                }
        d2d_cfg["mesh"] = {
            "control_port": ctl_port,
            "daemon_bind_ports": sorted(set(daemon_bind_ports)),
            "robots": mesh_robots,
        }

    all_active_ports = sorted({p for r in resolved_robots for p in r["active_ports"]})
    return {
        "fleet_schema_version": EXPECTED_FLEET_SCHEMA_VERSION,
        "world_arg": world_arg,
        "world_host_path": world_host,
        "world_container_path": world_cont,
        "fleet_seed": fleet_seed,
        "transport_mode": transport_mode,
        "sim_clock": {
            "enabled": sim_clock_enabled,
            "rate_hz": sim_clock_rate_hz,
            "stale_timeout_ms": sim_clock_stale_ms,
        },
        "network": {
            "bind_host": bind_host,
            "port_stride": port_stride,
        },
        "d2d": d2d_cfg,
        "robots": resolved_robots,
        "all_active_ports": all_active_ports,
    }


def load_fleet_file(
    path: str,
    sim_dir: str = SIM_DIR,
    *,
    allow_single: bool = False,
    bind_host_override: str | None = None,
) -> dict:
    if not os.path.isfile(path):
        raise ValueError(f"fleet config '{path}' not found")
    with open(path, encoding="utf-8") as fh:
        raw = yaml.safe_load(fh)
    return validate_and_resolve_fleet(
        raw,
        sim_dir=sim_dir,
        allow_single=allow_single,
        bind_host_override=bind_host_override,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fleet_yaml", help="Path to fleet.yaml file.")
    parser.add_argument("--sim-dir", default=SIM_DIR, help="Path to robot-gz-sim root.")
    parser.add_argument("--bind-host", default=None, help="Optional override for network.bind_host.")
    parser.add_argument("--allow-single", action="store_true", help="Allow N=1 fleet for unit testing.")
    parser.add_argument("--json", action="store_true", help="Emit canonical resolved fleet JSON to stdout.")
    parser.add_argument("--print-ports", action="store_true", help="Print comma-separated active GZS1 ports.")
    args = parser.parse_args(argv)

    try:
        resolved = load_fleet_file(
            args.fleet_yaml,
            sim_dir=args.sim_dir,
            allow_single=args.allow_single,
            bind_host_override=args.bind_host,
        )
    except ValueError as exc:
        print(f"[check_fleet_config] REFUSED: {exc}", file=sys.stderr, flush=True)
        return 2

    if args.print_ports:
        print(",".join(str(p) for p in resolved["all_active_ports"]))
    elif args.json:
        print(json.dumps(resolved, indent=2))
    else:
        print(
            f"[check_fleet_config] VALID: robots={len(resolved['robots'])} "
            f"bind_host={resolved['network']['bind_host']} "
            f"ports={len(resolved['all_active_ports'])} "
            f"world={resolved['world_container_path']}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
