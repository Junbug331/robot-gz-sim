#!/usr/bin/env python3
"""Deterministic, robot-agnostic per-robot resource allocator for multi-robot Gazebo fleets."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
import socket
import sys
from typing import Any

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
SIM_DIR = SCRIPT_DIR.parent if (SCRIPT_DIR.parent / "models").is_dir() else SCRIPT_DIR.parent.parent
for _p in (str(SCRIPT_DIR), str(SIM_DIR / "scripts" / "checks")):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

import check_fleet_config as cfc  # noqa: E402
from fleet_seed import derive_d2d_seed, derive_robot_seed, derive_sensor_seeds  # noqa: E402

MANIFEST_SCHEMA_VERSION = 1
DEFAULT_WEB_PORT_BASE = 8080
DEFAULT_FMS_PORT_BASE = 5611
DEFAULT_VCAN_BASE = 10
DEFAULT_FLEET_SEED = 20261215
DEFAULT_SPACING_M = 1.8
DEFAULT_SPAWN_Z_M = 0.02
ALLOWED_LIDAR_BACKENDS = ("swept", "gpu_lidar")
ALLOWED_GPU_MODES = ("auto", "nvidia", "cpu")

GZS1_PORT_OFFSETS: dict[str, int] = {
    "sim_clock": -1, "wheel_state": 0, "wheel_cmd": 1, "odom": 2, "lidar_0": 10, "lidar_1": 11,
    "gpu_lidar_0_composer": 12, "gpu_lidar_1_composer": 13, "imu": 20, "depth_0": 25, "depth_1": 26,
    "arm_state": 32, "arm_cmd": 33, "gripper_state": 34, "gripper_cmd": 35,
    "camera_0": 36, "camera_1": 37, "camera_control": 40, "clock_sync": 44, "ground_truth": 45,
}
_COUNT_SUFFIX_RE = re.compile(r"^(.+?)\s*[xX]\s*([1-9][0-9]*)$")


@dataclass(frozen=True)
class RobotRequest:
    """Single parsed robot specification prior to resource allocation."""

    model: str
    name: str | None = None
    profile: str | None = None
    world_t_robot: tuple[float, float, float] | None = None
    world_yaw_robot: float | None = None
    client_binary: str | None = None
    host: str = "local"
    enable_lidar_1: bool | str = "auto"
    enable_arm: bool | str = "auto"
    enable_depth: bool = False
    enable_cameras: bool = False
    enable_blob_tracker: bool = False
    fusion_mode: str = "lidar"
    camera_width: int | None = None
    camera_height: int | None = None
    camera_fps: int | None = None
    explicit_port_base: int | None = None
    explicit_web_port: int | None = None
    explicit_fms_port: int | None = None
    explicit_vcan: str | None = None


def parse_robot_spec(raw: str, default_z_m: float = DEFAULT_SPAWN_Z_M) -> list[RobotRequest]:
    """Parse 'lifter_amr x2', 'trolley_cart@3.5,0,0', or 'bot1=lifter_amr@0,0,0:/bin/app'."""
    token = raw.strip()
    if not token:
        raise ValueError("empty robot specification")
    cm = _COUNT_SUFFIX_RE.match(token)
    if cm and not any(ch in token for ch in "@:="):
        return [RobotRequest(model=cm.group(1).strip()) for _ in range(int(cm.group(2)))]

    explicit_name, body = None, token
    if "=" in body and ("@" not in body or body.index("=") < body.index("@")) and (":" not in body or body.index("=") < body.index(":")):
        explicit_name, body = body.split("=", 1)
        explicit_name = explicit_name.strip() or None

    client_binary = None
    colon_idx = body.find(":", body.find("@") + 1 if "@" in body else 0)
    if colon_idx >= 0:
        client_binary, body = body[colon_idx + 1 :].strip() or None, body[:colon_idx].strip()

    world_t_robot, world_yaw_robot = None, None
    if "@" in body:
        model_part, coord_part = body.split("@", 1)
        nums = [p.strip() for p in coord_part.split(",") if p.strip()]
        if len(nums) not in (3, 4):
            raise ValueError(f"invalid coordinates in '{raw}' (expected @x,y,yaw or @x,y,z,yaw)")
        vals = [float(p) for p in nums]
        if not all(math.isfinite(v) for v in vals):
            raise ValueError(f"non-finite coordinates in '{raw}'")
        world_t_robot = (round(vals[0], 6), round(vals[1], 6), round(default_z_m if len(vals) == 3 else vals[2], 6))
        world_yaw_robot = round(vals[-1], 6)
    else:
        model_part = body
    model = model_part.strip()
    if not model:
        raise ValueError(f"missing robot model in '{raw}'")
    return [RobotRequest(model=model, name=explicit_name, world_t_robot=world_t_robot,
                         world_yaw_robot=world_yaw_robot, client_binary=client_binary)]


def parse_fleet_spec_expression(expr: str, default_z_m: float = DEFAULT_SPAWN_Z_M) -> list[RobotRequest]:
    """Parse '+'-separated expressions such as 'lifter_amr@0,0,0 + trolley_cart@3.5,0,0'."""
    parts = [p.strip() for p in expr.split("+") if p.strip()]
    if not parts:
        raise ValueError("fleet spec expression is empty")
    return [req for part in parts for req in parse_robot_spec(part, default_z_m=default_z_m)]


def compute_grid_spawns(
    count: int, spacing_m: float = DEFAULT_SPACING_M, spawn_z_m: float = DEFAULT_SPAWN_Z_M,
    origin_world_t: tuple[float, float] = (0.0, 0.0), origin_world_yaw: float = 0.0, layout: str = "auto",
) -> list[tuple[tuple[float, float, float], float]]:
    """Compute collision-free (world_t_robot, world_yaw_robot) spawn tuples."""
    if count < 1 or not math.isfinite(spacing_m) or spacing_m <= 0.0:
        raise ValueError(f"invalid count={count} or spacing_m={spacing_m}")
    eff = ("row" if count <= 3 else "grid") if layout == "auto" else layout
    if eff not in ("row", "grid"):
        raise ValueError(f"unsupported layout '{layout}'")
    cols = count if eff == "row" else math.ceil(math.sqrt(count))
    rows = 1 if eff == "row" else math.ceil(count / cols)
    ox, oy = origin_world_t
    cy, sy = math.cos(origin_world_yaw), math.sin(origin_world_yaw)
    return [
        ((round(ox + (-((i // cols - (rows - 1) / 2.0) * spacing_m)) * cy - ((i % cols - (cols - 1) / 2.0) * spacing_m) * sy, 4),
          round(oy + (-((i // cols - (rows - 1) / 2.0) * spacing_m)) * sy + ((i % cols - (cols - 1) / 2.0) * spacing_m) * cy, 4),
          round(spawn_z_m, 4)), round(origin_world_yaw, 6))
        for i in range(count)
    ]


def check_ports_available(bind_host: str, ports: list[int]) -> list[int]:
    """Return any TCP ports on bind_host that are currently unavailable to bind."""
    busy: list[int] = []
    fam = socket.AF_INET6 if ":" in bind_host else socket.AF_INET
    for port in sorted(set(ports)):
        sock = socket.socket(fam, socket.SOCK_STREAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((bind_host, int(port)))
        except OSError:
            busy.append(int(port))
        finally:
            sock.close()
    return busy


def _canonical_world(sim_dir: Path, world_arg: str) -> tuple[str, str, str]:
    last_err: Exception | None = None
    for cand in ([world_arg] + ([] if world_arg.endswith(".sdf") else [f"{world_arg}.sdf"])):
        try:
            host_p, cont_p = cfc.resolve_world_path(str(sim_dir), cand)
            if host_p:
                try:
                    canon = Path(host_p).resolve().relative_to(sim_dir.resolve() / "worlds").as_posix()
                except ValueError:
                    canon = host_p
            else:
                canon = cont_p.removeprefix("/opt/gazebo_sim/worlds/") if cont_p.startswith("/opt/gazebo_sim/worlds/") else cand
            return canon, host_p, cont_p
        except ValueError as exc:
            last_err = exc
    raise ValueError(str(last_err) if last_err else f"world '{world_arg}' not found")


def _robot_topics(ns: str) -> dict[str, str]:
    return {
        "lidar_0_raw": f"/{ns}/lidar_0/gpu_raw", "lidar_1_raw": f"/{ns}/lidar_1/gpu_raw",
        "lidar_0_scan": f"/{ns}/lidar_0/scan", "lidar_1_scan": f"/{ns}/lidar_1/scan",
        "imu_raw": f"/{ns}/imu/raw", "imu": f"/{ns}/imu",
        "depth_0_image": f"/{ns}/depth_0/image", "depth_1_image": f"/{ns}/depth_1/image",
        "camera_0_image": f"/{ns}/camera_0/image", "camera_1_image": f"/{ns}/camera_1/image", "reset": f"/{ns}/reset",
    }


def allocate_fleet(
    requests: list[RobotRequest], *, sim_dir: Path | str = SIM_DIR,
    world: str = "basic/calibration_room.sdf", output_dir: Path | str = "/tmp/gazebo_fleet",
    bind_host: str = "127.0.0.1", port_base: int = cfc.DEFAULT_BASE_PORT,
    port_stride: int = cfc.DEFAULT_PORT_STRIDE, web_port_base: int = DEFAULT_WEB_PORT_BASE,
    fms_port_base: int = DEFAULT_FMS_PORT_BASE, vcan_base: int = DEFAULT_VCAN_BASE,
    fleet_seed: int = DEFAULT_FLEET_SEED, spacing_m: float = DEFAULT_SPACING_M,
    layout: str = "auto", spawn_z_m: float = DEFAULT_SPAWN_Z_M,
    min_separation_m: float = cfc.DEFAULT_MIN_SPAWN_SEP_M, naming: str = "indexed",
    gpu_mode: str = "auto", lidar_backend: str = "swept", check_ports: bool = False,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Allocate deterministic collision-free resources for N robots."""
    sim_root, out_root = Path(sim_dir).resolve(), Path(output_dir).resolve()
    if not requests or len(requests) > cfc.MAX_FLEET_ROBOTS:
        raise ValueError(f"robot count must be in 1..{cfc.MAX_FLEET_ROBOTS} (got {len(requests)})")
    if port_stride < cfc.MIN_PORT_STRIDE:
        raise ValueError(f"port_stride must be >= {cfc.MIN_PORT_STRIDE} (got {port_stride})")
    if lidar_backend not in ALLOWED_LIDAR_BACKENDS or gpu_mode not in ALLOWED_GPU_MODES:
        raise ValueError(f"invalid gpu_mode='{gpu_mode}' or lidar_backend='{lidar_backend}'")
    validated_host = cfc.validate_bind_host(bind_host, allow_rfc1918_lan=True)
    canon_world, world_host, world_cont = _canonical_world(sim_root, world)

    auto_spawns = compute_grid_spawns(len(requests), spacing_m=spacing_m, spawn_z_m=spawn_z_m, layout=layout)
    seen_names, seen_vcans, seen_topics = set(), set(), set()
    used_ports, reserved_blocks, placed_xy, model_counts = {}, [], [], {}
    yaml_robots, manifest_robots = [], []
    fms_range = set(range(fms_port_base, fms_port_base + len(requests)))
    node_link_base = 5610 if not ({5610 + i * 10 for i in range(len(requests))} & fms_range) else (fms_port_base + len(requests) + 10)

    for idx, req in enumerate(requests):
        if req.name:
            rname = req.name
        elif naming == "indexed":
            rname = f"robot_{idx}"
        else:
            stem = req.model.strip().lower()
            stem = stem if cfc.ROBOT_NAME_RE.match(stem) and stem not in cfc.RESERVED_ROBOT_NAMES else "robot"
            model_counts[stem] = model_counts.get(stem, 0) + 1
            rname = stem if model_counts[stem] == 1 else f"{stem}{model_counts[stem]}"
        if not cfc.ROBOT_NAME_RE.match(rname) or rname in cfc.RESERVED_ROBOT_NAMES or rname in seen_names:
            raise ValueError(f"invalid, reserved, or duplicate robot namespace '{rname}'")
        seen_names.add(rname)

        wx, wy, wz = req.world_t_robot if req.world_t_robot is not None else auto_spawns[idx][0]
        world_yaw_robot = req.world_yaw_robot if req.world_yaw_robot is not None else auto_spawns[idx][1]
        for ox, oy, oname in placed_xy:
            if math.hypot(wx - ox, wy - oy) < min_separation_m:
                raise ValueError(f"robot '{rname}' spawn ({wx:.2f},{wy:.2f}) too close to '{oname}' (< {min_separation_m:.2f} m)")
        placed_xy.append((wx, wy, rname))

        r_port_base = req.explicit_port_base if req.explicit_port_base is not None else port_base + idx * port_stride
        lo, hi = r_port_base + cfc.BLOCK_LOW_OFFSET, r_port_base + cfc.BLOCK_HIGH_OFFSET
        if lo < cfc.MIN_ALLOWED_PORT or hi > cfc.MAX_ALLOWED_PORT:
            raise ValueError(f"robot '{rname}' GZS1 block [{lo}..{hi}] outside [{cfc.MIN_ALLOWED_PORT}..{cfc.MAX_ALLOWED_PORT}]")
        for rlo, rhi, other in reserved_blocks:
            if not (hi < rlo or lo > rhi):
                raise ValueError(f"robot '{rname}' GZS1 block [{lo}..{hi}] overlaps '{other}' [{rlo}..{rhi}]")
        reserved_blocks.append((lo, hi, rname))
        gzs1_ports = {k: int(r_port_base + off) for k, off in GZS1_PORT_OFFSETS.items()}
        for pname, pval in gzs1_ports.items():
            if pval in used_ports:
                raise ValueError(f"port collision: {rname}.{pname}={pval} vs {used_ports[pval]}")
            used_ports[pval] = f"{rname}.gzs1.{pname}"

        aux = {
            "web_port": req.explicit_web_port if req.explicit_web_port is not None else web_port_base + idx,
            "fms_tcp_port": req.explicit_fms_port if req.explicit_fms_port is not None else fms_port_base + idx,
            "node_link_port": node_link_base + idx * 10, "gripper_remote_port": 7710 + idx * 10,
            "d2d_pub_port": 5556 + idx * 10, "d2d_sub_port": 5557 + idx * 10,
        }
        for label, pval in aux.items():
            if pval < cfc.MIN_ALLOWED_PORT or pval > cfc.MAX_ALLOWED_PORT or pval in used_ports or any(rlo <= pval <= rhi for rlo, rhi, _ in reserved_blocks):
                raise ValueError(f"port collision or out-of-range: {rname}.{label}={pval}")
            used_ports[pval] = f"{rname}.{label}"
        vcan_iface, topics = req.explicit_vcan or f"vcan{vcan_base + idx}", _robot_topics(rname)
        if vcan_iface in seen_vcans or any(t in seen_topics for t in topics.values()):
            raise ValueError(f"duplicate vcan '{vcan_iface}' or sensor topic under '{rname}'")
        seen_vcans.add(vcan_iface)
        seen_topics.update(topics.values())

        r_seed, r_root = derive_robot_seed(fleet_seed, rname), out_root / "robots" / rname
        dirs = {"root": str(r_root), "runtime_dir": str(r_root / "runtime"),
                "config_dir": str(r_root / "config"), "log_dir": str(r_root / "logs")}
        yaml_entry: dict[str, Any] = {
            "name": rname, "role": "lead" if idx == 0 else "peer", "model": req.model,
            "profile": req.profile or req.model, "host": req.host, "port_base": r_port_base,
            "web_port": aux["web_port"], "d2d_pub_port": aux["d2d_pub_port"], "d2d_sub_port": aux["d2d_sub_port"],
            "spawn": {"x": wx, "y": wy, "z": wz, "yaw": world_yaw_robot}, "expose_ground_truth": True,
        }
        yaml_entry.update({k: bool(v) for k, v in (("enable_lidar_1", req.enable_lidar_1), ("enable_arm", req.enable_arm)) if v != "auto"})
        yaml_entry.update({k: True for k, v in (("enable_depth", req.enable_depth), ("enable_cameras", req.enable_cameras), ("enable_blob_tracker", req.enable_blob_tracker)) if v})
        if req.fusion_mode != "lidar":
            yaml_entry["fusion_mode"] = req.fusion_mode
        if req.client_binary:
            yaml_entry["binary"] = req.client_binary
        yaml_entry.update({k: int(v) for k, v in (("camera_width", req.camera_width), ("camera_height", req.camera_height), ("camera_fps", req.camera_fps)) if v is not None})
        yaml_robots.append(yaml_entry)
        manifest_robots.append({
            "index": idx, "name": rname, "namespace": f"/{rname}", "model": req.model,
            "profile": req.profile or req.model, "host": req.host, "client_binary": req.client_binary,
            "spawn": {"x": wx, "y": wy, "z": wz, "yaw": world_yaw_robot}, "port_base": r_port_base,
            "gzs1_ports": gzs1_ports, "topics": topics, "vcan_iface": vcan_iface,
            **aux, "noise_seed": r_seed, "sensor_seeds": derive_sensor_seeds(r_seed), "dirs": dirs,
        })

    fleet_yaml: dict[str, Any] = {
        "fleet_schema_version": cfc.EXPECTED_FLEET_SCHEMA_VERSION, "world": canon_world,
        "fleet_seed": int(fleet_seed), "transport_mode": "gzs1", "min_spawn_separation_m": float(min_separation_m),
        "sim_clock": {"enabled": True, "rate_hz": 100.0, "stale_timeout_ms": 100},
        "network": {"bind_host": validated_host, "port_stride": int(port_stride)},
        "d2d": {"mode": "passthrough"}, "robots": yaml_robots,
    }
    resolved = cfc.validate_and_resolve_fleet(fleet_yaml, sim_dir=str(sim_root), allow_single=(len(requests) == 1))
    for mr, rr in zip(manifest_robots, resolved["robots"]):
        mr["active_gzs1_ports"] = list(rr["active_ports"])
        mr.update({k: bool(rr[k]) for k in ("enable_lidar_1", "enable_arm", "enable_depth", "enable_cameras")})
        mr["lidar_phase_offset_ns"] = int(rr["lidar_phase_offset_ns"])

    check_port_list = sorted(set(resolved["all_active_ports"]) | {
        r[k] for r in manifest_robots for k in ("web_port", "fms_tcp_port", "d2d_pub_port", "d2d_sub_port")
    })
    if check_ports:
        busy = check_ports_available(validated_host, check_port_list)
        if busy:
            raise ValueError(f"port(s) already in use on {validated_host}: {', '.join(str(p) for p in busy)}")
    return {
        "manifest_schema_version": MANIFEST_SCHEMA_VERSION, "world": canon_world,
        "world_host_path": world_host, "world_container_path": world_cont,
        "bind_host": validated_host, "gpu_mode": gpu_mode, "lidar_backend": lidar_backend,
        "fleet_seed": int(fleet_seed), "d2d_seed": derive_d2d_seed(fleet_seed),
        "output_dir": str(out_root), "robot_count": len(manifest_robots),
        "all_allocated_ports": sorted(used_ports.keys()), "all_checked_ports": check_port_list,
        "robots": manifest_robots,
    }, fleet_yaml


def load_requests_from_yaml(path: Path | str) -> tuple[str, list[RobotRequest], dict[str, Any]]:
    """Read robot requests from a schema-v1 fleet.yaml preset."""
    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    if not isinstance(raw, dict) or not isinstance(raw.get("robots"), list):
        raise ValueError(f"invalid fleet YAML '{path}': missing robots list")
    reqs: list[RobotRequest] = []
    for e in raw["robots"]:
        sp = e.get("spawn") or {}
        wt = (float(sp["x"]), float(sp["y"]), float(sp.get("z", DEFAULT_SPAWN_Z_M))) if "x" in sp and "y" in sp else None
        reqs.append(RobotRequest(
            model=str(e["model"]).strip(), name=str(e.get("name", "")).strip() or None,
            profile=str(e.get("profile", "")).strip() or None, world_t_robot=wt,
            world_yaw_robot=float(sp.get("yaw", 0.0)) if wt is not None else None,
            client_binary=str(e.get("binary", "")).strip() or None, host=str(e.get("host", "local")).strip() or "local",
            enable_lidar_1=e.get("enable_lidar_1", "auto"), enable_arm=e.get("enable_arm", "auto"),
            enable_depth=bool(e.get("enable_depth", False)), enable_cameras=bool(e.get("enable_cameras", False)),
            enable_blob_tracker=bool(e.get("enable_blob_tracker", False)), fusion_mode=str(e.get("fusion_mode", "lidar")),
            camera_width=e.get("camera_width"), camera_height=e.get("camera_height"), camera_fps=e.get("camera_fps"),
            explicit_port_base=e.get("port_base"), explicit_web_port=e.get("web_port"),
            explicit_fms_port=e.get("fms_tcp_port"), explicit_vcan=e.get("vcan_iface"),
        ))
    return str(raw.get("world", "basic/calibration_room.sdf")), reqs, raw


def _write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    for flag, kw in (
        ("--sim-dir", {"default": str(SIM_DIR)}), ("--world", {"default": "basic/calibration_room.sdf"}),
        ("--fleet", {"default": None}), ("--spec", {"default": None}), ("--robot", {"action": "append", "default": []}),
        ("--model", {"default": None}), ("--count", {"type": int, "default": 1}),
        ("--naming", {"choices": ("indexed", "model"), "default": "indexed"}), ("--output-dir", {"default": "/tmp/gazebo_fleet"}),
        ("--bind-host", {"default": "127.0.0.1"}), ("--port-base", {"type": int, "default": cfc.DEFAULT_BASE_PORT}),
        ("--port-stride", {"type": int, "default": cfc.DEFAULT_PORT_STRIDE}), ("--web-port-base", {"type": int, "default": DEFAULT_WEB_PORT_BASE}),
        ("--fms-port-base", {"type": int, "default": DEFAULT_FMS_PORT_BASE}), ("--vcan-base", {"type": int, "default": DEFAULT_VCAN_BASE}),
        ("--seed", {"type": int, "default": DEFAULT_FLEET_SEED}), ("--spacing", {"type": float, "default": DEFAULT_SPACING_M}),
        ("--min-separation", {"type": float, "default": cfc.DEFAULT_MIN_SPAWN_SEP_M}), ("--gpu", {"choices": ALLOWED_GPU_MODES, "default": "auto"}),
        ("--lidar-backend", {"choices": ALLOWED_LIDAR_BACKENDS, "default": "swept"}), ("--check-ports", {"action": "store_true"}),
        ("--manifest-out", {"default": "-"}), ("--fleet-yaml-out", {"default": None}),
    ):
        p.add_argument(flag, **kw)
    args = p.parse_args(argv)
    try:
        world, seed, min_sep = args.world, args.seed, args.min_separation
        if args.fleet:
            world, reqs, raw = load_requests_from_yaml(args.fleet)
            seed, min_sep = int(raw.get("fleet_seed", seed)), float(raw.get("min_spawn_separation_m", min_sep))
        elif args.spec:
            reqs = parse_fleet_spec_expression(args.spec)
        elif args.robot:
            reqs = [r for item in args.robot for r in parse_robot_spec(item)]
        elif args.model:
            reqs = [RobotRequest(model=args.model.strip()) for _ in range(args.count)]
        else:
            raise ValueError("provide --fleet, --spec, --robot, or --model")
        manifest, fleet_yaml = allocate_fleet(
            reqs, sim_dir=args.sim_dir, world=world, output_dir=args.output_dir, bind_host=args.bind_host,
            port_base=args.port_base, port_stride=args.port_stride, web_port_base=args.web_port_base,
            fms_port_base=args.fms_port_base, vcan_base=args.vcan_base, fleet_seed=seed, spacing_m=args.spacing,
            min_separation_m=min_sep, naming=args.naming, gpu_mode=args.gpu, lidar_backend=args.lidar_backend, check_ports=args.check_ports,
        )
    except ValueError as exc:
        print(f"[fleet_allocator] REFUSED: {exc}", file=sys.stderr, flush=True)
        return 2
    if args.fleet_yaml_out:
        _write_text(Path(args.fleet_yaml_out), yaml.safe_dump(fleet_yaml, sort_keys=False))
    rendered = json.dumps(manifest, indent=2) + "\n"
    sys.stdout.write(rendered) if args.manifest_out == "-" else _write_text(Path(args.manifest_out), rendered)
    return 0


if __name__ == "__main__":
    sys.exit(main())
