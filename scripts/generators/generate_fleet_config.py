#!/usr/bin/env python3
"""Client-agnostic generator for multi-robot Gazebo Jetty fleet YAML files (schema v1).

Generates deterministic, collision-free N-robot fleet configurations for homogeneous
(--model <stem> --count N) or heterogeneous (--models <m1,m2,...>) robot fleets in
any built-in or host world SDF, and validates the result through check_fleet_config.py
before writing output.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import sys

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
SIM_DIR = SCRIPT_DIR.parent.parent
CHECKS_DIR = SIM_DIR / "scripts" / "checks"
RUNTIME_DIR = SIM_DIR / "scripts" / "runtime"
for _p in (str(CHECKS_DIR), str(RUNTIME_DIR)):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

from check_fleet_config import (  # noqa: E402
    ALLOWED_TRANSPORT_MODES,
    BLOCK_HIGH_OFFSET,
    BLOCK_LOW_OFFSET,
    DEFAULT_BASE_PORT,
    DEFAULT_MIN_SPAWN_SEP_M,
    DEFAULT_PORT_STRIDE,
    EXPECTED_FLEET_SCHEMA_VERSION,
    MAX_ALLOWED_PORT,
    MAX_FLEET_ROBOTS,
    MIN_ALLOWED_PORT,
    MIN_PORT_STRIDE,
    RESERVED_ROBOT_NAMES,
    ROBOT_NAME_RE,
    resolve_world_path,
    validate_and_resolve_fleet,
)

DEFAULT_SPACING_M = 1.8
DEFAULT_SPAWN_Z_M = 0.02
DEFAULT_FLEET_SEED = 20261215
DEFAULT_WEB_PORT_BASE = 9091
ALLOWED_LAYOUTS = ("auto", "row", "grid")
ALLOWED_FUSION_MODES = ("lidar", "vision_lidar", "vision_only")


def resolve_world_spec(sim_dir: str, world_arg: str) -> tuple[str, str, str]:
    """Resolve a world stem, relative path, or host file path.

    Accepts bare stems without '.sdf' (e.g. 'calibration_room' -> 'basic/calibration_room.sdf').
    Returns (canonical_world_field, host_path_or_empty, container_path).
    """
    raw = str(world_arg or "").strip()
    if not raw:
        raise ValueError("world must be a non-empty name or path")

    candidates = [raw]
    if not raw.endswith(".sdf"):
        candidates.append(f"{raw}.sdf")
    if raw.startswith("worlds/"):
        stripped = raw[len("worlds/"):]
        candidates.append(stripped)
        if not stripped.endswith(".sdf"):
            candidates.append(f"{stripped}.sdf")

    last_err: Exception | None = None
    for cand in candidates:
        try:
            host_path, cont_path = resolve_world_path(sim_dir, cand)
        except ValueError as exc:
            last_err = exc
            continue
        worlds_root = Path(sim_dir).resolve() / "worlds"
        if host_path:
            abs_host = Path(host_path).resolve()
            try:
                canonical = abs_host.relative_to(worlds_root).as_posix()
            except ValueError:
                canonical = str(abs_host)
        elif cont_path.startswith("/opt/gazebo_sim/worlds/"):
            canonical = cont_path[len("/opt/gazebo_sim/worlds/"):]
        else:
            canonical = cand
        return canonical, host_path, cont_path

    raise ValueError(str(last_err) if last_err else f"world SDF '{raw}' not found")


def _parse_csv(raw: str, label: str) -> list[str]:
    parts = [item.strip() for item in str(raw or "").split(",") if item.strip()]
    if not parts:
        raise ValueError(f"{label} must contain at least one entry")
    return parts


def _parse_origin(raw: str) -> tuple[float, float, float]:
    parts = [p.strip() for p in str(raw).split(",")]
    if len(parts) != 3:
        raise ValueError(f"--origin must be 'x,y,yaw' (got {raw!r})")
    try:
        vals = tuple(float(p) for p in parts)
    except ValueError as exc:
        raise ValueError(f"--origin contains non-numeric value: {raw!r}") from exc
    if not all(math.isfinite(v) for v in vals):
        raise ValueError(f"--origin must contain finite numbers (got {raw!r})")
    return vals  # type: ignore[return-value]


def _parse_poses(raw: str, expected_count: int, default_z: float) -> list[dict[str, float]]:
    entries = [seg.strip() for seg in str(raw).split(";") if seg.strip()]
    if len(entries) != expected_count:
        raise ValueError(f"--poses provided {len(entries)} pose(s), expected {expected_count}")
    poses: list[dict[str, float]] = []
    for idx, seg in enumerate(entries):
        parts = [p.strip() for p in seg.split(",")]
        if len(parts) not in (3, 4):
            raise ValueError(f"--poses[{idx}] must be 'x,y,yaw' or 'x,y,z,yaw' (got {seg!r})")
        try:
            vals = [float(p) for p in parts]
        except ValueError as exc:
            raise ValueError(f"--poses[{idx}] contains non-numeric value: {seg!r}") from exc
        if not all(math.isfinite(v) for v in vals):
            raise ValueError(f"--poses[{idx}] contains non-finite value: {seg!r}")
        if len(vals) == 3:
            x, y, yaw = vals
            z = default_z
        else:
            x, y, z, yaw = vals
        poses.append({"x": round(x, 6), "y": round(y, 6), "z": round(z, 6), "yaw": round(yaw, 6)})
    return poses


def compute_auto_poses(
    count: int,
    *,
    spacing_m: float = DEFAULT_SPACING_M,
    spawn_z_m: float = DEFAULT_SPAWN_Z_M,
    origin: tuple[float, float, float] | None = None,
    layout: str = "auto",
) -> list[dict[str, float]]:
    """Compute collision-free row/grid spawn poses for N robots.

    When origin is None, robots are centered around (0, 0, 0) in open floor.
    When origin=(ox, oy, oyaw) is given, robot 0 starts at (ox, oy, oyaw) and
    subsequent robots extend cleanly in the origin frame by spacing_m.
    """
    if count < 1:
        raise ValueError(f"count must be >= 1 (got {count})")
    if not math.isfinite(spacing_m) or spacing_m <= 0.0:
        raise ValueError(f"spacing must be a positive finite number (got {spacing_m!r})")
    if not math.isfinite(spawn_z_m):
        raise ValueError(f"spawn_z must be finite (got {spawn_z_m!r})")
    if layout not in ALLOWED_LAYOUTS:
        raise ValueError(f"layout must be one of {ALLOWED_LAYOUTS} (got {layout!r})")

    eff_layout = ("row" if count <= 3 else "grid") if layout == "auto" else layout
    if eff_layout == "row":
        cols = count
        rows = 1
    else:
        cols = math.ceil(math.sqrt(count))
        rows = math.ceil(count / cols)

    ox, oy, oyaw = origin if origin is not None else (0.0, 0.0, 0.0)
    cos_y = math.cos(oyaw)
    sin_y = math.sin(oyaw)

    poses: list[dict[str, float]] = []
    for idx in range(count):
        r = idx // cols
        c = idx % cols
        if origin is None:
            local_x = -((r - (rows - 1) / 2.0) * spacing_m)
            local_y = (c - (cols - 1) / 2.0) * spacing_m
        else:
            local_x = -(r * spacing_m)
            local_y = c * spacing_m
        wx = ox + local_x * cos_y - local_y * sin_y
        wy = oy + local_x * sin_y + local_y * cos_y
        poses.append(
            {
                "x": round(wx, 4),
                "y": round(wy, 4),
                "z": round(spawn_z_m, 4),
                "yaw": round(oyaw, 6),
            }
        )
    return poses


def generate_default_names(models: list[str]) -> list[str]:
    """Generate deterministic valid unique robot names matching ROBOT_NAME_RE."""
    counts: dict[str, int] = {}
    names: list[str] = []
    for idx, model in enumerate(models):
        stem = str(model).strip().lower()
        if not ROBOT_NAME_RE.match(stem) or stem in RESERVED_ROBOT_NAMES:
            stem = "robot"
        occ = counts.get(stem, 0) + 1
        counts[stem] = occ
        candidate = stem if occ == 1 else f"{stem}{occ}"
        if not ROBOT_NAME_RE.match(candidate) or candidate in RESERVED_ROBOT_NAMES or candidate in names:
            candidate = f"robot_{idx + 1}"
        names.append(candidate)
    return names


def build_fleet_config(
    *,
    sim_dir: str,
    world: str,
    models: list[str],
    names: list[str] | None = None,
    profiles: list[str] | None = None,
    poses: list[dict[str, float]] | None = None,
    origin: tuple[float, float, float] | None = None,
    spacing_m: float = DEFAULT_SPACING_M,
    layout: str = "auto",
    spawn_z_m: float = DEFAULT_SPAWN_Z_M,
    min_separation_m: float = DEFAULT_MIN_SPAWN_SEP_M,
    port_base: int = DEFAULT_BASE_PORT,
    port_stride: int = DEFAULT_PORT_STRIDE,
    web_port_base: int = DEFAULT_WEB_PORT_BASE,
    bind_host: str = "127.0.0.1",
    transport_mode: str = "gzs1",
    enable_cameras: bool = False,
    camera_width: int | None = None,
    camera_height: int | None = None,
    camera_fps: int | None = None,
    enable_depth: bool = False,
    enable_arm: bool = False,
    enable_blob_tracker: bool = False,
    fusion_mode: str = "lidar",
    expose_ground_truth: bool = True,
    seed: int = DEFAULT_FLEET_SEED,
) -> tuple[dict, dict]:
    """Build and validate a schema-v1 fleet config dict.

    Returns (raw_fleet_yaml_dict, resolved_fleet_dict).
    """
    if not models:
        raise ValueError("at least one robot model is required")
    n_robots = len(models)
    if n_robots > MAX_FLEET_ROBOTS:
        raise ValueError(f"fleet exceeds max {MAX_FLEET_ROBOTS} robots (got {n_robots})")

    if not math.isfinite(min_separation_m) or min_separation_m < 0.0:
        raise ValueError(f"min_separation_m must be finite and >= 0 (got {min_separation_m!r})")

    if isinstance(port_base, bool) or not isinstance(port_base, int):
        raise ValueError(f"port_base must be an integer (got {port_base!r})")
    if isinstance(port_stride, bool) or not isinstance(port_stride, int) or port_stride < MIN_PORT_STRIDE:
        raise ValueError(f"port_stride must be an integer >= {MIN_PORT_STRIDE} (got {port_stride!r})")
    if isinstance(web_port_base, bool) or not isinstance(web_port_base, int):
        raise ValueError(f"web_port_base must be an integer (got {web_port_base!r})")

    if port_base + BLOCK_LOW_OFFSET < MIN_ALLOWED_PORT:
        raise ValueError(
            f"port_base={port_base} puts sim_clock port {port_base + BLOCK_LOW_OFFSET} below {MIN_ALLOWED_PORT}"
        )
    max_port = port_base + (n_robots - 1) * port_stride + BLOCK_HIGH_OFFSET
    if max_port > 65535 or max_port > MAX_ALLOWED_PORT:
        raise ValueError(
            f"port range [{port_base + BLOCK_LOW_OFFSET}..{max_port}] exceeds allowed bound "
            f"[{MIN_ALLOWED_PORT}..{MAX_ALLOWED_PORT}] (and <= 65535)"
        )
    max_web = web_port_base + n_robots - 1
    if web_port_base < MIN_ALLOWED_PORT or max_web > 65535 or max_web > MAX_ALLOWED_PORT:
        raise ValueError(
            f"web port range [{web_port_base}..{max_web}] exceeds allowed bound "
            f"[{MIN_ALLOWED_PORT}..{MAX_ALLOWED_PORT}]"
        )

    tmode = str(transport_mode).strip().lower()
    if tmode not in ALLOWED_TRANSPORT_MODES:
        raise ValueError(f"invalid transport_mode '{tmode}' (allowed: gzs1|ros2|both)")
    fmode = str(fusion_mode).strip().lower()
    if fmode not in ALLOWED_FUSION_MODES:
        raise ValueError(f"invalid fusion_mode '{fmode}' (allowed: lidar|vision_lidar|vision_only)")

    canonical_world, _, _ = resolve_world_spec(sim_dir, world)

    if names is not None:
        if len(names) != n_robots:
            raise ValueError(f"--names provided {len(names)} name(s), expected {n_robots}")
        robot_names = [str(n).strip() for n in names]
    else:
        robot_names = generate_default_names(models)

    if profiles is not None:
        if len(profiles) != n_robots:
            raise ValueError(f"--profiles provided {len(profiles)} profile(s), expected {n_robots}")
        robot_profiles = [str(p).strip() for p in profiles]
    else:
        robot_profiles = [str(m).strip() for m in models]

    if poses is not None:
        if len(poses) != n_robots:
            raise ValueError(f"--poses provided {len(poses)} pose(s), expected {n_robots}")
        robot_poses = poses
    else:
        if n_robots >= 2 and spacing_m < min_separation_m:
            raise ValueError(
                f"spacing {spacing_m:.2f} m is smaller than min_spawn_separation_m={min_separation_m:.2f} m"
            )
        robot_poses = compute_auto_poses(
            n_robots,
            spacing_m=spacing_m,
            spawn_z_m=spawn_z_m,
            origin=origin,
            layout=layout,
        )

    robots_entries: list[dict] = []
    for idx in range(n_robots):
        entry: dict = {
            "name": robot_names[idx],
            "role": "lead" if idx == 0 else "peer",
            "model": str(models[idx]).strip(),
            "profile": robot_profiles[idx],
            "host": "local",
            "port_base": int(port_base + idx * port_stride),
            "web_port": int(web_port_base + idx),
            "spawn": dict(robot_poses[idx]),
            "expose_ground_truth": bool(expose_ground_truth),
        }
        if enable_cameras:
            entry["enable_cameras"] = True
        if camera_width is not None:
            entry["camera_width"] = int(camera_width)
        if camera_height is not None:
            entry["camera_height"] = int(camera_height)
        if camera_fps is not None:
            entry["camera_fps"] = int(camera_fps)
        if enable_depth:
            entry["enable_depth"] = True
        if enable_arm:
            entry["enable_arm"] = True
        if enable_blob_tracker:
            entry["enable_blob_tracker"] = True
        if fmode != "lidar":
            entry["fusion_mode"] = fmode
        robots_entries.append(entry)

    raw_fleet: dict = {
        "fleet_schema_version": EXPECTED_FLEET_SCHEMA_VERSION,
        "world": canonical_world,
        "fleet_seed": int(seed),
        "transport_mode": tmode,
        "min_spawn_separation_m": float(min_separation_m),
        "sim_clock": {
            "enabled": True,
            "rate_hz": 100.0,
            "stale_timeout_ms": 100,
        },
        "network": {
            "bind_host": str(bind_host).strip(),
            "port_stride": int(port_stride),
        },
        "d2d": {
            "mode": "passthrough",
        },
        "robots": robots_entries,
    }

    resolved = validate_and_resolve_fleet(
        raw_fleet,
        sim_dir=sim_dir,
        allow_single=(n_robots == 1),
    )
    return raw_fleet, resolved


def _render_yaml(raw_fleet: dict) -> str:
    header = "# Generated by scripts/generators/generate_fleet_config.py (schema v1).\n"
    return header + yaml.safe_dump(raw_fleet, sort_keys=False)


def _normalize_negative_value_args(argv: list[str]) -> list[str]:
    """Bind negative coordinate strings after --poses / --origin with '=' for Python 3.12+ argparse."""
    out: list[str] = []
    i = 0
    while i < len(argv):
        tok = argv[i]
        if tok in ("--poses", "--origin") and i + 1 < len(argv):
            nxt = argv[i + 1]
            if len(nxt) >= 2 and nxt[0] == "-" and (nxt[1].isdigit() or nxt[1] == "."):
                out.append(f"{tok}={nxt}")
                i += 2
                continue
        out.append(tok)
        i += 1
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--world", required=True, help="World name, category/name.sdf, or host SDF path.")
    grp = parser.add_mutually_exclusive_group(required=True)
    grp.add_argument("--model", help="Single built-in simulator model stem (use with --count N).")
    grp.add_argument("--models", help="Comma-separated list of simulator model stems for heterogeneous fleets.")
    parser.add_argument("--count", type=int, default=None, help="Number of robots when using --model (N >= 1).")
    parser.add_argument("--names", default=None, help="Optional comma-separated robot names (length N).")
    parser.add_argument("--profiles", default=None, help="Optional comma-separated profile names (length N).")
    parser.add_argument("--poses", default=None, help="Optional semicolon-separated poses 'x,y,yaw;...' (length N).")
    parser.add_argument("--origin", default=None, help="Optional start pose 'x,y,yaw' (omit for centered placement).")
    parser.add_argument("--spacing", type=float, default=DEFAULT_SPACING_M, help="Auto-placement spacing in metres (default: 1.8).")
    parser.add_argument("--layout", choices=ALLOWED_LAYOUTS, default="auto", help="Auto-placement layout: auto|row|grid.")
    parser.add_argument("--spawn-z", type=float, default=DEFAULT_SPAWN_Z_M, help="Default spawn Z height in metres (default: 0.02).")
    parser.add_argument(
        "--min-separation",
        type=float,
        default=DEFAULT_MIN_SPAWN_SEP_M,
        help=f"Minimum pairwise XY spawn separation in metres (default: {DEFAULT_MIN_SPAWN_SEP_M}).",
    )
    parser.add_argument("--port-base", type=int, default=DEFAULT_BASE_PORT, help=f"First robot GZS1 port base (default: {DEFAULT_BASE_PORT}).")
    parser.add_argument("--port-stride", type=int, default=DEFAULT_PORT_STRIDE, help=f"Per-robot GZS1 port stride (default: {DEFAULT_PORT_STRIDE}).")
    parser.add_argument("--web-port-base", type=int, default=DEFAULT_WEB_PORT_BASE, help=f"First robot web port (default: {DEFAULT_WEB_PORT_BASE}).")
    parser.add_argument("--bind-host", default="127.0.0.1", help="Host relay bind IP (default: 127.0.0.1).")
    parser.add_argument("--transport-mode", choices=sorted(ALLOWED_TRANSPORT_MODES), default="gzs1", help="Fleet transport mode (default: gzs1).")
    parser.add_argument("--enable-cameras", action="store_true", help="Enable cameras on all robots in the fleet.")
    parser.add_argument("--camera-width", type=int, default=None, help="Override camera width in pixels.")
    parser.add_argument("--camera-height", type=int, default=None, help="Override camera height in pixels.")
    parser.add_argument("--camera-fps", type=int, default=None, help="Override camera frame rate in Hz.")
    parser.add_argument("--enable-depth", action="store_true", help="Enable depth sensors on all robots in the fleet.")
    parser.add_argument("--enable-arm", action="store_true", help="Enable manipulator arms on all robots in the fleet.")
    parser.add_argument("--enable-blob-tracker", action="store_true", help="Enable blob tracker (implies cameras).")
    parser.add_argument("--fusion-mode", choices=ALLOWED_FUSION_MODES, default="lidar", help="Localization fusion mode (default: lidar).")
    parser.add_argument("--no-ground-truth", action="store_true", help="Disable per-robot ground truth port exposure.")
    parser.add_argument("--seed", type=int, default=DEFAULT_FLEET_SEED, help=f"Master fleet seed 1..4294967295 (default: {DEFAULT_FLEET_SEED}).")
    parser.add_argument("--sim-dir", default=str(SIM_DIR), help="Path to simulator repository root.")
    parser.add_argument("--out", default="-", help="Output fleet YAML path ('-' for stdout).")
    parser.add_argument("--json", action="store_true", help="Print canonical resolved fleet JSON to stdout.")
    raw_argv = sys.argv[1:] if argv is None else list(argv)
    args = parser.parse_args(_normalize_negative_value_args(raw_argv))

    try:
        if args.model is not None:
            count = 1 if args.count is None else args.count
            if count < 1:
                raise ValueError(f"--count must be >= 1 (got {count})")
            models = [args.model.strip()] * count
        else:
            if args.count is not None:
                raise ValueError("--count cannot be combined with --models")
            models = _parse_csv(args.models, "--models")

        names = _parse_csv(args.names, "--names") if args.names is not None else None
        profiles = _parse_csv(args.profiles, "--profiles") if args.profiles is not None else None
        origin = _parse_origin(args.origin) if args.origin is not None else None
        poses = _parse_poses(args.poses, len(models), args.spawn_z) if args.poses is not None else None

        raw_fleet, resolved = build_fleet_config(
            sim_dir=args.sim_dir,
            world=args.world,
            models=models,
            names=names,
            profiles=profiles,
            poses=poses,
            origin=origin,
            spacing_m=args.spacing,
            layout=args.layout,
            spawn_z_m=args.spawn_z,
            min_separation_m=args.min_separation,
            port_base=args.port_base,
            port_stride=args.port_stride,
            web_port_base=args.web_port_base,
            bind_host=args.bind_host,
            transport_mode=args.transport_mode,
            enable_cameras=args.enable_cameras,
            camera_width=args.camera_width,
            camera_height=args.camera_height,
            camera_fps=args.camera_fps,
            enable_depth=args.enable_depth,
            enable_arm=args.enable_arm,
            enable_blob_tracker=args.enable_blob_tracker,
            fusion_mode=args.fusion_mode,
            expose_ground_truth=not args.no_ground_truth,
            seed=args.seed,
        )
    except ValueError as exc:
        print(f"[generate_fleet_config] REFUSED: {exc}", file=sys.stderr, flush=True)
        return 2

    yaml_text = _render_yaml(raw_fleet)
    if args.out and args.out != "-":
        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        tmp_path = out_path.with_name(f".{out_path.name}.tmp.{os.getpid()}")
        tmp_path.write_text(yaml_text, encoding="utf-8")
        os.replace(tmp_path, out_path)
        if args.json:
            print(json.dumps(resolved, indent=2))
    else:
        if args.json:
            print(json.dumps(resolved, indent=2))
        else:
            sys.stdout.write(yaml_text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
