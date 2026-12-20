#!/usr/bin/env python3
"""Multi-robot, multi-binary Gazebo + agent_drive orchestrator (auto, manual, and stop modes)."""

from __future__ import annotations

import argparse, json, os, shlex, shutil, signal, subprocess, sys, tempfile, time, urllib.error, urllib.request
from pathlib import Path
from typing import Any
import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
ADAPTER_DIR, SIM_DIR = SCRIPT_DIR.parent, SCRIPT_DIR.parents[2]
for _p in (str(SCRIPT_DIR), str(SIM_DIR / "scripts" / "runtime")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import fleet_allocator as fa  # noqa: E402
import stage_robot_profile as srp  # noqa: E402

DEFAULT_WEB_IMAGE = "rovifylab/agent_drive_dev:latest"
_GZ_WHEEL_MARKER = b"Gazebo Sim wheels"
_GZ_LIDAR_MARKER = b"[LiDAR-Gazebo]"


def _refuse(msg: str) -> None:
    print(f"[fleet_runner] REFUSED: {msg}", file=sys.stderr, flush=True)
    raise SystemExit(2)


def _find_device_plugins_dir(bin_path: Path) -> Path | None:
    resolved = bin_path.expanduser().resolve()
    for cand in (resolved.parent / "device_plugins", resolved.parent.parent / "device_plugins"):
        if cand.is_dir():
            return cand.resolve()
    return None


def _has_modular_lidar_plugin(bin_path: Path) -> bool:
    for cand_dir in (bin_path.parent / "device_plugins", bin_path.parent.parent / "device_plugins"):
        so_path = cand_dir / "sim_devices_lidar_plugin.so"
        drv_path = cand_dir / "sim_devices_lidar_plugin.driver"
        if so_path.is_file() and drv_path.is_file() and not drv_path.is_symlink():
            try:
                if _GZ_LIDAR_MARKER in so_path.read_bytes():
                    return True
            except OSError:
                continue
    return False


def verify_gazebo_binary(path: Path) -> Path:
    resolved = path.expanduser().resolve()
    if not resolved.is_file() or not os.access(resolved, os.X_OK):
        raise ValueError(f"binary not found or not executable: {path}")
    data = resolved.read_bytes()
    has_wheel = _GZ_WHEEL_MARKER in data
    has_lidar = (_GZ_LIDAR_MARKER in data) or _has_modular_lidar_plugin(resolved)
    missing: list[str] = []
    if not has_wheel:
        missing.append(_GZ_WHEEL_MARKER.decode("ascii"))
    if not has_lidar:
        missing.append(f"{_GZ_LIDAR_MARKER.decode('ascii')} (binary or device_plugins/sim_devices_lidar_plugin.{{so,driver}})")
    if missing:
        raise ValueError(f"binary '{resolved}' missing Gazebo sim support ({', '.join(missing)})")
    return resolved


def resolve_adapter_robot(requested: str) -> tuple[str, str, str]:
    try:
        profile, rstem, _ = srp.resolve_profile_and_robot(ADAPTER_DIR, requested)
    except SystemExit as exc:
        raise ValueError(str(exc).replace("[stage_robot_profile] REFUSED: ", "")) from exc
    ry = ADAPTER_DIR / "robots" / f"{rstem}.robot.yaml"
    sim_model = str(_load_yaml(ry).get("sim_model", "")).strip()
    if not ry.is_file() or not sim_model:
        raise ValueError(f"missing robot descriptor or sim_model in '{ry}' for '{requested}'")
    return profile, rstem, sim_model


def _checked_in_matches(cfg_dir: Path, robot: dict[str, Any]) -> bool:
    mp, motp = cfg_dir / "main.yaml", cfg_dir / "motor.yaml"
    if not (mp.is_file() and motp.is_file()) or robot.get("fusion_mode", "lidar") != "lidar":
        return False
    if any(robot.get(k) for k in ("enable_cameras", "enable_depth", "enable_arm", "enable_blob_tracker")):
        return False
    mc, mot, p = _load_yaml(mp), _load_yaml(motp), robot["gzs1_ports"]
    return (int(((mc.get("lidar") or {}).get("lidar_0") or {}).get("lidar_port", -1)) == int(p["lidar_0"])
            and (((mc.get("imu") or {}).get("gazebo") or {}).get("endpoint") or "") == f"tcp://127.0.0.1:{int(p['imu'])}"
            and (mot.get("gazebo") or {}).get("state_endpoint") == f"tcp://127.0.0.1:{int(p['wheel_state'])}"
            and (mot.get("gazebo") or {}).get("command_endpoint") == f"tcp://127.0.0.1:{int(p['wheel_cmd'])}")


def _container_path(host_path: Path) -> str:
    ws_root, hp = os.environ.get("AGENT_DRIVE_CONTAINER_WORKSPACE", "/root/workspace").rstrip("/"), host_path.resolve()
    for base, prefix in ((SIM_DIR.resolve(), f"{ws_root}/{SIM_DIR.name}"), (SIM_DIR.resolve().parent, ws_root)):
        if hp.is_relative_to(base):
            return f"{prefix}/{hp.relative_to(base).as_posix()}"
    return str(hp)


def _load_yaml(p: Path) -> dict[str, Any]:
    return (yaml.safe_load(p.read_text(encoding="utf-8")) or {}) if p.is_file() else {}


def _save_yaml(p: Path, data: dict[str, Any]) -> None:
    p.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")


def _rewrite_robot_configs(cfg_dir: Path, tools_dir: Path, r: dict[str, Any], target_ip: str, mirror: bool) -> dict[str, Any]:
    ports, main_p, motor_p = r["gzs1_ports"], cfg_dir / "main.yaml", cfg_dir / "motor.yaml"
    main_cfg = _load_yaml(main_p)
    if main_p.is_file():
        if isinstance(main_cfg.setdefault("robot", {}), dict):
            main_cfg["robot"]["name"] = r["name"]
            main_cfg["robot"].setdefault("description", r.get("robot_stem") or r["profile"])
        if isinstance(main_cfg.get("lidar"), dict):
            for k, en in (("lidar_0", True), ("lidar_1", bool(r.get("enable_lidar_1")))):
                if en and isinstance(main_cfg["lidar"].get(k), dict):
                    main_cfg["lidar"][k].update({"lidar_ip": target_ip, "lidar_port": int(ports[k])})
        if isinstance((main_cfg.get("imu") or {}).get("gazebo"), dict):
            main_cfg["imu"]["gazebo"]["endpoint"] = f"tcp://{target_ip}:{int(ports['imu'])}"
        if mirror:
            main_cfg["zmq"] = {"pub_endpoint": f"tcp://127.0.0.1:{int(r['d2d_pub_port'])}", "sub_endpoint": f"tcp://127.0.0.1:{int(r['d2d_sub_port'])}"}
        _save_yaml(main_p, main_cfg)
    if motor_p.is_file():
        mot = _load_yaml(motor_p)
        if isinstance(mot.get("gazebo"), dict):
            mot["gazebo"].update({"state_endpoint": f"tcp://{target_ip}:{int(ports['wheel_state'])}", "command_endpoint": f"tcp://{target_ip}:{int(ports['wheel_cmd'])}"})
        _save_yaml(motor_p, mot)
    for tname, tport in (("rgr_node_link", int(r["node_link_port"])), ("rgr_action_link", int(r["fms_tcp_port"])), ("dm_gripper_remote", int(r["gripper_remote_port"]))):
        tp, tc = tools_dir / tname / "config.yaml", _load_yaml(tools_dir / tname / "config.yaml")
        if isinstance(tc, dict) and "port" in tc:
            tc["port"] = tport
            _save_yaml(tp, tc)
    return main_cfg


def stage_fleet_configs(
    manifest: dict[str, Any], work_dir: Path, *, default_binary: str | None = None,
    reuse_checked_in: bool = False, staged_subdir: str = "robots", mirror_for_runtime: bool = True,
) -> dict[str, Any]:
    """Stage per-robot configs, maps, mirrors, and env_<robot>.sh scripts."""
    bind_host, world_host = manifest["bind_host"], manifest.get("world_host_path") or ""
    world_stem = Path(world_host).stem if world_host else "world"
    map_2d = work_dir / "fleet_world.pcd"
    if mirror_for_runtime and world_host and Path(world_host).is_file():
        subprocess.run(
            [sys.executable, "-B", str(SIM_DIR / "scripts" / "generators" / "generate_world_map.py"),
             "--world", world_host, "--resource-path", f"{SIM_DIR}/models:{SIM_DIR}/models/jetty_demo",
             "--ignore-unresolved-includes", "--write-map", str(map_2d)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False,
        )
    for r in manifest["robots"]:
        rname, base_prof, rstem = r["name"], r.get("base_profile") or r["profile"], r.get("robot_stem") or r["profile"]
        target_ip = "127.0.0.1" if r.get("host", "local") == "local" else bind_host
        rdir, cand_dir = work_dir / staged_subdir / rname, ADAPTER_DIR / "config" / rname
        home_dir = rdir / "home"
        home_dir.mkdir(parents=True, exist_ok=True)
        if reuse_checked_in and _checked_in_matches(cand_dir, r):
            cfg_dir, tools_dir, reused = cand_dir, cand_dir / "tools", True
        else:
            reused, cfg_dir = False, ((rdir / "profile") if mirror_for_runtime else rdir)
            tools_dir = (rdir / "tools") if mirror_for_runtime else (cfg_dir / "tools")
            for d in (cfg_dir, tools_dir, rdir / "logs"):
                d.mkdir(parents=True, exist_ok=True)
            srp.stage_profile(ADAPTER_DIR, SIM_DIR, base_prof, rstem, cfg_dir, enable_cameras=bool(r.get("enable_cameras")),
                              enable_depth=bool(r.get("enable_depth")), enable_arm=bool(r.get("enable_arm")),
                              enable_blob_tracker=bool(r.get("enable_blob_tracker")), fusion_mode=str(r.get("fusion_mode", "lidar")))
            if mirror_for_runtime and (cfg_dir / "tools").is_dir():
                for e in (cfg_dir / "tools").iterdir():
                    shutil.copytree(e, tools_dir / e.name, dirs_exist_ok=True) if e.is_dir() else shutil.copy2(e, tools_dir / e.name)
                shutil.rmtree(cfg_dir / "tools")
            main_cfg = _rewrite_robot_configs(cfg_dir, tools_dir, r, target_ip, mirror_for_runtime)
            if mirror_for_runtime:
                desc = (main_cfg.get("robot") or {}).get("description") if isinstance(main_cfg.get("robot"), dict) else None
                mname = desc.strip() if isinstance(desc, str) and desc.strip() and "/" not in desc else base_prof
                shutil.copytree(cfg_dir, rdir / "config" / mname, dirs_exist_ok=True)
                if map_2d.is_file() and map_2d.stat().st_size > 0:
                    (rdir / "maps").mkdir(parents=True, exist_ok=True)
                    shutil.copy2(map_2d, rdir / "maps" / f"{world_stem}.pcd")
                    shutil.copy2(map_2d, rdir / "map.pcd")
        main_yaml, bin_path = cfg_dir / "main.yaml", r.get("client_binary") or default_binary or "./build/app/agent_drive_web_live"
        cont_main, env_sh = _container_path(main_yaml), work_dir / f"env_{rname}.sh"
        env_sh.write_text(
            "#!/usr/bin/env bash\n"
            f"export ROBOT_NAME={shlex.quote(rname)} HOME={shlex.quote(str(home_dir))} AGENT_DRIVE_TOOLS_DIR={shlex.quote(str(tools_dir))}\n"
            f"export AGENT_DRIVE_RUNTIME_ERRORS_DIR={shlex.quote(str(rdir / 'logs' / 'runtime_errors'))} AGENT_DRIVE_MAIN_YAML={shlex.quote(str(main_yaml))}\n"
            f"export AGENT_DRIVE_WEB_PORT={int(r['web_port'])} AGENT_DRIVE_BIN={shlex.quote(str(bin_path))} GZS1_PORT_BASE={int(r['port_base'])}\n"
            f"export FMS_TCP_PORT={int(r['fms_tcp_port'])} VCAN_IFACE={shlex.quote(str(r['vcan_iface']))} ROBOT_MANIPULATOR_OBSERVE_ONLY=1\n"
            'export OMP_NUM_THREADS="${OMP_NUM_THREADS:-4}"\n'
            'export OMP_WAIT_POLICY="${OMP_WAIT_POLICY:-passive}"\n',
            encoding="utf-8",
        )
        env_sh.chmod(0o755)
        cmd_cfg = cont_main if not default_binary and not r.get("client_binary") else str(main_yaml)
        r.update({"reused_checked_in": reused, "runtime_root": str(rdir), "host_main_yaml": str(main_yaml),
                  "container_main_yaml": cont_main, "env_script": str(env_sh), "binary": str(bin_path),
                  "manual_cmd": f"{bin_path} {cmd_cfg} --port={int(r['web_port'])}"})
    return manifest


def _poll_robot_health(web_port: int, timeout_s: float = 1.5) -> tuple[bool, str]:
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{web_port}/api/status", timeout=timeout_s) as resp:
            data = json.loads(resp.read().decode("utf-8", errors="replace")) if resp.status == 200 else None
    except (urllib.error.URLError, OSError, ValueError):
        return False, "connecting"
    if not isinstance(data, dict):
        return False, "bad_json"
    if bool(data.get("lidar_connected")) and bool(data.get("imu_connected")) and bool(data.get("motor_connected")):
        return True, "READY"
    return False, "warming"


def print_status_table(rows: list[dict[str, Any]]) -> None:
    hdr = ("ROBOT_ID", "PROFILE", "BINARY", "WEB_URL", "FMS_PORT", "PID", "HEALTH")
    keys = ("name", "profile", "binary", "web_url", "fms_tcp_port", "pid", "health")
    widths = [max(len(h), *(len(str(r[k])) for r in rows)) for h, k in zip(hdr, keys)]
    fmt, sep = "  ".join(f"{{:<{w}}}" for w in widths), "-" * (sum(widths) + 2 * (len(widths) - 1))
    print(f"{sep}\n{fmt.format(*hdr)}\n{sep}\n" + "\n".join(fmt.format(*(r[k] for k in keys)) for r in rows) + f"\n{sep}", flush=True)


def print_manual_commands(manifest: dict[str, Any], *, sim_only: bool = True) -> None:
    print("=" * 72)
    print(f"MULTI_ROBOT_SIM_PLAN count={manifest['robot_count']} world={manifest['world']} mode={'sim-only' if sim_only else 'launch-agents'}")
    print(f"  Fleet YAML:     {manifest.get('fleet_yaml', '')}\n  Fleet Manifest: {manifest.get('manifest_json', '')}")
    for idx, r in enumerate(manifest["robots"], start=1):
        p, sp, src = r["gzs1_ports"], r["spawn"], ("checked-in" if r.get("reused_checked_in") else "staged")
        cam = f" cameras={p['camera_0']}/{p['camera_1']}/ctrl={p['camera_control']}" if r.get("enable_cameras") else ""
        print(f"  Terminal {idx} [{r['name']} ({r['model']}, {src})]: pose=({sp['x']},{sp['y']},{sp['yaw']}) wheels={p['wheel_state']}/{p['wheel_cmd']} lidar0={p['lidar_0']} imu={p['imu']}{cam}")
        print(f"    source {r['env_script']}\n    {r['manual_cmd']}")
    print("=" * 72, flush=True)


def _terminate_pid(pid: int, grace_s: float = 3.0) -> None:
    if pid <= 0:
        return
    try:
        os.kill(pid, signal.SIGTERM)
    except ProcessLookupError:
        return
    end = time.monotonic() + grace_s
    while time.monotonic() < end:
        try:
            os.kill(pid, 0)
            time.sleep(0.1)
        except ProcessLookupError:
            return
    try:
        os.kill(pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def _docker_rm_many(cids: list[str]) -> None:
    targets = [c.strip() for c in cids if c and c.strip()]
    if targets:
        subprocess.run(["docker", "rm", "-f", *targets], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)


def _read_cid(cid_f: str) -> str:
    return Path(cid_f).read_text(encoding="utf-8").strip() if cid_f and Path(cid_f).is_file() else ""


def stop_fleet(state_target: str | Path) -> int:
    sf = (Path(state_target) / "fleet_state.json") if Path(state_target).is_dir() else Path(state_target)
    if not sf.is_file():
        print(f"[fleet_runner] REFUSED: state file not found: {sf}", file=sys.stderr)
        return 2
    state = json.loads(sf.read_text(encoding="utf-8"))
    _docker_rm_many([str(state.get("sim_container_id") or "")] + [
        str(e.get("container_id") or "") or _read_cid(str(e.get("cid_file") or "")) for e in state.get("robots", [])
    ])
    for e in state.get("robots", []):
        _terminate_pid(int(e.get("pid") or 0))
    _terminate_pid(int(state.get("sim_pid") or 0))
    sf.unlink(missing_ok=True)
    print(f"[fleet_runner] STOPPED: cleaned {len(state.get('robots', []))} robot(s) and simulator", flush=True)
    return 0


def _launch_robot_process(r: dict[str, Any], *, agent_container: str, web_image: str, log_dir: Path) -> tuple[subprocess.Popen[bytes], str]:
    rname, rdir = r["name"], Path(r["runtime_root"])
    (log_dir / f"runtime_errors_{rname}").mkdir(parents=True, exist_ok=True)
    log_fh, bin_path, cid_file = open(log_dir / f"web_{rname}.log", "wb"), str(Path(r["binary"]).resolve()), rdir / "web.cid"
    cid_file.unlink(missing_ok=True)
    omp_threads = os.environ.get("OMP_NUM_THREADS") or "4"
    omp_wait = os.environ.get("OMP_WAIT_POLICY") or "passive"
    if agent_container == "ephemeral":
        bin_p = Path(bin_path)
        extra_mounts: list[str] = []
        dp_dir = _find_device_plugins_dir(bin_p)
        if dp_dir is not None:
            extra_mounts.extend(["--mount", f"type=bind,src={dp_dir},dst=/run/device_plugins,readonly"])
        if (bin_p.parent / "lib").is_dir():
            extra_mounts.extend(["--mount", f"type=bind,src={bin_p.parent / 'lib'},dst=/run/lib,readonly"])
        cmd = ["docker", "run", "--rm", "--pull=never", "--cidfile", str(cid_file), "--network", "host", "--cap-drop", "ALL",
               "--security-opt", "no-new-privileges:true", "--user", f"{os.getuid()}:{os.getgid()}",
               "--mount", f"type=bind,src={bin_path},dst=/run/agent_drive_web_live,readonly", *extra_mounts, "--mount", f"type=bind,src={rdir},dst=/run/gazebo_robot",
               "--mount", f"type=bind,src={log_dir},dst=/run/gazebo_logs", "-e", f"AGENT_DRIVE_RUNTIME_ERRORS_DIR=/run/gazebo_logs/runtime_errors_{rname}",
               "-e", "ROBOT_MANIPULATOR_OBSERVE_ONLY=1", "-e", f"OMP_NUM_THREADS={omp_threads}", "-e", f"OMP_WAIT_POLICY={omp_wait}",
               "-e", "HOME=/run/gazebo_robot/home", "-e", "AGENT_DRIVE_TOOLS_DIR=/run/gazebo_robot/tools",
               "--workdir", "/run/gazebo_robot", "--entrypoint", "/run/agent_drive_web_live", web_image, "/run/gazebo_robot/profile/main.yaml", f"--port={int(r['web_port'])}"]
        return subprocess.Popen(cmd, stdout=log_fh, stderr=subprocess.STDOUT), str(cid_file)
    if agent_container not in ("none", ""):
        cmd = ["docker", "exec", "-i", "-u", f"{os.getuid()}:{os.getgid()}", "-e", f"HOME={rdir / 'home'}", "-e", f"AGENT_DRIVE_TOOLS_DIR={rdir / 'tools'}",
               "-e", f"AGENT_DRIVE_RUNTIME_ERRORS_DIR={log_dir / f'runtime_errors_{rname}'}", "-e", "ROBOT_MANIPULATOR_OBSERVE_ONLY=1",
               "-e", f"OMP_NUM_THREADS={omp_threads}", "-e", f"OMP_WAIT_POLICY={omp_wait}",
               agent_container, bin_path, str(r["host_main_yaml"]), f"--port={int(r['web_port'])}"]
        return subprocess.Popen(cmd, stdout=log_fh, stderr=subprocess.STDOUT), ""
    env = dict(os.environ, HOME=str(rdir / "home"), AGENT_DRIVE_TOOLS_DIR=str(rdir / "tools"),
               AGENT_DRIVE_RUNTIME_ERRORS_DIR=str(log_dir / f"runtime_errors_{rname}"), ROBOT_MANIPULATOR_OBSERVE_ONLY="1",
               OMP_NUM_THREADS=omp_threads, OMP_WAIT_POLICY=omp_wait)
    return subprocess.Popen([bin_path, str(r["host_main_yaml"]), f"--port={int(r['web_port'])}"], cwd=str(rdir), env=env, stdout=log_fh, stderr=subprocess.STDOUT), ""


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__)
    for f, kw in (
        ("--stop", {}), ("--fleet", {}), ("--spec", {}), ("--robot", {"action": "append", "default": []}), ("--robots", {}), ("--count", {"type": int}), ("--names", {}), ("--poses", {}), ("--origin", {}),
        ("--world", {"default": "calibration_room.sdf"}), ("--spacing", {"type": float, "default": fa.DEFAULT_SPACING_M}), ("--layout", {"default": "auto"}), ("--min-separation", {"type": float, "default": 0.80}),
        ("--spawn-z", {"type": float, "default": 0.02}), ("--port-base", {"type": int, "default": 26550}), ("--port-stride", {"type": int, "default": 100}), ("--web-port-base", {"type": int, "default": fa.DEFAULT_WEB_PORT_BASE}),
        ("--fms-port-base", {"type": int, "default": fa.DEFAULT_FMS_PORT_BASE}), ("--vcan-base", {"type": int, "default": fa.DEFAULT_VCAN_BASE}), ("--seed", {"type": int, "default": fa.DEFAULT_FLEET_SEED}),
        ("--naming", {"choices": ("indexed", "model"), "default": "model"}), ("--bind-host", {"default": "127.0.0.1"}), ("--mode", {"choices": ("headless", "gui"), "default": "headless"}),
        ("--gpu", {"choices": fa.ALLOWED_GPU_MODES, "default": "auto"}), ("--lidar-backend", {"choices": fa.ALLOWED_LIDAR_BACKENDS, "default": "swept"}), ("--image", {}), ("--binary", {}),
        ("--agent-container", {"default": "none"}), ("--web-image", {"default": DEFAULT_WEB_IMAGE}), ("--camera-width", {"type": int}), ("--camera-height", {"type": int}), ("--camera-fps", {"type": int}),
        ("--fusion-mode", {"default": "lidar"}), ("--work-dir", {}), ("--log-dir", {}), ("--timeout-s", {"type": float, "default": 90.0}),
    ):
        p.add_argument(f, **kw)
    for flag in ("--enable-cameras", "--enable-depth", "--enable-arm", "--enable-blob-tracker", "--manual", "--reuse-checked-in", "--plan-only", "--dry-run", "--skip-port-probe"):
        p.add_argument(flag, action="store_true")
    return p.parse_args(argv)


def _build_requests(args: argparse.Namespace) -> tuple[str, list[fa.RobotRequest], list[tuple[str, str]]]:
    world = args.world
    if args.fleet:
        world, raw_reqs, _ = fa.load_requests_from_yaml(args.fleet)
    elif args.spec:
        raw_reqs = fa.parse_fleet_spec_expression(args.spec, default_z_m=args.spawn_z)
    elif args.robots:
        raw_reqs = [r for tok in args.robots.split(",") if tok.strip() for r in fa.parse_robot_spec(tok, default_z_m=args.spawn_z)]
    elif args.robot and len(args.robot) == 1 and args.count is not None and not any(ch in args.robot[0] for ch in "@:"):
        if args.count < 1:
            raise ValueError(f"--count must be >= 1 (got {args.count})")
        raw_reqs = [fa.RobotRequest(model=args.robot[0].strip()) for _ in range(args.count)]
    elif args.robot:
        raw_reqs = [r for item in args.robot for r in fa.parse_robot_spec(item, default_z_m=args.spawn_z)]
    else:
        raw_reqs = [fa.RobotRequest(model="smart_cart") for _ in range(args.count or 1)]
    names = [n.strip() for n in args.names.split(",") if n.strip()] if args.names else None
    if names is not None and len(names) != len(raw_reqs):
        raise ValueError(f"--names provided {len(names)} names, expected {len(raw_reqs)}")
    poses = None
    if args.poses:
        segs = [s.strip() for s in args.poses.split(";") if s.strip()]
        poses = [((v[0], v[1], args.spawn_z if len(v) == 3 else v[2]), v[-1])
                 for v in ([float(x.strip()) for x in s.split(",")] for s in segs) if len(v) in (3, 4)]
        if len(segs) != len(raw_reqs) or len(poses) != len(segs):
            raise ValueError(f"--poses must provide {len(raw_reqs)} valid x,y,yaw or x,y,z,yaw entries")
    elif args.origin:
        ov = [float(x.strip()) for x in args.origin.split(",")]
        if len(ov) != 3:
            raise ValueError(f"--origin must be x,y,yaw (got '{args.origin}')")
        poses = fa.compute_grid_spawns(len(raw_reqs), spacing_m=args.spacing, spawn_z_m=args.spawn_z, origin_world_t=(ov[0], ov[1]), origin_world_yaw=ov[2], layout=args.layout)
    resolved_reqs, meta, occ = [], [], {}
    for idx, req in enumerate(raw_reqs):
        prof, rstem, sim_model = resolve_adapter_robot(req.model)
        meta.append((prof, rstem))
        occ[prof] = occ.get(prof, 0) + 1
        rname = names[idx] if names is not None else (req.name or ((prof if occ[prof] == 1 else f"{prof}{occ[prof]}") if args.naming == "model" else f"robot_{idx}"))
        wt, wyaw = poses[idx] if poses is not None else (req.world_t_robot, req.world_yaw_robot)
        resolved_reqs.append(fa.RobotRequest(
            model=sim_model, name=rname, profile=rname if (ADAPTER_DIR / "config" / rname / "main.yaml").is_file() else prof,
            world_t_robot=wt, world_yaw_robot=wyaw, client_binary=req.client_binary, host=req.host, enable_lidar_1=req.enable_lidar_1,
            enable_arm=True if args.enable_arm else req.enable_arm, enable_depth=req.enable_depth or args.enable_depth,
            enable_cameras=req.enable_cameras or args.enable_cameras, enable_blob_tracker=req.enable_blob_tracker or args.enable_blob_tracker,
            fusion_mode=args.fusion_mode if args.fusion_mode != "lidar" else req.fusion_mode, camera_width=args.camera_width or req.camera_width,
            camera_height=args.camera_height or req.camera_height, camera_fps=args.camera_fps or req.camera_fps,
            explicit_port_base=req.explicit_port_base, explicit_web_port=req.explicit_web_port, explicit_fms_port=req.explicit_fms_port, explicit_vcan=req.explicit_vcan,
        ))
    return world, resolved_reqs, meta


def _run_live_fleet(args: argparse.Namespace, manifest: dict[str, Any], fleet_yaml_path: Path, work_dir: Path, log_dir: Path) -> int:
    sim_ready, sim_meta, sim_cid = work_dir / "sim.ready", work_dir / "gazebo.meta", ""
    sim_cmd = ["bash", str(SIM_DIR / "scripts" / "run_gazebo_sim.sh"), f"--{args.mode}", "--gpu", args.gpu,
               "--lidar-backend", args.lidar_backend, "--fleet", str(fleet_yaml_path), "--parent-pid", str(os.getpid()),
               "--timeout-s", str(args.timeout_s), "--ready-file", str(sim_ready), "--run-meta-file", str(sim_meta)]
    sim_cmd += (["--image", args.image] if args.image else []) + (["--fleet-bind-ip", args.bind_host] if args.bind_host != "127.0.0.1" else [])
    sim_log_fh, robot_procs, stop_flag = open(log_dir / "gazebo_fleet.log", "wb"), [], False
    sim_proc = subprocess.Popen(sim_cmd, stdout=sim_log_fh, stderr=subprocess.STDOUT)

    def _on_sig(_s: int, _f: Any) -> None:
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)
    try:
        deadline = time.monotonic() + args.timeout_s
        while not sim_ready.is_file() and time.monotonic() < deadline and not stop_flag:
            if sim_proc.poll() is not None:
                raise RuntimeError(f"Gazebo fleet exited early (rc={sim_proc.returncode}); see {log_dir / 'gazebo_fleet.log'}")
            time.sleep(0.15)
        if not sim_ready.is_file():
            raise RuntimeError(f"Gazebo fleet not ready within {args.timeout_s}s")
        if sim_meta.is_file():
            sim_cid = next((ln.split("=", 1)[1].strip() for ln in sim_meta.read_text(encoding="utf-8").splitlines() if ln.startswith("container_id=")), "")
        state: dict[str, Any] = {"sim_pid": sim_proc.pid, "sim_container_id": sim_cid, "robots": []}
        if args.manual:
            (work_dir / "fleet_state.json").write_text(json.dumps(state, indent=2) + "\n", encoding="utf-8")
            print_manual_commands(manifest, sim_only=True)
        else:
            for r in manifest["robots"]:
                proc, cid_f = _launch_robot_process(r, agent_container=args.agent_container, web_image=args.web_image, log_dir=log_dir)
                robot_procs.append((r, proc, cid_f))
                state["robots"].append({"name": r["name"], "pid": proc.pid, "cid_file": cid_f, "container_id": _read_cid(cid_f), "web_port": r["web_port"], "binary": r["binary"]})
            (work_dir / "fleet_state.json").write_text(json.dumps(state, indent=2) + "\n", encoding="utf-8")
            health, h_end = {r["name"]: "starting" for r in manifest["robots"]}, time.monotonic() + min(args.timeout_s, 45.0)
            while time.monotonic() < h_end and not stop_flag and not all(v == "READY" for v in health.values()):
                for r, proc, _ in robot_procs:
                    health[r["name"]] = f"EXITED({proc.returncode})" if proc.poll() is not None else (_poll_robot_health(int(r["web_port"]))[1] if health[r["name"]] != "READY" else "READY")
                time.sleep(0.4)
            for idx, (_, _, cid_f) in enumerate(robot_procs):
                state["robots"][idx]["container_id"] = _read_cid(cid_f)
            (work_dir / "fleet_state.json").write_text(json.dumps(state, indent=2) + "\n", encoding="utf-8")
            print_status_table([{"name": r["name"], "profile": r["profile"], "binary": r["binary"], "web_url": f"http://localhost:{int(r['web_port'])}",
                                 "fms_tcp_port": r["fms_tcp_port"], "pid": proc.pid, "health": health[r["name"]]} for r, proc, _ in robot_procs])
        while sim_proc.poll() is None and not stop_flag:
            time.sleep(0.35)
        return 0
    finally:
        _docker_rm_many([_read_cid(cid_f) for _, _, cid_f in robot_procs] + [sim_cid])
        for _, proc, _ in robot_procs:
            if proc.poll() is None:
                _terminate_pid(proc.pid, grace_s=2.0)
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    pass
        if sim_proc.poll() is None:
            _terminate_pid(sim_proc.pid, grace_s=3.0)
        sim_log_fh.close()
        (work_dir / "fleet_state.json").unlink(missing_ok=True)


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    if args.stop:
        return stop_fleet(args.stop)
    ephemeral_dir = None if args.work_dir else Path(tempfile.mkdtemp(prefix="gazebo_fleet_runner_"))
    work_dir = Path(args.work_dir).resolve() if args.work_dir else ephemeral_dir
    assert work_dir is not None
    log_dir = Path(args.log_dir).resolve() if args.log_dir else work_dir / "logs"
    for d in (work_dir, log_dir):
        d.mkdir(parents=True, exist_ok=True)
    try:
        world, reqs, meta = _build_requests(args)
        manifest, fleet_yaml = fa.allocate_fleet(
            reqs, sim_dir=SIM_DIR, world=world, output_dir=work_dir, bind_host=args.bind_host, port_base=args.port_base,
            port_stride=args.port_stride, web_port_base=args.web_port_base, fms_port_base=args.fms_port_base, vcan_base=args.vcan_base,
            fleet_seed=args.seed, spacing_m=args.spacing, layout=args.layout, spawn_z_m=args.spawn_z, min_separation_m=args.min_separation,
            naming=args.naming, gpu_mode=args.gpu, lidar_backend=args.lidar_backend, check_ports=(not args.skip_port_probe and not args.plan_only and not args.dry_run),
        )
        for r, (prof, rstem) in zip(manifest["robots"], meta):
            r["base_profile"], r["robot_stem"] = prof, rstem
        if len(manifest["robots"]) == 1 and int(manifest["robots"][0]["port_base"]) != 26550 and args.plan_only:
            raise ValueError(f"N=1 single-robot mode uses fixed port_base 26550 (got {manifest['robots'][0]['port_base']})")
        if not args.manual and not args.plan_only:
            for r in manifest["robots"]:
                b = r.get("client_binary") or args.binary
                if not b:
                    raise ValueError(f"robot '{r['name']}' needs --binary or per-robot :binary path (or pass --manual)")
                verify_gazebo_binary(Path(b))
    except ValueError as exc:
        shutil.rmtree(ephemeral_dir, ignore_errors=True) if ephemeral_dir else None
        _refuse(str(exc))

    fleet_yaml_path, manifest_path = work_dir / "fleet.yaml", work_dir / "fleet_manifest.json"
    _save_yaml(fleet_yaml_path, fleet_yaml)
    manifest["fleet_yaml"], manifest["manifest_json"] = str(fleet_yaml_path), str(manifest_path)
    stage_fleet_configs(manifest, work_dir, default_binary=args.binary, reuse_checked_in=args.reuse_checked_in,
                        staged_subdir="configs" if args.plan_only else "robots", mirror_for_runtime=not args.plan_only)
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    if args.plan_only:
        return 0
    try:
        if args.dry_run:
            print_manual_commands(manifest, sim_only=args.manual)
            print(f"DRY_RUN_FLEET_RUNNER: PASS count={manifest['robot_count']} mode={'manual' if args.manual else 'auto'} manifest={manifest_path}")
            return 0
        return _run_live_fleet(args, manifest, fleet_yaml_path, work_dir, log_dir)
    finally:
        if ephemeral_dir:
            shutil.rmtree(ephemeral_dir, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
