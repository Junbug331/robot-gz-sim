"""Subcommand operations for sim.sh: doctor, down, list, and table formatters."""

from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import tempfile

BOLD = "\033[1m"
GREEN = "\033[32m"
CYAN = "\033[36m"
YELLOW = "\033[33m"
RED = "\033[31m"
DIM = "\033[2m"
RESET = "\033[0m"

REALISM_PRESETS = (
    {"name": "ideal", "canonical": "nominal", "summary": "Deterministic clean-baseline physics and sensors"},
    {"name": "realistic", "canonical": "standard", "summary": "50 Hz wheel telemetry, battery discharge, dock hold, dark-surface LiDAR attenuation"},
    {"name": "harsh", "canonical": "field", "summary": "Realistic + rotor jitter, heavy-tail LiDAR noise, and burst dropouts"},
)

CORE_GZS1_PORTS = (26550, 26551, 26560, 26561, 26570)


def print_robots_table(robots: list[dict]) -> None:
    print(f"\n{BOLD}Available 3D Robot Models ({len(robots)} detected):{RESET}")
    print(f"{'#':<3} {'Model Stem':<22} {'Geometry':<18} {'Sensors':<30} {'Mesh'}")
    print("-" * 84)
    for idx, r in enumerate(robots, 1):
        geom = f"wb={r['wheel_base_m'] or '-'}m r={r['wheel_radius_m'] or '-'}m"
        sens = ", ".join(r["sensors"][:3]) + (f" (+{len(r['sensors'])-3})" if len(r["sensors"]) > 3 else "")
        mesh = "STL OK" if r["has_stl"] else "Procedural"
        print(f"{idx:<3} {CYAN}{r['stem']:<22}{RESET} {geom:<18} {sens:<30} {mesh}")
    print(f"\n{DIM}Launch with: ./sim.sh up --robot <model_or_alias> --world <world>{RESET}\n")


def print_worlds_table(worlds: list[dict]) -> None:
    print(f"\n{BOLD}Available Simulation Worlds ({len(worlds)} detected):{RESET}")
    by_cat: dict[str, list[dict]] = {}
    for w in worlds:
        by_cat.setdefault(w["category"], []).append(w)
    for cat, w_list in sorted(by_cat.items()):
        print(f"\n  {GREEN}[{cat.upper()}]{RESET}")
        for w in w_list:
            coll_info = f"{w['colliders']} colliders"
            if w["actors"] > 0:
                coll_info += f", {w['actors']} dynamic actors"
            print(f"    - {CYAN}{w['stem']:<36}{RESET} ({w['engine']}, {coll_info})")
            print(f"      {DIM}path: worlds/{w['rel_path']}{RESET}")
    print(f"\n{DIM}Launch with: ./sim.sh up --robot <model> --world <name_or_alias>{RESET}\n")


def print_fleets_table(fleets: list[dict]) -> None:
    print(f"\n{BOLD}Available Multi-Robot Fleets ({len(fleets)} detected):{RESET}")
    for idx, f in enumerate(fleets, 1):
        robots_str = ", ".join(f["robots"])
        print(f"  {idx}) {CYAN}{f['filename']:<35}{RESET} ({f['robot_count']} robots: {robots_str})")
        print(f"     {DIM}world: {f['world']}{RESET}")
    print()


def print_presets_table() -> None:
    print(f"\n{BOLD}Available Realism Presets:{RESET}")
    for p in REALISM_PRESETS:
        print(f"  - {CYAN}{p['name']:<10}{RESET} (alias: {p['canonical']:<8})  {p['summary']}")
    print()


def run_list(
    section: str | None,
    as_json: bool,
    robots: list[dict],
    worlds: list[dict],
    fleets: list[dict],
    adapters: dict[str, Path],
) -> int:
    sec = (section or "all").strip().lower()
    if as_json:
        payload = {
            "robots": robots,
            "worlds": [{"rel_path": w["rel_path"], "stem": w["stem"], "category": w["category"], "engine": w["engine"]} for w in worlds],
            "fleets": fleets,
            "presets": list(REALISM_PRESETS),
            "adapters": sorted(adapters.keys()),
        }
        if sec != "all" and sec in payload:
            print(json.dumps({sec: payload[sec]}, indent=2))
        else:
            print(json.dumps(payload, indent=2))
        return 0

    if sec in ("all", "robots", "models"):
        print_robots_table(robots)
    if sec in ("all", "worlds"):
        print_worlds_table(worlds)
    if sec in ("all", "fleets"):
        print_fleets_table(fleets)
    if sec in ("all", "presets", "realism"):
        print_presets_table()
    if sec in ("all", "adapters"):
        names = sorted(adapters.keys())
        print(f"{BOLD}Discovered Client Adapters:{RESET} {', '.join(names) if names else 'none'}\n")
    return 0


def _check_vcan_status() -> tuple[bool, str]:
    if Path("/sys/module/vcan").is_dir():
        return True, "LOADED (/sys/module/vcan)"
    modinfo = shutil.which("modinfo")
    if modinfo:
        p = subprocess.run([modinfo, "vcan"], capture_output=True, text=True, check=False, timeout=5)
        if p.returncode == 0:
            return True, "AVAILABLE (loadable via modprobe vcan)"
    return False, "NOT FOUND (needed only for --can-lift-deck)"


def _check_ports_free(ports: tuple[int, ...]) -> list[int]:
    busy: list[int] = []
    for port in ports:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.bind(("127.0.0.1", port))
            except OSError:
                busy.append(port)
    return busy


def _resolve_doctor_image(requested: str, docker_ok: bool) -> tuple[str, bool]:
    if not docker_ok:
        return requested, False
    candidates = [requested]
    if requested == "gazebo_sim:local":
        candidates.append("rovifylab/gazebo_sim:latest")
    for cand in candidates:
        p = subprocess.run(["docker", "image", "inspect", cand], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if p.returncode == 0:
            return cand, True
    return requested, False


def _probe_gpu_and_ogre2(sim_dir: Path, image: str, image_ok: bool, gpu_runtime: str) -> dict[str, str]:
    preflight = sim_dir / "scripts" / "runtime" / "sim_gpu_preflight.sh"
    if not preflight.is_file():
        return {}
    cmd = ["bash", str(preflight), "--gpu", "auto", "--gpu-runtime", gpu_runtime, "--print-env"]
    if image_ok:
        cmd.extend(["--image", image, "--check-container-egl", "--check-ogre2"])
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, check=False, timeout=25)
    except Exception:
        return {}
    kv: dict[str, str] = {}
    for line in proc.stdout.splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            kv[k.strip()] = v.strip()
    return kv


def run_doctor(
    sim_dir: Path,
    robots: list[dict],
    worlds: list[dict],
    fleets: list[dict],
    adapters: dict[str, Path],
    gpu_name: str | None,
    image: str,
    free_port: int | None,
    gpu_runtime: str = "auto",
) -> int:
    """Print an actionable, plain-English preflight report including Docker, GPU/OGRE2, vcan, ports, and maps."""
    docker_ok = (
        shutil.which("docker") is not None
        and subprocess.run(["docker", "info"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
    )
    resolved_image, image_ok = _resolve_doctor_image(image, docker_ok)
    vcan_ok, vcan_desc = _check_vcan_status()
    busy_gzs1 = _check_ports_free(CORE_GZS1_PORTS)
    gpu_info = _probe_gpu_and_ogre2(sim_dir, resolved_image, image_ok, gpu_runtime) if docker_ok else {}

    worlds_dir = sim_dir / "worlds"
    map_assets = list(worlds_dir.rglob("*.pgm")) + list(worlds_dir.rglob("*_nodes.json")) if worlds_dir.is_dir() else []

    resolved_gpu = gpu_info.get("RESOLVED_GPU", "nvidia" if gpu_name else "cpu")
    gpu_model = gpu_info.get("GPU_HOST_MODEL") or gpu_name or "None detected (CPU fallback)"
    gpu_driver = gpu_info.get("GPU_DRIVER_VERSION", "")
    gpu_docker_mode = gpu_info.get("GPU_DOCKER_MODE", "none")
    egl_renderer = gpu_info.get("GPU_RENDERER", "llvmpipe")
    ogre2_ready = gpu_info.get("OGRE2_READY") == "1"
    ogre2_detail = gpu_info.get("OGRE2_DETAIL", "")

    if resolved_gpu == "nvidia":
        gpu_line = f"{gpu_model}" + (f" (driver {gpu_driver})" if gpu_driver and gpu_driver != "unknown" else "")
        docker_gpu_flag = "--gpus all" if gpu_docker_mode == "gpus" else "--runtime=nvidia"
        egl_line = f"{egl_renderer} via {docker_gpu_flag}"
    else:
        reason = gpu_info.get("GPU_REASON", "no NVIDIA GPU")
        gpu_line = f"{gpu_model} (CPU fallback: {reason})"
        egl_line = f"{egl_renderer} (software)"

    if not image_ok:
        ogre2_line = "SKIPPED (local simulator image not found)"
    elif resolved_gpu == "nvidia" and ogre2_ready:
        ogre2_line = f"READY --headless-rendering ({ogre2_detail or 'ogre2 + sensors-system OK'})"
    elif resolved_gpu == "nvidia":
        ogre2_line = "NOT VERIFIED (check container EGL / OGRE2 plugins)"
    else:
        ogre2_line = "CPU fallback (llvmpipe)"

    gzs1_port_line = (
        f"FREE ({','.join(str(p) for p in CORE_GZS1_PORTS)})"
        if not busy_gzs1
        else f"BUSY ({','.join(str(p) for p in busy_gzs1)}) — run './sim.sh down' to clean up"
    )
    adapter_names = sorted(adapters.keys())

    print(f"\n{BOLD}=== robot-gz-sim Doctor ==={RESET}")
    print(f"  {CYAN}Sim Root:{RESET}      {sim_dir}")
    print(f"  {CYAN}Docker:{RESET}        {'OK' if docker_ok else 'UNAVAILABLE (check docker daemon / docker group)'}")
    print(f"  {CYAN}Sim Image:{RESET}     {resolved_image} ({'FOUND' if image_ok else 'NOT FOUND locally — build or pull'})")
    print(f"  {CYAN}GPU:{RESET}           {gpu_line}")
    print(f"  {CYAN}EGL Renderer:{RESET}  {egl_line}")
    print(f"  {CYAN}Gazebo OGRE2:{RESET}  {ogre2_line}")
    print(f"  {CYAN}vcan Module:{RESET}   {vcan_desc}")
    print(f"  {CYAN}GZS1 Ports:{RESET}    {gzs1_port_line}")
    print(f"  {CYAN}Free Web Port:{RESET} {free_port if free_port is not None else 'none free in 9090..9189'}")
    print(f"  {CYAN}Models:{RESET}        {len(robots)} ({', '.join(r['stem'] for r in robots)})")
    print(f"  {CYAN}Worlds:{RESET}        {len(worlds)} SDF files ({len(map_assets)} prebuilt map/nav-graph assets)")
    print(f"  {CYAN}Fleets:{RESET}        {len(fleets)} fleet configs")
    print(f"  {CYAN}Adapters:{RESET}      {', '.join(adapter_names) if adapter_names else 'none (standalone ROS 2 / GZS1)'}")
    print(f"\n{BOLD}Quick-Start Examples:{RESET}")
    print("  Standalone simulator (headless):      ./sim.sh up --robot lifter --world pick --realism realistic")
    print("  ROS 2 (Nav2 / slam_toolbox / RViz2):  ./sim.sh --ros2 --robot generic --world warehouse --headless")
    if adapter_names:
        print(f"  Manual 2-terminal workflow:           ./sim.sh manual --robot lifter --world pick --adapter {adapter_names[0]}")
    print("  Live sensor unplug/replug:            ./sim.sh sensor status")
    print("  Clean stop everything:                ./sim.sh down")
    return 0 if (docker_ok and image_ok and len(robots) > 0 and len(worlds) > 0 and not busy_gzs1) else 1


def _find_sim_containers(include_all: bool, explicit_name: str | None) -> list[tuple[str, str, str]]:
    if shutil.which("docker") is None:
        return []
    cmd = ["docker", "ps"]
    if include_all:
        cmd.append("-a")
    cmd.extend(["--format", "{{.ID}}\t{{.Names}}\t{{.Image}}\t{{.Labels}}"])
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False, timeout=15)
    if proc.returncode != 0:
        raise RuntimeError(f"docker ps failed: {(proc.stderr or proc.stdout).strip()}")
    found: list[tuple[str, str, str]] = []
    for line in proc.stdout.splitlines():
        parts = line.split("\t")
        if len(parts) < 4:
            continue
        cid, name, image, labels = parts[0].strip(), parts[1].strip(), parts[2].strip(), parts[3]
        if explicit_name:
            if name == explicit_name or cid.startswith(explicit_name):
                found.append((cid, name, image))
            continue
        is_sim = (
            "gazebo_sim_run_id=" in labels
            or "gazebo_sim_probe_id=" in labels
            or name.startswith("gazebo_sim_")
            or "gazebo_sim" in image.lower()
        )
        if is_sim:
            found.append((cid, name, image))
    return found


def _find_orphan_relays() -> list[tuple[int, str]]:
    my_uid = os.getuid()
    relays: list[tuple[int, str]] = []
    proc_root = Path("/proc")
    if not proc_root.is_dir():
        return relays
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == os.getpid():
            continue
        try:
            if entry.stat().st_uid != my_uid:
                continue
            cmdline = (entry / "cmdline").read_bytes().replace(b"\x00", b" ").decode("utf-8", errors="ignore")
        except OSError:
            continue
        if "tcp_uds_relay.py" in cmdline and "gazebo_sim_uds." in cmdline:
            relays.append((pid, cmdline.strip()))
    return relays


def run_down(include_all: bool = False, container_name: str | None = None, dry_run: bool = False) -> int:
    """Cleanly stop and remove simulator containers, orphan UDS relays, and stale temp dirs."""
    try:
        containers = _find_sim_containers(include_all=include_all, explicit_name=container_name)
    except RuntimeError as exc:
        print(f"[sim down] ERROR: {exc}")
        return 1
    relays = _find_orphan_relays() if container_name is None else []

    tmp_root = Path(os.environ.get("TMPDIR") or tempfile.gettempdir())
    stale_dirs: list[Path] = []
    if container_name is None and tmp_root.is_dir():
        my_uid = os.getuid()
        for pat in ("gazebo_sim_uds.*", "gazebo_sim_xauth.*", "gazebo_sim_control.*"):
            for p in tmp_root.glob(pat):
                try:
                    if p.is_dir() and not p.is_symlink() and p.stat().st_uid == my_uid:
                        stale_dirs.append(p)
                except OSError:
                    continue

    if not containers and not relays and not stale_dirs:
        print("[sim down] No running simulator containers or orphan relays found.")
        return 0

    for cid, name, image in containers:
        if dry_run:
            print(f"[sim down] DRY-RUN would remove container: {name} ({cid}, {image})")
        else:
            subprocess.run(["docker", "rm", "-f", cid], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
            print(f"[sim down] Removed container: {name} ({cid})")

    for pid, _cmd in relays:
        if dry_run:
            print(f"[sim down] DRY-RUN would stop relay PID {pid}")
        else:
            try:
                os.kill(pid, signal.SIGTERM)
                print(f"[sim down] Stopped orphan relay PID {pid}")
            except ProcessLookupError:
                pass

    for d in stale_dirs:
        if dry_run:
            print(f"[sim down] DRY-RUN would remove temp dir: {d}")
        else:
            shutil.rmtree(d, ignore_errors=True)

    if not dry_run:
        print(f"[sim down] Clean teardown complete ({len(containers)} container(s), {len(relays)} relay(s)).")
    return 0


def interactive_menu(
    robots: list[dict], worlds: list[dict], fleets: list[dict], gpu_name: str, free_port: int | None, pick_index_fn
) -> dict:
    """Display interactive numbered menu for easy selection."""
    print(f"{BOLD}===================================================={RESET}")
    print(f"  {GREEN}ROBOT-GZ-SIM: Dynamic Simulation Launcher{RESET}")
    print(f"{BOLD}===================================================={RESET}")
    if gpu_name:
        print(f"  {DIM}GPU Detected:{RESET} {GREEN}{gpu_name}{RESET}")
    print(f"  {DIM}Default Web Port:{RESET} {CYAN}{free_port if free_port is not None else 'none free in 9090..9189'}{RESET}\n")
    print(f"{BOLD}Select Simulation Mode [Default: 1]:{RESET}")
    print(f"  1) Single Robot + Web UI + 3D GUI Window {GREEN}[Recommended]{RESET}")
    print("  2) Multi-Robot Fleet Convoy")
    print("  3) Standalone 3D Simulator GUI Only (No client stack)")
    print("  4) Headless Simulation (Background / CI)")
    raw_mode = input("Enter choice [1-4, default 1]: ").strip() or "1"
    if raw_mode == "2":
        if not fleets:
            raise SystemExit("[sim_launcher] REFUSED: no fleet configs found under fleets/")
        print(f"\n{BOLD}Select Multi-Robot Fleet [Default: 1]:{RESET}")
        for idx, fl in enumerate(fleets, 1):
            print(f"  {idx}) {fl['filename']} ({fl['robot_count']} robots: {', '.join(fl['robots'])})")
        raw_f = input(f"Enter choice [1-{len(fleets)}, default 1]: ").strip() or "1"
        return {"target": "fleet", "fleet": fleets[pick_index_fn(raw_f, len(fleets))]["full_path"], "mode": "gui", "gpu": "auto", "port": free_port}
    if not robots:
        raise SystemExit("[sim_launcher] REFUSED: no 3D robot models found under models/")
    if not worlds:
        raise SystemExit("[sim_launcher] REFUSED: no simulation worlds found under worlds/")
    target = "standalone" if raw_mode == "3" else "adapter"
    gui_mode = "headless" if raw_mode == "4" else "gui"
    print(f"\n{BOLD}Select 3D Robot Model [Default: 1]:{RESET}")
    for idx, r in enumerate(robots, 1):
        print(f"  {idx}) {CYAN}{r['stem']}{RESET} - {DIM}{r['title'][:45]}{RESET}")
    chosen_robot = robots[pick_index_fn(input(f"Enter choice [1-{len(robots)}, default 1]: ").strip() or "1", len(robots))]["stem"]
    popular = [w for w in worlds if w["stem"] in ("jetty_demo_warehouse", "dynamic_logistics_warehouse", "warehouse", "calibration_room", "rolltainer_pick")] or worlds[:5]
    print(f"\n{BOLD}Select Simulation World [Default: 1]:{RESET}")
    for idx, w in enumerate(popular, 1):
        print(f"  {idx}) {CYAN}{w['stem']}{RESET} {DIM}[{w['category']}]{RESET}")
    chosen_world = popular[pick_index_fn(input(f"Enter choice [1-{len(popular)}, default 1]: ").strip() or "1", len(popular))]["rel_path"]
    return {"target": target, "robot": chosen_robot, "world": chosen_world, "mode": gui_mode, "gpu": "auto", "port": free_port}

