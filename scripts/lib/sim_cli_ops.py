"""Subcommand operations for sim.sh: doctor, down, list, and table formatters."""

from __future__ import annotations

import json
import os
from pathlib import Path
import re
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
        candidates.append("ghcr.io/junbug331/gazebo_sim:latest")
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
    slot: int = 0,
) -> int:
    """Print an actionable, plain-English preflight report including Docker, GPU/OGRE2, vcan, ports, and maps."""
    if slot < 0:
        print(f"ERROR: --slot must be >= 0 (got {slot})", file=sys.stderr)
        return 2
    slot_gzs1_ports = tuple(p + slot * 100 for p in CORE_GZS1_PORTS)
    docker_ok = (
        shutil.which("docker") is not None
        and subprocess.run(["docker", "info"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
    )
    resolved_image, image_ok = _resolve_doctor_image(image, docker_ok)
    vcan_ok, vcan_desc = _check_vcan_status()
    busy_gzs1 = _check_ports_free(slot_gzs1_ports)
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
        f"FREE (slot {slot}: {','.join(str(p) for p in slot_gzs1_ports)})"
        if not busy_gzs1
        else f"BUSY (slot {slot}: {','.join(str(p) for p in busy_gzs1)}) — run './sim.sh down --slot {slot}' (or '--container <name>') to clean up"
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
    print("  Clean stop a slot:                    ./sim.sh down --slot 0  (or --run-id <id> / --container <name>)")
    return 0 if (docker_ok and image_ok and len(robots) > 0 and len(worlds) > 0 and not busy_gzs1) else 1


_RUN_ID_UDS_RE = re.compile(r"^([A-Za-z0-9]{6})_([1-9][0-9]*)$")
_CONT_NAME_PID_RE = re.compile(r"^gazebo_sim_([1-9][0-9]*)_[0-9]+(?:_s[0-9]+)?$")
_TEMP_DIR_PATTERNS = ("gazebo_sim_uds.*", "gazebo_sim_xauth.*", "gazebo_sim_control.*")


def _parse_docker_labels(raw_labels: str) -> dict[str, str]:
    parsed: dict[str, str] = {}
    for item in raw_labels.split(","):
        if "=" in item:
            k, v = item.split("=", 1)
            k = k.strip()
            if k:
                parsed[k] = v.strip()
    return parsed


def _is_sim_container(name: str, image: str, labels: dict[str, str]) -> bool:
    return (
        "gazebo_sim_run_id" in labels
        or "gazebo_sim_probe_id" in labels
        or name.startswith("gazebo_sim_")
        or "gazebo_sim" in image.lower()
    )


def _list_docker_containers(include_all: bool) -> list[dict]:
    if shutil.which("docker") is None:
        return []
    cmd = ["docker", "ps"]
    if include_all:
        cmd.append("-a")
    cmd.extend(["--format", "{{.ID}}\t{{.Names}}\t{{.Image}}\t{{.Labels}}"])
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False, timeout=15)
    if proc.returncode != 0:
        raise RuntimeError(f"docker ps failed: {(proc.stderr or proc.stdout).strip()}")
    rows: list[dict] = []
    for line in proc.stdout.splitlines():
        parts = line.split("\t")
        if len(parts) < 4:
            continue
        cid, name, image, raw_labels = parts[0].strip(), parts[1].strip(), parts[2].strip(), parts[3]
        labels = _parse_docker_labels(raw_labels)
        rows.append(
            {
                "id": cid,
                "name": name,
                "image": image,
                "labels": labels,
                "run_id": labels.get("gazebo_sim_run_id"),
                "probe_id": labels.get("gazebo_sim_probe_id"),
                "slot": labels.get("gazebo_sim_slot"),
                "is_sim": _is_sim_container(name, image, labels),
            }
        )
    return rows


def _find_sim_containers(
    include_all: bool,
    explicit_name: str | None = None,
    run_id: str | None = None,
    slot: int | None = None,
) -> tuple[list[dict], list[dict]]:
    all_rows = _list_docker_containers(include_all=include_all)
    all_sim = [c for c in all_rows if c["is_sim"]]
    has_filter = explicit_name is not None or run_id is not None or slot is not None
    if not has_filter:
        return all_sim, []

    pool = all_rows if explicit_name is not None else all_sim
    targets: list[dict] = []
    for c in pool:
        if explicit_name is not None and not (c["name"] == explicit_name or c["id"].startswith(explicit_name)):
            continue
        if run_id is not None and c["run_id"] != run_id:
            continue
        if slot is not None and c["slot"] != str(slot):
            continue
        targets.append(c)

    target_ids = {c["id"] for c in targets}
    siblings = [c for c in all_sim if c["id"] not in target_ids]
    return targets, siblings


def _inspect_container_mounts(containers: list[dict]) -> dict[str, dict[str, Path | None]]:
    if not containers or shutil.which("docker") is None:
        return {}
    ids = [c["id"] for c in containers]
    proc = subprocess.run(
        ["docker", "inspect", "--format", "{{.Id}}\t{{range .Mounts}}{{.Source}}|{{.Destination}};{{end}}", *ids],
        capture_output=True,
        text=True,
        check=False,
        timeout=15,
    )
    if proc.returncode != 0 or not proc.stdout.strip():
        return {}
    result: dict[str, dict[str, Path | None]] = {}
    for line in proc.stdout.splitlines():
        if "\t" not in line:
            continue
        full_id, raw_mounts = line.split("\t", 1)
        full_id = full_id.strip()
        uds_dir: Path | None = None
        xauth_dir: Path | None = None
        for entry in raw_mounts.split(";"):
            if "|" not in entry:
                continue
            src, dst = entry.split("|", 1)
            src, dst = src.strip(), dst.strip()
            if not src:
                continue
            if dst == "/run/gazebo_sim_bridge":
                uds_dir = Path(src).resolve(strict=False)
            elif dst == "/run/gazebo_sim_xauth":
                parent = Path(src).resolve(strict=False).parent
                if parent.name.startswith("gazebo_sim_xauth."):
                    xauth_dir = parent
        for cid in ids:
            if full_id == cid or full_id.startswith(cid):
                result[cid] = {"uds_dir": uds_dir, "xauth_dir": xauth_dir}
    return result


def _infer_container_launcher_info(container: dict, tmp_root: Path) -> tuple[int | None, Path | None]:
    pid: int | None = None
    inferred_uds: Path | None = None
    run_id = container.get("run_id") or ""
    m_rid = _RUN_ID_UDS_RE.match(run_id)
    if m_rid:
        inferred_uds = (tmp_root / f"gazebo_sim_uds.{m_rid.group(1)}").resolve(strict=False)
        pid = int(m_rid.group(2))
    if pid is None:
        m_name = _CONT_NAME_PID_RE.match(container.get("name") or "")
        if m_name:
            pid = int(m_name.group(1))
    return pid, inferred_uds


def _is_pid_alive(pid: int, proc_root: Path = Path("/proc")) -> bool:
    if pid <= 0:
        return False
    status_path = proc_root / str(pid) / "status"
    try:
        with open(status_path, encoding="utf-8", errors="replace") as fh:
            for line in fh:
                if line.startswith("State:"):
                    parts = line.split()
                    if len(parts) >= 2 and parts[1].startswith("Z"):
                        return False
                    return True
    except OSError:
        return False
    return False


def _extract_uds_dir_from_token(token: str) -> Path | None:
    for part in token.split("="):
        if "gazebo_sim_uds." not in part:
            continue
        p = Path(part)
        for cand in (p, *p.parents):
            if cand.name.startswith("gazebo_sim_uds."):
                return cand.resolve(strict=False)
    return None


def _parse_relay_argv(argv: list[str]) -> tuple[int | None, Path | None]:
    parent_pid: int | None = None
    uds_dir: Path | None = None
    for idx, tok in enumerate(argv):
        if tok == "--parent-pid" and idx + 1 < len(argv) and argv[idx + 1].isdigit():
            parent_pid = int(argv[idx + 1])
        elif tok.startswith("--parent-pid="):
            val = tok.split("=", 1)[1]
            if val.isdigit():
                parent_pid = int(val)
        if uds_dir is None and "gazebo_sim_uds." in tok:
            uds_dir = _extract_uds_dir_from_token(tok)
    return parent_pid, uds_dir


def _find_orphan_relays(
    target_uds_dirs: set[Path] | None = None,
    sibling_uds_dirs: set[Path] | None = None,
    target_parent_pids: set[int] | None = None,
    proc_root: Path = Path("/proc"),
) -> tuple[list[dict], list[dict]]:
    """Classify UID tcp_uds_relay.py processes into (to_stop, preserved).

    A relay is stopped only when it does not belong to a live sibling container AND either:
      - its UDS directory or --parent-pid belongs to a container being stopped, OR
      - its --parent-pid is confirmed dead (missing or zombie in /proc).
    """
    target_uds = target_uds_dirs or set()
    sibling_uds = sibling_uds_dirs or set()
    target_pids = target_parent_pids or set()

    my_uid = os.getuid()
    to_stop: list[dict] = []
    preserved: list[dict] = []
    if not proc_root.is_dir():
        return to_stop, preserved

    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == os.getpid():
            continue
        try:
            if entry.stat().st_uid != my_uid:
                continue
            raw_cmd = (entry / "cmdline").read_bytes()
        except OSError:
            continue
        argv = [part.decode("utf-8", errors="ignore") for part in raw_cmd.split(b"\x00") if part]
        if not argv:
            continue
        cmdline = " ".join(argv)
        if "tcp_uds_relay.py" not in cmdline or "gazebo_sim_uds." not in cmdline:
            continue

        parent_pid, relay_uds_dir = _parse_relay_argv(argv)
        parent_alive = _is_pid_alive(parent_pid, proc_root=proc_root) if parent_pid is not None else None
        info = {
            "pid": pid,
            "cmdline": cmdline,
            "parent_pid": parent_pid,
            "parent_alive": parent_alive,
            "uds_dir": relay_uds_dir,
        }
        if relay_uds_dir is not None and relay_uds_dir in sibling_uds:
            preserved.append(info)
            continue
        belongs_to_target = (
            (relay_uds_dir is not None and relay_uds_dir in target_uds)
            or (parent_pid is not None and parent_pid in target_pids)
        )
        parent_confirmed_dead = parent_pid is not None and parent_alive is False
        if belongs_to_target or parent_confirmed_dead:
            to_stop.append(info)
        else:
            preserved.append(info)
    return to_stop, preserved


def _live_process_referenced_temp_dirs(
    tmp_root: Path,
    exclude_pids: set[int],
    proc_root: Path = Path("/proc"),
) -> set[Path]:
    protected: set[Path] = set()
    if not proc_root.is_dir() or not tmp_root.is_dir():
        return protected
    my_uid = os.getuid()
    resolved_tmp = tmp_root.resolve(strict=False)
    prefixes = ("gazebo_sim_uds.", "gazebo_sim_xauth.", "gazebo_sim_control.")

    def _record_if_temp_dir(path_str: str) -> None:
        if "gazebo_sim_" not in path_str:
            return
        p = Path(path_str)
        for cand in (p, *p.parents):
            if any(cand.name.startswith(pref) for pref in prefixes):
                res = cand.resolve(strict=False)
                if res.parent == resolved_tmp:
                    protected.add(res)
                break

    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == os.getpid() or pid in exclude_pids:
            continue
        try:
            if entry.stat().st_uid != my_uid:
                continue
            raw_cmd = (entry / "cmdline").read_bytes()
        except OSError:
            continue
        for part in raw_cmd.split(b"\x00"):
            if b"gazebo_sim_" in part:
                tok = part.decode("utf-8", errors="ignore")
                for seg in tok.split("="):
                    _record_if_temp_dir(seg)
        fd_dir = entry / "fd"
        if fd_dir.is_dir():
            try:
                for fd_entry in fd_dir.iterdir():
                    try:
                        _record_if_temp_dir(os.readlink(fd_entry))
                    except OSError:
                        continue
            except OSError:
                continue
    return protected


def _print_active_containers_and_targets(containers: list[dict]) -> None:
    if not containers:
        print("[sim down] No active simulator containers detected on this host.")
    else:
        print(f"[sim down] Active simulator container(s) ({len(containers)}):")
        for c in containers:
            slot_str = c["slot"] if c["slot"] is not None else "-"
            rid_str = c["run_id"] or "-"
            if c["run_id"]:
                suggested = f"./sim.sh down --run-id {c['run_id']}"
            elif c["slot"] is not None:
                suggested = f"./sim.sh down --slot {c['slot']}"
            else:
                suggested = f"./sim.sh down --container {c['name']}"
            print(
                f"  - name={c['name']} id={c['id']} slot={slot_str} run_id={rid_str}\n"
                f"    stop with: {suggested}  (or ./sim.sh down --container {c['name']})"
            )
    print("[sim down] For deliberate host-wide teardown of all slots: ./sim.sh down --all-slots --force")


def run_down(
    include_all: bool = False,
    container_name: str | None = None,
    run_id: str | None = None,
    slot: int | None = None,
    all_slots: bool = False,
    force: bool = False,
    dry_run: bool = False,
    proc_root: Path = Path("/proc"),
) -> int:
    """Cleanly stop and remove targeted simulator containers, owned/dead relays, and their temp dirs."""
    if slot is not None and slot < 0:
        print(f"[sim down] REFUSED: invalid --slot '{slot}' (expected integer >= 0)")
        return 2

    has_selector = container_name is not None or run_id is not None or slot is not None
    if all_slots and not force:
        print("[sim down] REFUSED: --all-slots requires --force for deliberate host-wide teardown.")
        try:
            active, _ = _find_sim_containers(include_all=include_all)
            _print_active_containers_and_targets(active)
        except RuntimeError as exc:
            print(f"[sim down] ERROR: {exc}")
        return 2

    if not has_selector and not (all_slots and force):
        print(
            "[sim down] REFUSED: explicit target required (--container <id|name>, --run-id <id>, or --slot <N>) "
            "to protect concurrent simulator slots."
        )
        try:
            active, _ = _find_sim_containers(include_all=include_all)
            _print_active_containers_and_targets(active)
        except RuntimeError as exc:
            print(f"[sim down] ERROR: {exc}")
        return 2

    try:
        containers, siblings = _find_sim_containers(
            include_all=include_all,
            explicit_name=container_name,
            run_id=run_id,
            slot=slot,
        )
    except RuntimeError as exc:
        print(f"[sim down] ERROR: {exc}")
        return 1

    tmp_root = Path(os.environ.get("TMPDIR") or tempfile.gettempdir())
    mounts = _inspect_container_mounts(containers + siblings)

    sibling_uds_dirs: set[Path] = set()
    sibling_xauth_dirs: set[Path] = set()
    sibling_parent_pids: set[int] = set()
    for s in siblings:
        m = mounts.get(s["id"], {})
        if m.get("uds_dir"):
            sibling_uds_dirs.add(m["uds_dir"])  # type: ignore[arg-type]
        if m.get("xauth_dir"):
            sibling_xauth_dirs.add(m["xauth_dir"])  # type: ignore[arg-type]
        spid, suds = _infer_container_launcher_info(s, tmp_root)
        if spid is not None:
            sibling_parent_pids.add(spid)
        if suds is not None:
            sibling_uds_dirs.add(suds)

    target_uds_dirs: set[Path] = set()
    target_xauth_dirs: set[Path] = set()
    target_parent_pids: set[int] = set()
    for c in containers:
        m = mounts.get(c["id"], {})
        if m.get("uds_dir") and m["uds_dir"] not in sibling_uds_dirs:
            target_uds_dirs.add(m["uds_dir"])  # type: ignore[arg-type]
        if m.get("xauth_dir") and m["xauth_dir"] not in sibling_xauth_dirs:
            target_xauth_dirs.add(m["xauth_dir"])  # type: ignore[arg-type]
        cpid, cuds = _infer_container_launcher_info(c, tmp_root)
        if cpid is not None and cpid not in sibling_parent_pids:
            target_parent_pids.add(cpid)
        if cuds is not None and cuds not in sibling_uds_dirs:
            target_uds_dirs.add(cuds)

    relays_to_stop, preserved_relays = _find_orphan_relays(
        target_uds_dirs=target_uds_dirs,
        sibling_uds_dirs=sibling_uds_dirs,
        target_parent_pids=target_parent_pids,
        proc_root=proc_root,
    )

    stop_relay_pids = {r["pid"] for r in relays_to_stop}
    protected_dirs: set[Path] = set(sibling_uds_dirs) | set(sibling_xauth_dirs)
    for pr in preserved_relays:
        if pr["uds_dir"] is not None:
            protected_dirs.add(pr["uds_dir"])
    protected_dirs |= _live_process_referenced_temp_dirs(
        tmp_root,
        exclude_pids=stop_relay_pids | target_parent_pids,
        proc_root=proc_root,
    )

    stale_dirs: list[Path] = []
    if tmp_root.is_dir():
        my_uid = os.getuid()
        resolved_tmp = tmp_root.resolve(strict=False)
        owned_candidates: set[Path] = set(target_uds_dirs) | set(target_xauth_dirs)
        for r in relays_to_stop:
            if r["uds_dir"] is not None:
                owned_candidates.add(r["uds_dir"])

        if all_slots and force:
            for pat in _TEMP_DIR_PATTERNS:
                for p in tmp_root.glob(pat):
                    owned_candidates.add(p.resolve(strict=False))

        for cand in sorted(owned_candidates):
            try:
                if cand.parent != resolved_tmp:
                    continue
                if cand in protected_dirs:
                    continue
                if cand.is_dir() and not cand.is_symlink() and cand.stat().st_uid == my_uid:
                    stale_dirs.append(cand)
            except OSError:
                continue

    if not containers and not relays_to_stop and not stale_dirs:
        print("[sim down] No matching simulator containers or orphan relays found.")
        return 0

    for c in containers:
        cid, name, image = c["id"], c["name"], c["image"]
        if dry_run:
            print(f"[sim down] DRY-RUN would remove container: {name} ({cid}, {image})")
        else:
            subprocess.run(["docker", "rm", "-f", cid], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
            print(f"[sim down] Removed container: {name} ({cid})")

    for r in relays_to_stop:
        pid = r["pid"]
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
        print(f"[sim down] Clean teardown complete ({len(containers)} container(s), {len(relays_to_stop)} relay(s)).")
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

