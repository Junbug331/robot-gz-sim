#!/usr/bin/env python3
"""Dynamic, resource-discovering simulator launcher for Gazebo Sim, 3D robots, and worlds.

Discovers available 3D robot models, simulation worlds, and multi-robot fleets at runtime,
supports smart fuzzy matching, auto-detects GPU and free Web UI ports, and provides an
interactive terminal picker menu.
"""

from __future__ import annotations

import argparse
import difflib
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
import xml.etree.ElementTree as ET
import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
SIM_DIR = SCRIPT_DIR.parent.parent
MODELS_DIR = SIM_DIR / "models"
WORLDS_DIR = SIM_DIR / "worlds"
FLEETS_DIR = SIM_DIR / "fleets"

# Terminal color codes
BOLD = "\033[1m"
GREEN = "\033[32m"
CYAN = "\033[36m"
YELLOW = "\033[33m"
DIM = "\033[2m"
RESET = "\033[0m"


def adapter_profiles_by_model(adapter_dir: Path | None) -> dict[str, list[str]]:
    """Map sim_model stem -> robot profile names declared by ONE adapter's robots/*.robot.yaml."""
    profiles: dict[str, list[str]] = {}
    if adapter_dir is None:
        return profiles
    for desc in sorted(adapter_dir.rglob("*.robot.yaml")):
        try:
            data = yaml.safe_load(desc.read_text(encoding="utf-8")) or {}
        except Exception:
            continue
        profile_name = desc.name[: -len(".robot.yaml")]
        model_stem = data.get("sim_model") or profile_name
        profiles.setdefault(model_stem, []).append(profile_name)
    return profiles


def discover_robots(sim_dir: Path, adapter_dir: Path | None = None) -> list[dict]:
    """Scan models/ and list every 3D robot model; adapter_profiles come only from adapter_dir."""
    robots: list[dict] = []
    models_path = sim_dir / "models"
    if not models_path.is_dir():
        return robots
    profiles_of = adapter_profiles_by_model(adapter_dir)

    for entry in sorted(models_path.iterdir()):
        if not entry.is_dir() or entry.name in ("common", "jetty_demo", "jetty_demo_dart", "map_probe", "rolltainers", "__pycache__"):
            continue

        model_stem = entry.name
        yaml_path = entry / "model.yaml"
        spec_path = entry / "SPEC.md"
        stl_path = entry / "model.stl"

        meta: dict = {}
        if yaml_path.is_file():
            try:
                meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
            except Exception:
                pass

        geom = meta.get("geometry", {}) or {}
        sensors = list(meta.get("sensors", {}).keys())
        capabilities = meta.get("capabilities", {}) or {}

        # Extract title or description from SPEC.md if available
        title = ""
        if spec_path.is_file():
            for line in spec_path.read_text(encoding="utf-8", errors="replace").splitlines()[:5]:
                if line.startswith("# "):
                    title = line.lstrip("# ").strip()
                    break

        robots.append({
            "stem": model_stem,
            "title": title or model_stem,
            "wheel_base_m": geom.get("wheel_base_m"),
            "wheel_radius_m": geom.get("wheel_radius_m"),
            "sensors": sensors,
            "has_arm": capabilities.get("has_arm", False),
            "can_lift_deck": capabilities.get("can_lift_deck", False),
            "has_stl": stl_path.is_file(),
            "adapter_profiles": sorted(set(profiles_of.get(model_stem, []))),
        })
    return robots


def discover_worlds(sim_dir: Path) -> list[dict]:
    """Scan worlds/ directory and discover all available world SDF files."""
    worlds: list[dict] = []
    worlds_path = sim_dir / "worlds"
    if not worlds_path.is_dir():
        return worlds

    for sdf_file in sorted(worlds_path.rglob("*.sdf")):
        rel_path = sdf_file.relative_to(worlds_path).as_posix()
        category = rel_path.split("/")[0] if "/" in rel_path else "root"
        stem = sdf_file.stem

        engine = "dart"
        colliders = 0
        actors = 0
        try:
            content = sdf_file.read_text(encoding="utf-8", errors="replace")
            content_lower = content.lower()
            if "bullet" in content_lower:
                engine = "bullet-featherstone"
            elif "dart" in content_lower:
                engine = "dart"
            colliders = content.count("<collision")
            actors = content.count("<actor")
        except Exception:
            pass

        worlds.append({
            "rel_path": rel_path,
            "stem": stem,
            "category": category,
            "engine": engine,
            "colliders": colliders,
            "actors": actors,
            "full_path": str(sdf_file),
        })
    return worlds


def discover_fleets(sim_dir: Path) -> list[dict]:
    """Scan fleets/ directory and discover multi-robot fleet configurations."""
    fleets: list[dict] = []
    fleets_path = sim_dir / "fleets"
    if not fleets_path.is_dir():
        return fleets

    for f_file in sorted(fleets_path.glob("*.fleet.yaml")):
        try:
            data = yaml.safe_load(f_file.read_text(encoding="utf-8")) or {}
            robots = data.get("robots", [])
            world = data.get("world", "")
            fleets.append({
                "filename": f_file.name,
                "rel_path": f"fleets/{f_file.name}",
                "full_path": str(f_file),
                "robot_count": len(robots),
                "world": world,
                "robots": [r.get("name", "") for r in robots],
            })
        except Exception:
            pass
    return fleets


def find_free_web_port(start: int = 9090, count: int = 100) -> int | None:
    """Return the first bindable loopback port in [start, start+count), or None when every one is taken."""
    for p in range(start, start + count):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.bind(("127.0.0.1", p))
                return p
            except OSError:
                continue
    return None


def pick_index(raw: str, count: int) -> int:
    """Zero-based index for a 1-based menu answer; anything outside 1..count selects the first entry."""
    try:
        index = int(raw) - 1
    except ValueError:
        return 0
    return index if 0 <= index < count else 0


def web_port_is_free(port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(("127.0.0.1", port))
            return True
        except OSError:
            return False


def discover_adapters(sim_dir: Path) -> dict[str, Path]:
    """Map adapter folder name -> adapter folder for every adapters/<name>/ that ships run_gazebo_robot.sh."""
    adapters_dir = sim_dir / "adapters"
    if not adapters_dir.is_dir():
        return {}
    return {
        entry.name: entry
        for entry in sorted(adapters_dir.iterdir())
        if (entry / "scripts" / "run_gazebo_robot.sh").is_file()
    }


def select_adapter(adapters: dict[str, Path], requested: str | None) -> Path:
    """Pick the adapter folder: the requested one, or the only one found. Exits with a message otherwise."""
    if requested:
        if requested not in adapters:
            names = " ".join(adapters) or "(none)"
            raise SystemExit(f"[sim_launcher] REFUSED: no adapter '{requested}' under adapters/ (found: {names})")
        return adapters[requested]
    if len(adapters) == 1:
        return next(iter(adapters.values()))
    if not adapters:
        raise SystemExit("[sim_launcher] REFUSED: no adapter under adapters/ provides a robot launch script; use --sim-only")
    raise SystemExit(
        "[sim_launcher] REFUSED: several adapters found (" + " ".join(adapters) + "); pass --adapter <name> or set GAZEBO_SIM_ADAPTER"
    )


def adapter_if_unambiguous(adapters: dict[str, Path], requested: str | None) -> Path | None:
    """The requested adapter, or the only one found; None when there is no single answer (no exit)."""
    if requested:
        return select_adapter(adapters, requested)
    return next(iter(adapters.values())) if len(adapters) == 1 else None


def web_port_number(raw: str) -> int:
    """argparse type: a TCP port in 1..65535."""
    try:
        port = int(raw)
    except ValueError:
        raise argparse.ArgumentTypeError(f"'{raw}' is not a port number")
    if not 1 <= port <= 65535:
        raise argparse.ArgumentTypeError(f"port {port} is outside 1..65535")
    return port


def probe_nvidia_gpu() -> str:
    """Check if NVIDIA GPU hardware acceleration is available."""
    try:
        proc = subprocess.run(
            ["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"],
            capture_output=True,
            text=True,
            check=False,
            timeout=10,
        )
        if proc.returncode == 0 and proc.stdout.strip():
            return proc.stdout.strip().splitlines()[0]
    except Exception:
        pass
    return ""


def resolve_robot_query(query: str, robots: list[dict]) -> dict | None:
    """Fuzzy match user query against robot model stems, titles, and adapter profiles."""
    q = query.strip().lower()
    if not q:
        return None

    # 1. Exact match on stem or adapter profile
    for r in robots:
        if q == r["stem"].lower() or q in [p.lower() for p in r["adapter_profiles"]]:
            return r

    # 2. Substring match
    matches = [r for r in robots if q in r["stem"].lower() or any(q in p.lower() for p in r["adapter_profiles"])]
    if len(matches) == 1:
        return matches[0]

    # 3. Fuzzy close matches
    stems = [r["stem"] for r in robots]
    close = difflib.get_close_matches(q, stems, n=1, cutoff=0.5)
    if close:
        for r in robots:
            if r["stem"] == close[0]:
                return r

    return matches[0] if matches else None


def resolve_world_query(query: str, worlds: list[dict]) -> dict | None:
    """Fuzzy match user query against world SDF paths, stems, and keywords."""
    q = query.strip().lower()
    if not q:
        return None

    # 1. Exact relative path or stem match
    for w in worlds:
        if q == w["rel_path"].lower() or q == w["stem"].lower() or q == f"{w['stem']}.sdf".lower():
            return w

    # 2. Substring match
    matches = [w for w in worlds if q in w["stem"].lower() or q in w["rel_path"].lower()]
    if len(matches) == 1:
        return matches[0]

    # Prioritize warehouse dynamic when typing 'dynamic' or 'jetty'
    for m in matches:
        if q in m["stem"].lower():
            return m

    # 3. Fuzzy match on stem
    stems = [w["stem"] for w in worlds]
    close = difflib.get_close_matches(q, stems, n=1, cutoff=0.4)
    if close:
        for w in worlds:
            if w["stem"] == close[0]:
                return w

    return matches[0] if matches else None


def print_robots_table(robots: list[dict]) -> None:
    print(f"\n{BOLD}Available 3D Robot Models ({len(robots)} detected):{RESET}")
    print(f"{'#':<3} {'Model Stem':<20} {'Geometry':<18} {'Sensors':<32} {'Mesh'}")
    print("-" * 80)
    for idx, r in enumerate(robots, 1):
        geom = f"wb={r['wheel_base_m'] or '-'}m r={r['wheel_radius_m'] or '-'}m"
        sens = ", ".join(r["sensors"][:3]) + (f" (+{len(r['sensors'])-3})" if len(r["sensors"]) > 3 else "")
        mesh = "STL OK" if r["has_stl"] else "Procedural"
        print(f"{idx:<3} {CYAN}{r['stem']:<20}{RESET} {geom:<18} {sens:<32} {mesh}")
    print(f"\n{DIM}You can launch any robot using: ./sim.sh --robot <model_or_keyword>{RESET}\n")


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
    print(f"\n{DIM}You can launch any world using: ./sim.sh --world <name_or_keyword>{RESET}\n")


def print_fleets_table(fleets: list[dict]) -> None:
    print(f"\n{BOLD}Available Multi-Robot Fleets ({len(fleets)} detected):{RESET}")
    for idx, f in enumerate(fleets, 1):
        robots_str = ", ".join(f["robots"])
        print(f"  {idx}) {CYAN}{f['filename']:<35}{RESET} ({f['robot_count']} robots: {robots_str})")
        print(f"     {DIM}world: {f['world']}{RESET}")
    print()


def interactive_menu(robots: list[dict], worlds: list[dict], fleets: list[dict], gpu_name: str, free_port: int | None) -> dict:
    """Display interactive numbered menu for easy selection."""
    print(f"{BOLD}===================================================={RESET}")
    print(f"  {GREEN}ROBOT-GZ-SIM: Dynamic Simulation Launcher{RESET}")
    print(f"{BOLD}===================================================={RESET}")
    if gpu_name:
        print(f"  {DIM}GPU Detected:{RESET} {GREEN}{gpu_name}{RESET}")
    print(f"  {DIM}Default Web Port:{RESET} {CYAN}{free_port if free_port is not None else 'none free in 9090..9199'}{RESET}")
    print()

    # Step 1: Mode selection
    print(f"{BOLD}Select Simulation Mode [Default: 1]:{RESET}")
    print(f"  1) Single Robot + Web UI + 3D GUI Window {GREEN}[Recommended]{RESET}")
    print(f"  2) Multi-Robot Fleet Convoy")
    print(f"  3) Standalone 3D Simulator GUI Only (No client stack)")
    print(f"  4) Headless Simulation (Background / CI)")
    raw_mode = input("Enter choice [1-4, default 1]: ").strip() or "1"

    if raw_mode == "2":
        print(f"\n{BOLD}Select Multi-Robot Fleet [Default: 1]:{RESET}")
        for idx, fl in enumerate(fleets, 1):
            print(f"  {idx}) {fl['filename']} ({fl['robot_count']} robots: {', '.join(fl['robots'])})")
        raw_f = input(f"Enter choice [1-{len(fleets)}, default 1]: ").strip() or "1"
        chosen_fleet = fleets[pick_index(raw_f, len(fleets))]["full_path"]
        return {"target": "fleet", "fleet": chosen_fleet, "mode": "gui", "gpu": "auto", "port": free_port}

    target = "standalone" if raw_mode == "3" else "adapter"
    gui_mode = "headless" if raw_mode == "4" else "gui"

    # Step 2: Robot selection
    print(f"\n{BOLD}Select 3D Robot Model [Default: 1]:{RESET}")
    for idx, r in enumerate(robots, 1):
        features = []
        if r["has_arm"]:
            features.append("Arm")
        if r["can_lift_deck"]:
            features.append("Lift")
        feat_str = f" [{', '.join(features)}]" if features else ""
        print(f"  {idx}) {CYAN}{r['stem']}{RESET}{feat_str} - {DIM}{r['title'][:45]}{RESET}")
    raw_r = input(f"Enter choice [1-{len(robots)}, default 1]: ").strip() or "1"
    chosen_robot = robots[pick_index(raw_r, len(robots))]["stem"]

    # Step 3: World selection (categorized / prioritized)
    popular_stems = ("dynamic_logistics_warehouse", "jetty_warehouse_dynamic", "warehouse", "calibration_room", "rolltainer_pick")
    popular_worlds = [w for w in worlds if w["stem"] in popular_stems]
    other_worlds = [w for w in worlds if w["stem"] not in popular_stems]

    print(f"\n{BOLD}Select Simulation World [Default: 1]:{RESET}")
    for idx, w in enumerate(popular_worlds, 1):
        extra = f" ({w['actors']} dynamic workers)" if w['actors'] > 0 else ""
        print(f"  {idx}) {CYAN}{w['stem']}{RESET}{extra} {DIM}[{w['category']}]{RESET}")
    print(f"  m) View all {len(worlds)} available simulation worlds...")

    raw_w = input(f"Enter choice [1-{len(popular_worlds)} or 'm', default 1]: ").strip() or "1"
    if raw_w.lower() == "m":
        for idx, w in enumerate(worlds, 1):
            print(f"  {idx:2d}) {CYAN}{w['rel_path']}{RESET}")
        raw_w2 = input(f"Enter world number [1-{len(worlds)}, default 1]: ").strip() or "1"
        chosen_world = worlds[pick_index(raw_w2, len(worlds))]["rel_path"]
    else:
        chosen_world = popular_worlds[pick_index(raw_w, len(popular_worlds))]["rel_path"]

    return {
        "target": target,
        "robot": chosen_robot,
        "world": chosen_world,
        "mode": gui_mode,
        "gpu": "auto",
        "port": free_port,
    }


def main() -> int:
    worlds = discover_worlds(SIM_DIR)
    fleets = discover_fleets(SIM_DIR)
    gpu_name = probe_nvidia_gpu()
    adapters = discover_adapters(SIM_DIR)
    free_port = find_free_web_port(9090)

    parser = argparse.ArgumentParser(
        description="Dynamic 3D robot, world, and fleet simulator launcher.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--robot", "-r", default=None, help="Robot model stem or alias (e.g. lifter, trolley, compact, arm, dual)")
    parser.add_argument("--world", "-w", default=None, help="Simulation world name or keyword (e.g. dynamic, jetty, warehouse, pick, calib)")
    parser.add_argument("--fleet", "-f", default=None, help="Path or name of fleet.yaml configuration")
    parser.add_argument("--port", "-p", type=web_port_number, default=None, help=f"Web UI port (default: first free from 9090; now {free_port})")
    parser.add_argument("--adapter", default=os.environ.get("GAZEBO_SIM_ADAPTER"), help="Client adapter folder under adapters/ (default: the only one found)")
    parser.add_argument("--sim-only", action="store_true", help="Launch standalone Gazebo 3D simulation only (no client app)")
    parser.add_argument("--headless", action="store_true", help="Run simulation in background without opening 3D GUI window")
    parser.add_argument("--gpu", choices=["auto", "nvidia", "cpu"], default="auto", help="GPU acceleration mode (default: auto)")
    parser.add_argument("--list-robots", "--list-models", action="store_true", help="Display all dynamically detected 3D robot models")
    parser.add_argument("--list-worlds", action="store_true", help="Display all dynamically detected simulation worlds")
    parser.add_argument("--list-fleets", action="store_true", help="Display all dynamically detected multi-robot fleet configs")
    parser.add_argument("--dry-run", action="store_true", help="Validate configuration, resolve paths, print launch commands and exit")

    args, extra_args = parser.parse_known_args()

    listing_adapter = adapter_if_unambiguous(adapters, args.adapter)
    if args.list_robots:
        print_robots_table(discover_robots(SIM_DIR, listing_adapter))
        return 0
    if args.list_worlds:
        print_worlds_table(worlds)
        return 0
    if args.list_fleets:
        print_fleets_table(fleets)
        return 0

    # If no robot/world/fleet specified on CLI, open interactive menu
    if args.robot is None and args.world is None and args.fleet is None and not args.dry_run:
        if not sys.stdin.isatty():
            print("[sim_launcher] REFUSED: no terminal for the interactive menu; pass --robot/--world/--fleet or --sim-only", file=sys.stderr)
            return 2
        try:
            selection = interactive_menu(discover_robots(SIM_DIR, listing_adapter), worlds, fleets, gpu_name, free_port)
        except EOFError:
            print("[sim_launcher] REFUSED: input closed during the interactive menu", file=sys.stderr)
            return 2
        target = selection["target"]
        resolved_robot = selection.get("robot", "dual_lidar_amr")
        resolved_world = selection.get("world", "warehouse/dynamic_logistics_warehouse.sdf")
        resolved_fleet = selection.get("fleet")
        mode = selection["mode"]
        gpu = selection["gpu"]
        web_port = selection["port"]
        adapter_dir = select_adapter(adapters, args.adapter) if target in ("fleet", "adapter") else None
        robots = discover_robots(SIM_DIR, adapter_dir)
    else:
        target = "fleet" if args.fleet else ("standalone" if args.sim_only else "adapter")
        mode = "headless" if args.headless else "gui"
        gpu = args.gpu
        web_port = args.port if args.port is not None else free_port
        adapter_dir = select_adapter(adapters, args.adapter) if target in ("fleet", "adapter") else None
        robots = discover_robots(SIM_DIR, adapter_dir)

        # Resolve robot
        r_query = args.robot or "dual_lidar_amr"
        r_match = resolve_robot_query(r_query, robots)
        resolved_robot = r_match["stem"] if r_match else r_query

        # Resolve world
        w_query = args.world or "warehouse/dynamic_logistics_warehouse.sdf"
        w_match = resolve_world_query(w_query, worlds)
        resolved_world = w_match["rel_path"] if w_match else w_query

        # Resolve fleet
        resolved_fleet = None
        if args.fleet:
            f_matches = [f for f in fleets if args.fleet.lower() in f["filename"].lower() or args.fleet == f["rel_path"]]
            resolved_fleet = f_matches[0]["full_path"] if f_matches else args.fleet

    # Determine adapter profile name (preserve exact profile match; when multiple profiles share
    # sim_model, prefer the single checked-in direct profile under adapter/config/<profile>/main.yaml).
    chosen_profile = resolved_robot
    q_lower = (args.robot or "").strip().lower()
    for r in robots:
        if r["stem"] == resolved_robot and r["adapter_profiles"]:
            exact = [p for p in r["adapter_profiles"] if p.lower() == q_lower]
            if exact:
                chosen_profile = exact[0]
            else:
                direct = [p for p in r["adapter_profiles"] if (adapter_dir / "config" / p / "main.yaml").is_file()]
                chosen_profile = direct[0] if len(direct) == 1 else r["adapter_profiles"][0]
            break

    if target == "fleet" and not (adapter_dir / "scripts" / "run_gazebo_fleet.sh").is_file():
        print(f"[sim_launcher] REFUSED: adapter '{adapter_dir.name}' provides no fleet launch script", file=sys.stderr)
        return 2
    if target == "adapter":
        if web_port is None:
            print("[sim_launcher] REFUSED: no free web port in 9090..9199 on 127.0.0.1; stop a running page or pass --port", file=sys.stderr)
            return 2
        if not web_port_is_free(web_port):
            print(f"[sim_launcher] REFUSED: web port {web_port} is already in use on 127.0.0.1", file=sys.stderr)
            return 2

    print(f"\n{BOLD}>>> Launching Gazebo Simulation:{RESET}")
    if target == "fleet":
        print(f"  {CYAN}Target:{RESET}   Multi-Robot Fleet Convoy")
        print(f"  {CYAN}Fleet:{RESET}    {resolved_fleet}")
        print(f"  {CYAN}GPU:{RESET}      {gpu}")
        cmd = [
            "bash", str(adapter_dir / "scripts" / "run_gazebo_fleet.sh"),
            "--fleet", str(resolved_fleet),
            "--gpu", gpu,
            f"--{mode}",
        ]
    elif target == "adapter":
        print(f"  {CYAN}Target:{RESET}   Full Robot + Client Web UI")
        print(f"  {CYAN}Robot:{RESET}    {resolved_robot} (profile: {chosen_profile})")
        print(f"  {CYAN}World:{RESET}    worlds/{resolved_world}")
        print(f"  {CYAN}Web Port:{RESET} {web_port}")
        print(f"  {CYAN}Mode:{RESET}     {mode}")
        print(f"  {CYAN}GPU:{RESET}      {gpu} {DIM}({gpu_name or 'CPU fallback'}){RESET}")
        cmd = [
            "bash", str(adapter_dir / "scripts" / "run_gazebo_robot.sh"),
            "--robot", chosen_profile,
            "--world", f"worlds/{resolved_world}",
            "--port", str(web_port),
            "--gpu", gpu,
            f"--{mode}",
        ]
    else:
        print(f"  {CYAN}Target:{RESET}   Standalone 3D Simulator (No client app)")
        print(f"  {CYAN}Robot:{RESET}    {resolved_robot}")
        print(f"  {CYAN}World:{RESET}    worlds/{resolved_world}")
        print(f"  {CYAN}Mode:{RESET}     {mode}")
        print(f"  {CYAN}GPU:{RESET}      {gpu}")
        cmd = [
            "bash", str(SIM_DIR / "scripts" / "run_gazebo_sim.sh"),
            "--robot", resolved_robot,
            "--world", f"worlds/{resolved_world}",
            "--gpu", gpu,
            f"--{mode}",
        ]

    if args.dry_run:
        cmd.append("--dry-run")
    if extra_args:
        cmd.extend(extra_args)

    print()
    # Replace current process with executable launch
    os.execv("/bin/bash", ["bash", "-c", 'exec "$@"', "_"] + cmd)
    return 0


if __name__ == "__main__":
    sys.exit(main())
