#!/usr/bin/env python3
"""Dynamic, resource-discovering CLI launcher for Gazebo Sim, 3D robots, fleets, and worlds.

Supports clean subcommands (up, manual, doctor, sensor, down, list) while keeping 100%
backward compatibility with all legacy flags and interactive terminal picker workflows.
"""

from __future__ import annotations

import argparse
import difflib
import os
from pathlib import Path
import socket
import subprocess
import sys

try:
    import yaml
except ImportError:
    yaml = None  # type: ignore[assignment]

SCRIPT_DIR = Path(__file__).resolve().parent
SIM_DIR = SCRIPT_DIR.parent.parent
MODELS_DIR = SIM_DIR / "models"
WORLDS_DIR = SIM_DIR / "worlds"
FLEETS_DIR = SIM_DIR / "fleets"
LIB_DIR = SIM_DIR / "scripts" / "lib"

BOLD, GREEN, CYAN, YELLOW, DIM, RESET = "\033[1m", "\033[32m", "\033[36m", "\033[33m", "\033[2m", "\033[0m"

ROBOT_ALIASES: dict[str, str] = {
    "dual": "dual_lidar_amr",
    "wb474": "compact_amr_wb474",
    "wb461": "compact_amr_wb461",
    "lifter": "lifter_amr",
    "trolley": "trolley_cart",
    "arm": "arm_amr",
    "generic": "generic_diff_drive",
    "diff": "generic_diff_drive",
}

WORLD_ALIASES: dict[str, str] = {
    "dynamic": "warehouse/dynamic_logistics_warehouse.sdf",
    "jetty": "warehouse/jetty_warehouse_dynamic.sdf",
    "jetty_demo": "warehouse/jetty_demo_warehouse.sdf",
    "jetty-demo": "warehouse/jetty_demo_warehouse.sdf",
    "warehouse": "warehouse/warehouse.sdf",
    "pick": "rolltainer/rolltainer_pick.sdf",
    "calib": "basic/calibration_room.sdf",
    "corridor": "basic/corridor_corner.sdf",
}

REALISM_MAP: dict[str, str] = {
    "ideal": "nominal",
    "nominal": "nominal",
    "realistic": "standard",
    "standard": "standard",
    "harsh": "field",
    "field": "field",
    "high": "field",
    "lifter_rig_1224": "lifter_rig_1224",
    "lifter_tim571_edge_1225": "lifter_tim571_edge_1225",
    "tb3_lds01_loss_1225": "tb3_lds01_loss_1225",
    "tb3_lds01_0102": "tb3_lds01_0102",
    "cart_wall_texture_1228": "cart_wall_texture_1228",
    "trolley_cart_corridor_1228": "trolley_cart_corridor_1228",
    "lifter_rig_1229": "lifter_rig_1229",
    "lifter_rig_1230": "lifter_rig_1230",
    "lifter_rig_1231": "lifter_rig_1231",
    "lifter_rig_0102": "lifter_rig_0102",
    "smart_cart_1230": "smart_cart_1230",
    "smart_cart_1231": "smart_cart_1231",
    "smart_cart_0102": "smart_cart_0102",
    "smart_cart_nov_15hz": "smart_cart_nov_15hz",
}

IMAGE_BAKED_WORLDS = frozenset({"jetty_demo.sdf", "warehouse/jetty_demo.sdf"})
SUBCOMMANDS = frozenset({"up", "manual", "doctor", "sensor", "down", "list"})


class AmbiguousQueryError(ValueError):
    """Raised when a robot or world substring matches more than one candidate."""

    def __init__(self, kind: str, query: str, candidates: list[str]) -> None:
        super().__init__(f"ambiguous {kind} '{query}': {', '.join(candidates)}")
        self.kind = kind
        self.query = query
        self.candidates = candidates


def _load_cli_ops():
    if LIB_DIR.is_dir() and str(LIB_DIR) not in sys.path:
        sys.path.insert(0, str(LIB_DIR))
    try:
        import sim_cli_ops
        return sim_cli_ops
    except ImportError:
        return None


def _require_yaml() -> None:
    if yaml is None:
        raise SystemExit(
            "[sim_launcher] REFUSED: PyYAML is required to read model and fleet metadata "
            "(install with: sudo apt install python3-yaml)"
        )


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
    """Scan models/ for 3D robot models (model.yaml or explicitly mapped by the selected adapter)."""
    robots: list[dict] = []
    models_path = sim_dir / "models"
    if not models_path.is_dir():
        return robots
    profiles_of = adapter_profiles_by_model(adapter_dir)
    for entry in sorted(models_path.iterdir()):
        if not entry.is_dir():
            continue
        yaml_path = entry / "model.yaml"
        model_stem = entry.name
        if not yaml_path.is_file() and model_stem not in profiles_of:
            continue
        meta: dict = {}
        if yaml_path.is_file():
            try:
                meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
            except Exception:
                pass
        geom = meta.get("geometry", {}) or {}
        capabilities = meta.get("capabilities", {}) or {}
        title = ""
        spec_path = entry / "SPEC.md"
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
            "sensors": list((meta.get("sensors", {}) or {}).keys()),
            "has_arm": capabilities.get("has_arm", False),
            "can_lift_deck": capabilities.get("can_lift_deck", False),
            "has_stl": (entry / "model.stl").is_file(),
            "adapter_profiles": sorted(set(profiles_of.get(model_stem, []))),
        })
    return robots


def discover_worlds(sim_dir: Path) -> list[dict]:
    worlds: list[dict] = []
    worlds_path = sim_dir / "worlds"
    if not worlds_path.is_dir():
        return worlds
    for sdf_file in sorted(worlds_path.rglob("*.sdf")):
        rel_path = sdf_file.relative_to(worlds_path).as_posix()
        category = rel_path.split("/")[0] if "/" in rel_path else "root"
        engine, colliders, actors = "dart", 0, 0
        try:
            content = sdf_file.read_text(encoding="utf-8", errors="replace")
            if "bullet" in content.lower():
                engine = "bullet-featherstone"
            colliders = content.count("<collision")
            actors = content.count("<actor")
        except Exception:
            pass
        worlds.append({
            "rel_path": rel_path,
            "stem": sdf_file.stem,
            "category": category,
            "engine": engine,
            "colliders": colliders,
            "actors": actors,
            "full_path": str(sdf_file),
        })
    return worlds


def discover_fleets(sim_dir: Path) -> list[dict]:
    fleets: list[dict] = []
    fleets_path = sim_dir / "fleets"
    if not fleets_path.is_dir():
        return fleets
    for f_file in sorted(fleets_path.glob("*.fleet.yaml")):
        try:
            data = yaml.safe_load(f_file.read_text(encoding="utf-8")) or {}
            robots = data.get("robots", [])
            fleets.append({
                "filename": f_file.name,
                "rel_path": f"fleets/{f_file.name}",
                "full_path": str(f_file),
                "robot_count": len(robots),
                "world": data.get("world", ""),
                "robots": [r.get("name", "") for r in robots],
            })
        except Exception:
            pass
    return fleets


def find_free_web_port(start: int = 9090, count: int = 100) -> int | None:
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
    adapters_dir = sim_dir / "adapters"
    if not adapters_dir.is_dir():
        return {}
    return {
        entry.name: entry
        for entry in sorted(adapters_dir.iterdir())
        if (entry / "scripts" / "run_gazebo_robot.sh").is_file()
    }


def select_adapter(adapters: dict[str, Path], requested: str | None) -> Path:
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
    if requested:
        return select_adapter(adapters, requested)
    return next(iter(adapters.values())) if len(adapters) == 1 else None


def web_port_number(raw: str) -> int:
    try:
        port = int(raw)
    except ValueError:
        raise argparse.ArgumentTypeError(f"'{raw}' is not a port number")
    if not 1 <= port <= 65535:
        raise argparse.ArgumentTypeError(f"port {port} is outside 1..65535")
    return port


def probe_nvidia_gpu() -> str:
    try:
        proc = subprocess.run(
            ["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"],
            capture_output=True, text=True, check=False, timeout=10,
        )
        if proc.returncode == 0 and proc.stdout.strip():
            return proc.stdout.strip().splitlines()[0]
    except Exception:
        pass
    return ""


def resolve_robot_query(query: str, robots: list[dict]) -> dict | None:
    q = query.strip().lower()
    if not q:
        return None
    for r in robots:
        if q == r["stem"].lower() or q in [p.lower() for p in r["adapter_profiles"]]:
            return r
    alias_stem = ROBOT_ALIASES.get(q)
    if alias_stem is not None:
        for r in robots:
            if r["stem"] == alias_stem:
                return r
    matches = [r for r in robots if q in r["stem"].lower() or any(q in p.lower() for p in r["adapter_profiles"])]
    if len(matches) == 1:
        return matches[0]
    if len(matches) > 1:
        raise AmbiguousQueryError("robot", query, [m["stem"] for m in matches])
    return None


def resolve_world_query(query: str, worlds: list[dict]) -> dict | None:
    q = query.strip().lower()
    if not q:
        return None
    for w in worlds:
        rel_l = w["rel_path"].lower()
        if q == rel_l or q == f"worlds/{rel_l}":
            return w
    exact_stem = [w for w in worlds if q == w["stem"].lower() or q == f"{w['stem']}.sdf".lower()]
    if len(exact_stem) == 1:
        return exact_stem[0]
    if len(exact_stem) > 1:
        raise AmbiguousQueryError("world", query, [w["rel_path"] for w in exact_stem])
    alias_rel = WORLD_ALIASES.get(q)
    if alias_rel is not None:
        for w in worlds:
            if w["rel_path"] == alias_rel:
                return w
    matches = [w for w in worlds if q in w["stem"].lower() or q in w["rel_path"].lower()]
    if len(matches) == 1:
        return matches[0]
    if len(matches) > 1:
        raise AmbiguousQueryError("world", query, [m["rel_path"] for m in matches])
    return None


def interactive_menu(robots: list[dict], worlds: list[dict], fleets: list[dict], gpu_name: str, free_port: int | None) -> dict:
    ops = _load_cli_ops()
    if ops is None:
        raise SystemExit("[sim_launcher] REFUSED: interactive menu requires scripts/lib/sim_cli_ops.py")
    return ops.interactive_menu(robots, worlds, fleets, gpu_name, free_port, pick_index)


def _discover_wrist_camera_choices() -> list[str]:
    reg_path = MODELS_DIR / "common" / "sensor_registry.yaml"
    if yaml is not None and reg_path.is_file():
        try:
            doc = yaml.safe_load(reg_path.read_text(encoding="utf-8")) or {}
            cams = doc.get("depth_cameras") if isinstance(doc.get("depth_cameras"), dict) else {}
            out: list[str] = []
            for canon, spec in cams.items():
                if not isinstance(spec, dict) or not spec.get("swappable_wrist"):
                    continue
                out.append(str(canon))
                for alias in spec.get("aliases") or []:
                    tok = str(alias).strip().lower()
                    if tok and tok not in out:
                        out.append(tok)
            if out:
                return out
        except Exception:
            pass
    return ["realsense_d435", "d435", "orbbec_gemini_336", "gemini_336", "gemini336"]


def _build_launch_parser(free_port: int | None, prog: str = "sim.sh") -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog=prog,
        description=(
            "Unified Gazebo Jetty simulator CLI (subcommands: up, manual, doctor, sensor, down, list).\n"
            "Legacy flags (e.g. ./sim.sh --robot ... --world ...) remain fully supported."
        ),
        epilog=(
            "Subcommands:\n"
            "  ./sim.sh up --robot <name> --world <name> [--realism ideal|realistic|harsh] [--gui] [--ros2]\n"
            "  ./sim.sh manual --robot <name> --world <name> [--adapter <name>] [--realism ...] [--save-config-back]\n"
            "  ./sim.sh doctor                      Check Docker, GPU, OGRE2, vcan, image, ports, and maps\n"
            "  ./sim.sh sensor <status|unplug|replug> ...  Toggle live IMU, LiDAR, depth, camera, or wheels\n"
            "  ./sim.sh down --slot <N> | --run-id <id> | --container <name>  Stop a targeted simulator slot\n"
            "  ./sim.sh list [robots|worlds|fleets|presets]  List available models, worlds, fleets, presets\n"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--robot", "-r", default=None, help="Robot model stem or alias (e.g. lifter, trolley, arm, dual, generic)")
    parser.add_argument("--world", "-w", default=None, help="World name, alias (dynamic, jetty, warehouse, pick, calib, corridor), or SDF path")
    parser.add_argument("--fleet", "-f", default=None, help="Path or name of fleet.yaml configuration")
    parser.add_argument("--image", default=None, help="Simulator Docker image tag (default: $GAZEBO_SIM_IMAGE or gazebo_sim:local)")
    parser.add_argument("--port", "-p", type=web_port_number, default=None, help=f"Web UI port (default: first free from 9090; now {free_port})")
    parser.add_argument("--adapter", default=os.environ.get("GAZEBO_SIM_ADAPTER"), help="Client adapter folder under adapters/ (auto-discovered)")
    parser.add_argument("--sim-only", action="store_true", help="Launch standalone Gazebo 3D simulation only (no client app)")
    parser.add_argument("--ros2", action="store_true", help="Standard ROS 2 mode (/clock, /odom, /scan, /imu, /cmd_vel, /tf)")
    parser.add_argument("--transport", choices=["gzs1", "ros2", "both"], default=None, help="Transport mode: gzs1, ros2, or both")
    parser.add_argument("--ros-domain-id", type=int, default=None, help="ROS_DOMAIN_ID for --ros2 / --transport ros2|both")
    parser.add_argument("--realism", choices=sorted(REALISM_MAP.keys()), default=None, help="Realism preset: ideal/nominal, realistic/standard, harsh/field/high")
    parser.add_argument("--headless", action="store_true", help="Run simulation headless with OGRE2 --headless-rendering")
    parser.add_argument("--gui", action="store_true", help="Open Gazebo 3D GUI window")
    parser.add_argument("--gpu", choices=["auto", "nvidia", "cpu"], default="auto", help="GPU acceleration mode (default: auto)")
    parser.add_argument("--gpu-runtime", choices=["auto", "gpus", "runtime"], default=None, help="Docker GPU mode: auto, gpus (--gpus all), runtime (--runtime=nvidia)")
    parser.add_argument("--lidar-backend", choices=["auto", "gpu_lidar", "swept"], default=None, help="2D LiDAR backend: auto (gpu_lidar on GPU), gpu_lidar, or swept")
    parser.add_argument("--wrist-camera", choices=_discover_wrist_camera_choices(), default=None, help="Swappable TB3 wrist camera from models/common/sensor_registry.yaml")
    parser.add_argument("--list-robots", "--list-models", action="store_true", help="List detected 3D robot models")
    parser.add_argument("--list-worlds", action="store_true", help="List detected simulation worlds")
    parser.add_argument("--list-fleets", action="store_true", help="List detected fleet configs")
    parser.add_argument("--doctor", action="store_true", help="Run preflight checks (Docker, GPU, OGRE2, vcan, image, ports)")
    parser.add_argument("--dry-run", action="store_true", help="Validate configuration, resolve paths, print launch commands and exit")
    return parser


def _resolve_robot_and_world(
    args: argparse.Namespace, robots: list[dict], worlds: list[dict]
) -> tuple[str | None, str | None, int]:
    r_query = args.robot or "dual_lidar_amr"
    try:
        r_match = resolve_robot_query(r_query, robots)
    except AmbiguousQueryError as exc:
        print(
            f"[sim_launcher] REFUSED: ambiguous --robot '{exc.query}'; matches: {', '.join(exc.candidates)}. "
            "Pass a full model stem or alias (use --list-robots to see all).",
            file=sys.stderr,
        )
        return None, None, 2
    if r_match is not None:
        resolved_robot = r_match["stem"]
    elif robots:
        candidates = sorted({r["stem"] for r in robots} | {p for r in robots for p in r["adapter_profiles"]} | set(ROBOT_ALIASES))
        close = difflib.get_close_matches(r_query.strip().lower(), candidates, n=3, cutoff=0.45)
        hint = f" Did you mean: {', '.join(close)}?" if close else ""
        print(f"[sim_launcher] REFUSED: unknown robot '{r_query}'.{hint} Use --list-robots to see available models.", file=sys.stderr)
        return None, None, 2
    else:
        resolved_robot = r_query

    w_query = args.world or "warehouse/dynamic_logistics_warehouse.sdf"
    w_path = Path(w_query)
    if w_query in IMAGE_BAKED_WORLDS:
        world_arg = w_query
    elif w_path.is_absolute() or w_path.is_file():
        if not w_path.is_file():
            print(f"[sim_launcher] REFUSED: world file '{w_query}' not found", file=sys.stderr)
            return None, None, 2
        world_arg = str(w_path.resolve())
    else:
        try:
            w_match = resolve_world_query(w_query, worlds)
        except AmbiguousQueryError as exc:
            print(
                f"[sim_launcher] REFUSED: ambiguous --world '{exc.query}'; matches: {', '.join(exc.candidates)}. "
                "Pass a more specific name or path (use --list-worlds to see all).",
                file=sys.stderr,
            )
            return None, None, 2
        if w_match is not None:
            world_arg = f"worlds/{w_match['rel_path']}"
        elif worlds:
            candidates = sorted({w["stem"] for w in worlds} | {w["rel_path"] for w in worlds} | set(WORLD_ALIASES))
            close = difflib.get_close_matches(w_query.strip().lower(), candidates, n=3, cutoff=0.45)
            hint = f" Did you mean: {', '.join(close)}?" if close else ""
            print(f"[sim_launcher] REFUSED: unknown world '{w_query}'.{hint} Use --list-worlds to see available worlds.", file=sys.stderr)
            return None, None, 2
        else:
            world_arg = f"worlds/{w_query}"
    return resolved_robot, world_arg, 0


def _handle_subcommand_dispatch(subcmd: str, rest: list[str], free_port: int | None) -> int | None:
    if subcmd == "sensor":
        sensor_py = SCRIPT_DIR / "sensor_switch.py"
        os.execv(sys.executable, [sys.executable, "-B", str(sensor_py), *rest])
        return 0
    ops = _load_cli_ops()
    if subcmd == "down":
        p = argparse.ArgumentParser(
            prog="sim.sh down",
            description="Stop and remove targeted simulator containers, owned/dead relays, and their temp dirs.",
        )
        p.add_argument("--all", action="store_true", help="Also include stopped/exited simulator containers")
        p.add_argument("--container", default=None, help="Remove only a specific simulator container name or ID prefix")
        p.add_argument("--run-id", default=None, help="Remove only simulator container(s) matching gazebo_sim_run_id=<id>")
        p.add_argument("--slot", type=int, default=None, help="Remove only simulator container(s) matching gazebo_sim_slot=<N>")
        p.add_argument("--all-slots", action="store_true", help="Target all simulator slots on this host (requires --force)")
        p.add_argument("--force", action="store_true", help="Confirm host-wide teardown when paired with --all-slots")
        p.add_argument("--dry-run", action="store_true", help="Show what would be removed without stopping anything")
        dargs = p.parse_args(rest)
        if ops is None:
            raise SystemExit("[sim_launcher] ERROR: scripts/lib/sim_cli_ops.py not found")
        return ops.run_down(
            include_all=dargs.all,
            container_name=dargs.container,
            run_id=dargs.run_id,
            slot=dargs.slot,
            all_slots=dargs.all_slots,
            force=dargs.force,
            dry_run=dargs.dry_run,
        )
    if subcmd == "doctor":
        p = argparse.ArgumentParser(prog="sim.sh doctor", description="Preflight check for Docker, GPU, OGRE2, vcan, image, ports, and maps.")
        p.add_argument("--image", default=None, help="Simulator Docker image tag to inspect")
        p.add_argument("--gpu-runtime", choices=["auto", "gpus", "runtime"], default="auto", help="Docker GPU runtime mode to probe")
        p.add_argument("--adapter", default=os.environ.get("GAZEBO_SIM_ADAPTER"))
        p.add_argument("--slot", type=int, default=int(os.environ.get("BUILDPOOL_SIM_SLOT", "0") or "0"),
                       help="Simulator slot index whose GZS1 ports to inspect (default: BUILDPOOL_SIM_SLOT or 0)")
        dargs = p.parse_args(rest)
        _require_yaml()
        adapters = discover_adapters(SIM_DIR)
        img = dargs.image or os.environ.get("GAZEBO_SIM_IMAGE") or "gazebo_sim:local"
        return ops.run_doctor(
            SIM_DIR, discover_robots(SIM_DIR, adapter_if_unambiguous(adapters, dargs.adapter)),
            discover_worlds(SIM_DIR), discover_fleets(SIM_DIR), adapters, probe_nvidia_gpu(), img, free_port,
            gpu_runtime=dargs.gpu_runtime, slot=dargs.slot,
        )
    if subcmd == "list":
        p = argparse.ArgumentParser(prog="sim.sh list", description="List available robots, worlds, fleets, presets, and adapters.")
        p.add_argument("section", nargs="?", choices=["all", "robots", "models", "worlds", "fleets", "presets", "adapters"], default="all")
        p.add_argument("--json", action="store_true", help="Emit JSON output")
        p.add_argument("--adapter", default=os.environ.get("GAZEBO_SIM_ADAPTER"))
        largs = p.parse_args(rest)
        _require_yaml()
        adapters = discover_adapters(SIM_DIR)
        return ops.run_list(
            largs.section, largs.json,
            discover_robots(SIM_DIR, adapter_if_unambiguous(adapters, largs.adapter)),
            discover_worlds(SIM_DIR), discover_fleets(SIM_DIR), adapters,
        )
    return None


def main(argv: list[str] | None = None) -> int:
    raw_argv = list(sys.argv[1:] if argv is None else argv)
    free_port = find_free_web_port(9090)

    subcmd = raw_argv[0] if raw_argv and raw_argv[0] in SUBCOMMANDS else None
    if subcmd in ("sensor", "down", "doctor", "list"):
        rc = _handle_subcommand_dispatch(subcmd, raw_argv[1:], free_port)
        return 0 if rc is None else rc

    parse_argv = raw_argv[1:] if subcmd in ("up", "manual") else raw_argv
    parser = _build_launch_parser(free_port, prog=f"sim.sh {subcmd}" if subcmd else "sim.sh")
    args, extra_args = parser.parse_known_args(parse_argv)
    _require_yaml()

    worlds = discover_worlds(SIM_DIR)
    fleets = discover_fleets(SIM_DIR)
    gpu_name = probe_nvidia_gpu()
    adapters = discover_adapters(SIM_DIR)
    ops = _load_cli_ops()

    listing_adapter = adapter_if_unambiguous(adapters, args.adapter)
    if args.doctor:
        img = args.image or os.environ.get("GAZEBO_SIM_IMAGE") or "gazebo_sim:local"
        doc_slot = args.slot if getattr(args, "slot", None) is not None else int(os.environ.get("BUILDPOOL_SIM_SLOT", "0") or "0")
        return ops.run_doctor(
            SIM_DIR, discover_robots(SIM_DIR, listing_adapter), worlds, fleets, adapters, gpu_name, img, free_port,
            gpu_runtime=args.gpu_runtime or "auto", slot=doc_slot,
        )
    if args.list_robots:
        robots_list = discover_robots(SIM_DIR, listing_adapter)
        if ops is not None:
            ops.print_robots_table(robots_list)
        else:
            for r in robots_list:
                print(r["stem"])
        return 0
    if args.list_worlds:
        ops.print_worlds_table(worlds)
        return 0
    if args.list_fleets:
        ops.print_fleets_table(fleets)
        return 0

    if args.ros2:
        args.sim_only = True
        if args.transport is None:
            args.transport = "ros2"

    resolved_robot = "dual_lidar_amr"
    world_arg_for_cmd = "worlds/warehouse/dynamic_logistics_warehouse.sdf"
    resolved_fleet = None

    if subcmd is None and args.robot is None and args.world is None and args.fleet is None and not args.sim_only and not args.headless and not args.dry_run:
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
        sel_world = selection.get("world", "warehouse/dynamic_logistics_warehouse.sdf")
        world_arg_for_cmd = sel_world if Path(sel_world).is_absolute() else f"worlds/{sel_world}"
        resolved_fleet = selection.get("fleet")
        mode, gpu, web_port = selection["mode"], selection["gpu"], selection["port"]
        adapter_dir = select_adapter(adapters, args.adapter) if target in ("fleet", "adapter") else None
        robots = discover_robots(SIM_DIR, adapter_dir)
    else:
        if subcmd == "manual":
            target = "manual"
            mode = "gui" if args.gui else ("headless" if args.headless else ("gui" if os.environ.get("DISPLAY") else "headless"))
        elif subcmd == "up":
            target = "fleet_standalone" if (args.fleet and not args.adapter) else (
                "fleet" if args.fleet else ("adapter" if (args.adapter and not args.sim_only and not args.ros2) else "standalone")
            )
            mode = "gui" if args.gui else "headless"
        else:
            target = (
                "fleet_standalone" if (args.fleet and args.sim_only)
                else ("fleet" if args.fleet else ("standalone" if args.sim_only else "adapter"))
            )
            mode = "headless" if args.headless else "gui"

        gpu = args.gpu
        web_port = args.port if args.port is not None else free_port
        adapter_dir = select_adapter(adapters, args.adapter) if target in ("fleet", "adapter", "manual") else None
        robots = discover_robots(SIM_DIR, adapter_dir)

        if target in ("fleet", "fleet_standalone"):
            f_matches = [f for f in fleets if args.fleet.lower() in f["filename"].lower() or args.fleet == f["rel_path"]]
            resolved_fleet = f_matches[0]["full_path"] if f_matches else args.fleet
        else:
            resolved_robot, world_arg_for_cmd, rrc = _resolve_robot_and_world(args, robots, worlds)
            if rrc != 0 or resolved_robot is None or world_arg_for_cmd is None:
                return rrc or 2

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
    if target in ("adapter", "manual"):
        if web_port is None:
            print("[sim_launcher] REFUSED: no free web port in 9090..9189 on 127.0.0.1; stop a running page or pass --port", file=sys.stderr)
            return 2
        if not web_port_is_free(web_port):
            print(f"[sim_launcher] REFUSED: web port {web_port} is already in use on 127.0.0.1", file=sys.stderr)
            return 2

    canon_realism = REALISM_MAP[args.realism] if args.realism else None
    print(f"\n{BOLD}>>> Launching Gazebo Simulation:{RESET}")
    if target == "fleet_standalone":
        print(f"  {CYAN}Target:{RESET}   Standalone Multi-Robot Fleet Simulator (No client app)")
        print(f"  {CYAN}Fleet:{RESET}    {resolved_fleet}\n  {CYAN}Mode:{RESET}     {mode}\n  {CYAN}GPU:{RESET}      {gpu}")
        cmd = ["bash", str(SIM_DIR / "scripts" / "run_gazebo_sim.sh"), "--fleet", str(resolved_fleet), "--gpu", gpu, f"--{mode}"]
    elif target == "fleet":
        print(f"  {CYAN}Target:{RESET}   Multi-Robot Fleet Convoy\n  {CYAN}Fleet:{RESET}    {resolved_fleet}\n  {CYAN}GPU:{RESET}      {gpu}")
        cmd = ["bash", str(adapter_dir / "scripts" / "run_gazebo_fleet.sh"), "--fleet", str(resolved_fleet), "--gpu", gpu, f"--{mode}"]
    elif target in ("adapter", "manual"):
        label = "Manual 2-Terminal Workflow (Terminal 1: Simulator)" if target == "manual" else "Full Robot + Client Web UI"
        print(f"  {CYAN}Target:{RESET}   {label}")
        print(f"  {CYAN}Robot:{RESET}    {resolved_robot} (profile: {chosen_profile})\n  {CYAN}World:{RESET}    {world_arg_for_cmd}")
        print(f"  {CYAN}Web Port:{RESET} {web_port}\n  {CYAN}Mode:{RESET}     {mode}\n  {CYAN}GPU:{RESET}      {gpu} {DIM}({gpu_name or 'CPU fallback'}){RESET}")
        cmd = [
            "bash", str(adapter_dir / "scripts" / "run_gazebo_robot.sh"),
            *(["--manual"] if target == "manual" else []),
            "--robot", chosen_profile, "--world", world_arg_for_cmd, "--port", str(web_port), "--gpu", gpu, f"--{mode}",
        ]
    else:
        print(f"  {CYAN}Target:{RESET}   Standalone 3D Simulator (No client app)")
        print(f"  {CYAN}Robot:{RESET}    {resolved_robot}\n  {CYAN}World:{RESET}    {world_arg_for_cmd}\n  {CYAN}Mode:{RESET}     {mode}\n  {CYAN}GPU:{RESET}      {gpu}")
        hint_dirs = [adapter_dir] if adapter_dir is not None else (
            sorted(p for p in (SIM_DIR / "adapters").iterdir() if p.is_dir()) if (SIM_DIR / "adapters").is_dir() else []
        )
        for hdir in hint_dirs:
            hint_script = hdir / "scripts" / "print_manual_hint.py"
            if hint_script.is_file():
                hint = subprocess.run([sys.executable, "-B", str(hint_script), chosen_profile, SIM_DIR.name], capture_output=True, text=True, check=False)
                if hint.returncode == 0 and hint.stdout.strip():
                    print(hint.stdout.rstrip())
        cmd = ["bash", str(SIM_DIR / "scripts" / "run_gazebo_sim.sh"), "--robot", resolved_robot, "--world", world_arg_for_cmd, "--gpu", gpu, f"--{mode}"]

    if args.transport and target in ("standalone", "fleet_standalone"):
        cmd.extend(["--transport", args.transport])
    if args.ros_domain_id is not None and target in ("standalone", "fleet_standalone"):
        cmd.extend(["--ros-domain-id", str(args.ros_domain_id)])
    if canon_realism:
        if target in ("standalone", "fleet_standalone", "fleet", "adapter", "manual"):
            cmd.extend(["--realism", canon_realism])
        else:
            os.environ["GAZEBO_SIM_REALISM"] = canon_realism
    if args.gpu_runtime:
        cmd.extend(["--gpu-runtime", args.gpu_runtime])
    if args.lidar_backend:
        cmd.extend(["--lidar-backend", args.lidar_backend])
    if args.wrist_camera:
        cmd.extend(["--wrist-camera", args.wrist_camera])
    if args.image:
        cmd.extend(["--image", args.image])
    if args.dry_run:
        cmd.append("--dry-run")
    if extra_args:
        cmd.extend(extra_args)

    print(flush=True)
    os.execv("/bin/bash", ["bash", "-c", 'exec "$@"', "_"] + cmd)
    return 0


if __name__ == "__main__":
    sys.exit(main())
