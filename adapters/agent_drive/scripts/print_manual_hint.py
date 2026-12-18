#!/usr/bin/env python3
"""Print ready-to-copy Terminal 2 and Terminal 3 commands for manual agent_drive simulation.

Supports both:
  1. Legacy 2-arg mode (called by sim_launcher --sim-only):
       print_manual_hint.py <profile_or_model> [repo_name]
  2. Rich --manual-banner mode (called by run_gazebo_robot.sh --manual):
       Prints Terminal 2 Option A (inside dev container), Option B (host docker exec / shell),
       and Terminal 3 live sensor unplug/replug commands (IMU, LiDAR, depth, wheels).
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import re
import shlex
import sys


def _resolve_profile(adapter_dir: Path, query: str) -> str | None:
    cfg_root = adapter_dir / "config"
    if (cfg_root / query / "main.yaml").is_file():
        return query
    robots_dir = adapter_dir / "robots"
    if not robots_dir.is_dir():
        return None
    matches: list[str] = []
    for rf in sorted(robots_dir.glob("*.robot.yaml")):
        text = rf.read_text(encoding="utf-8", errors="replace")
        m = re.search(r"^\s*sim_model\s*:\s*['\"]?([A-Za-z0-9_.-]+)['\"]?", text, re.M)
        if m and m.group(1) == query:
            stem = rf.name[:-len(".robot.yaml")]
            if (cfg_root / stem / "main.yaml").is_file():
                matches.append(stem)
    return matches[0] if matches else None


def _run_legacy_hint(query: str, repo_name: str) -> int:
    if not query:
        return 0
    adapter_dir = Path(__file__).resolve().parent.parent
    sim_dir = adapter_dir.parent.parent
    if not repo_name:
        repo_name = sim_dir.name
    profile = _resolve_profile(adapter_dir, query)
    if not profile:
        return 0

    profile_dir = adapter_dir / "config" / profile
    main_yaml = profile_dir / "main.yaml"
    ws_root = os.environ.get("AGENT_DRIVE_CONTAINER_WORKSPACE", "/root/workspace").rstrip("/")
    cfg_rel = main_yaml.relative_to(sim_dir).as_posix()
    cfg_in_container = f"{ws_root}/{repo_name}/{cfg_rel}"

    tools_dir = profile_dir / "tools"
    if tools_dir.is_dir():
        tools_rel = tools_dir.relative_to(sim_dir).as_posix()
        tools_in_container = f"{ws_root}/{repo_name}/{tools_rel}"
        print(
            f"  Manual client (inside container): "
            f"AGENT_DRIVE_TOOLS_DIR={tools_in_container} "
            f"./build/app/agent_drive_web_live {cfg_in_container} --config-selected"
        )
    else:
        print(
            f"  Manual client (inside container): "
            f"./build/app/agent_drive_web_live {cfg_in_container} --config-selected"
        )
    return 0


def _print_manual_banner(args: argparse.Namespace) -> int:
    stage_dir = args.stage_dir
    cont_stage_dir = args.cont_stage_dir or stage_dir
    cont_env = f"{cont_stage_dir}/env.sh"
    host_env = f"{stage_dir}/env.sh"
    dev_ctr = args.dev_container or "agent_drive"
    sim_ctr = args.sim_container or ""
    sim_sh = f"{args.sim_dir}/sim.sh" if args.sim_dir else "./sim.sh"
    binary = args.binary or "./build/app/agent_drive_web_live"
    port = args.port
    save_note = (
        f"ON (modified UI configs saved back to {args.save_config_dir} on Ctrl+C)"
        if args.save_config_back
        else "OFF (isolated per-run copy; pass --save-config-back to save UI edits)"
    )

    container_one_liner = (
        f"source {shlex.quote(cont_env)} && "
        f'cd "$AGENT_DRIVE_SIM_RUN_DIR" && '
        f'{binary} "$AGENT_DRIVE_SIM_CONFIG" --port=$AGENT_DRIVE_SIM_PORT --config-selected'
    )
    docker_exec_cmd = (
        f"docker exec -it {shlex.quote(dev_ctr)} bash -lc "
        + shlex.quote(
            f"source {shlex.quote(cont_env)} && cd \"$AGENT_DRIVE_SIM_RUN_DIR\" && "
            f"{binary} \"$AGENT_DRIVE_SIM_CONFIG\" --port=$AGENT_DRIVE_SIM_PORT --config-selected"
        )
    )
    host_one_liner = (
        f"source {shlex.quote(host_env)} && "
        f'cd "$AGENT_DRIVE_SIM_RUN_DIR" && '
        f'{binary} "$AGENT_DRIVE_SIM_CONFIG" --port=$AGENT_DRIVE_SIM_PORT --config-selected'
    )

    ctr_flag = f" --container {shlex.quote(sim_ctr)}" if sim_ctr else ""
    bar = "=" * 78
    print(f"\n{bar}")
    print("GAZEBO_MANUAL_READY  (Terminal 1: Simulator Live & Healthy)")
    print(bar)
    print(f"  Robot / Profile:     {args.robot} (profile: {args.profile})")
    print(f"  World / Map:         {args.world} ({args.map_file})")
    print(f"  Live Streams:        {args.streams or 'wheels, IMU, LiDAR'}")
    print(f"  Sim Container:       {sim_ctr or '(auto)'}")
    print(f"  Staged Runtime Dir:  {stage_dir}")
    print(f"  Source Env File:     {host_env}")
    print(f"  UI Config Save-Back: {save_note}")
    print(f"  Web UI URL:          http://127.0.0.1:{port}")
    print(f"  Surviving Logs:      {args.log_dir}")
    print()
    print("TERMINAL 2 — Run agent_drive_web_live (copy-paste 1 line):")
    print("  Option A (inside existing agent_drive dev container):")
    print(f"    {container_one_liner}")
    print("  Option B (from host shell via docker exec):")
    print(f"    {docker_exec_cmd}")
    if not args.dev_container:
        print("  Option B (direct host binary):")
        print(f"    {host_one_liner}")
    if args.has_lift and sim_ctr:
        print(f"  Lift note (--can-lift-deck): can2 is simulator-private; attach Terminal 2 with --network=container:{sim_ctr}")
    print()
    print("TERMINAL 3 — Live Sensor Cable Switch (unplug / replug without restarting):")
    print(f"  Status:       {sim_sh} sensor status{ctr_flag}")
    print(f"  IMU:          {sim_sh} sensor unplug imu{ctr_flag}    | {sim_sh} sensor replug imu{ctr_flag}")
    print(f"  LiDAR:        {sim_sh} sensor unplug lidar_0{ctr_flag} | {sim_sh} sensor replug lidar_0{ctr_flag}")
    print(f"  Depth camera: {sim_sh} sensor unplug depth_0{ctr_flag} | {sim_sh} sensor replug depth_0{ctr_flag}")
    print(f"  Wheels:       {sim_sh} sensor unplug wheels{ctr_flag}  | {sim_sh} sensor replug wheels{ctr_flag}")
    print()
    print("Stop cleanly: Press Ctrl+C in Terminal 1 (removes container, relays, and temp dirs)")
    print(f"{bar}\n", flush=True)
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Print manual Terminal 2 / Terminal 3 commands for agent_drive simulation."
    )
    p.add_argument("--manual-banner", action="store_true", help="Print full manual-mode Terminal 2/3 banner")
    p.add_argument("--robot", default="")
    p.add_argument("--profile", default="")
    p.add_argument("--world", default="")
    p.add_argument("--map-file", default="")
    p.add_argument("--port", default="9090")
    p.add_argument("--stage-dir", default="")
    p.add_argument("--cont-stage-dir", default="")
    p.add_argument("--log-dir", default="")
    p.add_argument("--sim-container", default="")
    p.add_argument("--dev-container", default="")
    p.add_argument("--sim-dir", default="")
    p.add_argument("--agent-drive-root", default="")
    p.add_argument("--binary", default="./build/app/agent_drive_web_live")
    p.add_argument("--streams", default="")
    p.add_argument("--save-config-back", action="store_true")
    p.add_argument("--save-config-dir", default="")
    p.add_argument("--has-depth", action="store_true")
    p.add_argument("--has-cameras", action="store_true")
    p.add_argument("--has-lift", action="store_true")
    p.add_argument("legacy_args", nargs="*", help="Legacy positional: <profile_or_model> [repo_name]")
    return p


def main(argv: list[str]) -> int:
    parser = build_parser()
    args = parser.parse_args(argv[1:])
    if args.manual_banner:
        return _print_manual_banner(args)
    query = args.legacy_args[0].strip() if len(args.legacy_args) >= 1 else ""
    repo_name = args.legacy_args[1].strip() if len(args.legacy_args) >= 2 else ""
    return _run_legacy_hint(query, repo_name)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
