#!/usr/bin/env python3
"""Live motor-drive fault injection CLI for a running robot-gz-sim instance.

Injects or clears motor-drive faults while Gazebo and any connected client keep
running, matching DiffDriveFidelityPlugin's runtime hooks via ROS 2 parameters
(--mode ros2, default) or Gazebo transport topics (--mode gz, or --mode auto):

    python3 scripts/runtime/drive_fault_switch.py --container <id> status
    python3 scripts/runtime/drive_fault_switch.py --container <id> voltage-sag 12.5
    python3 scripts/runtime/drive_fault_switch.py --container <id> voltage-clear
    python3 scripts/runtime/drive_fault_switch.py --container <id> encoder-dropout on
    python3 scripts/runtime/drive_fault_switch.py --container <id> overtemp-stop on
    python3 scripts/runtime/drive_fault_switch.py --container <id> clear-all

Always reads /proc/<pid>/environ for RMW/Zenoh settings, exports ROS_HOME, and
passes --no-daemon to every ros2 CLI call so rmw_zenoh_cpp is never shadowed.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shlex
import shutil
import subprocess
import sys
import time
from typing import Any, Callable, Optional, Sequence

BRIDGE_NODE_BASENAME = "gazebo_sim_link_bridge_node"
DEFAULT_GZ_FAULT_TOPIC = "/gazebo_sim/fault/wheel"
MAX_FAULT_DURATION_S = 86400.0

PARAM_VOLTAGE_SAG_V = "fault_voltage_sag_v"
PARAM_ENCODER_DROPOUT = "fault_encoder_dropout"
PARAM_OVERTEMP_STOP = "fault_overtemp_stop"

DRIVE_FAULT_PARAMS: tuple[str, ...] = (
    PARAM_VOLTAGE_SAG_V,
    PARAM_ENCODER_DROPOUT,
    PARAM_OVERTEMP_STOP,
)

PROC_ROS_ENV_KEYS: tuple[str, ...] = (
    "ROS_DOMAIN_ID",
    "ROS_AUTOMATIC_DISCOVERY_RANGE",
    "ROS_HOME",
    "RMW_IMPLEMENTATION",
    "ZENOH_SESSION_CONFIG_URI",
    "ZENOH_ROUTER_CONFIG_URI",
    "ZENOH_CONFIG",
)

_CONTAINER_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,127}$")
_GZ_TOPIC_RE = re.compile(r"^/[A-Za-z0-9_./-]+$")

_ROS_ENV_PREAMBLE = (
    "set -e; "
    "export ROS_DOMAIN_ID=\"${ROS_DOMAIN_ID:-77}\"; "
    "export ROS_AUTOMATIC_DISCOVERY_RANGE=\"${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}\"; "
    "export ROS_HOME=\"${ROS_HOME:-/tmp/gazebo_ros_home}\"; "
    "_bpid=$(pgrep -f gazebo_sim_link_bridge_node 2>/dev/null | head -n1 || true); "
    "if [ -n \"$_bpid\" ] && [ -r \"/proc/$_bpid/environ\" ]; then "
    "while IFS= read -r -d '' _kv; do "
    "case \"$_kv\" in "
    "ROS_DOMAIN_ID=*|ROS_AUTOMATIC_DISCOVERY_RANGE=*|ROS_HOME=*|RMW_IMPLEMENTATION=*|"
    "ZENOH_SESSION_CONFIG_URI=*|ZENOH_ROUTER_CONFIG_URI=*|ZENOH_CONFIG=*) export \"$_kv\" ;; "
    "esac; done < \"/proc/$_bpid/environ\"; fi; "
    "for _s in /opt/ros/*/setup.bash; do [ -f \"$_s\" ] && source \"$_s\" >/dev/null 2>&1; break; done; "
    "if [ -n \"${GAZEBO_SIM_WS_SETUP:-}\" ] && [ -f \"${GAZEBO_SIM_WS_SETUP}\" ]; then "
    "source \"${GAZEBO_SIM_WS_SETUP}\" >/dev/null 2>&1; "
    "elif [ -f /opt/gazebo_sim_ws/install/setup.bash ]; then "
    "source /opt/gazebo_sim_ws/install/setup.bash >/dev/null 2>&1; "
    "elif [ -f /opt/gazebo_sim/ros2_ws/install/setup.bash ]; then "
    "source /opt/gazebo_sim/ros2_ws/install/setup.bash >/dev/null 2>&1; fi; "
)

_GZ_ENV_PREAMBLE = (
    "set -e; "
    "export ROS_HOME=\"${ROS_HOME:-/tmp/gazebo_ros_home}\"; "
    "_gpid=$(pgrep -f 'gz sim|gazebo_sim_link_bridge_node' 2>/dev/null | head -n1 || true); "
    "if [ -n \"$_gpid\" ] && [ -r \"/proc/$_gpid/environ\" ]; then "
    "while IFS= read -r -d '' _kv; do "
    "case \"$_kv\" in "
    "GZ_PARTITION=*|GZ_IP=*|GZ_RELAY=*|GZ_SIM_RESOURCE_PATH=*|ROS_HOME=*) export \"$_kv\" ;; "
    "esac; done < \"/proc/$_gpid/environ\"; fi; "
    "for _s in /opt/ros/*/setup.bash; do [ -f \"$_s\" ] && source \"$_s\" >/dev/null 2>&1; break; done; "
)


class DriveFaultError(RuntimeError):
    """Raised when validation, target discovery, or fault injection fails."""


RunnerFn = Callable[[list[str]], subprocess.CompletedProcess[str]]


def _default_runner(cmd: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, capture_output=True, text=True, check=False)


def extract_proc_ros_env(environ_bytes: bytes) -> dict[str, str]:
    """Parse NUL-delimited /proc/<pid>/environ bytes for ROS 2 / Zenoh keys."""
    extracted: dict[str, str] = {}
    allowed = set(PROC_ROS_ENV_KEYS)
    for raw_entry in environ_bytes.split(b"\x00"):
        if not raw_entry or b"=" not in raw_entry:
            continue
        k_bytes, v_bytes = raw_entry.split(b"=", 1)
        key = k_bytes.decode("utf-8", errors="ignore")
        if key in allowed:
            extracted[key] = v_bytes.decode("utf-8", errors="ignore")
    return extracted


def validate_container_id(container: str) -> str:
    """Validate an exact Docker container ID or name (no empty strings or wildcards)."""
    stripped = container.strip()
    if not stripped:
        raise DriveFaultError("--container cannot be empty")
    if stripped != container or not _CONTAINER_NAME_RE.match(stripped):
        raise DriveFaultError(
            f"invalid --container '{container}' (expected exact container ID or name without wildcards/spaces)"
        )
    return stripped


def validate_voltage_sag_v(raw_value: str | float) -> float:
    """Parse and validate a finite, non-negative voltage sag value in volts."""
    try:
        volts = float(raw_value)
    except (TypeError, ValueError) as exc:
        raise DriveFaultError(f"invalid voltage sag '{raw_value}' (expected finite number >= 0)") from exc
    if not math.isfinite(volts) or volts < 0.0:
        raise DriveFaultError(f"invalid voltage sag '{raw_value}' (must be finite and >= 0.0 V)")
    return volts


def validate_duration_s(duration_s: Optional[float]) -> Optional[float]:
    if duration_s is None:
        return None
    if not math.isfinite(duration_s) or duration_s < 0.0 or duration_s > MAX_FAULT_DURATION_S:
        raise DriveFaultError(
            f"invalid --duration '{duration_s}' (must be finite in [0.0, {MAX_FAULT_DURATION_S}])"
        )
    return float(duration_s)


def parse_on_off(raw: str) -> bool:
    key = raw.strip().lower()
    if key == "on":
        return True
    if key == "off":
        return False
    raise DriveFaultError(f"expected 'on' or 'off', got '{raw}'")


def validate_gz_topic(topic: str) -> str:
    cleaned = topic.strip()
    if not cleaned or not _GZ_TOPIC_RE.match(cleaned):
        raise DriveFaultError(f"invalid Gazebo topic '{topic}'")
    return cleaned


def in_simulator_environment() -> bool:
    return os.path.isdir("/opt/ros") and (
        os.path.isfile("/opt/gazebo_sim_ws/install/setup.bash")
        or os.path.isfile("/opt/gazebo_sim/ros2_ws/install/setup.bash")
    )


def discover_sim_container(runner: RunnerFn = _default_runner) -> str:
    docker = shutil.which("docker")
    if not docker:
        raise DriveFaultError("ros2 is not available locally and docker was not found in PATH")
    proc = runner([docker, "ps", "--format", "{{.Names}}\t{{.Image}}"])
    if proc.returncode != 0:
        raise DriveFaultError(f"docker ps failed: {(proc.stderr or proc.stdout).strip()}")

    matches: list[str] = []
    for line in proc.stdout.splitlines():
        if "\t" not in line:
            continue
        cname, image = line.split("\t", 1)
        cname = cname.strip()
        image_l = image.strip().lower()
        name_l = cname.lower()
        if "gazebo_sim" in image_l or "gazebo_sim" in name_l or "gazebo-sim" in name_l:
            matches.append(cname)

    if len(matches) == 1:
        return validate_container_id(matches[0])
    if not matches:
        raise DriveFaultError(
            "no running gazebo_sim container found (pass --container <id_or_name> to specify one)"
        )
    raise DriveFaultError(
        f"multiple running gazebo_sim containers found ({', '.join(matches)}); "
        "pass --container <id_or_name> to choose one"
    )


def build_ros_exec_cmd(shell_cmd: str, container: Optional[str]) -> list[str]:
    full = _ROS_ENV_PREAMBLE + shell_cmd
    if container is not None:
        cid = validate_container_id(container)
        return ["docker", "exec", cid, "bash", "-lc", full]
    return ["bash", "-lc", full]


def build_gz_exec_cmd(shell_cmd: str, container: Optional[str]) -> list[str]:
    full = _GZ_ENV_PREAMBLE + shell_cmd
    if container is not None:
        cid = validate_container_id(container)
        return ["docker", "exec", cid, "bash", "-lc", full]
    return ["bash", "-lc", full]


def run_cmd(cmd: list[str], runner: RunnerFn = _default_runner, label: str = "command") -> str:
    proc = runner(cmd)
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout).strip()
        raise DriveFaultError(f"{label} failed (rc={proc.returncode}): {detail}")
    return proc.stdout


def discover_bridge_node(
    container: Optional[str],
    robot: Optional[str] = None,
    runner: RunnerFn = _default_runner,
) -> str:
    if robot is not None:
        ns = robot.strip().strip("/")
        if not ns:
            raise DriveFaultError("--robot cannot be empty")
        return f"/{ns}/{BRIDGE_NODE_BASENAME}"

    cmd = build_ros_exec_cmd("ros2 node list --no-daemon", container)
    out = run_cmd(cmd, runner=runner, label="ROS node discovery")
    candidates = [
        line.strip()
        for line in out.splitlines()
        if line.strip().endswith("/" + BRIDGE_NODE_BASENAME) or line.strip() == BRIDGE_NODE_BASENAME
    ]
    unique = list(dict.fromkeys(candidates))
    if len(unique) == 1:
        return unique[0]
    if not unique:
        raise DriveFaultError(
            f"no running {BRIDGE_NODE_BASENAME} found in ROS graph "
            "(is the simulator running? Pass --node <fqn> to override)"
        )
    raise DriveFaultError(
        f"multiple bridge nodes found ({', '.join(unique)}); "
        "pass --robot <name> or --node <fqn> to select one"
    )


def parse_drive_fault_dump(dump_text: str) -> dict[str, Any]:
    """Parse ros2 param dump output for motor-drive fault parameters."""
    parsed: dict[str, Any] = {}
    float_pat = re.compile(r"^\s*(fault_voltage_sag_v)\s*:\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)\s*$")
    bool_pat = re.compile(r"^\s*(fault_encoder_dropout|fault_overtemp_stop)\s*:\s*(true|false)\s*$", re.IGNORECASE)
    for line in dump_text.splitlines():
        mf = float_pat.match(line)
        if mf:
            parsed[mf.group(1)] = float(mf.group(2))
            continue
        mb = bool_pat.match(line)
        if mb:
            parsed[mb.group(1)] = mb.group(2).lower() == "true"
    return parsed


def build_ros_param_set_shell(node: str, updates: dict[str, Any]) -> str:
    q_node = shlex.quote(node)
    parts: list[str] = []
    for pname, value in updates.items():
        if isinstance(value, bool):
            val_str = "true" if value else "false"
        elif isinstance(value, (int, float)):
            val_str = f"{float(value):.6g}"
        else:
            val_str = str(value)
        parts.append(f"ros2 param set --no-daemon {q_node} {shlex.quote(pname)} {shlex.quote(val_str)}")
    return " && ".join(parts)


def build_ros_param_dump_shell(node: str) -> str:
    return f"ros2 param dump --no-daemon {shlex.quote(node)}"


def resolve_gz_fault_topic(gz_topic: Optional[str], robot: Optional[str]) -> str:
    if gz_topic is not None:
        return validate_gz_topic(gz_topic)
    if robot is not None:
        ns = robot.strip().strip("/")
        if not ns:
            raise DriveFaultError("--robot cannot be empty")
        return validate_gz_topic(f"/{ns}{DEFAULT_GZ_FAULT_TOPIC}")
    return DEFAULT_GZ_FAULT_TOPIC


def build_gz_topic_shells(
    action: str,
    gz_topic: str,
    *,
    volts: Optional[float] = None,
    enabled: Optional[bool] = None,
    duration_s: float = 0.0,
    gz_voltage_sag_topic: Optional[str] = None,
) -> list[str]:
    """Build gz topic publish commands matching DiffDriveFidelityPlugin::onWheelFault."""
    topic_q = shlex.quote(validate_gz_topic(gz_topic))
    dur_str = f"{duration_s:.6g}"
    shells: list[str] = []

    if action == "voltage-sag":
        assert volts is not None
        if gz_voltage_sag_topic:
            vtopic_q = shlex.quote(validate_gz_topic(gz_voltage_sag_topic))
            shells.append(f"gz topic -t {vtopic_q} -m gz.msgs.StringMsg -p {shlex.quote(f'data: \"{volts:.6g}\"')}")
        else:
            payload = f"fault_voltage_sag_v {volts:.6g}" if volts > 0.0 else "fault_voltage_sag_v 0"
            shells.append(f"gz topic -t {topic_q} -m gz.msgs.StringMsg -p {shlex.quote(f'data: \"{payload}\"')}")
    elif action == "voltage-clear":
        if gz_voltage_sag_topic:
            vtopic_q = shlex.quote(validate_gz_topic(gz_voltage_sag_topic))
            shells.append(f"gz topic -t {vtopic_q} -m gz.msgs.StringMsg -p {shlex.quote('data: \"0\"')}")
        else:
            shells.append(f"gz topic -t {topic_q} -m gz.msgs.StringMsg -p {shlex.quote('data: \"fault_voltage_sag_v 0\"')}")
    elif action == "encoder-dropout":
        assert enabled is not None
        payload = "fault_encoder_dropout 1" if enabled else "fault_encoder_dropout 0"
        shells.append(f"gz topic -t {topic_q} -m gz.msgs.StringMsg -p {shlex.quote(f'data: \"{payload}\"')}")
    elif action == "overtemp-stop":
        assert enabled is not None
        payload = "fault_overtemp_stop 1" if enabled else "fault_overtemp_stop 0"
        shells.append(f"gz topic -t {topic_q} -m gz.msgs.StringMsg -p {shlex.quote(f'data: \"{payload}\"')}")
    elif action == "clear-all":
        shells.append(f"gz topic -t {topic_q} -m gz.msgs.StringMsg -p {shlex.quote('data: \"clear_drive_faults\"')}")
        if gz_voltage_sag_topic:
            vtopic_q = shlex.quote(validate_gz_topic(gz_voltage_sag_topic))
            shells.append(f"gz topic -t {vtopic_q} -m gz.msgs.StringMsg -p {shlex.quote('data: \"0\"')}")
    else:
        raise DriveFaultError(f"Gazebo topic mode does not support action '{action}'")
    return shells


def get_drive_fault_status(
    node: str, container: Optional[str], runner: RunnerFn = _default_runner
) -> dict[str, Any]:
    cmd = build_ros_exec_cmd(build_ros_param_dump_shell(node), container)
    out = run_cmd(cmd, runner=runner, label="ROS param dump")
    parsed = parse_drive_fault_dump(out)
    if not parsed:
        raise DriveFaultError(
            f"node '{node}' does not expose drive fault parameters ({', '.join(DRIVE_FAULT_PARAMS)}). "
            "Use --mode gz for Gazebo topic fallback or update the simulator image."
        )
    return {k: parsed[k] for k in DRIVE_FAULT_PARAMS if k in parsed}


def set_drive_fault_params(
    node: str,
    updates: dict[str, Any],
    container: Optional[str],
    runner: RunnerFn = _default_runner,
) -> None:
    if not updates:
        return
    cmd = build_ros_exec_cmd(build_ros_param_set_shell(node, updates), container)
    run_cmd(cmd, runner=runner, label="ROS param set")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="drive_fault_switch.py",
        description=(
            "Inject or clear live motor-drive faults (voltage sag, encoder dropout, "
            "overtemp stop) on a running robot-gz-sim instance."
        ),
    )
    parser.add_argument(
        "--container",
        default=None,
        help="Exact target simulator Docker container ID or name (auto-detected on host; omit with --local).",
    )
    parser.add_argument(
        "--local",
        action="store_true",
        help="Run commands directly in the current environment without docker exec.",
    )
    parser.add_argument(
        "--robot",
        default=None,
        help="Fleet robot namespace (selects /<robot>/gazebo_sim_link_bridge_node).",
    )
    parser.add_argument(
        "--node",
        default=None,
        help="Explicit ROS 2 bridge node name (default: auto-discover gazebo_sim_link_bridge_node).",
    )
    parser.add_argument(
        "--mode",
        choices=("ros2", "gz", "auto"),
        default="ros2",
        help="Fault transport: ros2 params (default), gz topic fallback, or auto (ros2 then gz fallback).",
    )
    parser.add_argument(
        "--gz-topic",
        default=None,
        help=f"Gazebo fault topic for gz fallback mode (default: {DEFAULT_GZ_FAULT_TOPIC}).",
    )
    parser.add_argument(
        "--gz-voltage-sag-topic",
        default=None,
        help="Optional Gazebo gz.msgs.Double topic for continuous voltage sag override in gz mode.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Validate inputs and print planned commands without invoking Docker, ros2, or gz.",
    )
    parser.add_argument(
        "--sim-clock-endpoint",
        default=None,
        help="Optional GZS1 SimClock host:port (e.g. 127.0.0.1:26549) so --duration waits in simulated time.",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Emit machine-readable JSON output.",
    )

    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("status", help="Show current motor-drive fault states.")

    p_vsag = sub.add_parser("voltage-sag", help="Inject bus voltage sag in volts (fault_voltage_sag_v).")
    p_vsag.add_argument("volts", help="Voltage drop magnitude in volts (finite, >= 0.0).")
    p_vsag.add_argument("--duration", type=float, default=None, help="Optional seconds before auto-clearing.")

    sub.add_parser("voltage-clear", help="Clear injected bus voltage sag (fault_voltage_sag_v=0.0).")

    p_enc = sub.add_parser("encoder-dropout", help="Toggle wheel encoder dropout (fault_encoder_dropout).")
    p_enc.add_argument("state", help="Target state: on or off.")
    p_enc.add_argument("--duration", type=float, default=None, help="Optional seconds before auto-clearing (with 'on').")

    p_ot = sub.add_parser("overtemp-stop", help="Toggle motor overtemperature stop (fault_overtemp_stop).")
    p_ot.add_argument("state", help="Target state: on or off.")
    p_ot.add_argument("--duration", type=float, default=None, help="Optional seconds before auto-clearing (with 'on').")

    sub.add_parser("clear-all", help="Clear all active motor-drive faults.")
    return parser


def _reorder_global_flags(argv: Sequence[str]) -> list[str]:
    """Allow global options before or after the subcommand."""
    global_opts: list[str] = []
    rest: list[str] = []
    vflags = {"--container", "--robot", "--node", "--mode", "--gz-topic", "--gz-voltage-sag-topic", "--sim-clock-endpoint"}
    bflags = {"--local", "--dry-run", "--json"}
    i, items = 0, list(argv)
    while i < len(items):
        tok = items[i]
        if tok in bflags or any(tok.startswith(f + "=") for f in vflags):
            global_opts.append(tok)
            i += 1
        elif tok in vflags and i + 1 < len(items):
            global_opts.extend([tok, items[i + 1]])
            i += 2
        else:
            rest.append(tok)
            i += 1
    return global_opts + rest


def _resolve_action_plan(args: argparse.Namespace) -> tuple[dict[str, Any], dict[str, Any], Optional[float], dict[str, Any]]:
    """Validate subcommand inputs and return (ros_updates, clear_updates, duration_s, gz_kwargs)."""
    cmd = args.command
    if cmd == "status":
        return {}, {}, None, {}
    if cmd == "voltage-sag":
        volts = validate_voltage_sag_v(args.volts)
        dur = validate_duration_s(args.duration)
        return {PARAM_VOLTAGE_SAG_V: volts}, {PARAM_VOLTAGE_SAG_V: 0.0}, dur, {"volts": volts}
    if cmd == "voltage-clear":
        return {PARAM_VOLTAGE_SAG_V: 0.0}, {}, None, {}
    if cmd == "encoder-dropout":
        enabled = parse_on_off(args.state)
        dur = validate_duration_s(args.duration)
        if dur is not None and not enabled:
            raise DriveFaultError("--duration is only valid with 'encoder-dropout on'")
        return {PARAM_ENCODER_DROPOUT: enabled}, {PARAM_ENCODER_DROPOUT: False}, dur, {"enabled": enabled}
    if cmd == "overtemp-stop":
        enabled = parse_on_off(args.state)
        dur = validate_duration_s(args.duration)
        if dur is not None and not enabled:
            raise DriveFaultError("--duration is only valid with 'overtemp-stop on'")
        return {PARAM_OVERTEMP_STOP: enabled}, {PARAM_OVERTEMP_STOP: False}, dur, {"enabled": enabled}
    if cmd == "clear-all":
        return (
            {
                PARAM_VOLTAGE_SAG_V: 0.0,
                PARAM_ENCODER_DROPOUT: False,
                PARAM_OVERTEMP_STOP: False,
            },
            {},
            None,
            {},
        )
    raise DriveFaultError(f"unsupported command: {cmd}")


def _resolve_container_and_node(
    args: argparse.Namespace, runner: RunnerFn
) -> tuple[Optional[str], Optional[str]]:
    if args.local and args.container is not None:
        raise DriveFaultError("cannot combine --local with --container")
    if args.container is not None:
        container: Optional[str] = validate_container_id(args.container)
    elif args.local:
        container = None
    elif args.dry_run:
        container = None if in_simulator_environment() else None
    elif in_simulator_environment():
        container = None
    else:
        container = discover_sim_container(runner=runner)

    if args.node is not None:
        node_s = args.node.strip()
        if not node_s:
            raise DriveFaultError("--node cannot be empty")
        return container, node_s
    if args.robot is not None:
        ns = args.robot.strip().strip("/")
        if not ns:
            raise DriveFaultError("--robot cannot be empty")
        return container, f"/{ns}/{BRIDGE_NODE_BASENAME}"
    if args.dry_run or args.mode == "gz":
        return container, f"/{BRIDGE_NODE_BASENAME}"
    return container, discover_bridge_node(container, robot=None, runner=runner)


def _emit_output(payload: dict[str, Any], as_json: bool) -> None:
    if as_json:
        print(json.dumps(payload, indent=2))
        return
    if payload.get("dry_run"):
        print(f"DRY_RUN mode={payload['mode']} command={payload['command']} target={payload.get('target')}")
        for idx, cmd in enumerate(payload.get("commands", []), start=1):
            print(f"  [{idx}] {' '.join(shlex.quote(tok) for tok in cmd)}")
        return
    print(f"Target: {payload.get('target')} (mode={payload['mode']})")
    faults = payload.get("faults")
    if isinstance(faults, dict):
        for key in DRIVE_FAULT_PARAMS:
            if key not in faults:
                continue
            val = faults[key]
            val_str = f"{val:.3f} V" if key == PARAM_VOLTAGE_SAG_V else ("ON" if val else "OFF")
            print(f"  {key:<24} {val_str}")
    elif "published" in payload:
        for item in payload["published"]:
            print(f"  published: {item}")


def main(
    argv: Optional[Sequence[str]] = None,
    runner: RunnerFn = _default_runner,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> int:
    parser = build_parser()
    raw_argv = list(sys.argv[1:] if argv is None else argv)
    args = parser.parse_args(_reorder_global_flags(raw_argv))

    try:
        ros_updates, clear_updates, duration_s, gz_kwargs = _resolve_action_plan(args)
        container, node = _resolve_container_and_node(args, runner=runner)
        gz_topic = resolve_gz_fault_topic(args.gz_topic, args.robot)
        gz_vsag_topic = (
            validate_gz_topic(args.gz_voltage_sag_topic) if args.gz_voltage_sag_topic is not None else None
        )
        where = f"{container}:{node}" if container else str(node)

        if args.dry_run:
            planned_cmds: list[list[str]] = []
            if args.mode in ("ros2", "auto"):
                assert node is not None
                if args.command == "status":
                    planned_cmds.append(build_ros_exec_cmd(build_ros_param_dump_shell(node), container))
                else:
                    planned_cmds.append(build_ros_exec_cmd(build_ros_param_set_shell(node, ros_updates), container))
                    if duration_s is not None and clear_updates:
                        planned_cmds.append(build_ros_exec_cmd(build_ros_param_set_shell(node, clear_updates), container))
            if args.mode in ("gz", "auto") and args.command != "status":
                gz_shells = build_gz_topic_shells(
                    args.command,
                    gz_topic,
                    duration_s=duration_s or 0.0,
                    gz_voltage_sag_topic=gz_vsag_topic,
                    **gz_kwargs,
                )
                for sh in gz_shells:
                    planned_cmds.append(build_gz_exec_cmd(sh, container))
            elif args.mode == "gz" and args.command == "status":
                raise DriveFaultError("status requires ROS 2 parameter mode (--mode ros2); gz topic mode is write-only")

            _emit_output(
                {
                    "dry_run": True,
                    "mode": args.mode,
                    "command": args.command,
                    "container": container,
                    "node": node,
                    "gz_topic": gz_topic,
                    "target": where if args.mode != "gz" else (f"{container}:{gz_topic}" if container else gz_topic),
                    "updates": ros_updates,
                    "duration_s": duration_s,
                    "commands": planned_cmds,
                },
                args.json,
            )
            return 0

        if args.mode == "gz":
            if args.command == "status":
                raise DriveFaultError("status requires ROS 2 parameter mode (--mode ros2); gz topic mode is write-only")
            gz_shells = build_gz_topic_shells(
                args.command,
                gz_topic,
                duration_s=duration_s or 0.0,
                gz_voltage_sag_topic=gz_vsag_topic,
                **gz_kwargs,
            )
            for sh in gz_shells:
                run_cmd(build_gz_exec_cmd(sh, container), runner=runner, label="gz topic publish")
            _emit_output(
                {
                    "dry_run": False,
                    "mode": "gz",
                    "command": args.command,
                    "container": container,
                    "gz_topic": gz_topic,
                    "target": f"{container}:{gz_topic}" if container else gz_topic,
                    "published": gz_shells,
                    "duration_s": duration_s,
                },
                args.json,
            )
            return 0

        # ROS 2 param mode (or auto mode with gz fallback on missing parameters)
        assert node is not None
        if args.command == "status":
            faults = get_drive_fault_status(node, container, runner=runner)
            _emit_output(
                {
                    "dry_run": False,
                    "mode": "ros2",
                    "command": "status",
                    "container": container,
                    "node": node,
                    "target": where,
                    "faults": faults,
                },
                args.json,
            )
            return 0

        try:
            set_drive_fault_params(node, ros_updates, container, runner=runner)
        except DriveFaultError:
            if args.mode != "auto":
                raise
            gz_shells = build_gz_topic_shells(
                args.command,
                gz_topic,
                duration_s=duration_s or 0.0,
                gz_voltage_sag_topic=gz_vsag_topic,
                **gz_kwargs,
            )
            for sh in gz_shells:
                run_cmd(build_gz_exec_cmd(sh, container), runner=runner, label="gz topic fallback")
            _emit_output(
                {
                    "dry_run": False,
                    "mode": "gz_fallback",
                    "command": args.command,
                    "container": container,
                    "gz_topic": gz_topic,
                    "target": f"{container}:{gz_topic}" if container else gz_topic,
                    "published": gz_shells,
                    "duration_s": duration_s,
                },
                args.json,
            )
            return 0

        if duration_s is not None and clear_updates:
            try:
                if args.sim_clock_endpoint and sleep_fn is time.sleep:
                    import os as _os
                    _sdir = _os.path.dirname(_os.path.abspath(__file__))
                    if _sdir not in sys.path:
                        sys.path.insert(0, _sdir)
                    from sim_clock_client import SimClockClient as _SimClockClient
                    with _SimClockClient(args.sim_clock_endpoint) as _clk:
                        _clk.sleep_s(duration_s)
                else:
                    sleep_fn(duration_s)
            except KeyboardInterrupt:
                pass
            finally:
                set_drive_fault_params(node, clear_updates, container, runner=runner)
        faults = get_drive_fault_status(node, container, runner=runner)
        _emit_output(
            {
                "dry_run": False,
                "mode": "ros2",
                "command": args.command,
                "container": container,
                "node": node,
                "target": where,
                "faults": faults,
                "duration_s": duration_s,
            },
            args.json,
        )
        return 0
    except DriveFaultError as exc:
        print(f"[drive_fault_switch] ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
