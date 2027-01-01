#!/usr/bin/env python3
"""Runtime sensor cable unplug/replug switch for a running robot-gz-sim instance.

Toggles any simulated sensor/device stream on or off while the simulator and
connected client (e.g. a downstream navigation stack) keep running, without restarting either side:

    python3 scripts/runtime/sensor_switch.py status
    python3 scripts/runtime/sensor_switch.py unplug imu
    python3 scripts/runtime/sensor_switch.py replug imu
    python3 scripts/runtime/sensor_switch.py unplug lidar_0 --duration 5
    python3 scripts/runtime/sensor_switch.py replug --all

Works identically from the host (auto-detecting the running gazebo_sim Docker
container) or directly inside the simulator container.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import time
from typing import Callable, Optional, Sequence

SENSORS: tuple[str, ...] = (
    "imu",
    "lidar_0",
    "lidar_1",
    "depth_0",
    "depth_1",
    "camera_0",
    "camera_1",
    "wheels",
    "arm",
    "gripper",
)

SENSOR_ALIASES: dict[str, str] = {
    "imu": "imu",
    "lidar": "lidar_0",
    "lidar0": "lidar_0",
    "lidar_0": "lidar_0",
    "lidar1": "lidar_1",
    "lidar_1": "lidar_1",
    "depth": "depth_0",
    "depth0": "depth_0",
    "depth_0": "depth_0",
    "depth1": "depth_1",
    "depth_1": "depth_1",
    "cam": "camera_0",
    "cam0": "camera_0",
    "camera": "camera_0",
    "camera0": "camera_0",
    "camera_0": "camera_0",
    "cam1": "camera_1",
    "camera1": "camera_1",
    "camera_1": "camera_1",
    "wheel": "wheels",
    "wheels": "wheels",
    "motor": "wheels",
    "motors": "wheels",
    "drive": "wheels",
    "arm": "arm",
    "gripper": "gripper",
}

PARAM_PREFIX = "unplug_"
BRIDGE_NODE_BASENAME = "gazebo_sim_link_bridge_node"

_ROS_ENV_PREAMBLE = (
    "set -e; "
    "export ROS_DOMAIN_ID=\"${ROS_DOMAIN_ID:-77}\"; "
    "export ROS_AUTOMATIC_DISCOVERY_RANGE=\"${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}\"; "
    "_bpid=$(pgrep -f gazebo_sim_link_bridge_node 2>/dev/null | head -n1 || true); "
    "if [ -n \"$_bpid\" ] && [ -r \"/proc/$_bpid/environ\" ]; then "
    "while IFS= read -r -d '' _kv; do "
    "case \"$_kv\" in "
    "ROS_DOMAIN_ID=*|ROS_AUTOMATIC_DISCOVERY_RANGE=*|ROS_HOME=*|RMW_IMPLEMENTATION=*|"
    "ZENOH_SESSION_CONFIG_URI=*|ZENOH_ROUTER_CONFIG_URI=*) export \"$_kv\" ;; "
    "esac; done < \"/proc/$_bpid/environ\"; fi; "
    "for _s in /opt/ros/*/setup.bash; do [ -f \"$_s\" ] && source \"$_s\" >/dev/null 2>&1; break; done; "
    "if [ -n \"${GAZEBO_SIM_WS_SETUP:-}\" ] && [ -f \"${GAZEBO_SIM_WS_SETUP}\" ]; then "
    "source \"${GAZEBO_SIM_WS_SETUP}\" >/dev/null 2>&1; "
    "elif [ -f /opt/gazebo_sim_ws/install/setup.bash ]; then "
    "source /opt/gazebo_sim_ws/install/setup.bash >/dev/null 2>&1; "
    "elif [ -f /opt/gazebo_sim/ros2_ws/install/setup.bash ]; then "
    "source /opt/gazebo_sim/ros2_ws/install/setup.bash >/dev/null 2>&1; fi; "
)


class SwitchError(RuntimeError):
    """Raised when the simulator container, ROS node, or parameter call fails."""


RunnerFn = Callable[[list[str]], subprocess.CompletedProcess[str]]


def _default_runner(cmd: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, capture_output=True, text=True, check=False)


def normalize_sensor(name: str) -> str:
    key = name.strip().lower().replace("-", "_")
    if key in SENSOR_ALIASES:
        return SENSOR_ALIASES[key]
    raise SwitchError(
        f"unknown sensor '{name}'. Supported sensors: {', '.join(SENSORS)}"
    )


def resolve_sensors(names: Sequence[str], all_flag: bool = False) -> list[str]:
    if all_flag:
        if names:
            raise SwitchError("cannot combine --all with explicit sensor names")
        return list(SENSORS)
    if not names:
        raise SwitchError(
            f"specify at least one sensor (or --all). Supported: {', '.join(SENSORS)}"
        )
    out: list[str] = []
    seen: set[str] = set()
    for raw in names:
        canon = normalize_sensor(raw)
        if canon not in seen:
            seen.add(canon)
            out.append(canon)
    return out


def in_simulator_environment() -> bool:
    return os.path.isdir("/opt/ros") and (
        os.path.isfile("/opt/gazebo_sim_ws/install/setup.bash")
        or os.path.isfile("/opt/gazebo_sim/ros2_ws/install/setup.bash")
    )


def discover_sim_container(runner: RunnerFn = _default_runner) -> str:
    docker = shutil.which("docker")
    if not docker:
        raise SwitchError(
            "ros2 is not available locally and docker was not found in PATH"
        )
    proc = runner([docker, "ps", "--format", "{{.Names}}\t{{.Image}}"])
    if proc.returncode != 0:
        raise SwitchError(f"docker ps failed: {(proc.stderr or proc.stdout).strip()}")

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
        return matches[0]
    if not matches:
        raise SwitchError(
            "no running gazebo_sim container found (pass --container <name> to specify one)"
        )
    raise SwitchError(
        f"multiple running gazebo_sim containers found ({', '.join(matches)}); "
        "pass --container <name> to choose one"
    )


def build_exec_cmd(shell_cmd: str, container: Optional[str]) -> list[str]:
    full = _ROS_ENV_PREAMBLE + shell_cmd
    if container:
        return ["docker", "exec", container, "bash", "-lc", full]
    return ["bash", "-lc", full]


def run_ros_shell(
    shell_cmd: str, container: Optional[str], runner: RunnerFn = _default_runner
) -> str:
    cmd = build_exec_cmd(shell_cmd, container)
    proc = runner(cmd)
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout).strip()
        raise SwitchError(f"ROS command failed (rc={proc.returncode}): {detail}")
    return proc.stdout


def discover_bridge_node(
    container: Optional[str],
    robot: Optional[str] = None,
    runner: RunnerFn = _default_runner,
) -> str:
    if robot:
        ns = robot.strip().strip("/")
        if not ns:
            raise SwitchError("--robot cannot be empty")
        return f"/{ns}/{BRIDGE_NODE_BASENAME}"

    out = run_ros_shell("ros2 node list --no-daemon", container, runner=runner)
    candidates = [
        line.strip()
        for line in out.splitlines()
        if line.strip().endswith("/" + BRIDGE_NODE_BASENAME)
        or line.strip() == BRIDGE_NODE_BASENAME
    ]
    # Deduplicate while preserving order
    unique = list(dict.fromkeys(candidates))
    if len(unique) == 1:
        return unique[0]
    if not unique:
        raise SwitchError(
            f"no running {BRIDGE_NODE_BASENAME} found in ROS graph "
            "(is the simulator running? Pass --node <fqn> to override)"
        )
    raise SwitchError(
        f"multiple bridge nodes found ({', '.join(unique)}); "
        "pass --robot <name> or --node <fqn> to select one"
    )


def parse_param_dump(dump_text: str) -> dict[str, bool]:
    states: dict[str, bool] = {}
    pat = re.compile(r"^\s*(unplug_[a-z0-9_]+)\s*:\s*(true|false)\s*$", re.IGNORECASE)
    for line in dump_text.splitlines():
        m = pat.match(line)
        if not m:
            continue
        pname = m.group(1)
        sensor = pname[len(PARAM_PREFIX) :]
        if sensor in SENSORS:
            states[sensor] = m.group(2).lower() == "true"
    return states


def get_status(
    node: str, container: Optional[str], runner: RunnerFn = _default_runner
) -> dict[str, bool]:
    out = run_ros_shell(f"ros2 param dump --no-daemon {shlex.quote(node)}", container, runner=runner)
    states = parse_param_dump(out)
    if not states:
        raise SwitchError(
            f"node '{node}' does not expose unplug parameters ({', '.join(SENSORS)}). "
            "Update the gazebo_sim container image to a build with runtime sensor unplug support."
        )
    return {s: states[s] for s in SENSORS if s in states}


def set_sensors(
    node: str,
    updates: dict[str, bool],
    container: Optional[str],
    runner: RunnerFn = _default_runner,
) -> None:
    if not updates:
        return
    q_node = shlex.quote(node)
    parts = [
        f"ros2 param set --no-daemon {q_node} {shlex.quote(PARAM_PREFIX + sensor)} {'true' if unplugged else 'false'}"
        for sensor, unplugged in updates.items()
    ]
    run_ros_shell(" && ".join(parts), container, runner=runner)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="sensor_switch.py",
        description=(
            "Unplug or replug individual simulated sensors/devices at runtime "
            "without restarting Gazebo or the connected client."
        ),
    )
    parser.add_argument(
        "--container",
        default=None,
        help="Target simulator Docker container name (auto-detected on host; omit inside container).",
    )
    parser.add_argument(
        "--local",
        action="store_true",
        help="Run ros2 directly in the current environment without docker exec.",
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

    sub.add_parser("status", help="Show PLUGGED / UNPLUGGED status of all sensors.")

    p_unplug = sub.add_parser("unplug", help="Stop (unplug) one or more sensor streams.")
    p_unplug.add_argument("sensors", nargs="*", help=f"Sensors: {', '.join(SENSORS)}")
    p_unplug.add_argument("--all", action="store_true", help="Unplug all sensors.")
    p_unplug.add_argument(
        "--duration",
        type=float,
        default=None,
        help="Optional seconds to keep unplugged, then automatically replug.",
    )

    p_replug = sub.add_parser("replug", help="Restore (replug) one or more sensor streams.")
    p_replug.add_argument("sensors", nargs="*", help=f"Sensors: {', '.join(SENSORS)}")
    p_replug.add_argument("--all", action="store_true", help="Replug all sensors.")

    p_toggle = sub.add_parser("toggle", help="Flip current state of one or more sensors.")
    p_toggle.add_argument("sensors", nargs="+", help=f"Sensors: {', '.join(SENSORS)}")

    return parser


def _resolve_target(
    args: argparse.Namespace, runner: RunnerFn = _default_runner
) -> tuple[Optional[str], str]:
    if args.local:
        container = None
    elif args.container:
        container = args.container
    elif in_simulator_environment():
        container = None
    else:
        container = discover_sim_container(runner=runner)

    node = args.node or discover_bridge_node(container, robot=args.robot, runner=runner)
    return container, node


def _print_result(
    node: str, container: Optional[str], states: dict[str, bool], as_json: bool
) -> None:
    if as_json:
        payload = {
            "container": container,
            "node": node,
            "sensors": {k: ("unplugged" if v else "plugged") for k, v in states.items()},
            "unplugged": [k for k, v in states.items() if v],
        }
        print(json.dumps(payload, indent=2))
        return

    where = f"{container}:{node}" if container else node
    print(f"Target: {where}")
    for sensor in SENSORS:
        if sensor not in states:
            continue
        state_str = "UNPLUGGED" if states[sensor] else "PLUGGED"
        print(f"  {sensor:<10} {state_str}")


def _reorder_global_flags(argv: Sequence[str]) -> list[str]:
    """Allow global options (--container/--robot/--node/--local/--json) before or after subcommand."""
    global_opts: list[str] = []
    rest: list[str] = []
    vflags, bflags = {"--container", "--robot", "--node", "--sim-clock-endpoint"}, {"--local", "--json"}
    i, items = 0, list(argv)
    while i < len(items):
        tok = items[i]
        if tok in bflags or any(tok.startswith(f + "=") for f in vflags):
            global_opts.append(tok); i += 1
        elif tok in vflags and i + 1 < len(items):
            global_opts.extend([tok, items[i + 1]]); i += 2
        else:
            rest.append(tok); i += 1
    return global_opts + rest


def main(
    argv: Optional[Sequence[str]] = None,
    runner: RunnerFn = _default_runner,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> int:
    parser = build_parser()
    raw_argv = list(sys.argv[1:] if argv is None else argv)
    args = parser.parse_args(_reorder_global_flags(raw_argv))

    try:
        container, node = _resolve_target(args, runner=runner)

        if args.command == "status":
            states = get_status(node, container, runner=runner)
            _print_result(node, container, states, args.json)
            return 0

        if args.command == "unplug":
            if args.duration is not None and args.duration < 0.0:
                raise SwitchError("--duration must be >= 0")
            targets = resolve_sensors(args.sensors, all_flag=args.all)
            if args.all:
                cur = get_status(node, container, runner=runner)
                targets = [s for s in targets if s in cur]
            set_sensors(node, {s: True for s in targets}, container, runner=runner)
            if args.duration is not None:
                if not args.json:
                    print(
                        f"Unplugged {', '.join(targets)} for {args.duration:.2f}s "
                        "(Ctrl+C to replug early)..."
                    )
                try:
                    if args.sim_clock_endpoint and sleep_fn is time.sleep:
                        import os as _os
                        _sdir = _os.path.dirname(_os.path.abspath(__file__))
                        if _sdir not in sys.path:
                            sys.path.insert(0, _sdir)
                        from sim_clock_client import SimClockClient as _SimClockClient
                        with _SimClockClient(args.sim_clock_endpoint) as _clk:
                            _clk.sleep_s(args.duration)
                    else:
                        sleep_fn(args.duration)
                except KeyboardInterrupt:
                    pass
                finally:
                    set_sensors(node, {s: False for s in targets}, container, runner=runner)
            states = get_status(node, container, runner=runner)
            _print_result(node, container, states, args.json)
            return 0

        if args.command == "replug":
            targets = resolve_sensors(args.sensors, all_flag=args.all)
            if args.all:
                cur = get_status(node, container, runner=runner)
                targets = [s for s in targets if s in cur]
            set_sensors(node, {s: False for s in targets}, container, runner=runner)
            states = get_status(node, container, runner=runner)
            _print_result(node, container, states, args.json)
            return 0

        if args.command == "toggle":
            targets = resolve_sensors(args.sensors, all_flag=False)
            cur = get_status(node, container, runner=runner)
            updates = {s: (not cur[s]) for s in targets}
            set_sensors(node, updates, container, runner=runner)
            states = get_status(node, container, runner=runner)
            _print_result(node, container, states, args.json)
            return 0

        raise SwitchError(f"unsupported command: {args.command}")
    except SwitchError as exc:
        print(f"[sensor_switch] ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
