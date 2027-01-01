#!/usr/bin/env bash
# Multi-robot fleet launcher for Gazebo Jetty + separate hardware-mode agent_drive_web_live instances.
# Stages per-robot profile copies, offset tool ports, and maps inside an ephemeral run folder
# (never touching adapters/agent_drive/config/), preserves logs outside the ephemeral run folder,
# and isolates failures so one agent_drive exiting never stops Gazebo or the remaining robots.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./adapter_workspace.sh
source "${SCRIPT_DIR}/adapter_workspace.sh"
# shellcheck source=./gazebo_robot_helpers.sh
source "${SCRIPT_DIR}/gazebo_robot_helpers.sh"

_BOOT_SIM_SCRIPTS="$(cd "${SCRIPT_DIR}/../../../scripts" && pwd)"
# shellcheck source=../../../scripts/runtime/joystick_passthrough.sh
source "${_BOOT_SIM_SCRIPTS}/runtime/joystick_passthrough.sh"

FLEET_YAML=""
MODE="headless"
GPU_ARG="auto"
LIDAR_BACKEND_ARG="swept"
REALISM_ARG="${GAZEBO_SIM_REALISM:-}"
CLOCK_MODE_ARG="${GAZEBO_SIM_CLOCK_MODE:-}"
SIM_SPEED_ARG="${GAZEBO_SIM_SPEED:-}"
MAX_PROVEN_SPEED_ARG="${GAZEBO_SIM_MAX_PROVEN_SPEED:-}"
WAIT_FOR_UNPAUSE=0
DISABLE_D2D=0
SEED_ARG=""
CPUSET_CPUS=""
LOCAL_ASSETS=0
ENABLE_GRIPPER=0
READY_FILE=""
BIND_IP=""
IMAGE="${GAZEBO_SIM_IMAGE:-gazebo_sim:local}"
IMAGE_EXPLICIT=0
if [ -n "${GAZEBO_SIM_IMAGE:-}" ]; then
    IMAGE_EXPLICIT=1
fi
WEB_BIN_ARG=""
AGENT_DRIVE_ROOT_ARG=""
AGENT_CONTAINER_ARG="auto"
WEB_IMAGE_ARG="rovifylab/agent_drive_dev:latest"
WEB_IMAGE_EXPLICIT=0
SIM_ONLY=0
ENABLE_JOYSTICK=0
JOYSTICK_DEVICE="${JOYSTICK_DEFAULT_DEVICE}"
DRY_RUN=0
LOG_DIR_ARG=""
TIMEOUT_S="60"

usage() {
    cat <<'EOF'
Usage: run_gazebo_fleet.sh --fleet <fleet.yaml> [options]
  --fleet <path>                Fleet YAML config (schema v1, N >= 2 robots)
  --agent-drive-root <path>     Path to agent_drive checkout (overrides AGENT_DRIVE_ROOT env,
                                nested parent, and sibling ../agent_drive auto-detection)
  --headless|--gui              Simulator mode (default: headless)
  --gpu cpu|nvidia|auto         GPU mode passed to run_gazebo_sim.sh (default: auto)
  --lidar-backend swept|gpu_lidar
                                2D LiDAR backend passed to run_gazebo_sim.sh (default: swept)
  --realism <preset>            Physics/sensor realism preset: ideal/nominal, realistic/standard, harsh/field/high, lifter_rig_1229, lifter_rig_1230, lifter_rig_1231, lifter_rig_0102, smart_cart_1230, smart_cart_1231, smart_cart_0102, tb3_lds01_0102, smart_cart_nov_15hz
  --clock-mode <mode>           Clock pacing mode forwarded to run_gazebo_sim.sh: wall|fast_forward|lockstep
  --sim-speed <float>           Target real-time factor for --clock-mode fast_forward (0 = max CPU speed)
  --max-proven-speed <float>    Optional proven max speed ceiling forwarded to SIM_RUN_HEALTH (0 = unset)
  --wait-for-unpause            Keep Gazebo paused at t=0 until client sends GZST_OP_UNPAUSE on robot 0's clock_sync port
  --no-d2d                      Disable automatic launch of the simulated D2D wireless mesh daemon
  --seed <uint32|random>        Master RNG seed passed to run_gazebo_sim.sh
  --local-assets                Mount local models, worlds, and launch scripts read-only into simulator
  --cpuset-cpus <spec>          Optional Docker --cpuset-cpus pin forwarded to run_gazebo_sim.sh
  --enable-gripper              Enable optional physics gripper forwarded to run_gazebo_sim.sh
  --ready-file <path>           Write READY atomically once Gazebo fleet (and local web_live) are ready
  --fleet-bind-ip <ip>          Optional single RFC1918 IPv4 bind override for multi-host fleet mode
  --image <tag>                 Simulator image tag (default: $GAZEBO_SIM_IMAGE or gazebo_sim:local)
  --binary <path>               Path to BUILD_ROS_GAZEBO_SIM=ON agent_drive_web_live binary
  --agent-container <c|ephemeral|none|auto>
                                Execution target for agent_drive_web_live (default: auto -> running
                                NetworkMode=host 'agent_drive'/'agent_drive_dev', else ephemeral
                                --web-image, else bare host)
  --web-image <tag|none>        Docker image for ephemeral per-robot agent_drive_web_live containers
                                (default: rovifylab/agent_drive_dev:latest)
  --log-dir <path>              Persistent log folder (survives exit; default:
                                <workspace>/gazebo_fleet_logs/<fleet>_<ts>_<pid>)
  --timeout-s <float>           Startup wait timeout seconds in (0, 600] (default: 60)
  --sim-only                    Launch Gazebo fleet container only (skip local agent_drive instances)
  --joystick                    Opt-in least-privilege host /dev/input/js* passthrough + USB hotplug
  --joystick-device <path>      Host input device under /dev/input/(js*|event*|by-id/*|by-path/*) (implies --joystick)
  --dry-run                     Validate fleet.yaml, binary/ports, stage per-robot profiles, and exit 0
EOF
}

require_val() {
    if [ "$#" -lt 2 ] || [ -z "${2}" ]; then
        echo "[run_gazebo_fleet] REFUSED: option '${1}' requires a non-empty argument" >&2
        exit 2
    fi
}

while [ $# -gt 0 ]; do
    case "$1" in
        --fleet) require_val "$@"; FLEET_YAML="$2"; shift 2 ;;
        --agent-drive-root) require_val "$@"; AGENT_DRIVE_ROOT_ARG="$2"; shift 2 ;;
        --headless) MODE="headless"; shift ;;
        --gui) MODE="gui"; shift ;;
        --gpu) require_val "$@"; GPU_ARG="$2"; shift 2 ;;
        --lidar-backend) require_val "$@"; LIDAR_BACKEND_ARG="$2"; shift 2 ;;
        --realism) require_val "$@"; REALISM_ARG="${2,,}"; shift 2 ;;
        --clock-mode) require_val "$@"; CLOCK_MODE_ARG="${2,,}"; shift 2 ;;
        --sim-speed) require_val "$@"; SIM_SPEED_ARG="$2"; shift 2 ;;
        --max-proven-speed) require_val "$@"; MAX_PROVEN_SPEED_ARG="$2"; shift 2 ;;
        --wait-for-unpause) WAIT_FOR_UNPAUSE=1; shift ;;
        --no-d2d) DISABLE_D2D=1; shift ;;
        --seed) require_val "$@"; SEED_ARG="$2"; shift 2 ;;
        --local-assets) LOCAL_ASSETS=1; shift ;;
        --cpuset-cpus) require_val "$@"; CPUSET_CPUS="$2"; shift 2 ;;
        --enable-gripper) ENABLE_GRIPPER=1; shift ;;
        --ready-file) require_val "$@"; READY_FILE="$2"; shift 2 ;;
        --fleet-bind-ip) require_val "$@"; BIND_IP="$2"; shift 2 ;;
        --image) require_val "$@"; IMAGE="$2"; IMAGE_EXPLICIT=1; shift 2 ;;
        --binary) require_val "$@"; WEB_BIN_ARG="$2"; shift 2 ;;
        --agent-container) require_val "$@"; AGENT_CONTAINER_ARG="$2"; shift 2 ;;
        --web-image) require_val "$@"; WEB_IMAGE_ARG="$2"; WEB_IMAGE_EXPLICIT=1; shift 2 ;;
        --log-dir) require_val "$@"; LOG_DIR_ARG="$2"; shift 2 ;;
        --timeout-s) require_val "$@"; TIMEOUT_S="$2"; shift 2 ;;
        --sim-only|--manual) SIM_ONLY=1; shift ;;
        --joystick) ENABLE_JOYSTICK=1; shift ;;
        --joystick-device)
            if [ $# -lt 2 ] || [ -z "${2:-}" ]; then
                echo "[run_gazebo_fleet] REFUSED: --joystick-device requires a non-empty /dev/input/* path" >&2
                exit 2
            fi
            ENABLE_JOYSTICK=1
            JOYSTICK_DEVICE="$2"
            shift 2
            ;;
        --dry-run) DRY_RUN=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "[run_gazebo_fleet] REFUSED: unknown option '$1'" >&2; exit 2 ;;
    esac
done

adapter_resolve_workspace "$AGENT_DRIVE_ROOT_ARG" "run_gazebo_fleet" || exit $?
# shellcheck source=../../../scripts/runtime/checked_mktemp.sh
source "${SIM_SCRIPTS}/runtime/checked_mktemp.sh"
# shellcheck source=../../../scripts/runtime/pid_guard.sh
source "${SIM_SCRIPTS}/runtime/pid_guard.sh"

if [ -z "$FLEET_YAML" ] || [ ! -f "$FLEET_YAML" ]; then
    echo "[run_gazebo_fleet] REFUSED: --fleet <fleet.yaml> is required and must exist" >&2
    exit 2
fi
FLEET_YAML="$(cd "$(dirname "$FLEET_YAML")" && pwd)/$(basename "$FLEET_YAML")"

if ! python3 -c 'import math, sys; v = float(sys.argv[1]); sys.exit(0 if math.isfinite(v) and v > 0.0 and v <= 600.0 else 1)' "$TIMEOUT_S" 2>/dev/null; then
    echo "[run_gazebo_fleet] REFUSED: --timeout-s must be a finite number in (0, 600] (got '${TIMEOUT_S}')" >&2
    exit 2
fi
if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
    validate_joystick_device_path "$JOYSTICK_DEVICE" "run_gazebo_fleet" || exit $?
fi
if [ -n "$REALISM_ARG" ]; then
    case "$REALISM_ARG" in
        ideal|nominal|realistic|standard|harsh|field|high|lifter_rig_1229|lifter_rig_1230|lifter_rig_1231|lifter_rig_0102|smart_cart_1230|smart_cart_1231|smart_cart_0102|tb3_lds01_0102|smart_cart_nov_15hz) ;;
        *) echo "[run_gazebo_fleet] REFUSED: unsupported --realism '${REALISM_ARG}' (expected ideal|realistic|harsh|high|nominal|standard|field|lifter_rig_1229|lifter_rig_1230|lifter_rig_1231|lifter_rig_0102|smart_cart_1230|smart_cart_1231|smart_cart_0102|tb3_lds01_0102|smart_cart_nov_15hz)" >&2; exit 2 ;;
    esac
fi
if [ -n "$CLOCK_MODE_ARG" ]; then
    case "$CLOCK_MODE_ARG" in
        wall|fast_forward|lockstep) ;;
        *) echo "[run_gazebo_fleet] REFUSED: unsupported --clock-mode '${CLOCK_MODE_ARG}' (expected wall|fast_forward|lockstep)" >&2; exit 2 ;;
    esac
fi
if [ -n "$SIM_SPEED_ARG" ] && ! [[ "$SIM_SPEED_ARG" =~ ^([0-9]+(\.[0-9]+)?|\.[0-9]+)$ ]]; then
    echo "[run_gazebo_fleet] REFUSED: --sim-speed must be a finite non-negative number (got '${SIM_SPEED_ARG}')" >&2
    exit 2
fi
if [ -n "$MAX_PROVEN_SPEED_ARG" ] && ! [[ "$MAX_PROVEN_SPEED_ARG" =~ ^([0-9]+(\.[0-9]+)?|\.[0-9]+)$ ]]; then
    echo "[run_gazebo_fleet] REFUSED: --max-proven-speed must be a finite non-negative number (got '${MAX_PROVEN_SPEED_ARG}')" >&2
    exit 2
fi
if [ -n "$CPUSET_CPUS" ] && ! [[ "$CPUSET_CPUS" =~ ^[0-9]+(-[0-9]+)?(,[0-9]+(-[0-9]+)?)*$ ]]; then
    echo "[run_gazebo_fleet] REFUSED: invalid --cpuset-cpus '${CPUSET_CPUS}' (expected e.g. 0-7 or 0,2,4-7)" >&2
    exit 2
fi

WEB_BIN=""
ALL_CUSTOM_BINS=0
if [ "$SIM_ONLY" -eq 0 ]; then
    ALL_CUSTOM_BINS="$(python3 -B -c '
import sys, yaml
raw = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
robots = [r for r in (raw.get("robots") or []) if str(r.get("host", "local")).strip() in ("", "local")]
print("1" if robots and all(isinstance(r.get("binary"), str) and r["binary"].strip() for r in robots) else "0")
' "$FLEET_YAML" 2>/dev/null || echo 0)"
    resolve_web_execution_mode "$AGENT_CONTAINER_ARG" "$WEB_IMAGE_ARG" "$WEB_IMAGE_EXPLICIT" 0 "$DRY_RUN" "run_gazebo_fleet" || exit $?
    if [ "$ALL_CUSTOM_BINS" -eq 0 ]; then
        if [ -z "$WEB_BIN_ARG" ] && [ -z "${AGENT_DRIVE_WEB_LIVE_BIN:-}" ]; then
            adapter_require_agent_drive_root "run_gazebo_fleet" || exit $?
        elif [ "$WEB_LAUNCH_MODE" = "ephemeral" ] && [ "$DRY_RUN" -eq 0 ]; then
            adapter_require_agent_drive_root "run_gazebo_fleet" || exit $?
        fi
        # Require a verified BUILD_ROS_GAZEBO_SIM=ON binary even on --dry-run unless --sim-only was explicitly requested.
        resolve_gazebo_web_binary "$AGENT_DRIVE_ROOT" "$AGENT_CONTAINER" "$WEB_BIN_ARG" 0 "run_gazebo_fleet" || exit $?
    fi
    python3 -B - "$FLEET_YAML" "$SCRIPT_DIR" <<'PY' || exit $?
import pathlib, sys, yaml
sys.path.insert(0, sys.argv[2])
import fleet_runner as fr
raw = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
for r in raw.get("robots") or []:
    b = str(r.get("binary", "") or "").strip()
    if b:
        try:
            fr.verify_gazebo_binary(pathlib.Path(b))
        except ValueError as exc:
            print(f"[run_gazebo_fleet] REFUSED: robot '{r.get('name', '?')}' {exc}", file=sys.stderr)
            raise SystemExit(2)
PY
fi

WORKSPACE_PARENT="$(dirname "${AGENT_DRIVE_ROOT:-$SIM_DIR}")"
RUN_BASE="${TMPDIR:-/tmp}"
if [ "$SIM_ONLY" -eq 0 ] && [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_DRIVE_ROOT" ]; then
    RUN_BASE="$WORKSPACE_PARENT"
fi
checked_mktemp -d -p "$RUN_BASE" .gazebo_fleet_run.XXXXXX || exit 1
RUN_DIR="$CHECKED_MKTEMP_PATH"
chmod 0700 "$RUN_DIR"

CONT_RUN_DIR="$RUN_DIR"
if [ "$SIM_ONLY" -eq 0 ] && [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
    CONT_RUN_DIR="/run/gazebo_robot"
elif [ "$SIM_ONLY" -eq 0 ] && [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_CONTAINER" ] && [ "$DRY_RUN" -eq 0 ]; then
    if docker exec "$AGENT_CONTAINER" test -d "$RUN_DIR" 2>/dev/null; then
        CONT_RUN_DIR="$RUN_DIR"
    elif docker exec "$AGENT_CONTAINER" test -d "/root/workspace/$(basename "$RUN_DIR")" 2>/dev/null; then
        CONT_RUN_DIR="/root/workspace/$(basename "$RUN_DIR")"
    else
        echo "[run_gazebo_fleet] REFUSED: staging directory '${RUN_DIR}' is not visible inside container '${AGENT_CONTAINER}'" >&2
        exit 2
    fi
fi

LOG_DIR=""
CONT_LOG_DIR=""
AUTO_LOG_PARENT=""
FLEET_STEM="$(basename "$FLEET_YAML" .yaml)"
FLEET_STEM="${FLEET_STEM%.fleet}"
if [ -n "$LOG_DIR_ARG" ]; then
    LOG_DIR="$(python3 -B -c 'import os, sys; print(os.path.abspath(sys.argv[1]))' "$LOG_DIR_ARG")"
fi
if [ "$DRY_RUN" -eq 0 ]; then
    if [ -n "$LOG_DIR_ARG" ]; then
        mkdir -p "$LOG_DIR"
        LOG_DIR="$(cd "$LOG_DIR" && pwd)"
        rm -f -- "${LOG_DIR}/.gazebo_fleet_auto_log"
    else
        AUTO_LOG_PARENT="${WORKSPACE_PARENT}/gazebo_fleet_logs"
        LOG_DIR="${AUTO_LOG_PARENT}/${FLEET_STEM}_$(date +%Y%m%d_%H%M%S)_$$"
        mkdir -p "$AUTO_LOG_PARENT"
        mkdir -m 0700 "$LOG_DIR"
        : > "${LOG_DIR}/.gazebo_fleet_auto_log"
        prune_auto_log_dirs "$AUTO_LOG_PARENT" "$LOG_DIR" 10 ".gazebo_fleet_auto_log"
    fi
    CONT_LOG_DIR="$LOG_DIR"
    if [ "$SIM_ONLY" -eq 0 ] && [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
        CONT_LOG_DIR="/run/gazebo_logs"
    elif [ "$SIM_ONLY" -eq 0 ] && [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_CONTAINER" ]; then
        if docker exec "$AGENT_CONTAINER" test -d "$LOG_DIR" 2>/dev/null; then
            CONT_LOG_DIR="$LOG_DIR"
        else
            LOG_REL="$(python3 -c 'import os, sys; print(os.path.relpath(sys.argv[1], sys.argv[2]))' "$LOG_DIR" "$RUN_BASE")"
            if [[ "$LOG_REL" != ..* ]] && docker exec "$AGENT_CONTAINER" test -d "/root/workspace/${LOG_REL}" 2>/dev/null; then
                CONT_LOG_DIR="/root/workspace/${LOG_REL}"
            else
                echo "[run_gazebo_fleet] REFUSED: log directory '${LOG_DIR}' is not visible inside container '${AGENT_CONTAINER}' (choose a path under ${RUN_BASE})" >&2
                exit 2
            fi
        fi
    fi
fi

SIM_PID=""
D2D_PID=""
SIGNAL_RC=0
declare -A ROBOT_PIDS=()
declare -A ROBOT_CIDS=()
declare -A ROBOT_CONT_DIRS=()
declare -A ROBOT_WATCHDOG_PIDS=()

on_sigint() { SIGNAL_RC=130; exit 130; }
on_sigterm() { SIGNAL_RC=143; exit 143; }
on_sighup() { SIGNAL_RC=129; exit 129; }

cleanup() {
    local rc=$?
    trap '' INT TERM HUP
    trap - EXIT
    [ "$SIGNAL_RC" -ne 0 ] && rc="$SIGNAL_RC"
    for rname in "${!ROBOT_PIDS[@]}"; do
        local pid="${ROBOT_PIDS[$rname]}"
        local cid_file="${ROBOT_CIDS[$rname]:-}"
        local rdir="${RUN_DIR}/robots/${rname}"
        local cdir="${ROBOT_CONT_DIRS[$rname]:-$rdir}"
        stop_web_process "$AGENT_CONTAINER" "$rdir" "$cdir" "$pid" "$cid_file"
    done
    for rname in "${!ROBOT_WATCHDOG_PIDS[@]}"; do
        local wd_pid="${ROBOT_WATCHDOG_PIDS[$rname]:-}"
        if [ -n "$wd_pid" ]; then
            kill -TERM "$wd_pid" 2>/dev/null || true
            wait "$wd_pid" 2>/dev/null || true
        fi
    done
    if [ -n "$D2D_PID" ]; then
        kill -TERM "$D2D_PID" 2>/dev/null || true
        wait "$D2D_PID" 2>/dev/null || true
        D2D_PID=""
    fi
    stop_sim_process "$RUN_DIR" "$SIM_PID"
    SIM_PID=""
    [ -n "$RUN_DIR" ] && [ -d "$RUN_DIR" ] && rm -rf "$RUN_DIR"
    if [ -n "$LOG_DIR" ] && [ -d "$LOG_DIR" ] && [ "$DRY_RUN" -eq 0 ]; then
        echo "[run_gazebo_fleet] Logs preserved in: ${LOG_DIR}" >&2
    fi
    exit "$rc"
}
trap on_sigint INT
trap on_sigterm TERM
trap on_sighup HUP
trap cleanup EXIT

CHECK_ARGS=("$FLEET_YAML" --sim-dir "$SIM_DIR" --json)
[ -z "$BIND_IP" ] || CHECK_ARGS+=(--bind-host "$BIND_IP")
RESOLVED_JSON="${RUN_DIR}/fleet_resolved.json"
python3 -B "${SIM_SCRIPTS}/checks/check_fleet_config.py" "${CHECK_ARGS[@]}" > "$RESOLVED_JSON"

# Stage per-robot profile copies with rewritten GZS1/ZMQ/tool ports (zero edits to adapters/agent_drive/config/).
FLEET_LOCAL_PORTS="$(python3 -B - "$RESOLVED_JSON" "$GAZEBO_DIR" "$SIM_DIR" "$RUN_DIR" "$SIM_ONLY" "${LOG_DIR:-}" "$DISABLE_D2D" "${AGENT_DRIVE_ROOT:-}" <<'PY'
import json
import os
import shutil
import subprocess
import sys
import yaml

resolved = json.load(open(sys.argv[1], encoding="utf-8"))
gazebo_dir, sim_dir, run_dir = sys.argv[2], sys.argv[3], sys.argv[4]
sim_only = (sys.argv[5] == "1")
log_dir = sys.argv[6] if len(sys.argv) > 6 else ""
disable_d2d = (sys.argv[7] == "1") if len(sys.argv) > 7 else False
explicit_ad_root = sys.argv[8].strip() if len(sys.argv) > 8 else ""
bind_host = resolved["network"]["bind_host"]
world_host = resolved.get("world_host_path") or ""
runtime_dir = os.path.join(sim_dir, "scripts", "runtime")
if runtime_dir not in sys.path:
    sys.path.insert(0, runtime_dir)
import d2d_mesh_sim  # noqa: E402

shared_map_pcd = os.path.join(run_dir, "fleet_world.pcd")
shared_map_3d_pcd = os.path.join(run_dir, "fleet_world_3d.pcd")
shared_blobs_txt = os.path.join(run_dir, "fleet_world_markers.txt")
any_fleet_vision = any(r.get("enable_cameras") or r.get("enable_blob_tracker") for r in resolved["robots"])
if world_host and os.path.isfile(world_host):
    gen_cmd = [
        sys.executable, "-B", os.path.join(sim_dir, "scripts", "generators", "generate_world_map.py"),
        "--world", world_host,
        "--resource-path", f"{sim_dir}/models:{sim_dir}/models/jetty_demo",
        "--ignore-unresolved-includes",
        "--write-map", shared_map_pcd,
    ]
    if any_fleet_vision:
        gen_cmd.extend(["--out-3d-pcd", shared_map_3d_pcd, "--out-blobs-txt", shared_blobs_txt])
    subprocess.run(gen_cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)

check_ports = []
for idx, robot in enumerate(resolved["robots"]):
    name = robot["name"]
    profile = robot.get("profile") or robot["model"]
    rdir = os.path.join(run_dir, "robots", name)
    dst_profile = os.path.join(rdir, "profile")
    tools_dir = os.path.join(rdir, "tools")
    maps_dir = os.path.join(rdir, "maps")
    os.makedirs(dst_profile, exist_ok=True)
    os.makedirs(os.path.join(rdir, "home"), exist_ok=True)
    os.makedirs(tools_dir, exist_ok=True)
    os.makedirs(maps_dir, exist_ok=True)

    stage_cmd = [
        sys.executable, "-B", os.path.join(gazebo_dir, "scripts", "stage_robot_profile.py"),
        "--gazebo-dir", gazebo_dir,
        "--sim-dir", sim_dir,
        "--profile", profile,
        "--robot", profile,
        "--out-dir", dst_profile,
    ]
    if robot.get("enable_depth"):
        stage_cmd.append("--enable-depth")
    if robot.get("enable_arm"):
        stage_cmd.append("--enable-arm")
    if robot.get("enable_cameras"):
        stage_cmd.append("--enable-cameras")
    if robot.get("enable_blob_tracker"):
        stage_cmd.append("--enable-blob-tracker")
    if robot.get("fusion_mode") and robot.get("fusion_mode") != "lidar":
        stage_cmd.extend(["--fusion-mode", str(robot["fusion_mode"])])
    ad_root_env = explicit_ad_root or os.environ.get("AGENT_DRIVE_ROOT", "").strip()
    if ad_root_env:
        stage_cmd.extend(["--agent-drive-root", ad_root_env])
    else:
        rbin = str(robot.get("binary", "") or "").strip()
        if rbin:
            from pathlib import Path as _P
            for anc in _P(rbin).resolve().parents:
                if (anc / "config").is_dir() and (((anc / "CMakeLists.txt").is_file() and (anc / "app").is_dir()) or (anc / "GIT_SHA.txt").is_file()):
                    stage_cmd.extend(["--agent-drive-root", str(anc)])
                    break
    subprocess.run(stage_cmd, check=True)

    staged_tools = os.path.join(dst_profile, "tools")
    if os.path.isdir(staged_tools):
        for entry in os.listdir(staged_tools):
            src = os.path.join(staged_tools, entry)
            dst = os.path.join(tools_dir, entry)
            if os.path.isdir(src):
                shutil.copytree(src, dst, dirs_exist_ok=True)
            else:
                shutil.copy2(src, dst)
        shutil.rmtree(staged_tools)

    # Offset per-robot tool ports to avoid localhost collisions across fleet members.
    tool_port_specs = (
        ("rgr_node_link", 5610 + idx * 10),
        ("rgr_action_link", 5611 + idx * 10),
        ("dm_gripper_remote", 7710 + idx * 10),
    )
    for tname, tport in tool_port_specs:
        tcfg_path = os.path.join(tools_dir, tname, "config.yaml")
        if os.path.isfile(tcfg_path):
            tcfg = yaml.safe_load(open(tcfg_path, encoding="utf-8")) or {}
            if isinstance(tcfg, dict) and "port" in tcfg:
                tcfg["port"] = int(tport)
                with open(tcfg_path, "w", encoding="utf-8") as fh:
                    yaml.safe_dump(tcfg, fh, sort_keys=False)
                if robot["host"] == "local" and not sim_only and tname in ("rgr_node_link", "rgr_action_link"):
                    check_ports.append(int(tport))

    if os.path.isfile(shared_map_pcd) and os.path.getsize(shared_map_pcd) > 0:
        world_stem = os.path.splitext(os.path.basename(world_host))[0]
        if robot.get("enable_cameras") or robot.get("enable_blob_tracker"):
            mfolder = os.path.join(maps_dir, world_stem)
            os.makedirs(os.path.join(mfolder, "blobs"), exist_ok=True)
            with open(os.path.join(mfolder, "map.yaml"), "w", encoding="utf-8") as mfh:
                mfh.write(f"format: agent_drive_map_folder\nversion: 1\nname: {world_stem}\n")
            shutil.copy2(shared_map_pcd, os.path.join(mfolder, f"{world_stem}_2d.pcd"))
            if os.path.isfile(shared_map_3d_pcd) and os.path.getsize(shared_map_3d_pcd) > 0:
                shutil.copy2(shared_map_3d_pcd, os.path.join(mfolder, f"{world_stem}.pcd"))
            if os.path.isfile(shared_blobs_txt) and os.path.getsize(shared_blobs_txt) > 0:
                shutil.copy2(shared_blobs_txt, os.path.join(mfolder, "blobs", "markers.txt"))
        else:
            shutil.copy2(shared_map_pcd, os.path.join(maps_dir, f"{world_stem}.pcd"))
        shutil.copy2(shared_map_pcd, os.path.join(rdir, "map.pcd"))

    ports = robot["ports"]
    target_ip = "127.0.0.1" if robot["host"] == "local" else bind_host
    main_path = os.path.join(dst_profile, "main.yaml")
    main_cfg = {}
    if os.path.isfile(main_path):
        main_cfg = yaml.safe_load(open(main_path, encoding="utf-8")) or {}
        lidar = main_cfg.get("lidar")
        if isinstance(lidar, dict):
            if isinstance(lidar.get("lidar_0"), dict):
                lidar["lidar_0"]["lidar_ip"] = target_ip
                lidar["lidar_0"]["lidar_port"] = int(ports["lidar_0"])
            if isinstance(lidar.get("lidar_1"), dict) and robot["enable_lidar_1"]:
                lidar["lidar_1"]["lidar_ip"] = target_ip
                lidar["lidar_1"]["lidar_port"] = int(ports["lidar_1"])
        imu = main_cfg.get("imu")
        if isinstance(imu, dict) and isinstance(imu.get("gazebo"), dict):
            imu["gazebo"]["endpoint"] = f"tcp://{target_ip}:{int(ports['imu'])}"
        main_cfg["zmq"] = {
            "pub_endpoint": f"tcp://127.0.0.1:{int(robot['d2d_pub_port'])}",
            "sub_endpoint": f"tcp://127.0.0.1:{int(robot['d2d_sub_port'])}",
        }
        with open(main_path, "w", encoding="utf-8") as fh:
            yaml.safe_dump(main_cfg, fh, sort_keys=False)

    motor_path = os.path.join(dst_profile, "motor.yaml")
    if os.path.isfile(motor_path):
        motor_cfg = yaml.safe_load(open(motor_path, encoding="utf-8")) or {}
        gz_blk = motor_cfg.get("gazebo")
        if isinstance(gz_blk, dict):
            gz_blk["state_endpoint"] = f"tcp://{target_ip}:{int(ports['wheel_state'])}"
            gz_blk["command_endpoint"] = f"tcp://{target_ip}:{int(ports['wheel_cmd'])}"
        with open(motor_path, "w", encoding="utf-8") as fh:
            yaml.safe_dump(motor_cfg, fh, sort_keys=False)

    meta_path = os.path.join(dst_profile, "staged_meta.json")
    meta_doc = {}
    if os.path.isfile(meta_path):
        try:
            meta_doc = json.load(open(meta_path, encoding="utf-8"))
        except Exception:
            meta_doc = {}
    meta_doc["camera_control_endpoint"] = f"tcp://{target_ip}:{int(ports['camera_control'])}"
    with open(meta_path, "w", encoding="utf-8") as fh:
        json.dump(meta_doc, fh, indent=2)
        fh.write("\n")
    if log_dir and os.path.isdir(log_dir):
        shutil.copy2(meta_path, os.path.join(log_dir, f"staged_profile_meta_{name}.json"))

    # Mirror staged profile under config/<robot.description>/ for /api/models/<name>/mesh.
    mirror_name = profile
    if isinstance(main_cfg, dict):
        robot_blk = main_cfg.get("robot")
        desc = robot_blk.get("description") if isinstance(robot_blk, dict) else None
        if isinstance(desc, str) and desc.strip() and "/" not in desc and desc.strip() not in (".", ".."):
            mirror_name = desc.strip()
    cfg_mirror = os.path.join(rdir, "config", mirror_name)
    shutil.copytree(dst_profile, cfg_mirror, dirs_exist_ok=True)

    if robot["host"] == "local" and not sim_only:
        check_ports.extend(
            [
                int(robot["web_port"]),
                int(robot["d2d_pub_port"]),
                int(robot["d2d_sub_port"]),
                int(robot["d2d_link_port"]),
            ]
        )

    print(
        f"[run_gazebo_fleet] STAGED robot={name} profile={profile} host={robot['host']} "
        f"wheels={ports['wheel_state']}/{ports['wheel_cmd']} lidar0={ports['lidar_0']} "
        f"imu={ports['imu']} sim_clock={ports['sim_clock']} web={robot['web_port']} "
        f"d2d_link={robot['d2d_link_port']} dir={dst_profile}",
        file=sys.stderr,
    )

d2d_cfg = resolved.get("d2d") or {}
d2d_mesh = d2d_cfg.get("mesh") if (not disable_d2d and d2d_cfg.get("enabled")) else None
if isinstance(d2d_mesh, dict) and d2d_mesh.get("control_port"):
    plan = d2d_mesh_sim.build_mesh_plan_from_resolved_fleet(resolved)
    per_robot_paths = {
        r["name"]: os.path.join(run_dir, "robots", r["name"], "d2d_topology.json")
        for r in resolved["robots"]
    }
    summary_out = os.path.join(log_dir, "d2d_topology.json") if (log_dir and os.path.isdir(log_dir)) else ""
    d2d_mesh_sim.write_robot_topology_files(plan, per_robot_paths, summary_path=summary_out)
    if d2d_cfg.get("stage_cart_peers"):
        cp_map = d2d_mesh_sim.build_cart_peers_config_map(plan)
        for rname, cp_doc in cp_map.items():
            cp_dir = os.path.join(run_dir, "robots", rname, "tools", "cart_peers")
            os.makedirs(cp_dir, exist_ok=True)
            with open(os.path.join(cp_dir, "config.yaml"), "w", encoding="utf-8") as cfh:
                yaml.safe_dump(cp_doc, cfh, sort_keys=False)
    for p in d2d_mesh.get("daemon_bind_ports") or []:
        check_ports.append(int(p))
    print(
        f"[run_gazebo_fleet] STAGED_D2D mode={d2d_cfg.get('mode', 'passthrough')} "
        f"time_base={d2d_cfg.get('time_base', 'wall')} "
        f"stage_cart_peers={bool(d2d_cfg.get('stage_cart_peers', False))} "
        f"control=http://127.0.0.1:{int(d2d_mesh['control_port'])} "
        f"ports={len(d2d_mesh.get('daemon_bind_ports') or [])}",
        file=sys.stderr,
    )

print(",".join(str(p) for p in sorted(set(check_ports))))
PY
)"

if [ -n "$FLEET_LOCAL_PORTS" ]; then
    python3 -B "${SIM_SCRIPTS}/checks/check_loopback_ports.py" --ports "$FLEET_LOCAL_PORTS"
fi

SIM_READY_FILE="${RUN_DIR}/sim.ready"
SIM_CMD=(
    bash "${SIM_SCRIPTS}/run_gazebo_sim.sh"
    "--${MODE}"
    --gpu "$GPU_ARG"
    --lidar-backend "$LIDAR_BACKEND_ARG"
    --fleet "$FLEET_YAML"
    --parent-pid "$$"
    --timeout-s "$TIMEOUT_S"
    --ready-file "$SIM_READY_FILE"
    --run-meta-file "${RUN_DIR}/gazebo.meta"
)
[ "$LOCAL_ASSETS" -eq 1 ] && SIM_CMD+=(--local-assets)
[ -n "$REALISM_ARG" ] && SIM_CMD+=(--realism "$REALISM_ARG")
[ -n "$CLOCK_MODE_ARG" ] && SIM_CMD+=(--clock-mode "$CLOCK_MODE_ARG")
[ -n "$SIM_SPEED_ARG" ] && SIM_CMD+=(--sim-speed "$SIM_SPEED_ARG")
[ -n "$MAX_PROVEN_SPEED_ARG" ] && SIM_CMD+=(--max-proven-speed "$MAX_PROVEN_SPEED_ARG")
[ "$WAIT_FOR_UNPAUSE" -eq 1 ] && SIM_CMD+=(--wait-for-unpause)
[ -n "$SEED_ARG" ] && SIM_CMD+=(--seed "$SEED_ARG")
[ -n "$CPUSET_CPUS" ] && SIM_CMD+=(--cpuset-cpus "$CPUSET_CPUS")
[ "$ENABLE_GRIPPER" -eq 1 ] && SIM_CMD+=(--enable-gripper)
[ "$IMAGE_EXPLICIT" -eq 1 ] && SIM_CMD+=(--image "$IMAGE")
[ -z "$BIND_IP" ] || SIM_CMD+=(--fleet-bind-ip "$BIND_IP")
[ "$ENABLE_JOYSTICK" -eq 1 ] && SIM_CMD+=(--joystick --joystick-device "$JOYSTICK_DEVICE")
[ "$DRY_RUN" -eq 1 ] && SIM_CMD+=(--dry-run)

FLEET_MOUNT_ARGS=()
while IFS= read -r _fm_line; do
    [ -n "$_fm_line" ] && FLEET_MOUNT_ARGS+=("$_fm_line")
done < <(python3 -B - "${SCRIPT_DIR}" "$RESOLVED_JSON" "$RUN_DIR" "$SIM_DIR" <<'PY' 2>/dev/null || true
import json, pathlib, sys
sys.path.insert(0, sys.argv[1])
import stage_robot_profile as stager
resolved = json.load(open(sys.argv[2], encoding="utf-8"))
run_dir = pathlib.Path(sys.argv[3])
sim_dir = pathlib.Path(sys.argv[4])
for r in resolved.get("robots") or []:
    model = str(r.get("model", "")).strip()
    pdir = run_dir / "robots" / str(r.get("name", "")) / "profile"
    args = stager.extract_sim_mount_launch_args(pdir, sim_dir, model)
    if args:
        for a in args:
            print(a)
        break
PY
)
if [ "${#FLEET_MOUNT_ARGS[@]}" -gt 0 ]; then
    SIM_CMD+=(-- "${FLEET_MOUNT_ARGS[@]}")
fi

D2D_ENABLED="$(python3 -B -c 'import json,sys; d=(json.load(open(sys.argv[1])).get("d2d") or {}); print("1" if d.get("enabled") and isinstance(d.get("mesh"), dict) else "0")' "$RESOLVED_JSON")"
[ "$DISABLE_D2D" -eq 1 ] && D2D_ENABLED="0"
D2D_MODE_STR="$(python3 -B -c 'import json,sys; print((json.load(open(sys.argv[1])).get("d2d") or {}).get("mode","passthrough"))' "$RESOLVED_JSON")"
D2D_CTL_PORT="$(python3 -B -c 'import json,sys; m=((json.load(open(sys.argv[1])).get("d2d") or {}).get("mesh") or {}); print(m.get("control_port",""))' "$RESOLVED_JSON")"

if [ "$DRY_RUN" -eq 1 ]; then
    "${SIM_CMD[@]}"
    echo "DRY_RUN_FLEET: PASS fleet=${FLEET_YAML} sim_only=${SIM_ONLY} web_mode=${WEB_LAUNCH_MODE} binary=${WEB_BIN:-none} local_ports=${FLEET_LOCAL_PORTS:-none} d2d_enabled=${D2D_ENABLED} d2d_mode=${D2D_MODE_STR} d2d_ctl_port=${D2D_CTL_PORT:-none} local_assets=${LOCAL_ASSETS} realism=${REALISM_ARG:-default} clock_mode=${CLOCK_MODE_ARG:-wall} sim_speed=${SIM_SPEED_ARG:-auto} wait_for_unpause=${WAIT_FOR_UNPAUSE} seed=${SEED_ARG:-default} cpuset=${CPUSET_CPUS:-none} enable_gripper=${ENABLE_GRIPPER} ready_file=${READY_FILE:-none}"
    exit 0
fi

if [ -n "$READY_FILE" ]; then
    mkdir -p "$(dirname -- "$READY_FILE")"
fi

"${SIM_CMD[@]}" >"${LOG_DIR}/gazebo_fleet.log" 2>&1 &
SIM_PID=$!

WAIT_TICKS="$(python3 -c 'import math, sys; print(max(10, int(math.ceil(float(sys.argv[1]) * 10))))' "$TIMEOUT_S")"
for _ in $(seq 1 "$WAIT_TICKS"); do
    [ -f "$SIM_READY_FILE" ] && break
    if ! kill -0 "$SIM_PID" 2>/dev/null; then
        echo "[run_gazebo_fleet] FATAL: Gazebo fleet exited early" >&2
        cat "${LOG_DIR}/gazebo_fleet.log" >&2 || true
        exit 1
    fi
    sleep 0.1
done
[ -f "$SIM_READY_FILE" ] || { echo "[run_gazebo_fleet] FATAL: Gazebo fleet did not become ready within ${TIMEOUT_S} s" >&2; exit 1; }
echo "[run_gazebo_fleet] SIM_READY: $(cat "$SIM_READY_FILE")"
parse_gazebo_meta "${RUN_DIR}/gazebo.meta"

if [ "$D2D_ENABLED" = "1" ]; then
    D2D_READY_FILE="${RUN_DIR}/d2d_mesh.ready"
    D2D_ARGS=(--fleet-json "$RESOLVED_JSON" --ready-file "$D2D_READY_FILE")
    if [ "${CLOCK_MODE_ARG:-wall}" = "fast_forward" ] || [ "${CLOCK_MODE_ARG:-wall}" = "lockstep" ]; then
        D2D_ARGS+=(--time-base sim)
    fi
    python3 -B "${SIM_SCRIPTS}/runtime/d2d_mesh_sim.py" \
        "${D2D_ARGS[@]}" >"${LOG_DIR}/d2d_mesh.log" 2>&1 &
    D2D_PID=$!
    for _ in $(seq 1 100); do
        [ -f "$D2D_READY_FILE" ] && break
        if ! kill -0 "$D2D_PID" 2>/dev/null; then
            echo "[run_gazebo_fleet] FATAL: d2d_mesh_sim exited early" >&2
            cat "${LOG_DIR}/d2d_mesh.log" >&2 || true
            exit 1
        fi
        sleep 0.1
    done
    [ -f "$D2D_READY_FILE" ] || { echo "[run_gazebo_fleet] FATAL: d2d_mesh_sim did not become ready within 10 s" >&2; exit 1; }
    echo "[run_gazebo_fleet] D2D_MESH_READY: $(cat "$D2D_READY_FILE")"
fi

print_fleet_banner() {
    local sim_cid="${META_CONTAINER_ID:-<container_id>}"
    local d2d_line="  D2D Wireless Mesh:   disabled"
    if [ "$D2D_ENABLED" = "1" ]; then
        d2d_line="  D2D Wireless Mesh:   mode=${D2D_MODE_STR} control=http://127.0.0.1:${D2D_CTL_PORT}/status (log: ${LOG_DIR}/d2d_mesh.log)"
    fi
    cat <<EOF
========================================================================
GAZEBO_FLEET_RUNNING
  Fleet Config:        ${FLEET_YAML}
  Simulator Container: ${sim_cid}
${d2d_line}
  Surviving Logs:      ${LOG_DIR}/
  Fleet Control:
    python3 -B ${SIM_SCRIPTS}/runtime/fleet_ctl.py --fleet ${FLEET_YAML} --container ${sim_cid} status
    python3 -B ${SIM_SCRIPTS}/runtime/fleet_ctl.py --fleet ${FLEET_YAML} --container ${sim_cid} reset
    python3 -B ${SIM_SCRIPTS}/runtime/fleet_ctl.py --fleet ${FLEET_YAML} --container ${sim_cid} despawn <robot>
    python3 -B ${SIM_SCRIPTS}/runtime/fleet_ctl.py --fleet ${FLEET_YAML} --container ${sim_cid} spawn <robot>
  Stop cleanly:        Press Ctrl+C
========================================================================
EOF
}

if [ "$SIM_ONLY" -eq 1 ]; then
    if [ -n "$READY_FILE" ]; then
        printf 'READY fleet=%s container_id=%s d2d_enabled=%s d2d_ctl_port=%s log_dir=%s\n' \
            "$FLEET_YAML" "${META_CONTAINER_ID:-unknown}" "$D2D_ENABLED" "${D2D_CTL_PORT:-none}" "$LOG_DIR" >"${READY_FILE}.tmp.$$"
        mv "${READY_FILE}.tmp.$$" "$READY_FILE"
    fi
    print_fleet_banner
    wait "$SIM_PID"
    exit $?
fi

# Launch local agent_drive_web_live instances with failure isolation (one dying never kills Gazebo or peers).
while IFS='|' read -r rname rprofile rweb rhost rbin rcam_ep rd2d_rx rd2d_bcast; do
    [ "$rhost" = "local" ] || continue
    [ -n "$rprofile" ] || continue
    robot_bin="${rbin:-$WEB_BIN}"
    rdir="${RUN_DIR}/robots/${rname}"
    rlog="${LOG_DIR}/web_${rname}.log"
    mkdir -p "${LOG_DIR}/runtime_errors_${rname}"
    D2D_ENV_ARGS=(-e "AGENT_DRIVE_ROBOT_ID=${rname}")
    if [ "$D2D_ENABLED" = "1" ]; then
        D2D_ENV_ARGS+=(
            -e "AGENT_DRIVE_D2D_MODE=${D2D_MODE_STR}"
            -e "AGENT_DRIVE_D2D_CONTROL_URL=http://127.0.0.1:${D2D_CTL_PORT}"
            -e "AGENT_DRIVE_D2D_UDP_RX_PORT=${rd2d_rx}"
            -e "AGENT_DRIVE_D2D_UDP_BCAST_TX_PORT=${rd2d_bcast}"
        )
    fi
    if [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
        cid_file="${rdir}/web.cid"
        ROBOT_CIDS["$rname"]="$cid_file"
        ROBOT_CONT_DIRS["$rname"]="/run/gazebo_robot"
        WEB_REAL_BIN="$(realpath -e -- "$robot_bin")"
        WEB_EXTRA_MOUNTS=()
        append_ephemeral_web_binary_mounts WEB_EXTRA_MOUNTS "$WEB_REAL_BIN" "${AGENT_DRIVE_ROOT:-}"
        CONT_WEB_BIN="/run/agent_drive_web_live"
        WEB_FRONTEND_ARGS=()
        WEB_AD_MOUNT=()
        if [ -n "$AGENT_DRIVE_ROOT" ] && [ -d "$AGENT_DRIVE_ROOT" ]; then
            WEB_AD_MOUNT=(--mount "type=bind,src=${AGENT_DRIVE_ROOT},dst=/opt/agent_drive,readonly")
            if [ -d "${AGENT_DRIVE_ROOT}/web/frontend" ]; then
                WEB_FRONTEND_ARGS=(--frontend-dir=/opt/agent_drive/web/frontend)
            fi
        fi
        WEB_JOYSTICK_ARGS=()
        if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
            append_joystick_docker_args WEB_JOYSTICK_ARGS "$JOYSTICK_DEVICE"
        fi
        D2D_TOPO_ARG=()
        if [ "$D2D_ENABLED" = "1" ]; then
            D2D_TOPO_ARG=(-e "AGENT_DRIVE_D2D_TOPOLOGY=/run/gazebo_robot/d2d_topology.json")
        fi
        ROBOT_WATCHDOG_PIDS["$rname"]="$(start_ephemeral_web_watchdog "$$" "$cid_file")"
        docker run --rm --pull=never --cidfile "$cid_file" \
            --network host \
            --cap-drop ALL --security-opt no-new-privileges:true --user "$(id -u):$(id -g)" \
            "${WEB_JOYSTICK_ARGS[@]}" \
            "${WEB_AD_MOUNT[@]}" \
            --mount "type=bind,src=${rdir},dst=/run/gazebo_robot" \
            --mount "type=bind,src=${LOG_DIR},dst=/run/gazebo_logs" \
            "${WEB_EXTRA_MOUNTS[@]}" \
            "${D2D_ENV_ARGS[@]}" \
            "${D2D_TOPO_ARG[@]}" \
            -e "AGENT_DRIVE_RUNTIME_ERRORS_DIR=/run/gazebo_logs/runtime_errors_${rname}" \
            -e "AGENT_DRIVE_GAZEBO_CAMERA_ENDPOINT=${rcam_ep}" \
            -e "ROBOT_MANIPULATOR_OBSERVE_ONLY=1" \
            -e "OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}" \
            -e "OMP_WAIT_POLICY=${OMP_WAIT_POLICY:-passive}" \
            -e "HOME=/run/gazebo_robot/home" \
            -e "AGENT_DRIVE_TOOLS_DIR=/run/gazebo_robot/tools" \
            --workdir /run/gazebo_robot \
            --entrypoint /bin/bash "$WEB_IMAGE" -ec '
                bin="$1"; port="$2"; shift 2
                exec "$bin" /run/gazebo_robot/profile/main.yaml "--port=$port" "$@"
            ' _ "$CONT_WEB_BIN" "$rweb" "${WEB_FRONTEND_ARGS[@]}" >"$rlog" 2>&1 &
    elif [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_CONTAINER" ]; then
        c_rdir="${CONT_RUN_DIR}/robots/${rname}"
        ROBOT_CONT_DIRS["$rname"]="$c_rdir"
        D2D_TOPO_ARG=()
        if [ "$D2D_ENABLED" = "1" ]; then
            D2D_TOPO_ARG=(-e "AGENT_DRIVE_D2D_TOPOLOGY=${c_rdir}/d2d_topology.json")
        fi
        docker exec -i -u "$(id -u):$(id -g)" \
            "${D2D_ENV_ARGS[@]}" \
            "${D2D_TOPO_ARG[@]}" \
            -e "AGENT_DRIVE_RUNTIME_ERRORS_DIR=${CONT_LOG_DIR}/runtime_errors_${rname}" \
            -e "AGENT_DRIVE_GAZEBO_CAMERA_ENDPOINT=${rcam_ep}" \
            -e "ROBOT_MANIPULATOR_OBSERVE_ONLY=1" \
            -e "OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}" \
            -e "OMP_WAIT_POLICY=${OMP_WAIT_POLICY:-passive}" \
            "$AGENT_CONTAINER" bash -c '
            set -euo pipefail
            cd "$1"
            export HOME="$1/home"
            export AGENT_DRIVE_TOOLS_DIR="$1/tools"
            echo "$$" > "$1/agent_drive.pid"
            exec "$2" "$1/profile/main.yaml" --port="$3"
        ' _ "$c_rdir" "$robot_bin" "$rweb" >"$rlog" 2>&1 &
    else
        ROBOT_CONT_DIRS["$rname"]="$rdir"
        (
            cd "$rdir"
            export HOME="${rdir}/home"
            export AGENT_DRIVE_TOOLS_DIR="${rdir}/tools"
            export AGENT_DRIVE_RUNTIME_ERRORS_DIR="${LOG_DIR}/runtime_errors_${rname}"
            export AGENT_DRIVE_GAZEBO_CAMERA_ENDPOINT="${rcam_ep}"
            export AGENT_DRIVE_ROBOT_ID="${rname}"
            if [ "$D2D_ENABLED" = "1" ]; then
                export AGENT_DRIVE_D2D_TOPOLOGY="${rdir}/d2d_topology.json"
                export AGENT_DRIVE_D2D_MODE="${D2D_MODE_STR}"
                export AGENT_DRIVE_D2D_CONTROL_URL="http://127.0.0.1:${D2D_CTL_PORT}"
                export AGENT_DRIVE_D2D_UDP_RX_PORT="${rd2d_rx}"
                export AGENT_DRIVE_D2D_UDP_BCAST_TX_PORT="${rd2d_bcast}"
            fi
            export ROBOT_MANIPULATOR_OBSERVE_ONLY=1
            export OMP_NUM_THREADS="${OMP_NUM_THREADS:-4}"
            export OMP_WAIT_POLICY="${OMP_WAIT_POLICY:-passive}"
            exec "$robot_bin" "${rdir}/profile/main.yaml" --port="$rweb"
        ) >"$rlog" 2>&1 &
    fi
    ROBOT_PIDS["$rname"]=$!
    echo "[run_gazebo_fleet] STARTED_AGENT robot=${rname} mode=${WEB_LAUNCH_MODE} bin=${robot_bin} pid=${ROBOT_PIDS[$rname]} url=http://127.0.0.1:${rweb} log=${rlog}"
done < <(python3 -B -c '
import json, sys, yaml
d = json.load(open(sys.argv[1], encoding="utf-8"))
raw = yaml.safe_load(open(sys.argv[2], encoding="utf-8")) or {}
bins = {str(r.get("name", "")): str(r.get("binary", "") or "").strip() for r in (raw.get("robots") or [])}
bind_host = str(d.get("network", {}).get("bind_host", "127.0.0.1"))
mesh_robots = ((d.get("d2d") or {}).get("mesh") or {}).get("robots") or {}
for r in d["robots"]:
    name = str(r["name"])
    prof = str(r["profile"] or r["model"])
    target_ip = "127.0.0.1" if str(r["host"]) == "local" else bind_host
    cam_port = int(r["ports"]["camera_control"])
    cam_ep = f"tcp://{target_ip}:{cam_port}"
    rm = mesh_robots.get(name) or {}
    print("|".join([name, prof, str(r["web_port"]), str(r["host"]), bins.get(name, ""), cam_ep, str(rm.get("udp_rx_port", "")), str(rm.get("udp_bcast_tx_port", ""))]))
' "$RESOLVED_JSON" "$FLEET_YAML")

print_fleet_banner

# Verify every local fleet member's '[Boot] robot_footprint' line matches its staged profile.
for rname in "${!ROBOT_PIDS[@]}"; do
    rlog="${LOG_DIR}/web_${rname}.log"
    rmain="${RUN_DIR}/robots/${rname}/profile/main.yaml"
    [ -f "$rmain" ] || continue
    for _ in $(seq 1 100); do
        grep -q '\[Boot\] robot_footprint' "$rlog" 2>/dev/null && break
        pid="${ROBOT_PIDS[$rname]}"
        [ -n "$pid" ] && ! kill -0 "$pid" 2>/dev/null && break
        sleep 0.1
    done
    python3 -B "${SCRIPT_DIR}/check_boot_footprint.py" \
        --web-log "$rlog" \
        --profile "$rmain" || exit 1
done

if [ -n "$READY_FILE" ]; then
    FLEET_AD_SUMMARY="$(python3 -B - "${RUN_DIR}/robots" <<'PY' 2>/dev/null || true
import json, sys
from pathlib import Path
root = Path(sys.argv[1])
roots, revs = [], []
for p in sorted(root.glob("*/profile/staged_meta.json")):
    d = json.loads(p.read_text(encoding="utf-8"))
    r = str(d.get("agent_drive_root", "")).strip()
    v = str(d.get("agent_drive_git_label", "")).strip()
    if r and r not in roots: roots.append(r)
    if v and v not in revs: revs.append(v)
print(f"agent_drive_root={','.join(roots) or 'none'} agent_drive_rev={','.join(revs) or 'unknown'}")
PY
)"
    printf 'READY fleet=%s container_id=%s %s log_dir=%s\n' \
        "$FLEET_YAML" "${META_CONTAINER_ID:-unknown}" "${FLEET_AD_SUMMARY:-agent_drive_root=none agent_drive_rev=unknown}" "$LOG_DIR" >"${READY_FILE}.tmp.$$"
    mv "${READY_FILE}.tmp.$$" "$READY_FILE"
fi

# Monitor loop: log any exited agent_drive without tearing down Gazebo or surviving robots.
while kill -0 "$SIM_PID" 2>/dev/null; do
    for rname in "${!ROBOT_PIDS[@]}"; do
        pid="${ROBOT_PIDS[$rname]}"
        if [ -n "$pid" ] && ! kill -0 "$pid" 2>/dev/null; then
            rc=0
            wait "$pid" || rc=$?
            echo "[run_gazebo_fleet] ROBOT_EXITED robot=${rname} rc=${rc} (isolated: Gazebo and surviving robots keep running)" >&2
            ROBOT_PIDS["$rname"]=""
        fi
    done
    sleep 0.5
done
wait "$SIM_PID"
