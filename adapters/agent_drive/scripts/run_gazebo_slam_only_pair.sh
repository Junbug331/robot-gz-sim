#!/usr/bin/env bash
# One-command launcher for Gazebo Jetty + paired hardware-mode agent_drive_slam_only & client_dev_mock
# (Leadshine 1/2/3, disjoint device ownership over GZS1 + mirror-image ZMQ 5556/5560).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./adapter_workspace.sh
source "${SCRIPT_DIR}/adapter_workspace.sh"
# shellcheck source=./gazebo_robot_helpers.sh
source "${SCRIPT_DIR}/gazebo_robot_helpers.sh"

_BOOT_SIM_SCRIPTS="$(cd "${SCRIPT_DIR}/../../../scripts" && pwd)"
# shellcheck source=../../../scripts/runtime/joystick_passthrough.sh
source "${_BOOT_SIM_SCRIPTS}/runtime/joystick_passthrough.sh"

ROBOT_STEM="leadshine1"
WORLD_ARG="calibration_room.sdf"
SLAM_PORT="9090"
MOCK_PORT="9091"
SLAM_BIN_ARG=""
MOCK_BIN_ARG=""
AGENT_DRIVE_ROOT_ARG=""
AGENT_CONTAINER_ARG="auto"
WEB_IMAGE_ARG="rovifylab/agent_drive_dev:latest"
WEB_IMAGE_EXPLICIT=0
IMAGE="${GAZEBO_SIM_IMAGE:-gazebo_sim:local}"
IMAGE_EXPLICIT=0
[ -n "${GAZEBO_SIM_IMAGE:-}" ] && IMAGE_EXPLICIT=1
MODE="gui"
GPU_ARG="auto"
GPU_RUNTIME_ARG="${GAZEBO_SIM_DOCKER_GPU_MODE:-auto}"
LIDAR_BACKEND_ARG=""
REALISM_ARG="${GAZEBO_SIM_REALISM:-}"
SEED_ARG=""
LOCAL_ASSETS=0
ENABLE_DEPTH=0
ENABLE_GPU_DEPTH=0
DEPTH_MODE="auto"
DEPTH_MODE_EXPLICIT=0
PEER_HTTP_ARG=""
MANUAL_MODE=0
ENABLE_JOYSTICK=0
JOYSTICK_DEVICE="${JOYSTICK_DEFAULT_DEVICE}"
CP_MODE="on"
SIM_SLOT="${GAZEBO_SIM_SLOT:-${BUILDPOOL_SIM_SLOT:-0}}"
WEB_CPUSET_CPUS="${GZ_WEB_CPUSET:-}"
TIMEOUT_S="45"
LOG_DIR_ARG=""
READY_FILE=""
DRY_RUN=0
EXTRA_SIM_ARGS=()
LOG_SAVE_KEYS=(LOG_SAVE SLAM_LOG_SAVE MOTOR_LOG_SAVE NAV_LOG_SAVE FMS_LOG_SAVE CALIB_LOG_SAVE DATASET_LOG_SAVE)

usage() {
    cat <<'EOF'
Usage: run_gazebo_slam_only_pair.sh [options] [-- <extra run_gazebo_sim.sh args>]
Launches Gazebo Jetty + paired hardware-mode agent_drive_slam_only (LiDAR + IMU)
and client_dev_mock (hardware_mock: true, Gazebo wheels + optional joystick).

  --robot leadshine1|leadshine2|leadshine3   Leadshine rig (default: leadshine1)
  --world <sdf>                              World SDF (default: calibration_room.sdf)
  --port <N|auto>                            HTTP port for agent_drive_slam_only (default: 9090)
  --mock-port <N|auto>                       HTTP port for client_dev_mock (default: 9091)
  --slam-only-binary <path>                  Path to BUILD_SIM_DEVICES=ON agent_drive_slam_only
  --mock-binary <path>                       Path to BUILD_SIM_DEVICES=ON client_dev_mock
  --slot <0..9>                              Parallel slot (shifts GZS1 265xx & ZMQ 5556/5560 by slot*100)
  --cpuset-cpus <spec>                       Optional Docker --cpuset-cpus pin for both ephemeral containers
  --local-assets                             Mount local models/worlds/launch read-only into simulator
  --enable-depth                             Enable front/rear D455 depth (26575/26576) on slam_only
  --enable-gpu-depth                         Enable 848x480 OGRE2 GPU stereo depth (implies --enable-depth)
  --depth-mode <cpu|gpu|auto>                Depth camera backend forwarded to run_gazebo_sim.sh
  --peer-http <http://...|auto|none>         Set CLIENT_DEV_MOCK_PEER_HTTP on client_dev_mock
  --manual                                   Start simulator, stage pair + env.sh (run_agent_drive_slam_only & run_client_dev_mock)
  --joystick                                 Pass host /dev/input/js* ONLY to client_dev_mock
  --joystick-device <path>                   Host input device under /dev/input/* (implies --joystick)
  --agent-container <auto|ephemeral|host|none|name>  Runtime target (default: auto)
  --web-image <tag|none>                     Docker image for ephemeral execution
  --agent-drive-root <path>                  Path to agent_drive checkout
  --cp on|off                                Collision prevention toggle (default: on)
  --gui | --headless | --gui-virtual         Gazebo display mode (default: --gui)
  --gpu auto|cpu|nvidia                      GPU mode forwarded to run_gazebo_sim.sh (default: auto)
  --gpu-runtime <auto|gpus|runtime>          Docker GPU runtime mode
  --lidar-backend <auto|swept|gpu_lidar>     2D LiDAR backend
  --realism <preset>                         Sensor/physics realism preset
  --seed <uint32|random>                     Master RNG seed
  --image <tag>                              Simulator image tag
  --log-dir <path>                           Persistent log directory
  --timeout-s <float>                        Startup timeout in seconds (default: 45)
  --ready-file <path>                        Write READY atomically once simulator + pair are live
  --dry-run                                  Validate args/profiles/binaries, print summary, and exit 0
EOF
}

require_val() {
    if [ "$#" -lt 2 ] || [ -z "${2}" ]; then
        echo "[run_gazebo_slam_only_pair] REFUSED: option '${1}' requires a non-empty argument" >&2
        exit 2
    fi
}

while [ $# -gt 0 ]; do
    case "$1" in
        --robot) require_val "$@"; ROBOT_STEM="$2"; shift 2 ;;
        --world) require_val "$@"; WORLD_ARG="$2"; shift 2 ;;
        --port) require_val "$@"; SLAM_PORT="$2"; shift 2 ;;
        --mock-port) require_val "$@"; MOCK_PORT="$2"; shift 2 ;;
        --slam-only-binary) require_val "$@"; SLAM_BIN_ARG="$2"; shift 2 ;;
        --mock-binary) require_val "$@"; MOCK_BIN_ARG="$2"; shift 2 ;;
        --agent-drive|--agent-drive-root) require_val "$@"; AGENT_DRIVE_ROOT_ARG="$2"; shift 2 ;;
        --agent-container) require_val "$@"; AGENT_CONTAINER_ARG="$2"; shift 2 ;;
        --web-image) require_val "$@"; WEB_IMAGE_ARG="$2"; WEB_IMAGE_EXPLICIT=1; shift 2 ;;
        --image) require_val "$@"; IMAGE="$2"; IMAGE_EXPLICIT=1; shift 2 ;;
        --gui) MODE="gui"; shift ;;
        --headless) MODE="headless"; shift ;;
        --gui-virtual) MODE="gui-virtual"; shift ;;
        --gpu) require_val "$@"; GPU_ARG="$2"; shift 2 ;;
        --gpu-runtime) require_val "$@"; GPU_RUNTIME_ARG="${2,,}"; shift 2 ;;
        --lidar-backend) require_val "$@"; LIDAR_BACKEND_ARG="${2,,}"; shift 2 ;;
        --realism) require_val "$@"; REALISM_ARG="${2,,}"; shift 2 ;;
        --seed) require_val "$@"; SEED_ARG="$2"; shift 2 ;;
        --local-assets) LOCAL_ASSETS=1; shift ;;
        --enable-depth) ENABLE_DEPTH=1; shift ;;
        --enable-gpu-depth) ENABLE_GPU_DEPTH=1; ENABLE_DEPTH=1; shift ;;
        --depth-mode) require_val "$@"; DEPTH_MODE="${2,,}"; DEPTH_MODE_EXPLICIT=1; shift 2 ;;
        --peer-http) require_val "$@"; PEER_HTTP_ARG="$2"; shift 2 ;;
        --manual) MANUAL_MODE=1; shift ;;
        --joystick) ENABLE_JOYSTICK=1; shift ;;
        --joystick-device) require_val "$@"; ENABLE_JOYSTICK=1; JOYSTICK_DEVICE="$2"; shift 2 ;;
        --cp) require_val "$@"; CP_MODE="$2"; shift 2 ;;
        --slot) require_val "$@"; SIM_SLOT="$2"; shift 2 ;;
        --cpuset-cpus) require_val "$@"; WEB_CPUSET_CPUS="$2"; shift 2 ;;
        --timeout-s) require_val "$@"; TIMEOUT_S="$2"; shift 2 ;;
        --log-dir) require_val "$@"; LOG_DIR_ARG="$2"; shift 2 ;;
        --ready-file) require_val "$@"; READY_FILE="$2"; shift 2 ;;
        --dry-run) DRY_RUN=1; shift ;;
        --) shift; EXTRA_SIM_ARGS=("$@"); break ;;
        -h|--help) usage; exit 0 ;;
        *) echo "[run_gazebo_slam_only_pair] REFUSED: unknown option '$1'" >&2; usage >&2; exit 2 ;;
    esac
done

adapter_resolve_workspace "$AGENT_DRIVE_ROOT_ARG" "run_gazebo_slam_only_pair" || exit $?
# shellcheck source=../../../scripts/runtime/checked_mktemp.sh
source "${SIM_SCRIPTS}/runtime/checked_mktemp.sh"
# shellcheck source=../../../scripts/runtime/pid_guard.sh
source "${SIM_SCRIPTS}/runtime/pid_guard.sh"

case "$ROBOT_STEM" in
    leadshine1|leadshine2|leadshine3) ;;
    *) echo "[run_gazebo_slam_only_pair] REFUSED: unsupported --robot '${ROBOT_STEM}' (expected leadshine1|leadshine2|leadshine3)" >&2; exit 2 ;;
esac
case "$CP_MODE" in
    on|off) ;;
    *) echo "[run_gazebo_slam_only_pair] REFUSED: --cp must be on|off (got '${CP_MODE}')" >&2; exit 2 ;;
esac
if ! [[ "$SIM_SLOT" =~ ^[0-9]$ ]]; then
    echo "[run_gazebo_slam_only_pair] REFUSED: invalid --slot '${SIM_SLOT}' (expected integer 0..9)" >&2; exit 2
fi
if [ -n "${BUILDPOOL_SIM_SLOT:-}" ] && [ "$SIM_SLOT" != "$BUILDPOOL_SIM_SLOT" ]; then
    echo "[run_gazebo_slam_only_pair] REFUSED: --slot '${SIM_SLOT}' conflicts with leased BUILDPOOL_SIM_SLOT='${BUILDPOOL_SIM_SLOT}'" >&2; exit 2
fi
if [ -n "$WEB_CPUSET_CPUS" ] && ! [[ "$WEB_CPUSET_CPUS" =~ ^[0-9]+(-[0-9]+)?(,[0-9]+(-[0-9]+)?)*$ ]]; then
    echo "[run_gazebo_slam_only_pair] REFUSED: invalid --cpuset-cpus '${WEB_CPUSET_CPUS}'" >&2; exit 2
fi
if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
    validate_joystick_device_path "$JOYSTICK_DEVICE" "run_gazebo_slam_only_pair" || exit $?
fi
if [ "$ENABLE_GPU_DEPTH" -eq 1 ]; then
    if [ "$DEPTH_MODE_EXPLICIT" -eq 1 ] && [ "$DEPTH_MODE" = "cpu" ]; then
        echo "[run_gazebo_slam_only_pair] REFUSED: --enable-gpu-depth conflicts with --depth-mode cpu" >&2; exit 2
    fi
    DEPTH_MODE="gpu"
fi

pick_free_port() {
    local start_p="$1" avoid_p="${2:-0}"
    python3 -B - "$start_p" "$avoid_p" <<'PY'
import socket, sys
start_p, avoid_p = int(sys.argv[1]), int(sys.argv[2])
for port in range(start_p, start_p + 200):
    if port == avoid_p:
        continue
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        try:
            s.bind(("127.0.0.1", port))
            print(port); sys.exit(0)
        except OSError:
            continue
sys.exit(1)
PY
}

if [ "$SLAM_PORT" = "auto" ]; then SLAM_PORT="$(pick_free_port 9090 0)"; fi
if [ "$MOCK_PORT" = "auto" ]; then MOCK_PORT="$(pick_free_port 9091 "$SLAM_PORT")"; fi
for _p in "$SLAM_PORT" "$MOCK_PORT"; do
    if ! [[ "$_p" =~ ^[0-9]+$ ]] || [ "$_p" -lt 1 ] || [ "$_p" -gt 65535 ]; then
        echo "[run_gazebo_slam_only_pair] REFUSED: invalid HTTP port '${_p}'" >&2; exit 2
    fi
done
if [ "$SLAM_PORT" = "$MOCK_PORT" ]; then
    echo "[run_gazebo_slam_only_pair] REFUSED: --port (${SLAM_PORT}) and --mock-port (${MOCK_PORT}) must differ" >&2; exit 2
fi

PEER_HTTP_EFFECTIVE=""
if [ -n "$PEER_HTTP_ARG" ] && [ "$PEER_HTTP_ARG" != "none" ]; then
    if [ "$PEER_HTTP_ARG" = "auto" ]; then
        PEER_HTTP_EFFECTIVE="http://127.0.0.1:${SLAM_PORT}"
    elif [[ "$PEER_HTTP_ARG" =~ ^https?://[^/[:space:]]+$ ]]; then
        PEER_HTTP_EFFECTIVE="$PEER_HTTP_ARG"
    else
        echo "[run_gazebo_slam_only_pair] REFUSED: --peer-http must be an http:// or https:// origin without path (got '${PEER_HTTP_ARG}')" >&2; exit 2
    fi
fi

ROBOT_YAML="${GAZEBO_DIR}/robots/${ROBOT_STEM}.robot.yaml"
SIM_MODEL="$(gazebo_sim_model_for_profile "$ROBOT_YAML")" || exit 2

RESOLVED_EXEC_ARG="$AGENT_CONTAINER_ARG"
[ "$RESOLVED_EXEC_ARG" = "host" ] && RESOLVED_EXEC_ARG="none"
if [ "$MANUAL_MODE" -eq 0 ]; then
    resolve_web_execution_mode "$RESOLVED_EXEC_ARG" "$WEB_IMAGE_ARG" "$WEB_IMAGE_EXPLICIT" 0 "$DRY_RUN" "run_gazebo_slam_only_pair" || exit $?
else
    WEB_LAUNCH_MODE="manual"
    AGENT_CONTAINER=""
    WEB_IMAGE=""
fi

is_slam_only_gazebo_binary() {
    local container="$1" bin_path="$2"
    local probe='import os, sys
p = os.path.realpath(sys.argv[1])
with open(p, "rb") as fh:
    data = fh.read()
has_imu = b"[GazeboIMU]" in data
has_lidar = b"[LiDAR-Gazebo]" in data
if not has_lidar:
    bdir = os.path.dirname(p)
    for d in (os.path.join(bdir, "device_plugins"), os.path.join(bdir, "..", "device_plugins")):
        so_p = os.path.join(d, "sim_devices_lidar_plugin.so")
        drv_p = os.path.join(d, "sim_devices_lidar_plugin.driver")
        if os.path.isfile(so_p) and os.path.isfile(drv_p) and not os.path.islink(drv_p):
            with open(so_p, "rb") as pfh:
                if b"[LiDAR-Gazebo]" in pfh.read():
                    has_lidar = True
                    break
sys.exit(0 if (has_imu and has_lidar) else 1)'
    if [ -n "$container" ]; then
        docker exec "$container" python3 -c "$probe" "$bin_path" 2>/dev/null
    else
        python3 -c "$probe" "$bin_path" 2>/dev/null
    fi
}

is_client_dev_mock_gazebo_binary() {
    local container="$1" bin_path="$2"
    local probe='import os, sys
p = os.path.realpath(sys.argv[1])
with open(p, "rb") as fh:
    data = fh.read()
has_wheels = b"Gazebo Sim wheels (the motor file\x27s gazebo: block)" in data
page_idx = os.path.join(os.path.dirname(p), "client_dev_mock_page", "index.html")
has_page = os.path.isfile(page_idx)
sys.exit(0 if (has_wheels and has_page) else 1)'
    if [ -n "$container" ]; then
        docker exec "$container" python3 -c "$probe" "$bin_path" 2>/dev/null
    else
        python3 -c "$probe" "$bin_path" 2>/dev/null
    fi
}

resolve_pair_binary() {
    local kind="$1" explicit_bin="$2"
    local -a candidates=()
    local explicit=0
    if [ -n "$explicit_bin" ]; then
        candidates+=("$explicit_bin")
        explicit=1
    else
        local roots=()
        [ -n "$AGENT_DRIVE_ROOT" ] && roots+=("$AGENT_DRIVE_ROOT")
        if [ -n "$AGENT_CONTAINER" ]; then
            local c_src
            c_src="$(gazebo_container_src_dir "$AGENT_CONTAINER" "$AGENT_DRIVE_ROOT")"
            [ -n "$c_src" ] && roots+=("$c_src")
        fi
        local r
        for r in "${roots[@]}"; do
            if [ "$kind" = "slam_only" ]; then
                candidates+=("${r}/build_gazebo/app/agent_drive_slam_only" "${r}/build/app/agent_drive_slam_only")
            else
                candidates+=("${r}/build_gazebo/app/client_dev_mock/client_dev_mock" "${r}/build/app/client_dev_mock/client_dev_mock")
            fi
        done
    fi

    local cand is_exec
    local -a rejected=()
    for cand in "${candidates[@]}"; do
        is_exec=0
        if [ -n "$AGENT_CONTAINER" ]; then
            docker exec "$AGENT_CONTAINER" test -x "$cand" 2>/dev/null && is_exec=1 || true
        else
            [ -x "$cand" ] && is_exec=1 || true
        fi
        if [ "$is_exec" -eq 1 ]; then
            if [ "$kind" = "slam_only" ]; then
                if is_slam_only_gazebo_binary "$AGENT_CONTAINER" "$cand"; then SLAM_BIN="$cand"; return 0; fi
            else
                if is_client_dev_mock_gazebo_binary "$AGENT_CONTAINER" "$cand"; then MOCK_BIN="$cand"; return 0; fi
            fi
            rejected+=("$cand")
        fi
    done

    if [ "$explicit" -eq 1 ]; then
        if [ "$kind" = "slam_only" ]; then
            echo "[run_gazebo_slam_only_pair] REFUSED: --slam-only-binary '${explicit_bin}' failed Gazebo check (needs device_plugins/sim_devices_lidar_plugin.{so,driver} + [GazeboIMU])." >&2
        else
            echo "[run_gazebo_slam_only_pair] REFUSED: --mock-binary '${explicit_bin}' failed Gazebo check (needs Gazebo Sim wheels + sibling client_dev_mock_page/index.html)." >&2
        fi
        return 2
    fi
    if [ "$DRY_RUN" -eq 1 ]; then
        if [ "$kind" = "slam_only" ]; then SLAM_BIN="(unbuilt; needs BUILD_SIM_DEVICES=ON)"; else MOCK_BIN="(unbuilt; needs BUILD_SIM_DEVICES=ON)"; fi
        return 0
    fi
    echo "[run_gazebo_slam_only_pair] REFUSED: no valid Gazebo-enabled ${kind} binary found (rejected: ${rejected[*]:-none}). Rebuild with -DBUILD_SIM_DEVICES=ON." >&2
    return 2
}

SLAM_BIN=""
MOCK_BIN=""
if [ "$MANUAL_MODE" -eq 0 ]; then
    resolve_pair_binary "slam_only" "$SLAM_BIN_ARG" || exit $?
    resolve_pair_binary "client_dev_mock" "$MOCK_BIN_ARG" || exit $?
fi

RUN_DIR=""
CONT_RUN_DIR=""
LOG_DIR=""
CONT_LOG_DIR=""
AUTO_LOG_PARENT=""
SIM_PID=""
SPEED_PID=""
SLAM_PID=""
MOCK_PID=""
SLAM_CID_FILE=""
MOCK_CID_FILE=""
SLAM_WATCHDOG_PID=""
MOCK_WATCHDOG_PID=""
SIGNAL_RC=0

on_sigint() { SIGNAL_RC=130; exit 130; }
on_sigterm() { SIGNAL_RC=143; exit 143; }
on_sighup() { SIGNAL_RC=129; exit 129; }

stop_pair_member() {
    local label="$1" pid="$2" cid_file="$3" wd_pid="$4" needle="$5"
    if [ -n "$cid_file" ]; then
        stop_ephemeral_web_container "$cid_file"
    fi
    if [ -n "$AGENT_CONTAINER" ] && [ -n "$RUN_DIR" ] && [ -f "${RUN_DIR}/${label}.pid" ]; then
        local cpid
        cpid="$(tr -dc '0-9' <"${RUN_DIR}/${label}.pid" 2>/dev/null || true)"
        if [ -n "$cpid" ]; then
            docker exec "$AGENT_CONTAINER" bash -c '
                p="$1"; needle="$2"
                [ -r "/proc/${p}/cmdline" ] || exit 0
                cmd="$(tr "\0" " " <"/proc/${p}/cmdline" 2>/dev/null || true)"
                case "$cmd" in *"$needle"*) ;; *) exit 0 ;; esac
                kill -TERM "$p" 2>/dev/null || true
                for _ in $(seq 1 30); do [ ! -d "/proc/${p}" ] && exit 0; sleep 0.1; done
                kill -KILL "$p" 2>/dev/null || true
            ' _ "$cpid" "$needle" 2>/dev/null || true
        fi
    fi
    if [ -n "$pid" ]; then
        if [ -n "$cid_file" ]; then
            stop_child_with_exec_grace "$pid" 30 "docker" "$cid_file"
        elif [ -n "$AGENT_CONTAINER" ]; then
            stop_child_with_exec_grace "$pid" 30 "$AGENT_CONTAINER" "$CONT_RUN_DIR"
        else
            stop_child_with_exec_grace "$pid" 30 "main.yaml" "$CONT_RUN_DIR"
        fi
    fi
    if [ -n "$wd_pid" ]; then
        kill -TERM "$wd_pid" 2>/dev/null || true
        wait "$wd_pid" 2>/dev/null || true
    fi
}

cleanup() {
    local rc=$?
    trap '' INT TERM HUP
    trap - EXIT
    [ "$SIGNAL_RC" -ne 0 ] && rc="$SIGNAL_RC"
    [ -n "$SPEED_PID" ] && kill -TERM "$SPEED_PID" 2>/dev/null || true
    stop_pair_member "client_dev_mock" "$MOCK_PID" "$MOCK_CID_FILE" "$MOCK_WATCHDOG_PID" "${CONT_RUN_DIR}/profile_client_dev_mock/main.yaml"
    MOCK_PID=""; MOCK_WATCHDOG_PID=""
    stop_pair_member "slam_only" "$SLAM_PID" "$SLAM_CID_FILE" "$SLAM_WATCHDOG_PID" "${CONT_RUN_DIR}/profile_slam_only/main.yaml"
    SLAM_PID=""; SLAM_WATCHDOG_PID=""
    stop_sim_process "$RUN_DIR" "$SIM_PID"
    SIM_PID=""
    if [ -n "$SPEED_PID" ]; then wait "$SPEED_PID" 2>/dev/null || true; fi
    if [ -n "$RUN_DIR" ] && [ -d "$RUN_DIR" ]; then rm -rf "$RUN_DIR"; fi
    if [ -n "$LOG_DIR" ] && [ -d "$LOG_DIR" ] && [ "$DRY_RUN" -eq 0 ]; then
        echo "[run_gazebo_slam_only_pair] Logs preserved in: ${LOG_DIR}" >&2
    fi
    exit "$rc"
}
trap on_sigint INT
trap on_sigterm TERM
trap on_sighup HUP
trap cleanup EXIT

WORKSPACE_PARENT="$(dirname "${AGENT_DRIVE_ROOT:-$SIM_DIR}")"
RUN_BASE="${TMPDIR:-/tmp}"
if [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_DRIVE_ROOT" ]; then
    RUN_BASE="$WORKSPACE_PARENT"
fi
checked_mktemp -d -p "$RUN_BASE" .gazebo_slam_only_pair.XXXXXX || exit 1
RUN_DIR="$CHECKED_MKTEMP_PATH"
chmod 0700 "$RUN_DIR"
CONT_RUN_DIR="$RUN_DIR"
[ "$WEB_LAUNCH_MODE" = "ephemeral" ] && CONT_RUN_DIR="/run/gazebo_slam_only_pair"

if [ -n "$LOG_DIR_ARG" ]; then
    LOG_DIR="$(python3 -B -c 'import os, sys; print(os.path.abspath(sys.argv[1]))' "$LOG_DIR_ARG")"
elif [ "$DRY_RUN" -eq 0 ]; then
    AUTO_LOG_PARENT="${WORKSPACE_PARENT}/gazebo_robot_logs"
    LOG_DIR="${AUTO_LOG_PARENT}/slam_only_pair_${ROBOT_STEM}_$(date +%Y%m%d_%H%M%S)_$$"
    mkdir -p "$AUTO_LOG_PARENT"
    mkdir -m 0700 "$LOG_DIR"
    : > "${LOG_DIR}/.gazebo_robot_auto_log"
    prune_auto_log_dirs "$AUTO_LOG_PARENT" "$LOG_DIR" 10
fi
if [ "$DRY_RUN" -eq 0 ]; then
    mkdir -p "$LOG_DIR" "${LOG_DIR}/slam_only_logs" "${LOG_DIR}/client_dev_mock_logs" "${LOG_DIR}/runtime_errors"
    LOG_DIR="$(cd "$LOG_DIR" && pwd)"
    CONT_LOG_DIR="$LOG_DIR"
    [ "$WEB_LAUNCH_MODE" = "ephemeral" ] && CONT_LOG_DIR="/run/gazebo_logs"
fi

STAGE_CMD=(
    python3 -B "${SCRIPT_DIR}/stage_slam_only_pair.py"
    --gazebo-dir "$GAZEBO_DIR"
    --sim-dir "$SIM_DIR"
    --robot "$ROBOT_STEM"
    --out-dir "$RUN_DIR"
    --slot "$SIM_SLOT"
    --cp "$CP_MODE"
)
[ "$ENABLE_JOYSTICK" -eq 1 ] && STAGE_CMD+=(--joystick)
[ "$ENABLE_DEPTH" -eq 1 ] && STAGE_CMD+=(--enable-depth)
"${STAGE_CMD[@]}" >/dev/null

if [ -f "$WORLD_ARG" ]; then
    RESOLVED_WORLD="$(cd "$(dirname "$WORLD_ARG")" && pwd)/$(basename "$WORLD_ARG")"
elif RESOLVED_WORLD="$("${SIM_SCRIPTS}/run_gazebo_sim.sh" --resolve-world "$WORLD_ARG" 2>/dev/null)" && [ -f "$RESOLVED_WORLD" ]; then
    :
else
    echo "[run_gazebo_slam_only_pair] REFUSED: world SDF '${WORLD_ARG}' not found" >&2; exit 2
fi
MAP_STEM="$(basename "$RESOLVED_WORLD" .sdf)"
mkdir -p "${RUN_DIR}/maps"
python3 -B "${SIM_SCRIPTS}/generators/generate_world_map.py" \
    --world "$RESOLVED_WORLD" \
    --write-map "${RUN_DIR}/maps/${MAP_STEM}.pcd" >/dev/null
MAP_FILE="maps/${MAP_STEM}.pcd"

SIM_CMD=(
    "${SIM_SCRIPTS}/run_gazebo_sim.sh"
    "--${MODE}"
    --gpu "$GPU_ARG"
    --robot "$SIM_MODEL"
    --world "$RESOLVED_WORLD"
    --parent-pid "$$"
    --timeout-s "$TIMEOUT_S"
    --slot "$SIM_SLOT"
)
[ "$GPU_RUNTIME_ARG" != "auto" ] && SIM_CMD+=(--gpu-runtime "$GPU_RUNTIME_ARG")
[ -n "$LIDAR_BACKEND_ARG" ] && SIM_CMD+=(--lidar-backend "$LIDAR_BACKEND_ARG")
[ -n "$REALISM_ARG" ] && SIM_CMD+=(--realism "$REALISM_ARG")
[ "$IMAGE_EXPLICIT" -eq 1 ] && SIM_CMD+=(--image "$IMAGE")
[ -n "$SEED_ARG" ] && SIM_CMD+=(--seed "$SEED_ARG")
[ "$LOCAL_ASSETS" -eq 1 ] && SIM_CMD+=(--local-assets)
if [ "$ENABLE_GPU_DEPTH" -eq 1 ]; then
    SIM_CMD+=(--enable-gpu-depth)
elif [ "$ENABLE_DEPTH" -eq 1 ]; then
    SIM_CMD+=(--enable-depth)
    [ "$DEPTH_MODE_EXPLICIT" -eq 1 ] && SIM_CMD+=(--depth-mode "$DEPTH_MODE")
fi
[ "$ENABLE_JOYSTICK" -eq 1 ] && SIM_CMD+=(--joystick --joystick-device "$JOYSTICK_DEVICE")
if [ "${#EXTRA_SIM_ARGS[@]}" -gt 0 ]; then SIM_CMD+=("${EXTRA_SIM_ARGS[@]}"); fi

write_manual_pair_env_sh() {
    local env_file="${RUN_DIR}/env.sh"
    local peer_export=""
    [ -n "$PEER_HTTP_EFFECTIVE" ] && peer_export="export CLIENT_DEV_MOCK_PEER_HTTP=\"${PEER_HTTP_EFFECTIVE}\""
    cat > "$env_file" <<EOF
# Source this file in Terminal 2 (agent_drive_slam_only) and Terminal 3 (client_dev_mock):
#   source ${env_file}
export AGENT_DRIVE_SIM_RUN_DIR="${RUN_DIR}"
export AGENT_DRIVE_SIM_LOG_DIR="${LOG_DIR:-$RUN_DIR}"
export AGENT_DRIVE_SLAM_ONLY_CONFIG="\${AGENT_DRIVE_SIM_RUN_DIR}/profile_slam_only/main.yaml"
export AGENT_DRIVE_CLIENT_DEV_MOCK_CONFIG="\${AGENT_DRIVE_SIM_RUN_DIR}/profile_client_dev_mock/main.yaml"
export AGENT_DRIVE_SIM_MAP="${MAP_FILE}"
export AGENT_DRIVE_SLAM_ONLY_PORT="${SLAM_PORT}"
export AGENT_DRIVE_CLIENT_DEV_MOCK_PORT="${MOCK_PORT}"
export AGENT_DRIVE_SIM_ROBOT="${ROBOT_STEM}"
export AGENT_DRIVE_SIM_SLOT="${SIM_SLOT}"
export OMP_NUM_THREADS="\${OMP_NUM_THREADS:-4}"
export OMP_WAIT_POLICY="\${OMP_WAIT_POLICY:-passive}"
${peer_export}

run_agent_drive_slam_only() {
    local bin="\${1:-./build_gazebo/app/agent_drive_slam_only}"
    [ \$# -gt 0 ] && shift
    (cd "\$AGENT_DRIVE_SIM_RUN_DIR" && exec "\$bin" "\$AGENT_DRIVE_SLAM_ONLY_CONFIG" "--port=\${AGENT_DRIVE_SLAM_ONLY_PORT}" "\$@")
}

run_client_dev_mock() {
    local bin="\${1:-./build_gazebo/app/client_dev_mock/client_dev_mock}"
    [ \$# -gt 0 ] && shift
    (cd "\$AGENT_DRIVE_SIM_RUN_DIR" && exec "\$bin" "\$AGENT_DRIVE_CLIENT_DEV_MOCK_CONFIG" "--port=\${AGENT_DRIVE_CLIENT_DEV_MOCK_PORT}" "\$@")
}
EOF
    chmod 0644 "$env_file"
}

if [ "$DRY_RUN" -eq 1 ]; then
    "${SIM_CMD[@]}" --dry-run
    JOY_SUMMARY="joystick=off"
    [ "$ENABLE_JOYSTICK" -eq 1 ] && JOY_SUMMARY="joystick=on joystick_device=${JOYSTICK_DEVICE}"
    echo "DRY_RUN_SLAM_ONLY_PAIR: PASS robot=${ROBOT_STEM} sim_model=${SIM_MODEL} world=${RESOLVED_WORLD} port=${SLAM_PORT} mock_port=${MOCK_PORT} slot=${SIM_SLOT} cp=${CP_MODE} enable_depth=${ENABLE_DEPTH} enable_gpu_depth=${ENABLE_GPU_DEPTH} peer_http=${PEER_HTTP_EFFECTIVE:-none} cpuset=${WEB_CPUSET_CPUS:-none} web_mode=${WEB_LAUNCH_MODE} manual=${MANUAL_MODE} slam_bin=${SLAM_BIN:-none} mock_bin=${MOCK_BIN:-none} ${JOY_SUMMARY}"
    if [ "$MANUAL_MODE" -eq 1 ]; then
        write_manual_pair_env_sh
        echo "DRY_RUN_MANUAL_PAIR: env_sh=${RUN_DIR}/env.sh slam_config=${RUN_DIR}/profile_slam_only/main.yaml mock_config=${RUN_DIR}/profile_client_dev_mock/main.yaml port=${SLAM_PORT} mock_port=${MOCK_PORT}"
    fi
    exit 0
fi

SIM_CMD+=(--container-log "${LOG_DIR}/gazebo_sim_container.log" --ready-file "${RUN_DIR}/gazebo.ready" --run-meta-file "${RUN_DIR}/gazebo.meta")
GAZEBO_LOG="${LOG_DIR}/gazebo.log"
SLAM_LOG="${LOG_DIR}/slam_only.log"
MOCK_LOG="${LOG_DIR}/client_dev_mock.log"

echo "[run_gazebo_slam_only_pair] Starting Gazebo (${ROBOT_STEM}/${SIM_MODEL}, world=${MAP_STEM}, slot=${SIM_SLOT}, mode=${MODE})..."
setsid "${SIM_CMD[@]}" >"$GAZEBO_LOG" 2>&1 &
SIM_PID=$!

WAIT_TICKS="$(python3 -c 'import sys; print(max(10, int(float(sys.argv[1]) * 10)))' "$TIMEOUT_S")"
for _ in $(seq 1 "$WAIT_TICKS"); do
    [ -f "${RUN_DIR}/gazebo.ready" ] && break
    if [ ! -d "/proc/${SIM_PID}" ]; then
        echo "[run_gazebo_slam_only_pair] FATAL: simulator exited early (see ${GAZEBO_LOG})" >&2
        cat "$GAZEBO_LOG" >&2 || true; exit 1
    fi
    sleep 0.1
done
[ -f "${RUN_DIR}/gazebo.ready" ] || { echo "[run_gazebo_slam_only_pair] FATAL: simulator timeout (${TIMEOUT_S}s)" >&2; exit 1; }

start_speed_monitor

if [ "$MANUAL_MODE" -eq 1 ]; then
    write_manual_pair_env_sh
    cat <<EOF
========================================================================
GAZEBO_SLAM_ONLY_PAIR_MANUAL_READY
  Robot:          ${ROBOT_STEM} (${SIM_MODEL}), slot=${SIM_SLOT}
  Env script:     source ${RUN_DIR}/env.sh
  Terminal 2:     run_agent_drive_slam_only  # http://127.0.0.1:${SLAM_PORT}
  Terminal 3:     run_client_dev_mock        # http://127.0.0.1:${MOCK_PORT}
  Logs:           ${LOG_DIR}/
========================================================================
EOF
    if [ -n "$READY_FILE" ]; then
        printf 'READY mode=manual robot=%s slot=%s port=%s mock_port=%s env_sh=%s\n' \
            "$ROBOT_STEM" "$SIM_SLOT" "$SLAM_PORT" "$MOCK_PORT" "${RUN_DIR}/env.sh" >"${READY_FILE}.tmp.$$"
        mv "${READY_FILE}.tmp.$$" "$READY_FILE"
    fi
    while [ -d "/proc/${SPEED_PID}" ] && [ -d "/proc/${SIM_PID}" ]; do sleep 0.2; done
    exit 0
fi

COMMON_ENV_ARGS=(
    -e "AGENT_DRIVE_RUNTIME_ERRORS_DIR=${CONT_LOG_DIR}/runtime_errors"
    -e "OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}"
    -e "OMP_WAIT_POLICY=${OMP_WAIT_POLICY:-passive}"
)
for _lk in "${LOG_SAVE_KEYS[@]}"; do
    [ -n "${!_lk:-}" ] && COMMON_ENV_ARGS+=(-e "${_lk}=${!_lk}")
done
MOCK_EXTRA_ENV=()
[ -n "$PEER_HTTP_EFFECTIVE" ] && MOCK_EXTRA_ENV+=(-e "CLIENT_DEV_MOCK_PEER_HTTP=${PEER_HTTP_EFFECTIVE}")

mkdir -p "${RUN_DIR}/run_slam_only" "${RUN_DIR}/run_client_dev_mock"
ln -s "${CONT_LOG_DIR}/slam_only_logs" "${RUN_DIR}/run_slam_only/logs"
ln -s "${CONT_LOG_DIR}/client_dev_mock_logs" "${RUN_DIR}/run_client_dev_mock/logs"
ln -s "${CONT_RUN_DIR}/maps" "${RUN_DIR}/run_slam_only/maps"
ln -s "${CONT_RUN_DIR}/maps" "${RUN_DIR}/run_client_dev_mock/maps"

if [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
    DOCKER_EXTRA=()
    [ -n "$WEB_CPUSET_CPUS" ] && DOCKER_EXTRA+=(--cpuset-cpus "$WEB_CPUSET_CPUS")
    AD_RO_MOUNT=()
    [ -n "$AGENT_DRIVE_ROOT" ] && [ -d "$AGENT_DRIVE_ROOT" ] && AD_RO_MOUNT=(--mount "type=bind,src=${AGENT_DRIVE_ROOT},dst=/opt/agent_drive,readonly")

    SLAM_REAL_BIN="$(realpath -e -- "$SLAM_BIN")"
    SLAM_MOUNTS=(--mount "type=bind,src=${SLAM_REAL_BIN},dst=/run/agent_drive_slam_only,readonly")
    if _dp_dir="$(resolve_host_device_plugins_dir "$SLAM_REAL_BIN" 2>/dev/null)" && [ -n "$_dp_dir" ]; then
        SLAM_MOUNTS+=(--mount "type=bind,src=${_dp_dir},dst=/run/device_plugins,readonly")
    fi
    [ -d "$(dirname "$SLAM_REAL_BIN")/lib" ] && SLAM_MOUNTS+=(--mount "type=bind,src=$(realpath -e -- "$(dirname "$SLAM_REAL_BIN")/lib"),dst=/run/lib,readonly")

    SLAM_CID_FILE="${RUN_DIR}/slam_only.cid"
    SLAM_WATCHDOG_PID="$(start_ephemeral_web_watchdog "$$" "$SLAM_CID_FILE")"
    docker run --rm --pull=never --cidfile "$SLAM_CID_FILE" --network host \
        --cap-drop ALL --security-opt no-new-privileges:true --user "$(id -u):$(id -g)" \
        "${DOCKER_EXTRA[@]}" "${AD_RO_MOUNT[@]}" \
        --mount "type=bind,src=${RUN_DIR},dst=${CONT_RUN_DIR}" \
        --mount "type=bind,src=${LOG_DIR},dst=${CONT_LOG_DIR}" \
        "${SLAM_MOUNTS[@]}" "${COMMON_ENV_ARGS[@]}" \
        --workdir "${CONT_RUN_DIR}/run_slam_only" -e "HOME=${CONT_RUN_DIR}/home_slam" \
        --entrypoint /bin/bash "$WEB_IMAGE" -ec '
            mkdir -p "$HOME"
            exec /run/agent_drive_slam_only "$1" "--port=$2"
        ' _ "${CONT_RUN_DIR}/profile_slam_only/main.yaml" "$SLAM_PORT" >"$SLAM_LOG" 2>&1 &
    SLAM_PID=$!

    MOCK_REAL_BIN="$(realpath -e -- "$MOCK_BIN")"
    MOCK_BIN_DIR="$(dirname "$MOCK_REAL_BIN")"
    MOCK_PAGE_DIR="$(realpath -e -- "${MOCK_BIN_DIR}/client_dev_mock_page")"
    MOCK_MOUNTS=(
        --mount "type=bind,src=${MOCK_REAL_BIN},dst=/run/client_dev_mock,readonly"
        --mount "type=bind,src=${MOCK_PAGE_DIR},dst=/run/client_dev_mock_page,readonly"
    )
    [ -d "${MOCK_BIN_DIR}/lib" ] && MOCK_MOUNTS+=(--mount "type=bind,src=$(realpath -e -- "${MOCK_BIN_DIR}/lib"),dst=/run/lib,readonly")
    MOCK_JOY_ARGS=()
    [ "$ENABLE_JOYSTICK" -eq 1 ] && append_joystick_docker_args MOCK_JOY_ARGS "$JOYSTICK_DEVICE"

    MOCK_CID_FILE="${RUN_DIR}/client_dev_mock.cid"
    MOCK_WATCHDOG_PID="$(start_ephemeral_web_watchdog "$$" "$MOCK_CID_FILE")"
    docker run --rm --pull=never --cidfile "$MOCK_CID_FILE" --network host \
        --cap-drop ALL --security-opt no-new-privileges:true --user "$(id -u):$(id -g)" \
        "${DOCKER_EXTRA[@]}" "${MOCK_JOY_ARGS[@]}" "${AD_RO_MOUNT[@]}" \
        --mount "type=bind,src=${RUN_DIR},dst=${CONT_RUN_DIR}" \
        --mount "type=bind,src=${LOG_DIR},dst=${CONT_LOG_DIR}" \
        "${MOCK_MOUNTS[@]}" "${COMMON_ENV_ARGS[@]}" "${MOCK_EXTRA_ENV[@]}" \
        --workdir "${CONT_RUN_DIR}/run_client_dev_mock" -e "HOME=${CONT_RUN_DIR}/home_mock" \
        --entrypoint /bin/bash "$WEB_IMAGE" -ec '
            mkdir -p "$HOME"
            exec /run/client_dev_mock "$1" "--port=$2"
        ' _ "${CONT_RUN_DIR}/profile_client_dev_mock/main.yaml" "$MOCK_PORT" >"$MOCK_LOG" 2>&1 &
    MOCK_PID=$!
elif [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_CONTAINER" ]; then
    docker exec -i -u "$(id -u):$(id -g)" "${COMMON_ENV_ARGS[@]}" "$AGENT_CONTAINER" bash -c '
        set -euo pipefail; mkdir -p "$1/home_slam"; export HOME="$1/home_slam"
        cd "$1/run_slam_only"; echo "$$" > "$1/slam_only.pid"
        exec "$2" "$1/profile_slam_only/main.yaml" "--port=$3"
    ' _ "$CONT_RUN_DIR" "$SLAM_BIN" "$SLAM_PORT" >"$SLAM_LOG" 2>&1 &
    SLAM_PID=$!
    docker exec -i -u "$(id -u):$(id -g)" "${COMMON_ENV_ARGS[@]}" "${MOCK_EXTRA_ENV[@]}" "$AGENT_CONTAINER" bash -c '
        set -euo pipefail; mkdir -p "$1/home_mock"; export HOME="$1/home_mock"
        cd "$1/run_client_dev_mock"; echo "$$" > "$1/client_dev_mock.pid"
        exec "$2" "$1/profile_client_dev_mock/main.yaml" "--port=$3"
    ' _ "$CONT_RUN_DIR" "$MOCK_BIN" "$MOCK_PORT" >"$MOCK_LOG" 2>&1 &
    MOCK_PID=$!
else
    (
        cd "${RUN_DIR}/run_slam_only"
        export AGENT_DRIVE_RUNTIME_ERRORS_DIR="${LOG_DIR}/runtime_errors"
        export OMP_NUM_THREADS="${OMP_NUM_THREADS:-4}"
        export OMP_WAIT_POLICY="${OMP_WAIT_POLICY:-passive}"
        exec "$SLAM_BIN" "${RUN_DIR}/profile_slam_only/main.yaml" "--port=${SLAM_PORT}"
    ) >"$SLAM_LOG" 2>&1 &
    SLAM_PID=$!
    (
        cd "${RUN_DIR}/run_client_dev_mock"
        export AGENT_DRIVE_RUNTIME_ERRORS_DIR="${LOG_DIR}/runtime_errors"
        export OMP_NUM_THREADS="${OMP_NUM_THREADS:-4}"
        export OMP_WAIT_POLICY="${OMP_WAIT_POLICY:-passive}"
        [ -n "$PEER_HTTP_EFFECTIVE" ] && export CLIENT_DEV_MOCK_PEER_HTTP="$PEER_HTTP_EFFECTIVE"
        exec "$MOCK_BIN" "${RUN_DIR}/profile_client_dev_mock/main.yaml" "--port=${MOCK_PORT}"
    ) >"$MOCK_LOG" 2>&1 &
    MOCK_PID=$!
fi

# Wait for both HTTP servers and client_dev_mock motor link.
python3 -B - "$SLAM_PORT" "$MOCK_PORT" "$TIMEOUT_S" "$SLAM_PID" "$MOCK_PID" "$SIM_PID" <<'PY' || { tail -n 50 "$SLAM_LOG" "$MOCK_LOG" >&2 || true; exit 1; }
import json, os, sys, time, urllib.request
s_port, m_port, timeout_s = int(sys.argv[1]), int(sys.argv[2]), float(sys.argv[3])
s_pid, m_pid, sim_pid = int(sys.argv[4]), int(sys.argv[5]), int(sys.argv[6])
deadline = time.monotonic() + timeout_s
s_ok = m_ok = motor_ok = False
while time.monotonic() < deadline:
    for name, pid in (("agent_drive_slam_only", s_pid), ("client_dev_mock", m_pid), ("Gazebo", sim_pid)):
        if not os.path.isdir(f"/proc/{pid}"):
            print(f"[run_gazebo_slam_only_pair] FATAL: {name} exited before becoming ready", file=sys.stderr)
            sys.exit(1)
    if not s_ok:
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{s_port}/api/status", timeout=0.5) as r:
                s_ok = r.status == 200
        except Exception:
            pass
    if not m_ok:
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{m_port}/api/status", timeout=0.5) as r:
                m_ok = r.status == 200
        except Exception:
            pass
    if m_ok and not motor_ok:
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{m_port}/api/motor/status", timeout=0.5) as r:
                motor_ok = json.loads(r.read().decode("utf-8")).get("motor_connected") is True
        except Exception:
            pass
    if s_ok and m_ok and motor_ok:
        sys.exit(0)
    time.sleep(0.2)
print(f"[run_gazebo_slam_only_pair] FATAL: readiness timeout (slam_http={s_ok} mock_http={m_ok} motor_connected={motor_ok})", file=sys.stderr)
sys.exit(1)
PY

cat <<EOF
========================================================================
GAZEBO_SLAM_ONLY_PAIR_RUNNING
  Robot:               ${ROBOT_STEM} (${SIM_MODEL}, slot=${SIM_SLOT})
  World / Map:         ${MAP_STEM} (${MAP_FILE})
  slam_only UI:        http://127.0.0.1:${SLAM_PORT}
  client_dev_mock UI:  http://127.0.0.1:${MOCK_PORT} (peer_http=${PEER_HTTP_EFFECTIVE:-none})
  Logs:                ${LOG_DIR}/ (gazebo.log, slam_only.log, client_dev_mock.log)
  Stop cleanly:        Press Ctrl+C
========================================================================
EOF

if [ -n "$READY_FILE" ]; then
    printf 'READY robot=%s slot=%s port=%s mock_port=%s log_dir=%s\n' \
        "$ROBOT_STEM" "$SIM_SLOT" "$SLAM_PORT" "$MOCK_PORT" "$LOG_DIR" >"${READY_FILE}.tmp.$$"
    mv "${READY_FILE}.tmp.$$" "$READY_FILE"
fi

while [ -d "/proc/${SIM_PID}" ] && [ -d "/proc/${SLAM_PID}" ] && [ -d "/proc/${MOCK_PID}" ] && [ -d "/proc/${SPEED_PID}" ]; do
    sleep 0.2
done
