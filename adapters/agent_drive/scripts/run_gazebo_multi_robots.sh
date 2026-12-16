#!/usr/bin/env bash
# Generic N-robot multi-model, multi-binary Gazebo Jetty launcher for agent_drive.
# Supports homogeneous (--robot smart_cart --count N), heterogeneous (--robots r1,r2,...),
# per-robot spawn & binary specs (--robot profile@x,y,yaw[:/path/to/binary]), --spec,
# manual terminal mode (--manual / --sim-only), auto all-in-one mode (--launch-agents / --auto),
# and one-step teardown (--stop <state_dir>).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./adapter_workspace.sh
source "${SCRIPT_DIR}/adapter_workspace.sh"

WORLD_ARG="calibration_room.sdf"
ROBOT_ARGS=()
ROBOTS_CSV=""
SPEC_ARG=""
COUNT_ARG=""
NAMES_CSV=""
POSES_ARG=""
ORIGIN_ARG=""
SPACING_ARG="1.8"
LAYOUT_ARG="auto"
MIN_SEP_ARG="0.80"
SPAWN_Z_ARG="0.02"
PORT_BASE_ARG="26550"
PORT_STRIDE_ARG="100"
WEB_PORT_BASE_ARG="9091"
FMS_PORT_BASE_ARG="5611"
VCAN_BASE_ARG="10"
SEED_ARG="20261215"
MODE="headless"
GPU_ARG="auto"
LIDAR_BACKEND_ARG="swept"
BIND_IP=""
IMAGE="${GAZEBO_SIM_IMAGE:-gazebo_sim:local}"
IMAGE_EXPLICIT=0
[ -n "${GAZEBO_SIM_IMAGE:-}" ] && IMAGE_EXPLICIT=1
ENABLE_CAMERAS=0
CAMERA_WIDTH=""
CAMERA_HEIGHT=""
CAMERA_FPS=""
ENABLE_DEPTH=0
ENABLE_ARM=0
ENABLE_BLOB_TRACKER=0
FUSION_MODE="lidar"
SIM_ONLY=1
SIM_ONLY_EXPLICIT=0
LAUNCH_AGENTS=0
STOP_ARG=""
DRY_RUN=0
CONFIG_OUT_DIR=""
AGENT_DRIVE_ROOT_ARG=""
WEB_BIN_ARG=""
AGENT_CONTAINER_ARG="auto"
WEB_IMAGE_ARG=""
LOG_DIR_ARG=""
TIMEOUT_S="60"
ENABLE_JOYSTICK=0
JOYSTICK_DEVICE=""

usage() {
    cat <<'EOF'
Usage: run_gazebo_multi_robots.sh [options]

Launch ANY count N (1..32) of homogeneous or heterogeneous robots in ONE shared Gazebo world
with ONE shared binary OR independent custom binaries per robot.

Robot & world selection:
  --world <name-or-path>        World name (with or without .sdf), category/name.sdf, or host path
  --robot <spec>                Repeatable robot/profile spec: <profile>[@x,y,yaw[:/path/to/binary]]
                                (use a single --robot <profile> with --count N; default: smart_cart)
  --count <N>                   Number of robots when using a single --robot (N >= 1; default: 1)
  --robots <s1,s2,...>          Comma-separated robot specs for mixed fleets
  --spec "<s1> + <s2> + ..."    Plus-separated fleet spec expression
  --names <n1,n2,...>           Optional comma-separated robot names (length N)
  --poses "x,y,yaw;..."         Optional semicolon-separated explicit spawn poses (length N)
  --origin "x,y,yaw"            Optional anchor pose for automatic placement
  --spacing <m>                 Automatic placement spacing in metres (default: 1.8)
  --layout auto|row|grid        Automatic placement layout (default: auto)
  --min-separation <m>          Minimum pairwise XY spawn separation in metres (default: 0.80)
  --spawn-z <m>                 Default spawn Z height in metres (default: 0.02)

Ports, GPU, sensors & simulation:
  --port-base <int>             First robot GZS1 port base (default: 26550)
  --port-stride <int>           Per-robot GZS1 port stride >= 50 (default: 100)
  --web-port-base <int>         First robot HTTP web port (default: 9091)
  --fms-port-base <int>         First robot FMS TCP port (default: 5611)
  --vcan-base <int>             First robot vcan index (default: 10 -> vcan10, vcan11, ...)
  --lidar-backend <mode>        2D LiDAR backend: swept|gpu_lidar (default: swept)
  --gpu cpu|nvidia|auto         GPU selection (default: auto)
  --headless|--gui              Gazebo display mode (default: headless)
  --enable-cameras|--enable-depth|--enable-arm|--enable-blob-tracker
  --camera-width <W> --camera-height <H> --camera-fps <Hz>
  --fusion-mode <mode>          lidar|vision_lidar|vision_only (default: lidar)
  --seed <uint32>               Master fleet RNG seed 1..4294967295 (default: 20261215)
  --fleet-bind-ip <ip>          Optional RFC1918 IPv4 bind override for multi-host fleet mode
  --image <tag>                 Simulator image tag (default: $GAZEBO_SIM_IMAGE or gazebo_sim:local)
  --timeout-s <float>           Startup timeout in seconds (default: 60)

Execution mode:
  --sim-only|--manual           Launch Gazebo + bridges, stage configs + env_<robot>.sh, print Terminal 1..N commands
  --launch-agents|--auto        All-in-one mode: launch Gazebo + all N agent_drive_web_live binaries
  --stop <state_dir>            Stop a running fleet cleanly from its state directory and exit
  --config-out-dir <dir>        Write generated fleet.yaml, fleet_manifest.json, env_*.sh and configs here
  --agent-drive-root <path>     Path to agent_drive checkout
  --binary <path>               Default agent_drive_web_live binary path (overridden per-robot via :binary)
  --agent-container <mode>      Agent container mode (auto|ephemeral|none|<container>)
  --web-image <tag|none>        Ephemeral agent_drive Docker image
  --log-dir <path>              Persistent log folder
  --joystick                    Enable host joystick passthrough
  --joystick-device <path>      Host input device path under /dev/input/* (implies --joystick)
  --dry-run                     Validate world/robots/poses/ports, stage configs, print commands, exit 0
  -h, --help                    Show this help and exit 0
EOF
}

require_val() {
    if [ "$#" -lt 2 ] || [ -z "${2}" ]; then
        echo "[run_gazebo_multi_robots] REFUSED: option '${1}' requires a non-empty argument" >&2
        exit 2
    fi
}

while [ $# -gt 0 ]; do
    case "$1" in
        --world) require_val "$@"; WORLD_ARG="$2"; shift 2 ;;
        --robot) require_val "$@"; ROBOT_ARGS+=("$2"); shift 2 ;;
        --robots) require_val "$@"; ROBOTS_CSV="$2"; shift 2 ;;
        --spec) require_val "$@"; SPEC_ARG="$2"; shift 2 ;;
        --count) require_val "$@"; COUNT_ARG="$2"; shift 2 ;;
        --names) require_val "$@"; NAMES_CSV="$2"; shift 2 ;;
        --poses) require_val "$@"; POSES_ARG="$2"; shift 2 ;;
        --origin) require_val "$@"; ORIGIN_ARG="$2"; shift 2 ;;
        --spacing) require_val "$@"; SPACING_ARG="$2"; shift 2 ;;
        --layout) require_val "$@"; LAYOUT_ARG="$2"; shift 2 ;;
        --min-separation) require_val "$@"; MIN_SEP_ARG="$2"; shift 2 ;;
        --spawn-z) require_val "$@"; SPAWN_Z_ARG="$2"; shift 2 ;;
        --port-base) require_val "$@"; PORT_BASE_ARG="$2"; shift 2 ;;
        --port-stride) require_val "$@"; PORT_STRIDE_ARG="$2"; shift 2 ;;
        --web-port-base) require_val "$@"; WEB_PORT_BASE_ARG="$2"; shift 2 ;;
        --fms-port-base) require_val "$@"; FMS_PORT_BASE_ARG="$2"; shift 2 ;;
        --vcan-base) require_val "$@"; VCAN_BASE_ARG="$2"; shift 2 ;;
        --seed) require_val "$@"; SEED_ARG="$2"; shift 2 ;;
        --headless) MODE="headless"; shift ;;
        --gui) MODE="gui"; shift ;;
        --gpu) require_val "$@"; GPU_ARG="$2"; shift 2 ;;
        --lidar-backend) require_val "$@"; LIDAR_BACKEND_ARG="$2"; shift 2 ;;
        --fleet-bind-ip) require_val "$@"; BIND_IP="$2"; shift 2 ;;
        --image) require_val "$@"; IMAGE="$2"; IMAGE_EXPLICIT=1; shift 2 ;;
        --enable-cameras) ENABLE_CAMERAS=1; shift ;;
        --camera-width) require_val "$@"; CAMERA_WIDTH="$2"; shift 2 ;;
        --camera-height) require_val "$@"; CAMERA_HEIGHT="$2"; shift 2 ;;
        --camera-fps) require_val "$@"; CAMERA_FPS="$2"; shift 2 ;;
        --enable-depth) ENABLE_DEPTH=1; shift ;;
        --enable-arm) ENABLE_ARM=1; shift ;;
        --enable-blob-tracker) ENABLE_BLOB_TRACKER=1; shift ;;
        --fusion-mode) require_val "$@"; FUSION_MODE="$2"; shift 2 ;;
        --sim-only|--manual) SIM_ONLY=1; SIM_ONLY_EXPLICIT=1; shift ;;
        --launch-agents|--all-in-one|--auto) LAUNCH_AGENTS=1; SIM_ONLY=0; shift ;;
        --stop) require_val "$@"; STOP_ARG="$2"; shift 2 ;;
        --config-out-dir) require_val "$@"; CONFIG_OUT_DIR="$2"; shift 2 ;;
        --agent-drive-root) require_val "$@"; AGENT_DRIVE_ROOT_ARG="$2"; shift 2 ;;
        --binary) require_val "$@"; WEB_BIN_ARG="$2"; shift 2 ;;
        --agent-container) require_val "$@"; AGENT_CONTAINER_ARG="$2"; shift 2 ;;
        --web-image) require_val "$@"; WEB_IMAGE_ARG="$2"; shift 2 ;;
        --log-dir) require_val "$@"; LOG_DIR_ARG="$2"; shift 2 ;;
        --timeout-s) require_val "$@"; TIMEOUT_S="$2"; shift 2 ;;
        --joystick) ENABLE_JOYSTICK=1; shift ;;
        --joystick-device) require_val "$@"; ENABLE_JOYSTICK=1; JOYSTICK_DEVICE="$2"; shift 2 ;;
        --dry-run) DRY_RUN=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "[run_gazebo_multi_robots] REFUSED: unknown option '$1'" >&2; exit 2 ;;
    esac
done

if [ -n "$STOP_ARG" ]; then
    exec python3 -B "${SCRIPT_DIR}/fleet_runner.py" --stop "$STOP_ARG"
fi
if [ "$SIM_ONLY_EXPLICIT" -eq 1 ] && [ "$LAUNCH_AGENTS" -eq 1 ]; then
    echo "[run_gazebo_multi_robots] REFUSED: --sim-only/--manual and --launch-agents/--auto are mutually exclusive" >&2
    exit 2
fi
if [ "${#ROBOT_ARGS[@]}" -gt 0 ] && [ -n "$ROBOTS_CSV" ]; then
    echo "[run_gazebo_multi_robots] REFUSED: --robot and --robots are mutually exclusive" >&2
    exit 2
fi
if [ -n "$ROBOTS_CSV" ] && [ -n "$COUNT_ARG" ]; then
    echo "[run_gazebo_multi_robots] REFUSED: --count cannot be combined with --robots" >&2
    exit 2
fi
if [ "${#ROBOT_ARGS[@]}" -eq 0 ] && [ -z "$ROBOTS_CSV" ] && [ -z "$SPEC_ARG" ]; then
    ROBOT_ARGS=("smart_cart")
fi
if [ "${#ROBOT_ARGS[@]}" -eq 1 ] && [ -n "$COUNT_ARG" ]; then
    if ! [[ "$COUNT_ARG" =~ ^[1-9][0-9]*$ ]]; then
        echo "[run_gazebo_multi_robots] REFUSED: --count must be an integer >= 1 (got '${COUNT_ARG}')" >&2
        exit 2
    fi
fi

adapter_resolve_workspace "$AGENT_DRIVE_ROOT_ARG" "run_gazebo_multi_robots" || exit $?
# shellcheck source=../../../scripts/runtime/checked_mktemp.sh
source "${SIM_SCRIPTS}/runtime/checked_mktemp.sh"

RESOLVED_WORLD=""
if [ "$WORLD_ARG" = "jetty_demo.sdf" ] || [ "$WORLD_ARG" = "warehouse/jetty_demo.sdf" ]; then
    RESOLVED_WORLD="$WORLD_ARG"
elif [ -f "$WORLD_ARG" ]; then
    RESOLVED_WORLD="$(cd "$(dirname "$WORLD_ARG")" && pwd)/$(basename "$WORLD_ARG")"
elif RESOLVED_WORLD="$(bash "${SIM_SCRIPTS}/run_gazebo_sim.sh" --resolve-world "$WORLD_ARG" 2>/dev/null)"; then
    :
elif [[ "$WORLD_ARG" != *.sdf ]] && RESOLVED_WORLD="$(bash "${SIM_SCRIPTS}/run_gazebo_sim.sh" --resolve-world "${WORLD_ARG}.sdf" 2>/dev/null)"; then
    :
else
    echo "[run_gazebo_multi_robots] REFUSED: world '${WORLD_ARG}' not found (run 'bash scripts/run_gazebo_sim.sh --list-worlds' to see built-in worlds)" >&2
    exit 2
fi

EPHEMERAL_RUN_DIR=""
WORK_DIR=""
CHILD_PID=""
SIGNAL_RC=0
on_sigint() { SIGNAL_RC=130; exit 130; }
on_sigterm() { SIGNAL_RC=143; exit 143; }
on_sighup() { SIGNAL_RC=129; exit 129; }
cleanup() {
    local rc=$?
    trap '' INT TERM HUP
    trap - EXIT
    [ "$SIGNAL_RC" -ne 0 ] && rc="$SIGNAL_RC"
    if [ -n "$CHILD_PID" ] && kill -0 "$CHILD_PID" 2>/dev/null; then
        kill -TERM "$CHILD_PID" 2>/dev/null || true
        wait "$CHILD_PID" 2>/dev/null || true
    fi
    if [ -n "$EPHEMERAL_RUN_DIR" ] && [ -d "$EPHEMERAL_RUN_DIR" ]; then
        rm -rf "$EPHEMERAL_RUN_DIR"
    fi
    exit "$rc"
}
trap on_sigint INT
trap on_sigterm TERM
trap on_sighup HUP
trap cleanup EXIT

if [ -n "$CONFIG_OUT_DIR" ]; then
    mkdir -p "$CONFIG_OUT_DIR"
    WORK_DIR="$(cd "$CONFIG_OUT_DIR" && pwd)"
else
    RUN_BASE="${TMPDIR:-/tmp}"
    WORKSPACE_PARENT="$(dirname "${AGENT_DRIVE_ROOT:-$SIM_DIR}")"
    [ "$DRY_RUN" -eq 0 ] && [ "$SIM_ONLY" -eq 1 ] && [ -w "$WORKSPACE_PARENT" ] && RUN_BASE="$WORKSPACE_PARENT"
    checked_mktemp -d -p "$RUN_BASE" .gazebo_multi_robots.XXXXXX || exit 1
    EPHEMERAL_RUN_DIR="$CHECKED_MKTEMP_PATH"
    chmod 0700 "$EPHEMERAL_RUN_DIR"
    WORK_DIR="$EPHEMERAL_RUN_DIR"
fi

PLAN_CMD=(
    python3 -B "${SCRIPT_DIR}/fleet_runner.py"
    --plan-only --reuse-checked-in
    --world "$RESOLVED_WORLD" --work-dir "$WORK_DIR"
    --spacing "$SPACING_ARG" --layout "$LAYOUT_ARG"
    --min-separation "$MIN_SEP_ARG" --spawn-z "$SPAWN_Z_ARG"
    --port-base "$PORT_BASE_ARG" --port-stride "$PORT_STRIDE_ARG"
    --web-port-base "$WEB_PORT_BASE_ARG" --fms-port-base "$FMS_PORT_BASE_ARG"
    --vcan-base "$VCAN_BASE_ARG" --seed "$SEED_ARG"
    --gpu "$GPU_ARG" --lidar-backend "$LIDAR_BACKEND_ARG" --fusion-mode "$FUSION_MODE"
)
for _r in "${ROBOT_ARGS[@]}"; do PLAN_CMD+=(--robot "$_r"); done
[ -n "$ROBOTS_CSV" ] && PLAN_CMD+=(--robots "$ROBOTS_CSV")
[ -n "$SPEC_ARG" ] && PLAN_CMD+=(--spec "$SPEC_ARG")
[ -n "$COUNT_ARG" ] && PLAN_CMD+=(--count "$COUNT_ARG")
[ -n "$NAMES_CSV" ] && PLAN_CMD+=(--names "$NAMES_CSV")
[ -n "$POSES_ARG" ] && PLAN_CMD+=(--poses "$POSES_ARG")
[ -n "$ORIGIN_ARG" ] && PLAN_CMD+=(--origin "$ORIGIN_ARG")
[ -n "$BIND_IP" ] && PLAN_CMD+=(--bind-host "$BIND_IP")
[ -n "$WEB_BIN_ARG" ] && PLAN_CMD+=(--binary "$WEB_BIN_ARG")
[ "$ENABLE_CAMERAS" -eq 1 ] && PLAN_CMD+=(--enable-cameras)
[ -n "$CAMERA_WIDTH" ] && PLAN_CMD+=(--camera-width "$CAMERA_WIDTH")
[ -n "$CAMERA_HEIGHT" ] && PLAN_CMD+=(--camera-height "$CAMERA_HEIGHT")
[ -n "$CAMERA_FPS" ] && PLAN_CMD+=(--camera-fps "$CAMERA_FPS")
[ "$ENABLE_DEPTH" -eq 1 ] && PLAN_CMD+=(--enable-depth)
[ "$ENABLE_ARM" -eq 1 ] && PLAN_CMD+=(--enable-arm)
[ "$ENABLE_BLOB_TRACKER" -eq 1 ] && PLAN_CMD+=(--enable-blob-tracker)

"${PLAN_CMD[@]}" || exit $?

FLEET_YAML="${WORK_DIR}/fleet.yaml"
MANIFEST_JSON="${WORK_DIR}/fleet_manifest.json"
python3 -B -c 'import json,sys; sys.path.insert(0,sys.argv[1]); import fleet_runner as fr; fr.print_manual_commands(json.load(open(sys.argv[2])), sim_only=(sys.argv[3]=="1"))' \
    "$SCRIPT_DIR" "$MANIFEST_JSON" "$SIM_ONLY"

read -r ROBOT_COUNT SINGLE_MODEL SINGLE_PROFILE SINGLE_WEB_PORT SINGLE_SX SINGLE_SY SINGLE_SZ SINGLE_SYAW < <(
    python3 -B -c 'import json,sys; d=json.load(open(sys.argv[1])); r=d["robots"][0]; s=r["spawn"]; print(d["robot_count"], r["model"], r["base_profile"], r["web_port"], s["x"], s["y"], s["z"], s["yaw"])' "$MANIFEST_JSON"
)

if [ "$ROBOT_COUNT" -eq 1 ]; then
    if [ "$SIM_ONLY" -eq 1 ]; then
        LAUNCH_CMD=(bash "${SIM_SCRIPTS}/run_gazebo_sim.sh" "--${MODE}" --gpu "$GPU_ARG" --lidar-backend "$LIDAR_BACKEND_ARG" --robot "$SINGLE_MODEL" --world "$RESOLVED_WORLD" --seed "$SEED_ARG" --timeout-s "$TIMEOUT_S")
        [ "$IMAGE_EXPLICIT" -eq 1 ] && LAUNCH_CMD+=(--image "$IMAGE")
        [ "$ENABLE_CAMERAS" -eq 1 ] && LAUNCH_CMD+=(--enable-cameras)
        [ "$ENABLE_DEPTH" -eq 1 ] && LAUNCH_CMD+=(--enable-depth)
        [ "$ENABLE_ARM" -eq 1 ] && LAUNCH_CMD+=(--enable-arm)
        [ "$ENABLE_JOYSTICK" -eq 1 ] && LAUNCH_CMD+=(--joystick) && [ -n "$JOYSTICK_DEVICE" ] && LAUNCH_CMD+=(--joystick-device "$JOYSTICK_DEVICE")
        [ "$DRY_RUN" -eq 1 ] && LAUNCH_CMD+=(--dry-run)
        EXTRA_LAUNCH=("spawn_x:=${SINGLE_SX}" "spawn_y:=${SINGLE_SY}" "spawn_z:=${SINGLE_SZ}" "spawn_yaw:=${SINGLE_SYAW}")
        [ -n "$CAMERA_WIDTH" ] && EXTRA_LAUNCH+=("camera_width:=${CAMERA_WIDTH}")
        [ -n "$CAMERA_HEIGHT" ] && EXTRA_LAUNCH+=("camera_height:=${CAMERA_HEIGHT}")
        [ -n "$CAMERA_FPS" ] && EXTRA_LAUNCH+=("camera_fps:=${CAMERA_FPS}")
        LAUNCH_CMD+=(-- "${EXTRA_LAUNCH[@]}")
    else
        LAUNCH_CMD=(bash "${SCRIPT_DIR}/run_gazebo_robot.sh" "--${MODE}" --gpu "$GPU_ARG" --robot "$SINGLE_PROFILE" --world "$RESOLVED_WORLD" --port "$SINGLE_WEB_PORT" --seed "$SEED_ARG" --timeout-s "$TIMEOUT_S" --agent-container "$AGENT_CONTAINER_ARG")
        [ -n "$AGENT_DRIVE_ROOT_ARG" ] && LAUNCH_CMD+=(--agent-drive-root "$AGENT_DRIVE_ROOT_ARG")
        [ -n "$WEB_BIN_ARG" ] && LAUNCH_CMD+=(--binary "$WEB_BIN_ARG")
        [ -n "$WEB_IMAGE_ARG" ] && LAUNCH_CMD+=(--web-image "$WEB_IMAGE_ARG")
        [ -n "$LOG_DIR_ARG" ] && LAUNCH_CMD+=(--log-dir "$LOG_DIR_ARG")
        [ "$IMAGE_EXPLICIT" -eq 1 ] && LAUNCH_CMD+=(--image "$IMAGE")
        [ "$ENABLE_CAMERAS" -eq 1 ] && LAUNCH_CMD+=(--enable-cameras)
        [ -n "$CAMERA_WIDTH" ] && LAUNCH_CMD+=(--camera-width "$CAMERA_WIDTH")
        [ -n "$CAMERA_HEIGHT" ] && LAUNCH_CMD+=(--camera-height "$CAMERA_HEIGHT")
        [ -n "$CAMERA_FPS" ] && LAUNCH_CMD+=(--camera-fps "$CAMERA_FPS")
        [ "$ENABLE_DEPTH" -eq 1 ] && LAUNCH_CMD+=(--enable-depth)
        [ "$ENABLE_ARM" -eq 1 ] && LAUNCH_CMD+=(--enable-arm)
        [ "$ENABLE_BLOB_TRACKER" -eq 1 ] && LAUNCH_CMD+=(--enable-blob-tracker)
        [ "$FUSION_MODE" != "lidar" ] && LAUNCH_CMD+=(--fusion-mode "$FUSION_MODE")
        [ "$ENABLE_JOYSTICK" -eq 1 ] && LAUNCH_CMD+=(--joystick) && [ -n "$JOYSTICK_DEVICE" ] && LAUNCH_CMD+=(--joystick-device "$JOYSTICK_DEVICE")
        [ "$DRY_RUN" -eq 1 ] && LAUNCH_CMD+=(--dry-run)
    fi
elif [ "$SIM_ONLY" -eq 1 ]; then
    LAUNCH_CMD=(bash "${SIM_SCRIPTS}/run_gazebo_sim.sh" "--${MODE}" --gpu "$GPU_ARG" --lidar-backend "$LIDAR_BACKEND_ARG" --fleet "$FLEET_YAML" --parent-pid "$$" --timeout-s "$TIMEOUT_S")
    [ "$IMAGE_EXPLICIT" -eq 1 ] && LAUNCH_CMD+=(--image "$IMAGE")
    [ -n "$BIND_IP" ] && LAUNCH_CMD+=(--fleet-bind-ip "$BIND_IP")
    [ "$ENABLE_JOYSTICK" -eq 1 ] && LAUNCH_CMD+=(--joystick) && [ -n "$JOYSTICK_DEVICE" ] && LAUNCH_CMD+=(--joystick-device "$JOYSTICK_DEVICE")
    [ "$DRY_RUN" -eq 1 ] && LAUNCH_CMD+=(--dry-run)
else
    LAUNCH_CMD=(bash "${SCRIPT_DIR}/run_gazebo_fleet.sh" --fleet "$FLEET_YAML" "--${MODE}" --gpu "$GPU_ARG" --lidar-backend "$LIDAR_BACKEND_ARG" --timeout-s "$TIMEOUT_S" --agent-container "$AGENT_CONTAINER_ARG")
    [ -n "$AGENT_DRIVE_ROOT_ARG" ] && LAUNCH_CMD+=(--agent-drive-root "$AGENT_DRIVE_ROOT_ARG")
    [ -n "$WEB_BIN_ARG" ] && LAUNCH_CMD+=(--binary "$WEB_BIN_ARG")
    [ -n "$WEB_IMAGE_ARG" ] && LAUNCH_CMD+=(--web-image "$WEB_IMAGE_ARG")
    [ -n "$LOG_DIR_ARG" ] && LAUNCH_CMD+=(--log-dir "$LOG_DIR_ARG")
    [ "$IMAGE_EXPLICIT" -eq 1 ] && LAUNCH_CMD+=(--image "$IMAGE")
    [ -n "$BIND_IP" ] && LAUNCH_CMD+=(--fleet-bind-ip "$BIND_IP")
    [ "$ENABLE_JOYSTICK" -eq 1 ] && LAUNCH_CMD+=(--joystick) && [ -n "$JOYSTICK_DEVICE" ] && LAUNCH_CMD+=(--joystick-device "$JOYSTICK_DEVICE")
    [ "$DRY_RUN" -eq 1 ] && LAUNCH_CMD+=(--dry-run)
fi

if [ "$DRY_RUN" -eq 1 ]; then
    "${LAUNCH_CMD[@]}"
    echo "DRY_RUN_MULTI_ROBOTS: PASS count=${ROBOT_COUNT} world=${RESOLVED_WORLD} sim_only=${SIM_ONLY} fleet_yaml=${FLEET_YAML}"
    exit 0
fi

"${LAUNCH_CMD[@]}" &
CHILD_PID=$!
wait "$CHILD_PID"
CHILD_RC=$?
CHILD_PID=""
exit "$CHILD_RC"
