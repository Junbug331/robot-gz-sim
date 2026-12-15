#!/usr/bin/env bash
# Unified launcher for the isolated Gazebo Jetty simulator (--network=none + loopback UDS relay).
# Modes: --headless (default), --gui (real display local or ssh -X), --gui-virtual (in-container Xvfb proof only).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUNTIME_DIR="${SCRIPT_DIR}/runtime"
CHECKS_DIR="${SCRIPT_DIR}/checks"
SIM_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

# shellcheck source=./runtime/checked_mktemp.sh
source "${RUNTIME_DIR}/checked_mktemp.sh"
# shellcheck source=./runtime/pid_guard.sh
source "${RUNTIME_DIR}/pid_guard.sh"
# shellcheck source=./runtime/gui_screenshot.sh
source "${RUNTIME_DIR}/gui_screenshot.sh"
# shellcheck source=./runtime/orgo_deck_launch.sh
source "${RUNTIME_DIR}/orgo_deck_launch.sh"
# shellcheck source=./runtime/sim_model_cli.sh
source "${RUNTIME_DIR}/sim_model_cli.sh"
# shellcheck source=./runtime/joystick_passthrough.sh
source "${RUNTIME_DIR}/joystick_passthrough.sh"

MODE="headless"
TRANSPORT_MODE="gzs1"
ROS_DOMAIN_ID_ARG="77"
REALISM_PRESET="${GAZEBO_SIM_REALISM:-nominal}"
GPU_ARG="auto"
RMW_ARG="${GAZEBO_SIM_RMW:-auto}"
SEED_ARG="${GAZEBO_SIM_SEED:-0}"
WORLD_ARG="calibration_room.sdf"
WORLD_ARG_EXPLICIT=0
ROBOT_STEM="generic_diff_drive"
FLEET_YAML=""
FLEET_BIND_IP=""
FLEET_BIND_HOST="127.0.0.1"
FLEET_RESOLVED_JSON_TEXT=""
EXPOSE_GT=0
ENABLE_ARM=0
ENABLE_GRIPPER=0
ENABLE_CAMERAS=0
LIDAR_BACKEND="swept"
ENABLE_BUMPER_CONTACT=0
LOCAL_ASSETS=0
ENABLE_DEPTH=0
ENABLE_GPU_DEPTH=0
DEPTH_MODE="auto"
DEPTH_MODE_EXPLICIT=0
EXPLICIT_DEPTH_SOURCE=""
ENABLE_SIM_CLOCK=0
CAN_LIFT_DECK=0
ENABLE_JOYSTICK=0
JOYSTICK_DEVICE="$JOYSTICK_DEFAULT_DEVICE"
WEB_RELAY_PORT=""
DRY_RUN=0
MIN_RTF=""
SCREENSHOT_OUT=""
CAMERA_POSE=""
CHECK_MODE=""
IMAGE="${GAZEBO_SIM_IMAGE:-gazebo_sim:local}"
IMAGE_EXPLICIT=0
if [ -n "${GAZEBO_SIM_IMAGE:-}" ]; then
    IMAGE_EXPLICIT=1
fi
TIMEOUT_S="30"
READY_FILE=""
RUN_META_FILE=""
CONTAINER_LOG=""
PARENT_PID=""
WATCH_PID=""
RUN_ID_ARG=""
SHOW_VERSION=0
LIST_MODELS=0
LIST_WORLDS=0
DESCRIBE_MODELS=0
JSON_OUT=0
EXPORT_URDF_MODEL=""
EXPORT_OUT=""
RESOLVE_WORLD=""
PRINT_RESOURCE_PATH=0
EXTRA_LAUNCH_ARGS=()

usage() {
    cat <<'EOF'
Usage: run_gazebo_sim.sh [options] [-- <extra ros2 launch args>]
  --headless              Run gz sim server headless (default; never starts Xvfb)
  --gui                   Attach GUI viewer to real local (:N) or ssh -X (localhost:N.M) display
  --gui-virtual           Run GUI viewer inside in-container Xvfb virtual display (proof mode only)
  --transport <mode>      Client transport: gzs1 (default, isolated --network=none + loopback UDS relay), ros2 (standard ROS 2 topics /clock /odom /scan /imu /cmd_vel on loopback DDS), or both
  --ros2                  Shorthand for --transport ros2 (standard ROS 2 Nav2 / slam_toolbox / RViz2 mode)
  --ros-domain-id <77>    ROS_DOMAIN_ID for --transport ros2|both (pinned to 77 by localhost confinement policy)
  --realism <preset>      Physics/sensor realism preset: nominal (default, deterministic gate baseline), standard (50 Hz wheel telemetry, battery discharge, dock hold, dark-surface LiDAR attenuation), or field (standard + STL-27L rotor jitter, heavy-tail noise, burst dropouts)
  --gpu cpu|nvidia|auto   GPU selection (default: auto; fail-closed gate, CPU fallback logged in one line)
  --rmw zenoh|fastrtps    ROS 2 RMW implementation (default: auto -> zenoh when rmw_zenoh_cpp is installed)
  --seed <uint32|random>  Master RNG seed (default: 0/random = fresh OS entropy; 1..4294967295 = deterministic)
  --world <sdf>           World SDF category/name, short name, or host path (default: calibration_room.sdf)
  --robot <stem>          Built-in model stem under models/ (default: generic_diff_drive)
  --fleet <fleet.yaml>    Opt-in multi-robot fleet mode (schema v1, N >= 2; single-robot default stays zero-overhead)
  --fleet-bind-ip <ip>    Opt-in fleet-only host relay bind IP (explicit RFC1918 IPv4 only; never 0.0.0.0/::/public)
  --version               Print module, wire protocol, and model schema versions and exit 0
  --list-models           List built-in model stems under models/ and exit 0 (alias: --list-robots)
  --list-robots           Alias for --list-models
  --list-worlds           List built-in world SDF paths under worlds/ (pass --json for JSON) and exit 0
  --describe-models       Print built-in model specs (pass --json for machine-readable JSON) and exit 0
  --export-urdf <model>   Expand built-in model URDF via xacro into --out <path> and exit 0
  --out <path>            Output path for --export-urdf
  --resolve-world <name>  Print absolute path of a built-in world SDF and exit 0
  --print-resource-path   Print GZ_SIM_RESOURCE_PATH for local native runs and exit 0
  --local-assets          Mount local models, worlds and launch scripts read-only (single robot)
  --enable-depth          Relay front and rear depth in single-robot mode (26575/26576); backend selected by --depth-mode
  --enable-gpu-depth      Enable full 848x480 OGRE2 GPU stereo depth + noisy stereo processor (implies --enable-depth --depth-mode gpu; requires GPU)
  --depth-mode <mode>     Depth camera backend: auto (default: gpu in --gui on GPU host, cpu in --headless), cpu (fast 64x48 analytic hook), or gpu (full 848x480 OGRE2 stereo depth)
  --enable-sim-clock      Relay the simulated clock in single-robot mode (26549)
  --enable-arm            Enable optional physics manipulator arm and relay ports 26582/26583 (default: OFF)
  --enable-gripper        Enable optional physics gripper and relay ports 26584/26585 (default: OFF)
  --enable-cameras        Enable optional robot RGB/fisheye cameras and relay GZS1 ports 26586/26587/26590 (default: OFF; requires GPU)
  --lidar-backend <mode>  2D LiDAR backend: swept (default, CPU rolling-sweep) or gpu_lidar (OGRE2 GPU LiDAR + rolling-shutter distortion; requires GPU)
  --enable-bumper-contact Enable opt-in front bumper contact sensor (<sensor type="contact"> + gz-sim-contact-system)
  --can-lift-deck         Enable simulated CAN lift deck on private can2 (requires capabilities.can_lift_deck=true and vcan)
  --joystick              Opt-in least-privilege host /dev/input/js* passthrough + USB hotplug (cgroup c 13:* rw)
  --joystick-device <p>   Host input device under /dev/input/(js*|event*|by-id/*|by-path/*) (implies --joystick; default: /dev/input/js0)
  --web-relay-port <N>    Relay an external HTTP port to loopback when --can-lift-deck is active
  --expose-ground-truth   Expose loopback TCP 127.0.0.1:26595 for verification harnesses (default: OFF)
  --dry-run               Validate world/preflight/ports and print exact container + relay arguments
  --min-rtf <float>       Minimum real-time factor before VOID exit 3 (default from zmtp_parity_check.py)
  --screenshot-out <path> Save Gazebo GUI screenshot PNG (with --gui-virtual or --gui)
  --camera-pose "<6>"     Optional GUI camera pose "x y z roll pitch yaw" applied before screenshot
  --check-mode <mode>     Run scripted check (parity, swept_lidar, wheel_drift, watchdog, imu_and_faults, ...)
  --image <tag>           Simulator container image tag (default: $GAZEBO_SIM_IMAGE or gazebo_sim:local)
  --timeout-s <float>     Startup/stream timeout in seconds (default: 30)
  --ready-file <path>     Write READY atomically once relay + container are ready (interactive mode)
  --parent-pid <pid>      Remove the simulator container when this launcher parent dies.
  --container-log <path>  Save Docker stdout and stderr before container removal.
  --run-meta-file <path>  Write container_id/run_id/relay_pids/uds/xauth metadata before docker run
  --run-id <id>           Pre-assigned gazebo_sim_run_id label (6..64 chars [A-Za-z0-9_.-])
EOF
}

require_arg() {
    if [ "$#" -lt 2 ] || [ -z "$2" ]; then
        echo "[run_gazebo_sim] REFUSED: $1 requires a value" >&2
        usage >&2
        exit 2
    fi
}

while [ $# -gt 0 ]; do
    case "$1" in
        --headless) MODE="headless"; shift ;;
        --gui) MODE="gui"; shift ;;
        --gui-virtual) MODE="gui-virtual"; shift ;;
        --transport) require_arg "$1" "${2:-}"; TRANSPORT_MODE="${2,,}"; shift 2 ;;
        --ros2) TRANSPORT_MODE="ros2"; shift ;;
        --ros-domain-id) require_arg "$1" "${2:-}"; ROS_DOMAIN_ID_ARG="$2"; shift 2 ;;
        --realism) require_arg "$1" "${2:-}"; REALISM_PRESET="${2,,}"; shift 2 ;;
        --gpu) require_arg "$1" "${2:-}"; GPU_ARG="$2"; shift 2 ;;
        --rmw) require_arg "$1" "${2:-}"; RMW_ARG="$2"; shift 2 ;;
        --seed) require_arg "$1" "${2:-}"; SEED_ARG="$2"; shift 2 ;;
        --world) require_arg "$1" "${2:-}"; WORLD_ARG="$2"; WORLD_ARG_EXPLICIT=1; shift 2 ;;
        --robot) require_arg "$1" "${2:-}"; ROBOT_STEM="$2"; shift 2 ;;
        --fleet) require_arg "$1" "${2:-}"; FLEET_YAML="$2"; shift 2 ;;
        --fleet-bind-ip) require_arg "$1" "${2:-}"; FLEET_BIND_IP="$2"; shift 2 ;;
        --version) SHOW_VERSION=1; shift ;;
        --list-models|--list-robots) LIST_MODELS=1; shift ;;
        --list-worlds) LIST_WORLDS=1; shift ;;
        --describe-models) DESCRIBE_MODELS=1; shift ;;
        --json) JSON_OUT=1; shift ;;
        --export-urdf) require_arg "$1" "${2:-}"; EXPORT_URDF_MODEL="$2"; shift 2 ;;
        --out) require_arg "$1" "${2:-}"; EXPORT_OUT="$2"; shift 2 ;;
        --resolve-world) require_arg "$1" "${2:-}"; RESOLVE_WORLD="$2"; shift 2 ;;
        --print-resource-path) PRINT_RESOURCE_PATH=1; shift ;;
        --local-assets) LOCAL_ASSETS=1; shift ;;
        --enable-depth) ENABLE_DEPTH=1; shift ;;
        --enable-gpu-depth) ENABLE_GPU_DEPTH=1; ENABLE_DEPTH=1; shift ;;
        --depth-mode) require_arg "$1" "${2:-}"; DEPTH_MODE="${2,,}"; DEPTH_MODE_EXPLICIT=1; shift 2 ;;
        --enable-sim-clock) ENABLE_SIM_CLOCK=1; shift ;;
        --enable-arm) ENABLE_ARM=1; shift ;;
        --enable-gripper) ENABLE_GRIPPER=1; shift ;;
        --enable-cameras) ENABLE_CAMERAS=1; shift ;;
        --lidar-backend) require_arg "$1" "${2:-}"; LIDAR_BACKEND="$2"; shift 2 ;;
        --enable-bumper-contact) ENABLE_BUMPER_CONTACT=1; shift ;;
        --can-lift-deck) CAN_LIFT_DECK=1; shift ;;
        --joystick) ENABLE_JOYSTICK=1; shift ;;
        --joystick-device)
            if [ $# -lt 2 ] || [ -z "${2:-}" ]; then
                echo "[run_gazebo_sim] REFUSED: --joystick-device requires a non-empty /dev/input/* path" >&2
                exit 2
            fi
            ENABLE_JOYSTICK=1
            JOYSTICK_DEVICE="$2"
            shift 2
            ;;
        --web-relay-port) require_arg "$1" "${2:-}"; WEB_RELAY_PORT="$2"; shift 2 ;;
        --expose-ground-truth) EXPOSE_GT=1; shift ;;
        --dry-run) DRY_RUN=1; shift ;;
        --min-rtf) require_arg "$1" "${2:-}"; MIN_RTF="$2"; shift 2 ;;
        --screenshot-out) require_arg "$1" "${2:-}"; SCREENSHOT_OUT="$2"; shift 2 ;;
        --camera-pose) require_arg "$1" "${2:-}"; CAMERA_POSE="$2"; shift 2 ;;
        --check-mode) require_arg "$1" "${2:-}"; CHECK_MODE="$2"; shift 2 ;;
        --image) require_arg "$1" "${2:-}"; IMAGE="$2"; IMAGE_EXPLICIT=1; shift 2 ;;
        --timeout-s) require_arg "$1" "${2:-}"; TIMEOUT_S="$2"; shift 2 ;;
        --ready-file) require_arg "$1" "${2:-}"; READY_FILE="$2"; shift 2 ;;
        --parent-pid)
            require_arg "$1" "${2:-}"
            [[ "$2" =~ ^[1-9][0-9]*$ ]] || { echo "[run_gazebo_sim] REFUSED: invalid --parent-pid '$2'" >&2; exit 2; }
            PARENT_PID="$2"; shift 2 ;;
        --container-log) require_arg "$1" "${2:-}"; CONTAINER_LOG="$2"; shift 2 ;;
        --run-meta-file) require_arg "$1" "${2:-}"; RUN_META_FILE="$2"; shift 2 ;;
        --run-id) require_arg "$1" "${2:-}"; RUN_ID_ARG="$2"; shift 2 ;;
        --) shift; EXTRA_LAUNCH_ARGS=("$@"); break ;;
        -h|--help) usage; exit 0 ;;
        *)
            echo "[run_gazebo_sim] REFUSED: unknown option '$1'" >&2
            usage >&2
            exit 2
            ;;
    esac
done

MODULE_VERSION="$(read_module_version)"
handle_sim_query_cli

emit_sim_fail() {
    local fail_class="$1"
    shift
    echo "SIM_FAIL[${fail_class}]: $*" >&2
}

case "$TRANSPORT_MODE" in
    gzs1|ros2|both) ;;
    *)
        echo "[run_gazebo_sim] REFUSED: unsupported --transport '${TRANSPORT_MODE}' (expected gzs1|ros2|both)" >&2
        exit 2
        ;;
esac
if [ "$ROS_DOMAIN_ID_ARG" != "77" ]; then
    echo "[run_gazebo_sim] REFUSED: --ros-domain-id '${ROS_DOMAIN_ID_ARG}' refused by localhost confinement policy (required: 77 so sim DDS never reaches real robots)" >&2
    exit 2
fi
case "$REALISM_PRESET" in
    nominal|standard|field) ;;
    *)
        echo "[run_gazebo_sim] REFUSED: unsupported --realism '${REALISM_PRESET}' (expected nominal|standard|field)" >&2
        exit 2
        ;;
esac

case "$RMW_ARG" in
    ""|auto) RMW_ARG="auto" ;;
    zenoh|fastrtps) ;;
    *)
        emit_sim_fail RMW_ROUTER "unsupported --rmw / GAZEBO_SIM_RMW '${RMW_ARG}' (expected zenoh|fastrtps|auto)"
        echo "[run_gazebo_sim] REFUSED: unsupported --rmw '${RMW_ARG}' (expected zenoh|fastrtps|auto)" >&2
        exit 2
        ;;
esac

case "$LIDAR_BACKEND" in
    swept|gpu_lidar) ;;
    *)
        echo "[run_gazebo_sim] REFUSED: unsupported --lidar-backend '${LIDAR_BACKEND}' (expected swept|gpu_lidar)" >&2
        exit 2
        ;;
esac

case "$DEPTH_MODE" in
    auto|cpu|gpu) ;;
    *)
        echo "[run_gazebo_sim] REFUSED: unsupported --depth-mode '${DEPTH_MODE}' (expected cpu|gpu|auto)" >&2
        exit 2
        ;;
esac
if [ "$ENABLE_GPU_DEPTH" -eq 1 ]; then
    if [ "$DEPTH_MODE_EXPLICIT" -eq 1 ] && [ "$DEPTH_MODE" = "cpu" ]; then
        echo "[run_gazebo_sim] REFUSED: --enable-gpu-depth conflicts with --depth-mode cpu" >&2
        exit 2
    fi
    DEPTH_MODE="gpu"
fi

SIM_SEED="0"
if [ -z "$SEED_ARG" ] || [ "${SEED_ARG,,}" = "random" ] || [ "$SEED_ARG" = "0" ]; then
    SIM_SEED="0"
elif [[ "$SEED_ARG" =~ ^[0-9]+$ ]]; then
    _seed_trimmed="${SEED_ARG#"${SEED_ARG%%[!0]*}"}"
    if [ -n "$_seed_trimmed" ] && [ "${#_seed_trimmed}" -le 10 ] && [ "$((10#$_seed_trimmed))" -ge 1 ] && [ "$((10#$_seed_trimmed))" -le 4294967295 ]; then
        SIM_SEED="$((10#$_seed_trimmed))"
    else
        emit_sim_fail SEED_INVALID "invalid --seed / GAZEBO_SIM_SEED '${SEED_ARG}' (expected random, 0, or uint32 1..4294967295)"
        echo "[run_gazebo_sim] REFUSED: invalid --seed '${SEED_ARG}' (expected random, 0, or uint32 1..4294967295)" >&2
        exit 2
    fi
else
    emit_sim_fail SEED_INVALID "invalid --seed / GAZEBO_SIM_SEED '${SEED_ARG}' (expected random, 0, or uint32 1..4294967295)"
    echo "[run_gazebo_sim] REFUSED: invalid --seed '${SEED_ARG}' (expected random, 0, or uint32 1..4294967295)" >&2
    exit 2
fi

transport_mode=gzs1
if [ "${#EXTRA_LAUNCH_ARGS[@]}" -gt 0 ]; then
    for arg in "${EXTRA_LAUNCH_ARGS[@]}"; do
        value="${arg#*:=}"
        case "${arg%%:=*}" in
            enable_depth|enable_sim_clock|enable_gpu_depth)
                case "${value,,}" in
                    true) enabled=1 ;;
                    false) enabled=0 ;;
                    *) echo "[run_gazebo_sim] REFUSED: expected true or false for $arg" >&2; exit 2 ;;
                esac
                if [[ "$arg" == enable_depth:=* ]]; then
                    ENABLE_DEPTH=$enabled
                elif [[ "$arg" == enable_gpu_depth:=* ]]; then
                    if [ "$enabled" -eq 1 ]; then
                        if [ "$DEPTH_MODE_EXPLICIT" -eq 1 ] && [ "$DEPTH_MODE" = "cpu" ]; then
                            echo "[run_gazebo_sim] REFUSED: enable_gpu_depth:=true conflicts with --depth-mode cpu" >&2
                            exit 2
                        fi
                        ENABLE_GPU_DEPTH=1
                        ENABLE_DEPTH=1
                        DEPTH_MODE="gpu"
                    fi
                else
                    ENABLE_SIM_CLOCK=$enabled
                fi ;;
            depth_mode)
                case "${value,,}" in
                    auto|cpu|gpu)
                        if [ "$ENABLE_GPU_DEPTH" -eq 1 ] && [ "${value,,}" = "cpu" ]; then
                            echo "[run_gazebo_sim] REFUSED: --enable-gpu-depth conflicts with depth_mode:=cpu" >&2
                            exit 2
                        fi
                        DEPTH_MODE="${value,,}"
                        DEPTH_MODE_EXPLICIT=1 ;;
                    *) echo "[run_gazebo_sim] REFUSED: unsupported depth_mode '${value}' (expected cpu|gpu|auto)" >&2; exit 2 ;;
                esac ;;
            depth_source)
                case "${value,,}" in
                    analytic|d455|realsense) EXPLICIT_DEPTH_SOURCE="${value,,}" ;;
                    *) echo "[run_gazebo_sim] REFUSED: unsupported depth_source '${value}' (expected analytic|d455|realsense)" >&2; exit 2 ;;
                esac ;;
            enable_arm)
                case "${value,,}" in
                    true) ENABLE_ARM=1 ;;
                    false) ENABLE_ARM=0 ;;
                    auto) ;;
                    *) echo "[run_gazebo_sim] REFUSED: expected true, false, or auto for $arg" >&2; exit 2 ;;
                esac ;;
            enable_gripper)
                case "${value,,}" in
                    true) ENABLE_GRIPPER=1 ;;
                    false) ENABLE_GRIPPER=0 ;;
                    auto) ;;
                    *) echo "[run_gazebo_sim] REFUSED: expected true, false, or auto for $arg" >&2; exit 2 ;;
                esac ;;
            transport_mode) transport_mode="${value,,}" ;;
        esac
    done
fi
if [ "$ENABLE_GPU_DEPTH" -eq 1 ] && [ "$ENABLE_DEPTH" -eq 0 ]; then
    echo "[run_gazebo_sim] REFUSED: --enable-gpu-depth conflicts with enable_depth:=false" >&2
    exit 2
fi
if [ "$EXPLICIT_DEPTH_SOURCE" = "analytic" ] && { [ "$ENABLE_GPU_DEPTH" -eq 1 ] || [ "$DEPTH_MODE" = "gpu" ]; }; then
    echo "[run_gazebo_sim] REFUSED: depth_source:=analytic conflicts with GPU depth mode" >&2
    exit 2
fi
if [ "$EXPLICIT_DEPTH_SOURCE" = "d455" ] || [ "$EXPLICIT_DEPTH_SOURCE" = "realsense" ]; then
    if [ "$DEPTH_MODE_EXPLICIT" -eq 1 ] && [ "$DEPTH_MODE" = "cpu" ]; then
        echo "[run_gazebo_sim] REFUSED: depth_source:=${EXPLICIT_DEPTH_SOURCE} conflicts with --depth-mode cpu" >&2
        exit 2
    fi
fi
if (( ENABLE_DEPTH || ENABLE_SIM_CLOCK )) && [[ "$transport_mode" != gzs1 && "$transport_mode" != both ]]; then
    echo "[run_gazebo_sim] REFUSED: depth and clock relays require GZS1 (transport_mode:=gzs1 or both)" >&2
    exit 2
fi
if [ -n "$FLEET_YAML" ] && (( LOCAL_ASSETS || ENABLE_DEPTH || ENABLE_SIM_CLOCK )); then
    echo "[run_gazebo_sim] REFUSED: local assets and depth/clock relays require single-robot mode" >&2
    exit 2
fi

if [ -n "$WEB_RELAY_PORT" ] && { [ "$CAN_LIFT_DECK" != 1 ] || ! [[ "$WEB_RELAY_PORT" =~ ^[1-9][0-9]{0,4}$ ]] || (( WEB_RELAY_PORT > 65535 )); }; then
    echo "[Gazebo/OrgoDeck] invalid web relay port" >&2
    exit 2
fi

if [ -n "$RUN_ID_ARG" ] && ! [[ "$RUN_ID_ARG" =~ ^[A-Za-z0-9_.-]{6,64}$ ]]; then
    echo "[run_gazebo_sim] REFUSED: invalid --run-id '${RUN_ID_ARG}' (expected 6..64 chars [A-Za-z0-9_.-])" >&2
    exit 2
fi

if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
    validate_joystick_device_path "$JOYSTICK_DEVICE" "run_gazebo_sim" || exit $?
    validate_joystick_host_state "$JOYSTICK_DEVICE" "$DRY_RUN" "run_gazebo_sim" || exit $?
fi

if [ -z "$MIN_RTF" ]; then
    MIN_RTF="$(python3 -B "${CHECKS_DIR}/zmtp_parity_check.py" --print-default-min-rtf)"
fi

if [ -z "$FLEET_YAML" ] && [ -n "$FLEET_BIND_IP" ]; then
    echo "[run_gazebo_sim] REFUSED: --fleet-bind-ip is allowed in --fleet mode only (single-robot mode is loopback-only)" >&2
    exit 2
fi

if [ -n "$FLEET_YAML" ]; then
    FLEET_CHECK_ARGS=("$FLEET_YAML" --sim-dir "$SIM_DIR" --json)
    [ -z "$FLEET_BIND_IP" ] || FLEET_CHECK_ARGS+=(--bind-host "$FLEET_BIND_IP")
    FLEET_RESOLVED_JSON_TEXT="$(python3 -B "${CHECKS_DIR}/check_fleet_config.py" "${FLEET_CHECK_ARGS[@]}")" || exit $?
    FLEET_BIND_HOST="$(python3 -B -c 'import json,sys; print(json.loads(sys.argv[1])["network"]["bind_host"])' "$FLEET_RESOLVED_JSON_TEXT")"
    if [ "$WORLD_ARG_EXPLICIT" -eq 0 ]; then
        WORLD_ARG="$(python3 -B -c 'import json,sys; d=json.loads(sys.argv[1]); print(d["world_host_path"] or d["world_arg"])' "$FLEET_RESOLVED_JSON_TEXT")"
    fi
else
    # Validate built-in model registration, schema version, lift capability, and matching xacro.
    MODEL_YAML="${SIM_DIR}/models/${ROBOT_STEM}/model.yaml"
    if [ ! -f "$MODEL_YAML" ]; then
        emit_sim_fail WORLD_MISSING "model spec '${MODEL_YAML}' not found"
        echo "[run_gazebo_sim] REFUSED: model spec '${MODEL_YAML}' not found" >&2
        exit 2
    fi
    validate_model_spec "$MODEL_YAML" "$CAN_LIFT_DECK" "$ENABLE_DEPTH"
    ROBOT_XACRO="${SIM_DIR}/models/${ROBOT_STEM}/${ROBOT_STEM}.urdf.xacro"
    if [ ! -f "$ROBOT_XACRO" ]; then
        emit_sim_fail WORLD_MISSING "robot xacro '${ROBOT_XACRO}' not found"
        echo "[run_gazebo_sim] REFUSED: robot xacro '${ROBOT_XACRO}' not found" >&2
        exit 2
    fi
fi
if [ -n "$CAMERA_POSE" ]; then
    if ! python3 -B -c 'import math, sys; vals = [float(x) for x in sys.argv[1].split()]; sys.exit(0 if len(vals) == 6 and all(math.isfinite(v) for v in vals) else 1)' "$CAMERA_POSE" 2>/dev/null; then
        echo "[run_gazebo_sim] REFUSED: invalid --camera-pose '${CAMERA_POSE}' (expected 6 finite numbers: x y z roll pitch yaw)" >&2
        exit 2
    fi
fi

# Resolve host world file for primitive-geometry check and container path.
WORLD_HOST_PATH=""
WORLD_CONT_PATH=""
WORLD_MOUNT_ARG=""
WORLD_IMAGE_BAKED=0
WORLD_USES_JETTY_DEMO=0
if [ "$WORLD_ARG" = "jetty_demo.sdf" ] || [ "$WORLD_ARG" = "warehouse/jetty_demo.sdf" ]; then
    WORLD_CONT_PATH="/opt/gazebo_sim/worlds/warehouse/jetty_demo.sdf"
    WORLD_IMAGE_BAKED=1
elif WORLD_HOST_PATH="$(resolve_builtin_world "$WORLD_ARG")"; then
    WORLD_CONT_PATH="/opt/gazebo_sim/worlds/${WORLD_HOST_PATH#"${SIM_DIR}/worlds/"}"
    case "$(basename "$WORLD_HOST_PATH")" in
        jetty_warehouse_dynamic.sdf|jetty_demo_warehouse.sdf) WORLD_USES_JETTY_DEMO=1 ;;
    esac
elif [ -f "$WORLD_ARG" ]; then
    WORLD_HOST_PATH="$(cd "$(dirname "$WORLD_ARG")" && pwd)/$(basename "$WORLD_ARG")"
    if [[ "$WORLD_HOST_PATH" == "${SIM_DIR}/worlds/"* ]]; then
        WORLD_CONT_PATH="/opt/gazebo_sim/worlds/${WORLD_HOST_PATH#"${SIM_DIR}/worlds/"}"
        case "$(basename "$WORLD_HOST_PATH")" in
            jetty_warehouse_dynamic.sdf|jetty_demo_warehouse.sdf) WORLD_USES_JETTY_DEMO=1 ;;
        esac
    else
        WORLD_CONT_PATH="/run/gazebo_sim_world.sdf"
        WORLD_MOUNT_ARG="${WORLD_HOST_PATH}:${WORLD_CONT_PATH}:ro"
        if grep -qE '<uri>[[:space:]]*jetty_demo(_dart)?/' "$WORLD_HOST_PATH" 2>/dev/null; then
            WORLD_USES_JETTY_DEMO=1
        fi
    fi
else
    emit_sim_fail WORLD_MISSING "world SDF '${WORLD_ARG}' not found"
    echo "[run_gazebo_sim] REFUSED: world SDF '${WORLD_ARG}' not found" >&2
    exit 2
fi

if (( LOCAL_ASSETS && WORLD_IMAGE_BAKED )); then
    echo "[run_gazebo_sim] REFUSED: this image-only world requires /opt/gazebo_sim/worlds from the image, omit --local-assets" >&2
    exit 2
fi

# Guard 0: verify Docker CLI, daemon reachability, local image presence, and wire protocol version
# before any container probe or GPU preflight.
if [ "$DRY_RUN" -eq 0 ]; then
    if ! command -v docker >/dev/null 2>&1; then
        emit_sim_fail DOCKER_UNAVAILABLE "docker CLI not found in PATH"
        echo "[run_gazebo_sim] REFUSED: docker CLI not found in PATH (install Docker Engine to run containerized Gazebo)" >&2
        exit 2
    fi
    set +e
    DOCKER_INFO_ERR="$(docker info 2>&1 >/dev/null)"
    DOCKER_INFO_RC=$?
    set -e
    if [ "$DOCKER_INFO_RC" -ne 0 ]; then
        DOCKER_INFO_ERR="$(printf '%s' "$DOCKER_INFO_ERR" | tr '\r\n' '  ' | sed 's/  */ /g; s/^ //; s/ $//')"
        emit_sim_fail DOCKER_UNAVAILABLE "docker daemon unreachable: ${DOCKER_INFO_ERR:-docker info failed}"
        echo "[run_gazebo_sim] REFUSED: docker daemon is unreachable (${DOCKER_INFO_ERR:-docker info failed}); ensure Docker is running and your user has permission to access /var/run/docker.sock" >&2
        exit 2
    fi
    if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
        if [ "$IMAGE_EXPLICIT" -eq 0 ] && [ "$IMAGE" = "gazebo_sim:local" ] && docker image inspect "rovifylab/gazebo_sim:latest" >/dev/null 2>&1; then
            echo "[run_gazebo_sim] INFO: 'gazebo_sim:local' not found locally; using local 'rovifylab/gazebo_sim:latest' (pass --image or set GAZEBO_SIM_IMAGE to override)" >&2
            IMAGE="rovifylab/gazebo_sim:latest"
        fi
    fi
    if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
        emit_sim_fail IMAGE_MISSING "local Docker image '${IMAGE}' not found"
        echo "[run_gazebo_sim] REFUSED: local Docker image '${IMAGE}' not found." >&2
        echo "[run_gazebo_sim] ACTION: pull with 'docker pull rovifylab/gazebo_sim:latest' (and optionally 'docker tag rovifylab/gazebo_sim:latest gazebo_sim:local'), or build locally with 'docker build -f docker/Dockerfile -t gazebo_sim:local .' (or scripts/build_simulator.sh for native ROS 2)." >&2
        exit 2
    fi
    IMG_PROTO="$(docker image inspect --format '{{index .Config.Labels "gazebo_sim.protocol_version"}}' "$IMAGE" 2>/dev/null || true)"
    if [ "$IMG_PROTO" != "$EXPECTED_PROTOCOL_VERSION" ]; then
        emit_sim_fail BRIDGE_READY_TIMEOUT "image '${IMAGE}' gazebo_sim.protocol_version='${IMG_PROTO}' (required '${EXPECTED_PROTOCOL_VERSION}')"
        echo "[run_gazebo_sim] REFUSED: image '${IMAGE}' gazebo_sim.protocol_version='${IMG_PROTO}' (required '${EXPECTED_PROTOCOL_VERSION}'; rebuild image)" >&2
        exit 2
    fi
fi

# Guard 1: refuse any world with <collision><mesh> before starting Docker.
# Image-baked jetty_demo worlds resolve models from /opt/gazebo_sim/models/jetty_demo inside the image.
if [ "$WORLD_IMAGE_BAKED" -eq 0 ] && [ "$WORLD_USES_JETTY_DEMO" -eq 0 ]; then
    python3 -B "${CHECKS_DIR}/check_world_primitives.py" "$WORLD_HOST_PATH"
elif [ "$WORLD_USES_JETTY_DEMO" -eq 1 ] && [ -d "/opt/gazebo_sim/models/jetty_demo" ]; then
    GZ_SIM_RESOURCE_PATH="/opt/gazebo_sim/models/jetty_demo${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}" \
        python3 -B "${CHECKS_DIR}/check_world_primitives.py" "$WORLD_HOST_PATH"
elif [ "$WORLD_USES_JETTY_DEMO" -eq 1 ] && [ "$DRY_RUN" -eq 0 ]; then
    _PROBE_WORLD_ARGS=()
    _PROBE_WORLD_PATH="$WORLD_CONT_PATH"
    if [ -n "$WORLD_HOST_PATH" ] && [ -f "$WORLD_HOST_PATH" ]; then
        _PROBE_WORLD_ARGS+=(-v "${WORLD_HOST_PATH}:/run/gazebo_sim_check_world.sdf:ro")
        _PROBE_WORLD_PATH="/run/gazebo_sim_check_world.sdf"
    fi
    if [ -f "${SIM_DIR}/scripts/generators/simplify_jetty_collisions.py" ]; then
        _PROBE_WORLD_ARGS+=(-v "${SIM_DIR}/scripts/generators/simplify_jetty_collisions.py:/run/simplify_jetty_collisions.py:ro")
    fi
    docker run --rm --pull=never --network=none --user "$(id -u):$(id -g)" \
        --security-opt no-new-privileges:true --cap-drop ALL \
        "${_PROBE_WORLD_ARGS[@]}" \
        "$IMAGE" bash -lc '
            set -e
            EXTRA_PATH=""
            if [ -d /opt/gazebo_sim/models/jetty_demo/Generator ] && [ ! -d /opt/gazebo_sim/models/jetty_demo_dart/Generator ] && [ -f /run/simplify_jetty_collisions.py ]; then
                python3 -B /run/simplify_jetty_collisions.py --src /opt/gazebo_sim/models/jetty_demo --dst /tmp/jdart_chk/jetty_demo_dart >/dev/null
                EXTRA_PATH="/tmp/jdart_chk:"
            fi
            GZ_SIM_RESOURCE_PATH="${EXTRA_PATH}${GZ_SIM_RESOURCE_PATH}" python3 -B /opt/gazebo_sim/scripts/check_world_primitives.py "$1"
        ' _ "$_PROBE_WORLD_PATH"
fi

# Guard 2: GPU preflight (runs container EGL probe for headless and real GUI when not --dry-run).
PREFLIGHT_ARGS=(--gpu "$GPU_ARG" --print-env)
if [ "$DRY_RUN" -eq 0 ] && [ "$MODE" != "gui-virtual" ]; then
    PREFLIGHT_ARGS+=(--image "$IMAGE" --check-container-egl)
fi
PREFLIGHT_OUT="$("${RUNTIME_DIR}/sim_gpu_preflight.sh" "${PREFLIGHT_ARGS[@]}")"
RESOLVED_GPU="$(grep '^RESOLVED_GPU=' <<<"$PREFLIGHT_OUT" | sed 's/^RESOLVED_GPU=//' || true)"
GPU_RENDERER="$(grep '^GPU_RENDERER=' <<<"$PREFLIGHT_OUT" | sed 's/^GPU_RENDERER=//' || true)"
GPU_REASON="$(grep '^GPU_REASON=' <<<"$PREFLIGHT_OUT" | sed 's/^GPU_REASON=//' || true)"
if [ -z "$RESOLVED_GPU" ]; then
    emit_sim_fail GPU_GATE "failed to parse sim_gpu_preflight.sh output"
    echo "[run_gazebo_sim] FATAL: failed to parse sim_gpu_preflight.sh output" >&2
    exit 1
fi
if [ "$GPU_ARG" = "auto" ] && [ "$RESOLVED_GPU" = "cpu" ] && [ "$MODE" != "gui-virtual" ]; then
    echo "[run_gazebo_sim] GPU auto fallback -> CPU (llvmpipe): ${GPU_REASON:-unknown} (use --gpu nvidia to refuse instead)" >&2
fi

# Guard 2b: Worlds containing GPU-rendering sensors (or explicit enable_cameras:=true) are invalid on CPU
# (RTF 0.49-0.59, LiDAR ~6 Hz). Fails closed on parse errors, xacro includes, or unexpanded xacro.
CAMERA_SENSORS=""
CAM_CHECK_RC=0
if [ "$WORLD_IMAGE_BAKED" -eq 0 ] && [ "$WORLD_USES_JETTY_DEMO" -eq 0 ]; then
    set +e
    CAMERA_SENSORS="$(python3 -B "${CHECKS_DIR}/check_camera_sensors.py" --world "$WORLD_HOST_PATH" --models-dir "${SIM_DIR}/models")"
    CAM_CHECK_RC=$?
    set -e
elif [ "$WORLD_USES_JETTY_DEMO" -eq 1 ] && [ "$DRY_RUN" -eq 0 ]; then
    _PROBE_WORLD_ARGS=()
    _PROBE_WORLD_PATH="$WORLD_CONT_PATH"
    if [ -n "$WORLD_HOST_PATH" ] && [ -f "$WORLD_HOST_PATH" ]; then
        _PROBE_WORLD_ARGS+=(-v "${WORLD_HOST_PATH}:/run/gazebo_sim_check_world.sdf:ro")
        _PROBE_WORLD_PATH="/run/gazebo_sim_check_world.sdf"
    fi
    if [ -f "${SIM_DIR}/scripts/generators/simplify_jetty_collisions.py" ]; then
        _PROBE_WORLD_ARGS+=(-v "${SIM_DIR}/scripts/generators/simplify_jetty_collisions.py:/run/simplify_jetty_collisions.py:ro")
    fi
    set +e
    CAMERA_SENSORS="$(docker run --rm --pull=never --network=none --user "$(id -u):$(id -g)" \
        --security-opt no-new-privileges:true --cap-drop ALL \
        "${_PROBE_WORLD_ARGS[@]}" \
        "$IMAGE" bash -lc '
            set -e
            EXTRA_PATH=""
            if [ -d /opt/gazebo_sim/models/jetty_demo/Generator ] && [ ! -d /opt/gazebo_sim/models/jetty_demo_dart/Generator ] && [ -f /run/simplify_jetty_collisions.py ]; then
                python3 -B /run/simplify_jetty_collisions.py --src /opt/gazebo_sim/models/jetty_demo --dst /tmp/jdart_chk/jetty_demo_dart >/dev/null
                EXTRA_PATH="/tmp/jdart_chk:"
            fi
            GZ_SIM_RESOURCE_PATH="${EXTRA_PATH}${GZ_SIM_RESOURCE_PATH}" python3 -B /opt/gazebo_sim/scripts/check_camera_sensors.py \
                --world "$1" --models-dir /opt/gazebo_sim/models
        ' _ "$_PROBE_WORLD_PATH")"
    CAM_CHECK_RC=$?
    set -e
fi
if [ "$CAM_CHECK_RC" -ne 0 ]; then
    emit_sim_fail GPU_GATE "camera-sensor guard failed closed on '${WORLD_HOST_PATH:-$WORLD_CONT_PATH}'"
    echo "[run_gazebo_sim] REFUSED: camera-sensor guard failed closed on '${WORLD_HOST_PATH:-$WORLD_CONT_PATH}'" >&2
    exit 1
fi
if [ "${#EXTRA_LAUNCH_ARGS[@]}" -gt 0 ]; then
    for _arg in "${EXTRA_LAUNCH_ARGS[@]}"; do
        if [[ "${_arg,,}" == "enable_cameras:=true" ]]; then
            ENABLE_CAMERAS=1
        elif [[ "${_arg,,}" == "lidar_backend:=gpu_lidar" ]]; then
            LIDAR_BACKEND="gpu_lidar"
        fi
    done
fi
RESOLVED_DEPTH_MODE="off"
if [ "$ENABLE_DEPTH" -eq 1 ]; then
    if [ "$DEPTH_MODE" = "gpu" ] || [ "$EXPLICIT_DEPTH_SOURCE" = "d455" ] || [ "$EXPLICIT_DEPTH_SOURCE" = "realsense" ]; then
        RESOLVED_DEPTH_MODE="gpu"
    elif [ "$DEPTH_MODE" = "cpu" ] || [ "$EXPLICIT_DEPTH_SOURCE" = "analytic" ]; then
        RESOLVED_DEPTH_MODE="cpu"
    elif [ "$MODE" = "gui" ] && [ "$RESOLVED_GPU" = "nvidia" ]; then
        RESOLVED_DEPTH_MODE="gpu"
    else
        RESOLVED_DEPTH_MODE="cpu"
        if [ "$MODE" = "gui" ] && [ "$RESOLVED_GPU" = "cpu" ]; then
            echo "[run_gazebo_sim] Depth auto fallback -> CPU (64x48 analytic): GPU unavailable (${GPU_REASON:-unknown}; pass --enable-gpu-depth to require GPU)" >&2
        fi
    fi
fi
if [ -n "$FLEET_YAML" ] && [ -n "$FLEET_RESOLVED_JSON_TEXT" ]; then
    if python3 -B -c 'import json,sys; sys.exit(0 if any(r.get("enable_cameras") for r in json.loads(sys.argv[1]).get("robots", [])) else 1)' "$FLEET_RESOLVED_JSON_TEXT"; then
        CAMERA_SENSORS="${CAMERA_SENSORS:+${CAMERA_SENSORS},}fleet:enable_cameras"
    fi
fi
if [ "$ENABLE_CAMERAS" -eq 1 ]; then
    CAMERA_SENSORS="${CAMERA_SENSORS:+${CAMERA_SENSORS},}enable_cameras:=true"
fi
if [ "$LIDAR_BACKEND" = "gpu_lidar" ]; then
    CAMERA_SENSORS="${CAMERA_SENSORS:+${CAMERA_SENSORS},}lidar_backend:=gpu_lidar"
fi
if [ "$RESOLVED_DEPTH_MODE" = "gpu" ]; then
    CAMERA_SENSORS="${CAMERA_SENSORS:+${CAMERA_SENSORS},}depth_mode:=gpu"
fi
if [ -n "$CAMERA_SENSORS" ] && { [ "$RESOLVED_GPU" = "cpu" ] || [ "$MODE" = "gui-virtual" ]; }; then
    CAM_CPU_REASON="${GPU_REASON:-unknown}"
    [ "$MODE" = "gui-virtual" ] && CAM_CPU_REASON="gui-virtual forces CPU software rendering"
    if [ "$GPU_ARG" = "auto" ]; then
        emit_sim_fail GPU_GATE "world/robot requires GPU for [${CAMERA_SENSORS}] but GPU resolved to CPU (${CAM_CPU_REASON})"
        echo "[run_gazebo_sim] REFUSED: world/robot has GPU-rendering sensor(s) [${CAMERA_SENSORS}] but GPU resolved to CPU (${CAM_CPU_REASON}); CPU camera runs are VOID (RTF 0.49-0.59, LiDAR ~6 Hz) — fix GPU or pass --gpu cpu explicitly" >&2
        exit 1
    fi
    echo "[run_gazebo_sim] VOID: world/robot has GPU-rendering sensor(s) [${CAMERA_SENSORS}] on CPU (llvmpipe); run is invalid for timing claims (measured RTF 0.49-0.59, LiDAR ~6 Hz)" >&2
fi

# Guard 3: refuse startup immediately if any target host relay port is already bound.
if [ -n "$FLEET_YAML" ]; then
    TARGET_PORTS=()
    while IFS= read -r _fp; do
        [ -n "$_fp" ] && TARGET_PORTS+=("$_fp")
    done < <(python3 -B -c 'import json,sys; [print(p) for p in json.loads(sys.argv[1])["all_active_ports"]]' "$FLEET_RESOLVED_JSON_TEXT")
else
    TARGET_PORTS=(26550 26551 26560 26561 26570)
    if (( ENABLE_DEPTH )); then TARGET_PORTS+=(26575 26576); fi
    if (( ENABLE_SIM_CLOCK )); then TARGET_PORTS+=(26549); fi
    if [ "$ENABLE_ARM" -eq 1 ]; then
        TARGET_PORTS+=(26582 26583)
    fi
    if [ "$ENABLE_GRIPPER" -eq 1 ]; then
        TARGET_PORTS+=(26584 26585)
    fi
    if [ -n "$FLEET_YAML" ] && [ -n "$FLEET_RESOLVED_JSON_TEXT" ]; then
    if python3 -B -c 'import json,sys; sys.exit(0 if any(r.get("enable_cameras") for r in json.loads(sys.argv[1]).get("robots", [])) else 1)' "$FLEET_RESOLVED_JSON_TEXT"; then
        CAMERA_SENSORS="${CAMERA_SENSORS:+${CAMERA_SENSORS},}fleet:enable_cameras"
    fi
fi
if [ "$ENABLE_CAMERAS" -eq 1 ]; then
        TARGET_PORTS+=(26586 26587 26590)
    fi
    if [ "$EXPOSE_GT" -eq 1 ]; then
        TARGET_PORTS+=(26595)
    fi
    [ -z "$WEB_RELAY_PORT" ] || TARGET_PORTS+=("$WEB_RELAY_PORT")
fi
PORTS_CSV="$(IFS=,; printf '%s' "${TARGET_PORTS[*]}")"
if [ "$TRANSPORT_MODE" != "ros2" ]; then
    python3 -B "${CHECKS_DIR}/check_loopback_ports.py" --host "$FLEET_BIND_HOST" --ports "$PORTS_CSV"
fi

# Per-run ephemeral 0700 socket folder (and optional per-run 0600 Xauth file).
TMP_BASE="${TMPDIR:-/tmp}"
checked_mktemp -d -p "$TMP_BASE" gazebo_sim_uds.XXXXXX || exit 1
UDS_DIR="$CHECKED_MKTEMP_PATH"
chmod 0700 "$UDS_DIR"

XAUTH_DIR=""
XAUTH_FILE=""
RUN_ID="${RUN_ID_ARG:-${UDS_DIR##*.}_${$}}"
CONTAINER_NAME="gazebo_sim_${$}_$(date +%s)"
CONTAINER_ID=""
CONTAINER_STARTED=0
CONTROL_DIR=""
HOST_RELAY_PID=""
X11_RELAY_PID=""
DOCKER_WAIT_PID=""
RELAY_PIDS=()
SIGNAL_RC=0

on_sigint() { SIGNAL_RC=130; exit 130; }
on_sigterm() { SIGNAL_RC=143; exit 143; }

remove_own_container() {
    if [[ "$CONTAINER_ID" =~ ^[0-9a-f]{12,64}$ ]]; then
        docker rm -f "$CONTAINER_ID" >/dev/null 2>&1 || true
    elif [ "$CONTAINER_STARTED" -eq 1 ]; then
        local cid
        while IFS= read -r cid; do
            [ -n "$cid" ] && docker rm -f "$cid" >/dev/null 2>&1 || true
        done < <(docker ps -a -q --no-trunc --filter "label=gazebo_sim_run_id=${RUN_ID}" 2>/dev/null || true)
    fi
}

cleanup() {
    local rc=$?
    trap - EXIT
    trap '' INT TERM USR1
    if [ -n "$RUN_META_FILE" ]; then
        : > "${RUN_META_FILE}.stopping"
    fi
    [ "$SIGNAL_RC" -ne 0 ] && rc="$SIGNAL_RC"
    if [ -n "$WATCH_PID" ]; then
        kill "$WATCH_PID" 2>/dev/null || true
        wait "$WATCH_PID" 2>/dev/null || true
    fi
    if [ -n "$DOCKER_WAIT_PID" ]; then
        kill "$DOCKER_WAIT_PID" 2>/dev/null || true
        wait "$DOCKER_WAIT_PID" 2>/dev/null || true
    fi
    if [ -n "$CONTAINER_LOG" ] && [[ "$CONTAINER_ID" =~ ^[0-9a-f]{12,64}$ ]]; then
        docker logs "$CONTAINER_ID" >"$CONTAINER_LOG" 2>&1 || {
            echo "[run_gazebo_sim] Failed to save container logs to $CONTAINER_LOG" >&2
            [ "$rc" -ne 0 ] || rc=1
        }
    fi
    remove_own_container
    local pid
    if [ "${#RELAY_PIDS[@]}" -gt 0 ]; then
        for pid in "${RELAY_PIDS[@]}"; do
            stop_pid_if_cmdline_matches "$pid" 20 "tcp_uds_relay.py" "$UDS_DIR"
        done
    fi
    [ -n "$XAUTH_FILE" ] && [ -f "$XAUTH_FILE" ] && rm -f "$XAUTH_FILE"
    [ -n "$XAUTH_DIR" ] && [ -d "$XAUTH_DIR" ] && rm -rf "$XAUTH_DIR"
    [ -n "$UDS_DIR" ] && [ -d "$UDS_DIR" ] && rm -rf "$UDS_DIR"
    [ -z "$CONTROL_DIR" ] || rm -rf "$CONTROL_DIR"
    exit "$rc"
}
trap on_sigint INT
trap on_sigterm TERM
trap 'CONTAINER_LOG=""; exit 143' USR1
trap cleanup EXIT
if [ -n "$PARENT_PID" ]; then
    watch_sim_parent "$PARENT_PID" "$$" "$RUN_ID" &
    WATCH_PID=$!
fi

# Prepare GUI display wiring strictly under --network=none (zero xhost, zero Xauth logging).
GUI_DOCKER_ARGS=()
X11_RELAY_TARGET_PORT=""
X11_KIND="none"

create_single_entry_xauth() {
    local display_val="$1"
    checked_mktemp -d -p "$TMP_BASE" gazebo_sim_xauth.XXXXXX || exit 1
    XAUTH_DIR="$CHECKED_MKTEMP_PATH"
    chmod 0700 "$XAUTH_DIR"
    checked_mktemp -p "$XAUTH_DIR" xauth.XXXXXX || exit 1
    XAUTH_FILE="$CHECKED_MKTEMP_PATH"
    chmod 0600 "$XAUTH_FILE"
    if [ "$DRY_RUN" -eq 1 ]; then
        return 0
    fi
    if ! command -v xauth >/dev/null 2>&1; then
        echo "[run_gazebo_sim] REFUSED: xauth not found on host (install is a user step; zero xhost fallback)" >&2
        exit 1
    fi
    # Extract ONLY the single display's entry with FamilyWild (ffff) and never print cookie bytes.
    local xauth_rc=0
    set +e
    xauth nlist "$display_val" 2>/dev/null | sed -e 's/^..../ffff/' | xauth -f "$XAUTH_FILE" nmerge - >/dev/null 2>&1
    xauth_rc=$?
    set -e
    if [ "$xauth_rc" -ne 0 ] || [ ! -s "$XAUTH_FILE" ]; then
        echo "[run_gazebo_sim] REFUSED: failed to extract single-display Xauthority entry for DISPLAY='${display_val}'" >&2
        exit 1
    fi
}

if [ "$MODE" = "gui" ]; then
    DISPLAY_VAL="${DISPLAY:-}"
    if [ -z "$DISPLAY_VAL" ]; then
        echo "[run_gazebo_sim] REFUSED: --gui requires DISPLAY to be set (:N for local desktop or localhost:N.M for ssh -X) (or pass --headless to run without a display)" >&2
        exit 1
    fi
    if [[ "$DISPLAY_VAL" =~ ^:([0-9]+)(\.[0-9]+)?$ ]]; then
        X11_KIND="local_unix"
        X_NUM="${BASH_REMATCH[1]}"
        X_SOCK="/tmp/.X11-unix/X${X_NUM}"
        if [ "$DRY_RUN" -eq 0 ] && [ ! -S "$X_SOCK" ]; then
            echo "[run_gazebo_sim] REFUSED: local X11 socket '${X_SOCK}' does not exist for DISPLAY='${DISPLAY_VAL}'" >&2
            exit 1
        fi
        create_single_entry_xauth "$DISPLAY_VAL"
        GUI_DOCKER_ARGS+=(
            -v "${X_SOCK}:${X_SOCK}:ro"
            -v "${XAUTH_FILE}:/run/gazebo_sim_xauth:ro"
            -e "DISPLAY=${DISPLAY_VAL}"
            -e "XAUTHORITY=/run/gazebo_sim_xauth"
        )
    elif [[ "$DISPLAY_VAL" =~ ^(localhost|127\.0\.0\.1):([0-9]+)(\.([0-9]+))?$ ]]; then
        X11_KIND="ssh_x11_uds_relay"
        X_NUM="${BASH_REMATCH[2]}"
        X_SCREEN="${BASH_REMATCH[4]:-0}"
        X11_RELAY_TARGET_PORT="$((6000 + X_NUM))"
        create_single_entry_xauth "$DISPLAY_VAL"
        GUI_DOCKER_ARGS+=(
            -v "${XAUTH_FILE}:/run/gazebo_sim_xauth:ro"
            -e "GAZEBO_SIM_X11_RELAY_PORT=${X11_RELAY_TARGET_PORT}"
            -e "DISPLAY=127.0.0.1:${X_NUM}.${X_SCREEN}"
            -e "XAUTHORITY=/run/gazebo_sim_xauth"
        )
    else
        echo "[run_gazebo_sim] REFUSED: unsupported DISPLAY='${DISPLAY_VAL}' (allowed: :N or localhost:N.M)" >&2
        exit 1
    fi
elif [ "$MODE" = "headless" ]; then
    GUI_DOCKER_ARGS+=(-e "DISPLAY=")
fi

# Assemble least-privilege docker run arguments (--pull=never forbids implicit registry pulls).
AUTO_REMOVE=(--rm)
[ -z "$CONTAINER_LOG" ] || AUTO_REMOVE=()
DOCKER_NET_ARG="--network=none"
if [ "$TRANSPORT_MODE" = "ros2" ] || [ "$TRANSPORT_MODE" = "both" ]; then
    DOCKER_NET_ARG="--network=host"
fi
DOCKER_ARGS=(
    docker run "${AUTO_REMOVE[@]}" -d --pull=never
    "$DOCKER_NET_ARG"
    --name "$CONTAINER_NAME"
    --label "gazebo_sim_run_id=${RUN_ID}"
    --user "$(id -u):$(id -g)"
    --security-opt no-new-privileges:true
    --cap-drop ALL
    -v "${UDS_DIR}:/run/gazebo_sim_bridge"
    -e "GAZEBO_SIM_MODE=${MODE}"
    -e "GAZEBO_SIM_TRANSPORT=${TRANSPORT_MODE}"
    -e "GAZEBO_SIM_REALISM=${REALISM_PRESET}"
    -e "GAZEBO_SIM_WORLD=${WORLD_CONT_PATH}"
    -e "GAZEBO_SIM_ROBOT=${ROBOT_STEM}"
    -e "GAZEBO_SIM_EXPOSE_GT=${EXPOSE_GT}"
    -e "GAZEBO_SIM_ENABLE_DEPTH=${ENABLE_DEPTH}"
    -e "GAZEBO_SIM_DEPTH_MODE=${RESOLVED_DEPTH_MODE}"
    -e "GAZEBO_SIM_ENABLE_SIM_CLOCK=${ENABLE_SIM_CLOCK}"
    -e "GAZEBO_SIM_ENABLE_ARM=${ENABLE_ARM}"
    -e "GAZEBO_SIM_ENABLE_GRIPPER=${ENABLE_GRIPPER}"
    -e "GAZEBO_SIM_ENABLE_CAMERAS=${ENABLE_CAMERAS}"
    -e "GAZEBO_SIM_LIDAR_BACKEND=${LIDAR_BACKEND}"
    -e "GAZEBO_SIM_ENABLE_BUMPER_CONTACT=${ENABLE_BUMPER_CONTACT}"
    -e "GAZEBO_SIM_RMW=${RMW_ARG}"
    -e "GAZEBO_SIM_SEED=${SIM_SEED}"
    -e "GAZEBO_SIM_BRIDGE_DIR=/run/gazebo_sim_bridge"
    -e "GZ_SIM_RESOURCE_PATH=/opt/gazebo_sim/models:/opt/gazebo_sim/models/jetty_demo:/opt/gazebo_sim/worlds:/opt/gazebo_sim/worlds/basic:/opt/gazebo_sim/worlds/warehouse:/opt/gazebo_sim/worlds/human_interaction:/opt/gazebo_sim/worlds/rolltainer:/opt/gazebo_sim/worlds/cp_on_cells:/opt/gazebo_sim/worlds/narrow_passage:/opt/gazebo_sim/worlds/vision_lidar"
)
if [ "$TRANSPORT_MODE" = "ros2" ] || [ "$TRANSPORT_MODE" = "both" ]; then
    DOCKER_ARGS+=(
        -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID_ARG}"
        -e "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
    )
fi
if [ "$CAN_LIFT_DECK" = 1 ]; then
    DOCKER_ARGS+=(--cap-add NET_ADMIN -e GAZEBO_SIM_ORGO_DECK=true -e "GAZEBO_SIM_WEB_PORT=$WEB_RELAY_PORT")
fi
if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
    append_joystick_docker_args DOCKER_ARGS "$JOYSTICK_DEVICE"
fi
if (( LOCAL_ASSETS )); then
    if [ "$WORLD_USES_JETTY_DEMO" -eq 1 ]; then
        # Preserve image-baked /opt/gazebo_sim/models/jetty_demo{,_dart} while mounting local robot/actor models.
        for _local_model_dir in "${SIM_DIR}/models"/*; do
            [ -d "$_local_model_dir" ] || continue
            _local_model_name="$(basename "$_local_model_dir")"
            case "$_local_model_name" in
                jetty_demo|jetty_demo_dart|__pycache__) continue ;;
            esac
            DOCKER_ARGS+=(-v "${_local_model_dir}:/opt/gazebo_sim/models/${_local_model_name}:ro")
        done
        if [ -f "${SIM_DIR}/scripts/generators/simplify_jetty_collisions.py" ]; then
            DOCKER_ARGS+=(-v "${SIM_DIR}/scripts/generators/simplify_jetty_collisions.py:/opt/gazebo_sim/local_scripts/simplify_jetty_collisions.py:ro")
        fi
    else
        DOCKER_ARGS+=(-v "${SIM_DIR}/models:/opt/gazebo_sim/models:ro")
    fi
    DOCKER_ARGS+=(
        -v "${SIM_DIR}/worlds:/opt/gazebo_sim/worlds:ro"
        -v "${SIM_DIR}/ros2_ws/src/gazebo_sim_bridge/launch:/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/launch:ro"
        -v "${SIM_DIR}/ros2_ws/src/gazebo_sim_bridge/scripts:/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/scripts:ro"
        -v "${SIM_DIR}/docker/container_launch.sh:/usr/local/bin/gazebo_sim_container_launch.sh:ro"
    )
fi
if [ -n "$WORLD_MOUNT_ARG" ]; then
    DOCKER_ARGS+=(-v "$WORLD_MOUNT_ARG")
fi
if [ -n "$FLEET_YAML" ]; then
    printf '%s\n' "$FLEET_RESOLVED_JSON_TEXT" > "${UDS_DIR}/fleet_resolved.json"
    chmod 0644 "${UDS_DIR}/fleet_resolved.json"
    DOCKER_ARGS+=(
        -v "${UDS_DIR}/fleet_resolved.json:/run/gazebo_sim_fleet.json:ro"
        -e "GAZEBO_SIM_FLEET_JSON=/run/gazebo_sim_fleet.json"
    )
fi
if [ "$RESOLVED_GPU" = "nvidia" ] && [ "$MODE" != "gui-virtual" ]; then
    DOCKER_ARGS+=(
        --runtime=nvidia
        -e "NVIDIA_VISIBLE_DEVICES=all"
        -e "NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute"
        -e "__NV_PRIME_RENDER_OFFLOAD=1"
        -e "__GLX_VENDOR_LIBRARY_NAME=nvidia"
        -e "__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json"
        -e "OGRE_RTT_MODE=Copy"
    )
else
    DOCKER_ARGS+=(-e "LIBGL_ALWAYS_SOFTWARE=1")
fi
if [ "${#GUI_DOCKER_ARGS[@]}" -gt 0 ]; then
    DOCKER_ARGS+=("${GUI_DOCKER_ARGS[@]}")
fi
REALISM_LAUNCH_ARGS=()
_has_extra_launch_arg() {
    local prefix="$1" a
    for a in "${EXTRA_LAUNCH_ARGS[@]}"; do
        case "$a" in
            "${prefix}":=*) return 0 ;;
        esac
    done
    return 1
}
if [ "$REALISM_PRESET" = "standard" ] || [ "$REALISM_PRESET" = "field" ]; then
    _has_extra_launch_arg wheel_state_rate_hz || REALISM_LAUNCH_ARGS+=("wheel_state_rate_hz:=50.0")
    _has_extra_launch_arg enable_battery_discharge || REALISM_LAUNCH_ARGS+=("enable_battery_discharge:=true")
    _has_extra_launch_arg hold_at_dock_torque_nm || REALISM_LAUNCH_ARGS+=("hold_at_dock_torque_nm:=6.0")
    _has_extra_launch_arg lidar_low_remission_max_range_m || REALISM_LAUNCH_ARGS+=("lidar_low_remission_max_range_m:=4.0")
fi
if [ "$REALISM_PRESET" = "field" ]; then
    _has_extra_launch_arg lidar_heavy_tail_prob || REALISM_LAUNCH_ARGS+=("lidar_heavy_tail_prob:=0.008")
    _has_extra_launch_arg lidar_burst_dropout_prob || REALISM_LAUNCH_ARGS+=("lidar_burst_dropout_prob:=0.004")
    if [ "$ROBOT_STEM" = "trolley_cart" ]; then
        _has_extra_launch_arg lidar_scan_rate_hz || REALISM_LAUNCH_ARGS+=("lidar_scan_rate_hz:=9.90")
    fi
fi

if [ "$TRANSPORT_MODE" = "ros2" ]; then
    HEADLESS_BOOL="true"
    [ "$MODE" = "gui" ] && HEADLESS_BOOL="false"
    DOCKER_ARGS+=(
        -e "HOME=/tmp"
        -e "ROS_HOME=/tmp/ros_home"
        "$IMAGE"
        /usr/local/bin/gazebo_sim_entrypoint.sh
        ros2 launch gazebo_sim_bridge ros2_standard_sim.launch.py
        "robot:=${ROBOT_STEM}"
        "world:=${WORLD_CONT_PATH}"
        "headless:=${HEADLESS_BOOL}"
        "sim_seed:=${SIM_SEED}"
        "lidar_backend:=${LIDAR_BACKEND}"
    )
    if [ "$ENABLE_BUMPER_CONTACT" -eq 1 ]; then
        DOCKER_ARGS+=("enable_bumper_contact:=true")
    fi
    if [ "$ENABLE_ARM" -eq 1 ]; then
        DOCKER_ARGS+=("enable_arm:=true")
    fi
    if [ "$ENABLE_GRIPPER" -eq 1 ]; then
        DOCKER_ARGS+=("enable_gripper:=true")
    fi
    if [ "${#REALISM_LAUNCH_ARGS[@]}" -gt 0 ]; then
        DOCKER_ARGS+=("${REALISM_LAUNCH_ARGS[@]}")
    fi
    if [ "${#EXTRA_LAUNCH_ARGS[@]}" -gt 0 ]; then
        DOCKER_ARGS+=("${EXTRA_LAUNCH_ARGS[@]}")
    fi
else
    DOCKER_ARGS+=("$IMAGE" /usr/local/bin/gazebo_sim_container_launch.sh)
    if [ "$ENABLE_DEPTH" -eq 1 ] && [ "$RESOLVED_DEPTH_MODE" = "gpu" ] && [ -z "$EXPLICIT_DEPTH_SOURCE" ]; then
        DOCKER_ARGS+=("depth_source:=d455")
    fi
    if [ "${#REALISM_LAUNCH_ARGS[@]}" -gt 0 ]; then
        DOCKER_ARGS+=("${REALISM_LAUNCH_ARGS[@]}")
    fi
    if [ "${#EXTRA_LAUNCH_ARGS[@]}" -gt 0 ]; then
        DOCKER_ARGS+=("${EXTRA_LAUNCH_ARGS[@]}")
    fi
fi

HOST_RELAY_CMD=(
    python3 -B "${RUNTIME_DIR}/tcp_uds_relay.py"
    --mode tcp-to-uds
    --parent-pid "$$"
    --ready-file "${UDS_DIR}/host_relay.ready"
)
if [ -n "$FLEET_YAML" ] && [ "$FLEET_BIND_HOST" != "127.0.0.1" ] && [ "$FLEET_BIND_HOST" != "::1" ]; then
    HOST_RELAY_CMD+=(--allow-lan-bind)
fi
for port in "${TARGET_PORTS[@]}"; do
    HOST_RELAY_CMD+=(--map "${FLEET_BIND_HOST}:${port}=${UDS_DIR}/${port}.sock")
done

X11_HOST_RELAY_CMD=()
if [ -n "$X11_RELAY_TARGET_PORT" ]; then
    X11_HOST_RELAY_CMD=(
        python3 -B "${RUNTIME_DIR}/tcp_uds_relay.py"
        --mode uds-to-tcp
        --parent-pid "$$"
        --ready-file "${UDS_DIR}/x11_host_relay.ready"
        --map "${UDS_DIR}/x11.sock=127.0.0.1:${X11_RELAY_TARGET_PORT}"
    )
fi

if [ "$DRY_RUN" -eq 1 ]; then
    JOYSTICK_SUMMARY="joystick=off"
    if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
        JOYSTICK_SUMMARY="joystick=on joystick_device=${JOYSTICK_DEVICE}"
    fi
    echo "DRY_RUN: PASS version=${MODULE_VERSION} protocol_version=${EXPECTED_PROTOCOL_VERSION} mode=${MODE} transport=${TRANSPORT_MODE} realism=${REALISM_PRESET} ros_domain_id=${ROS_DOMAIN_ID_ARG} gpu=${RESOLVED_GPU} renderer=\"${GPU_RENDERER}\" world=${WORLD_HOST_PATH:-$WORLD_CONT_PATH} robot=${ROBOT_STEM} x11_kind=${X11_KIND} expose_gt=${EXPOSE_GT} depth_mode=${RESOLVED_DEPTH_MODE} rmw=${RMW_ARG} seed=${SIM_SEED} ${JOYSTICK_SUMMARY}"
    if [ -n "$XAUTH_FILE" ]; then
        echo "DRY_RUN_XAUTH: per-run mode=0600 single-entry file=${XAUTH_FILE} mount=/run/gazebo_sim_xauth:ro (content never logged; zero xhost calls)"
    fi
    if [ "$TRANSPORT_MODE" != "ros2" ]; then
        printf 'DRY_RUN_HOST_RELAY:'
        printf ' %q' "${HOST_RELAY_CMD[@]}"
        printf '\n'
    fi
    if [ "${#X11_HOST_RELAY_CMD[@]}" -gt 0 ]; then
        printf 'DRY_RUN_X11_RELAY:'
        printf ' %q' "${X11_HOST_RELAY_CMD[@]}"
        printf '\n'
    fi
    printf 'DRY_RUN_DOCKER_CMD:'
    printf ' %q' "${DOCKER_ARGS[@]}"
    printf '\n'
    exit 0
fi

wait_host_relay_ready() {
    local ready_path="$1" relay_pid="$2" label="$3"
    for _ in $(seq 1 50); do
        [ -f "$ready_path" ] && return 0
        if [ ! -d "/proc/${relay_pid}" ]; then
            emit_sim_fail BRIDGE_READY_TIMEOUT "${label} exited unexpectedly"
            echo "[run_gazebo_sim] FATAL: ${label} exited unexpectedly" >&2
            return 1
        fi
        sleep 0.1
    done
    emit_sim_fail BRIDGE_READY_TIMEOUT "${label} did not reach ready state"
    echo "[run_gazebo_sim] FATAL: ${label} did not reach ready state" >&2
    return 1
}

# Start host X11 relay first if ssh -X remote GUI is active.
if [ "${#X11_HOST_RELAY_CMD[@]}" -gt 0 ]; then
    "${X11_HOST_RELAY_CMD[@]}" &
    X11_RELAY_PID=$!
    RELAY_PIDS+=("$X11_RELAY_PID")
    wait_host_relay_ready "${UDS_DIR}/x11_host_relay.ready" "$X11_RELAY_PID" "host X11 UDS relay"
fi

write_run_meta() {
    [ -z "$RUN_META_FILE" ] && return 0
    printf 'run_id=%s\ncontainer=%s\ncontainer_id=%s\nuds_dir=%s\nxauth_file=%s\nxauth_dir=%s\nhost_relay_pid=%s\nx11_relay_pid=%s\n' \
        "$RUN_ID" "$CONTAINER_NAME" "$CONTAINER_ID" "$UDS_DIR" "$XAUTH_FILE" "$XAUTH_DIR" \
        "$HOST_RELAY_PID" "$X11_RELAY_PID" > "${RUN_META_FILE}.tmp.$$"
    mv "${RUN_META_FILE}.tmp.$$" "$RUN_META_FILE"
}

# Record run metadata and arm container cleanup BEFORE docker run so EXIT/INT/TERM cleanup
# and caller label-based reclaim can remove this run's container, relays, and directories.
write_run_meta
CONTAINER_STARTED=1
CONTROL_BASE="$TMP_BASE"
if [ -n "$RUN_META_FILE" ]; then CONTROL_BASE="$(dirname -- "$RUN_META_FILE")"; fi
checked_mktemp -d -p "$CONTROL_BASE" gazebo_sim_control.XXXXXX || exit 1
CONTROL_DIR="$CHECKED_MKTEMP_PATH"
DOCKER_ERR_FILE="${CONTROL_DIR}/docker_run.err"
set +e
CONTAINER_ID="$("${DOCKER_ARGS[@]}" 2>"$DOCKER_ERR_FILE")"
DOCKER_RC=$?
set -e
if [ "$DOCKER_RC" -ne 0 ]; then
    DOCKER_ERR="$(tr '\r\n' '  ' <"$DOCKER_ERR_FILE" | sed 's/  */ /g; s/^ //; s/ $//')"
    if [ "$RESOLVED_GPU" = "nvidia" ] && [ "$MODE" != "gui-virtual" ]; then
        GPU_CAUSE="$("${RUNTIME_DIR}/sim_gpu_preflight.sh" --image "$IMAGE" --diagnose-error "$DOCKER_ERR" 2>/dev/null || true)"
        echo "[run_gazebo_sim] REFUSED: ${GPU_CAUSE:-GPU container start failed (see docker error)}" >&2
        echo "[run_gazebo_sim] FATAL: docker run exited ${DOCKER_RC}: ${DOCKER_ERR}" >&2
        emit_sim_fail GPU_GATE "${GPU_CAUSE:-GPU container start failed} (rc=${DOCKER_RC})"
    else
        echo "[run_gazebo_sim] FATAL: docker run exited ${DOCKER_RC}: ${DOCKER_ERR}" >&2
        emit_sim_fail BRIDGE_READY_TIMEOUT "docker run exited ${DOCKER_RC}: ${DOCKER_ERR}"
    fi
    exit "$DOCKER_RC"
fi
[ -s "$DOCKER_ERR_FILE" ] && cat "$DOCKER_ERR_FILE" >&2
if ! [[ "$CONTAINER_ID" =~ ^[0-9a-f]{12,64}$ ]]; then
    emit_sim_fail BRIDGE_READY_TIMEOUT "docker run -d returned invalid container ID '${CONTAINER_ID}'"
    echo "[run_gazebo_sim] FATAL: docker run -d returned invalid container ID '${CONTAINER_ID}'" >&2
    exit 1
fi
write_run_meta

if [ "$CAN_LIFT_DECK" = 1 ]; then
    if ! setup_orgo_vcan "$CONTAINER_ID"; then
        docker logs "$CONTAINER_ID" >&2 || true
        exit 1
    fi
fi

if [ "$TRANSPORT_MODE" = "ros2" ]; then
    # Standard ROS 2 mode publishes directly on loopback DDS (no GZS1 UDS relay).
    sleep 1.0
    STATUS="$(docker inspect -f '{{.State.Running}}' "$CONTAINER_ID" 2>/dev/null || echo false)"
    if [ "$STATUS" != "true" ]; then
        emit_sim_fail BRIDGE_READY_TIMEOUT "ROS 2 simulator container exited early"
        echo "[run_gazebo_sim] FATAL: ROS 2 simulator container exited early:" >&2
        docker logs "$CONTAINER_ID" >&2 || true
        exit 1
    fi
    if [ -n "$READY_FILE" ]; then
        printf 'READY version=%s protocol_version=%s transport=ros2 ros_domain_id=%s container=%s container_id=%s run_id=%s\n' \
            "$MODULE_VERSION" "$EXPECTED_PROTOCOL_VERSION" "$ROS_DOMAIN_ID_ARG" "$CONTAINER_NAME" "$CONTAINER_ID" "$RUN_ID" > "${READY_FILE}.tmp.$$"
        mv "${READY_FILE}.tmp.$$" "$READY_FILE"
    fi
    echo "GAZEBO_SIM_RUNNING: container=${CONTAINER_NAME} container_id=${CONTAINER_ID} mode=${MODE} transport=ros2 realism=${REALISM_PRESET} ros_domain_id=${ROS_DOMAIN_ID_ARG} gpu=${RESOLVED_GPU} network=host(localhost-dds)"
else
    RELAY_WAIT_TICKS="$(python3 -B -c 'import math,sys
try:
    t = float(sys.argv[1])
    t = t if math.isfinite(t) and t > 0 else 10.0
except Exception:
    t = 10.0
print(max(100, int(math.ceil(t * 10.0))))
' "$TIMEOUT_S")"
    for _ in $(seq 1 "$RELAY_WAIT_TICKS"); do
        [ -f "${UDS_DIR}/container_relay.ready" ] && break
        STATUS="$(docker inspect -f '{{.State.Running}}' "$CONTAINER_ID" 2>/dev/null || echo false)"
        if [ "$STATUS" != "true" ]; then
            emit_sim_fail BRIDGE_READY_TIMEOUT "simulator container exited before container relay became ready"
            echo "[run_gazebo_sim] FATAL: simulator container exited early:" >&2
            docker logs "$CONTAINER_ID" >&2 || true
            exit 1
        fi
        sleep 0.1
    done
    if [ ! -f "${UDS_DIR}/container_relay.ready" ]; then
        emit_sim_fail BRIDGE_READY_TIMEOUT "container relay did not become ready within $((RELAY_WAIT_TICKS / 10)) s"
        echo "[run_gazebo_sim] FATAL: container relay did not become ready within $((RELAY_WAIT_TICKS / 10)) s" >&2
        docker logs "$CONTAINER_ID" >&2 || true
        exit 1
    fi

    for port in "${TARGET_PORTS[@]}"; do
        if [ ! -S "${UDS_DIR}/${port}.sock" ]; then
            emit_sim_fail BRIDGE_READY_TIMEOUT "image did not create relay socket for port ${port}"
            echo "[run_gazebo_sim] FATAL: image did not create the relay socket for port $port" >&2
            exit 1
        fi
    done

    # Start host loopback TCP -> UDS relay.
    "${HOST_RELAY_CMD[@]}" &
    HOST_RELAY_PID=$!
    RELAY_PIDS+=("$HOST_RELAY_PID")
    write_run_meta
    wait_host_relay_ready "${UDS_DIR}/host_relay.ready" "$HOST_RELAY_PID" "host TCP->UDS relay"

    if [ -n "$READY_FILE" ]; then
        printf 'READY version=%s protocol_version=%s container=%s container_id=%s run_id=%s uds_dir=%s host_relay_pid=%s\n' \
            "$MODULE_VERSION" "$EXPECTED_PROTOCOL_VERSION" "$CONTAINER_NAME" "$CONTAINER_ID" "$RUN_ID" "$UDS_DIR" "$HOST_RELAY_PID" > "${READY_FILE}.tmp.$$"
        mv "${READY_FILE}.tmp.$$" "$READY_FILE"
    fi

    if [ -n "$CHECK_MODE" ]; then
        CHECK_RC=0
        if [ "$CHECK_MODE" = "parity" ]; then
            set +e
            python3 -B "${CHECKS_DIR}/zmtp_parity_check.py" \
                --host 127.0.0.1 \
                --mode-label "$MODE" \
                --min-rtf "$MIN_RTF" \
                --timeout-s "$TIMEOUT_S"
            CHECK_RC=$?
            set -e
        else
            set +e
            docker exec "$CONTAINER_ID" /usr/local/bin/gazebo_sim_entrypoint.sh python3 -B \
                /opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/scripts/verify_sim_gates.py \
                --mode "$CHECK_MODE" \
                --world-path "$WORLD_CONT_PATH" \
                --timeout-s "$TIMEOUT_S"
            CHECK_RC=$?
            set -e
        fi
        if [ "$CHECK_RC" -ne 0 ]; then
            emit_sim_fail STREAM_STALE "check_mode=${CHECK_MODE} failed (rc=${CHECK_RC})"
        fi
        if [ -n "$SCREENSHOT_OUT" ] && [ "$CHECK_RC" -eq 0 ]; then
            capture_gui_screenshot "$SCREENSHOT_OUT"
        fi
        exit "$CHECK_RC"
    fi

    if [ -n "$SCREENSHOT_OUT" ]; then
        capture_gui_screenshot "$SCREENSHOT_OUT"
        exit 0
    fi

    echo "GAZEBO_SIM_RUNNING: container=${CONTAINER_NAME} container_id=${CONTAINER_ID} mode=${MODE} transport=${TRANSPORT_MODE} realism=${REALISM_PRESET} gpu=${RESOLVED_GPU} ports=${PORTS_CSV} network=${DOCKER_NET_ARG#--network=}"
fi
EXIT_RC_FILE="${CONTROL_DIR}/container_exit.rc"
docker wait "$CONTAINER_ID" >"$EXIT_RC_FILE" 2>/dev/null &
DOCKER_WAIT_PID=$!
WAIT_STATUS=0
wait "$DOCKER_WAIT_PID" || WAIT_STATUS=$?
CONT_RC="$(tr -dc '0-9' <"$EXIT_RC_FILE" 2>/dev/null || true)"
if [ -n "$CONT_RC" ]; then
    exit "$CONT_RC"
elif [ "$WAIT_STATUS" -ne 0 ]; then
    exit "$WAIT_STATUS"
else
    echo "[run_gazebo_sim] FATAL: docker wait returned no exit code for container ${CONTAINER_ID}" >&2
    exit 1
fi
