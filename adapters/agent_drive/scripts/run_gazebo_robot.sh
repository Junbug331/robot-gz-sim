#!/usr/bin/env bash
# Unified one-command launcher for a Gazebo Jetty robot + hardware-mode agent_drive_web_live.
# Stages a per-run deterministic 2D map, tool seed folder, and profile copy (zero repo writes),
# launches run_gazebo_sim.sh (--network=none + loopback UDS relay), starts agent_drive_web_live
# with LOG_SAVE forwarding into a surviving log folder, and cleans up staging/processes on exit.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./adapter_workspace.sh
source "${SCRIPT_DIR}/adapter_workspace.sh"
# shellcheck source=./gazebo_robot_helpers.sh
source "${SCRIPT_DIR}/gazebo_robot_helpers.sh"

_BOOT_SIM_SCRIPTS="$(cd "${SCRIPT_DIR}/../../../scripts" && pwd)"
if [ -f "${_BOOT_SIM_SCRIPTS}/runtime/joystick_passthrough.sh" ]; then
    # shellcheck source=../../../scripts/runtime/joystick_passthrough.sh
    source "${_BOOT_SIM_SCRIPTS}/runtime/joystick_passthrough.sh"
else
    JOYSTICK_DEFAULT_DEVICE="/dev/input/js0"
    validate_joystick_device_path() {
        local dev="$1" caller="${2:-run_gazebo_robot}"
        case "$dev" in
            ""|*$'\n'*|*$'\r'*|*$'\t'*|*" "*)
                echo "[${caller}] REFUSED: invalid joystick device path '${dev}'" >&2
                return 2
                ;;
        esac
        if [[ "$dev" =~ ^/dev/input/(js|event)[0-9]+$ ]]; then
            return 0
        fi
        if [[ "$dev" =~ ^/dev/input/(by-id|by-path)/([A-Za-z0-9._:+-]+)$ ]]; then
            local leaf="${BASH_REMATCH[2]}"
            if [ "$leaf" != "." ] && [ "$leaf" != ".." ] && [[ "$leaf" != *..* ]]; then
                return 0
            fi
        fi
        echo "[${caller}] REFUSED: invalid joystick device path '${dev}'" >&2
        return 2
    }
fi

ROBOT_STEM="ulamr_a600_vesc"
WORLD_ARG=""
WORLD_EXPLICIT=0
MAP_FOLDER=""
CART_PRESET="reference"
CART_SET=0
CASTER_Z_OFFSET="0.0"
CASTER_Z_SET=0
CP_MODE="on"
MODE="gui"
GPU_ARG="auto"
WEB_PORT="9090"
WEB_PORT_EXPLICIT=0
WEB_BIN_ARG=""
AGENT_DRIVE_ROOT_ARG=""
AGENT_CONTAINER_ARG="auto"
WEB_IMAGE_ARG="rovifylab/agent_drive_dev:latest"
WEB_IMAGE_EXPLICIT=0
IMAGE="${GAZEBO_SIM_IMAGE:-gazebo_sim:local}"
IMAGE_EXPLICIT=0
if [ -n "${GAZEBO_SIM_IMAGE:-}" ]; then
    IMAGE_EXPLICIT=1
fi
TIMEOUT_S="45"
READY_FILE=""
LOG_DIR_ARG=""
SCREENSHOT_OUT=""
CAMERA_POSE=""
SEED_ARG=""
SIM_ONLY=0
LOCAL_ASSETS=0
CAN_LIFT_DECK=0
ALLOW_LIFT_MOTION=0
ENABLE_ARM=0
ENABLE_CAMERAS=0
ENABLE_DEPTH=0
ENABLE_GPU_DEPTH=0
DEPTH_MODE="auto"
DEPTH_MODE_EXPLICIT=0
ENABLE_SIM_CLOCK=0
ENABLE_IMU=0
DISABLE_IMU=0
ENABLE_WORKER_TRACK=0
WORKER_TRACK_MODEL=""
WORKER_TRACK_CAMERA=""
CAMERA_CALIB_DIR=""
ENABLE_IO_BOARD=0
ENABLE_BLOB_TRACKER=0
FUSION_MODE="lidar"
FUSION_MODE_EXPLICIT=0
BUILD_BLOB_MAP=0
NO_SEED_MARKERS=0
CAMERA_WIDTH=""
CAMERA_HEIGHT=""
CAMERA_FPS=""
ENABLE_JOYSTICK=0
JOYSTICK_DEVICE="${JOYSTICK_DEFAULT_DEVICE}"
DRY_RUN=0
EXTRA_SIM_ARGS=()
LOG_SAVE_KEYS=(LOG_SAVE SLAM_LOG_SAVE MOTOR_LOG_SAVE NAV_LOG_SAVE FMS_LOG_SAVE CALIB_LOG_SAVE DATASET_LOG_SAVE)
ARM_INTERLOCK_KEY=ROBOT_MANIPULATOR_OBSERVE_ONLY

usage() {
    cat <<'EOF'
Usage: run_gazebo_robot.sh [options] [-- <extra run_gazebo_sim.sh args>]
Launches Gazebo Jetty + hardware-mode agent_drive_web_live with a per-run
deterministic 2D room map, staged profile, and device-free tool seeds.
For ulamr_a600_vesc, supports live rolltainer detection (rolltainer_pose),
SLAM localization, collision prevention (--cp on|off), D455 depth (--enable-depth),
and physics ORGO-30 lift deck on simulator-private can2 (--can-lift-deck).

  --robot <stem>              Profile name, robot descriptor, or simulator model stem
                              (default: ulamr_a600_vesc)
  --agent-drive-root <path>   Path to agent_drive checkout (overrides AGENT_DRIVE_ROOT env,
                              nested parent, and sibling ../agent_drive auto-detection)
  --map-folder <path>         Stage the paired rolltainer map and SURGE tiles for this exact SDF
                              (auto-selects matching world from world.sha256 if --world is omitted)
  --world <sdf>               World SDF basename, category/name, or host path
                              (default: rolltainer_pick.sdf for ulamr_a600_vesc, else calibration_room.sdf)
  --cart reference|narrow_long|t_rax_83
                              Rolltainer preset for rolltainer_pick.sdf only (default: reference;
                              t_rax_83 maps to narrow_long; refused on other worlds)
  --caster-z-offset <m>       Raise rolltainer + casters by Z metres on rolltainer_pick.sdf only
                              (default: 0.0; refused on other worlds)
  --cp on|off                 Collision prevention toggle in staged profile copy (default: on)
  --gui                       Attach Gazebo GUI to DISPLAY (:N or ssh -X localhost:N.M; default)
  --headless                  Run Gazebo server headless (no GUI, no Xvfb)
  --gui-virtual               Run Gazebo GUI inside in-container Xvfb (proof/screenshot mode)
  --gpu cpu|nvidia|auto       GPU selection passed to run_gazebo_sim.sh (default: auto)
  --seed <uint32|random>      Master RNG seed passed to run_gazebo_sim.sh (0/random or 1..4294967295)
  --local-assets              Mount local models, worlds, and launch scripts read-only into simulator
  --port <N|auto>             HTTP port for agent_drive_web_live (default: 9090; 'auto' picks first free in 9090..9199)
  --binary <path>             Path to BUILD_ROS_GAZEBO_SIM=ON agent_drive_web_live binary
  --agent-container <c|ephemeral|none|auto>
                              Execution target for agent_drive_web_live (default: auto -> running
                              NetworkMode=host 'agent_drive'/'agent_drive_dev', else ephemeral
                              --web-image, else bare host; 'ephemeral' forces ephemeral container)
  --web-image <tag|none>      Docker image for ephemeral agent_drive_web_live execution
                              (default: rovifylab/agent_drive_dev:latest; required for --can-lift-deck)
  --log-dir <path>            Persistent gazebo.log, gazebo_sim_container.log, sim_speed.log,
                              web_live.log, and enabled sink logs (canonicalized to absolute path;
                              default: <workspace>/gazebo_robot_logs/<robot>_<ts>_<pid>;
                              keeps current run + 9 inactive marked folders)
  --image <tag>               Simulator image tag (default: $GAZEBO_SIM_IMAGE or gazebo_sim:local)
  --timeout-s <float>         Startup timeout in seconds for Gazebo and web_live (default: 45)
  --ready-file <path>         Write READY atomically once Gazebo + web_live + robot wheel link are live
  --screenshot-out <path>     Capture Gazebo GUI screenshot PNG via run_gazebo_sim.sh and exit
  --camera-pose "<6>"         Optional GUI camera pose "x y z roll pitch yaw" for screenshot
  --sim-only                  Stage world + map and run Gazebo only (skip agent_drive_web_live)
  --can-lift-deck             Enable ORGO-30 physics lift on private can2 (stages can2 tool config and
                              runs web_live in ephemeral --network container:<sim_cid> with --web-relay-port)
  --allow-lift-motion         Set allow_motion: true in staged can2 orgo_lift/config.yaml (default: false)
  --enable-depth              Enable D455 depth relays (26575,26576) and stage camera_source: gazebo [-5,-6]
  --enable-gpu-depth          Enable full 848x480 OGRE2 GPU stereo depth + noisy stereo processor
                              (implies --enable-depth --depth-mode gpu; requires GPU)
  --depth-mode <cpu|gpu|auto> Depth camera backend forwarded to run_gazebo_sim.sh
                              (default: auto -> gpu in --gui on GPU host, cpu in --headless)
  --enable-sim-clock          Enable simulated clock relay (26549) in single-robot mode
  --enable-arm, --moons-arm   Enable optional physics arm (26582,26583) and tool_capabilities.arm=true
                              (agent_drive_web_live is launched with ROBOT_MANIPULATOR_OBSERVE_ONLY=1 interlock)
  --enable-cameras            Enable RGB/fisheye cameras (26586,26587,26590; requires GPU) and stage
                              camera_source: gazebo in main.yaml
  --camera-width <W>          Override simulator RGB/fisheye camera width (default: robot calibration width, e.g. 1920)
  --camera-height <H>         Override simulator RGB/fisheye camera height (default: robot calibration height, e.g. 1080)
  --camera-fps <N>            Override simulator RGB/fisheye camera frame rate (default: 30)
  --enable-blob-tracker       Enable ceiling blob tracker (implies --enable-cameras and --build-blob-map)
  --fusion-mode <mode>        SLAM vision/LiDAR fusion mode: lidar|vision_lidar|vision_only
                              (non-lidar implies --enable-blob-tracker, --enable-cameras, --build-blob-map)
  --build-blob-map            Stage canonical map folder maps/<world>/ (map.yaml, <world>.pcd 3D XYZI,
                              <world>_2d.pcd, and blobs/markers.txt unless --no-seed-markers)
  --no-seed-markers           Omit blobs/markers.txt when staging maps/<world>/ so Extract Markers can build it
  --enable-worker-track       Enable Gazebo cameras + stage vision.worker_track and motor.yaml follow:
                              parameters for one-command camera worker-following
  --worker-track-model <path> Detector model path for vision.worker_track.model (requires --enable-worker-track)
  --worker-track-camera <id>  Camera device_id for vision.worker_track.camera (requires --enable-worker-track)
  --camera-calib-dir <dir>    Host directory with camera0_calibration.json / camera4_calibration.json to copy
                              into the staged profile copy
  --enable-io-board           Set tool_capabilities.io_board: true in staged main.yaml (e.g. follow_camera_servo)
  --enable-imu                Ensure Gazebo WT901 IMU and fuse odometry in staged main.yaml
  --disable-imu               Disable IMU (imu.vendor: none, odom_mode: wheel) in staged main.yaml
  --joystick                  Opt-in least-privilege host /dev/input/js* passthrough + USB hotplug (cgroup c 13:* rw)
  --joystick-device <path>    Host input device under /dev/input/(js*|event*|by-id/*|by-path/*) (implies --joystick; default: /dev/input/js0)
  --dry-run                   Validate config/world/ports, stage+verify map, print commands, and exit 0

Exit codes: 0 success, 1 launch or measurement failure, 2 invalid invocation,
3 timing measurement VOID. Child failures and signal exit codes take precedence.

Use Ctrl+C for full cleanup. After SIGKILL of this launcher, the parent-death watchdogs
remove both the simulator container and any ephemeral agent_drive_web_live container.
EOF
}

require_val() {
    if [ "$#" -lt 2 ] || [ -z "${2}" ]; then
        echo "[run_gazebo_robot] REFUSED: option '${1}' requires a non-empty argument" >&2
        exit 2
    fi
}

while [ $# -gt 0 ]; do
    case "$1" in
        --robot) require_val "$@"; ROBOT_STEM="$2"; shift 2 ;;
        --agent-drive-root) require_val "$@"; AGENT_DRIVE_ROOT_ARG="$2"; shift 2 ;;
        --map-folder) require_val "$@"; MAP_FOLDER="$2"; shift 2 ;;
        --world) require_val "$@"; WORLD_ARG="$2"; WORLD_EXPLICIT=1; shift 2 ;;
        --cart) require_val "$@"; CART_PRESET="$2"; CART_SET=1; shift 2 ;;
        --caster-z-offset) require_val "$@"; CASTER_Z_OFFSET="$2"; CASTER_Z_SET=1; shift 2 ;;
        --cp) require_val "$@"; CP_MODE="$2"; shift 2 ;;
        --gui) MODE="gui"; shift ;;
        --headless) MODE="headless"; shift ;;
        --gui-virtual) MODE="gui-virtual"; shift ;;
        --gpu) require_val "$@"; GPU_ARG="$2"; shift 2 ;;
        --seed) require_val "$@"; SEED_ARG="$2"; shift 2 ;;
        --local-assets) LOCAL_ASSETS=1; shift ;;
        --port) require_val "$@"; WEB_PORT="$2"; WEB_PORT_EXPLICIT=1; shift 2 ;;
        --binary) require_val "$@"; WEB_BIN_ARG="$2"; shift 2 ;;
        --agent-container) require_val "$@"; AGENT_CONTAINER_ARG="$2"; shift 2 ;;
        --web-image) require_val "$@"; WEB_IMAGE_ARG="$2"; WEB_IMAGE_EXPLICIT=1; shift 2 ;;
        --log-dir) require_val "$@"; LOG_DIR_ARG="$2"; shift 2 ;;
        --image) require_val "$@"; IMAGE="$2"; IMAGE_EXPLICIT=1; shift 2 ;;
        --timeout-s) require_val "$@"; TIMEOUT_S="$2"; shift 2 ;;
        --ready-file) require_val "$@"; READY_FILE="$2"; shift 2 ;;
        --screenshot-out) require_val "$@"; SCREENSHOT_OUT="$2"; shift 2 ;;
        --camera-pose) require_val "$@"; CAMERA_POSE="$2"; shift 2 ;;
        --sim-only) SIM_ONLY=1; shift ;;
        --can-lift-deck) CAN_LIFT_DECK=1; shift ;;
        --allow-lift-motion) ALLOW_LIFT_MOTION=1; shift ;;
        --enable-arm|--moons-arm) ENABLE_ARM=1; shift ;;
        --enable-cameras) ENABLE_CAMERAS=1; shift ;;
        --camera-width) require_val "$@"; CAMERA_WIDTH="$2"; shift 2 ;;
        --camera-height) require_val "$@"; CAMERA_HEIGHT="$2"; shift 2 ;;
        --camera-fps) require_val "$@"; CAMERA_FPS="$2"; shift 2 ;;
        --enable-blob-tracker) ENABLE_BLOB_TRACKER=1; ENABLE_CAMERAS=1; BUILD_BLOB_MAP=1; shift ;;
        --fusion-mode) require_val "$@"; FUSION_MODE="${2,,}"; FUSION_MODE_EXPLICIT=1; shift 2 ;;
        --build-blob-map) BUILD_BLOB_MAP=1; shift ;;
        --no-seed-markers) NO_SEED_MARKERS=1; shift ;;
        --enable-depth) ENABLE_DEPTH=1; shift ;;
        --enable-gpu-depth) ENABLE_GPU_DEPTH=1; ENABLE_DEPTH=1; shift ;;
        --depth-mode) require_val "$@"; DEPTH_MODE="${2,,}"; DEPTH_MODE_EXPLICIT=1; shift 2 ;;
        --enable-sim-clock) ENABLE_SIM_CLOCK=1; shift ;;
        --enable-worker-track) ENABLE_WORKER_TRACK=1; ENABLE_CAMERAS=1; shift ;;
        --worker-track-model) require_val "$@"; WORKER_TRACK_MODEL="$2"; shift 2 ;;
        --worker-track-camera) require_val "$@"; WORKER_TRACK_CAMERA="$2"; shift 2 ;;
        --camera-calib-dir) require_val "$@"; CAMERA_CALIB_DIR="$2"; shift 2 ;;
        --enable-io-board) ENABLE_IO_BOARD=1; shift ;;
        --enable-imu) ENABLE_IMU=1; shift ;;
        --disable-imu) DISABLE_IMU=1; shift ;;
        --joystick) ENABLE_JOYSTICK=1; shift ;;
        --joystick-device) require_val "$@"; ENABLE_JOYSTICK=1; JOYSTICK_DEVICE="$2"; shift 2 ;;
        --dry-run) DRY_RUN=1; shift ;;
        --) shift; EXTRA_SIM_ARGS=("$@"); break ;;
        -h|--help) usage; exit 0 ;;
        *)
            echo "[run_gazebo_robot] REFUSED: unknown option '$1'" >&2
            usage >&2
            exit 2
            ;;
    esac
done

adapter_resolve_workspace "$AGENT_DRIVE_ROOT_ARG" "run_gazebo_robot" || exit $?
# shellcheck source=../../../scripts/runtime/checked_mktemp.sh
source "${SIM_SCRIPTS}/runtime/checked_mktemp.sh"
# shellcheck source=../../../scripts/runtime/pid_guard.sh
source "${SIM_SCRIPTS}/runtime/pid_guard.sh"

if [ "$ENABLE_IMU" -eq 1 ] && [ "$DISABLE_IMU" -eq 1 ]; then
    echo "[run_gazebo_robot] REFUSED: --enable-imu and --disable-imu are mutually exclusive" >&2
    exit 2
fi
case "$FUSION_MODE" in
    lidar|vision_lidar|vision_only) ;;
    *)
        echo "[run_gazebo_robot] REFUSED: unsupported --fusion-mode '${FUSION_MODE}' (expected lidar|vision_lidar|vision_only)" >&2
        exit 2
        ;;
esac
if [ "$FUSION_MODE" != "lidar" ]; then
    ENABLE_BLOB_TRACKER=1
    ENABLE_CAMERAS=1
    BUILD_BLOB_MAP=1
fi
for _cam_kv in "camera-width:${CAMERA_WIDTH}" "camera-height:${CAMERA_HEIGHT}" "camera-fps:${CAMERA_FPS}"; do
    _cam_k="${_cam_kv%%:*}"
    _cam_v="${_cam_kv#*:}"
    if [ -n "$_cam_v" ]; then
        if ! [[ "$_cam_v" =~ ^[1-9][0-9]*$ ]]; then
            echo "[run_gazebo_robot] REFUSED: --${_cam_k} must be a positive integer (got '${_cam_v}')" >&2
            exit 2
        fi
    fi
done
case "$DEPTH_MODE" in
    auto|cpu|gpu) ;;
    *)
        echo "[run_gazebo_robot] REFUSED: unsupported --depth-mode '${DEPTH_MODE}' (expected cpu|gpu|auto)" >&2
        exit 2
        ;;
esac
if [ "$ENABLE_GPU_DEPTH" -eq 1 ]; then
    if [ "$DEPTH_MODE_EXPLICIT" -eq 1 ] && [ "$DEPTH_MODE" = "cpu" ]; then
        echo "[run_gazebo_robot] REFUSED: --enable-gpu-depth conflicts with --depth-mode cpu" >&2
        exit 2
    fi
    DEPTH_MODE="gpu"
fi
if [ -n "$WORKER_TRACK_MODEL" ] && [ "$ENABLE_WORKER_TRACK" -eq 0 ]; then
    echo "[run_gazebo_robot] REFUSED: --worker-track-model requires --enable-worker-track" >&2
    exit 2
fi
if [ -n "$WORKER_TRACK_CAMERA" ]; then
    if [ "$ENABLE_WORKER_TRACK" -eq 0 ]; then
        echo "[run_gazebo_robot] REFUSED: --worker-track-camera requires --enable-worker-track" >&2
        exit 2
    fi
    if ! [[ "$WORKER_TRACK_CAMERA" =~ ^[0-9]+$ ]]; then
        echo "[run_gazebo_robot] REFUSED: --worker-track-camera must be a non-negative integer (got '${WORKER_TRACK_CAMERA}')" >&2
        exit 2
    fi
fi
if [ -n "$CAMERA_CALIB_DIR" ]; then
    if [ ! -d "$CAMERA_CALIB_DIR" ]; then
        echo "[run_gazebo_robot] REFUSED: --camera-calib-dir '${CAMERA_CALIB_DIR}' does not exist or is not a directory" >&2
        exit 2
    fi
    CAMERA_CALIB_DIR="$(cd "$CAMERA_CALIB_DIR" && pwd)"
fi
if ! [[ "$ROBOT_STEM" =~ ^[A-Za-z0-9_.-]+$ ]]; then
    echo "[run_gazebo_robot] REFUSED: invalid --robot '${ROBOT_STEM}'" >&2
    exit 2
fi
if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
    validate_joystick_device_path "$JOYSTICK_DEVICE" "run_gazebo_robot" || exit $?
fi
selection="$(gazebo_profile_model "${GAZEBO_DIR}/config" "$ROBOT_STEM")" || exit 2
read -r profile_name ROBOT_STEM <<< "$selection"
PROFILE_SRC_DIR="${GAZEBO_DIR}/config/${profile_name}"
ROBOT_YAML="${GAZEBO_DIR}/robots/${ROBOT_STEM}.robot.yaml"
if [ ! -f "$ROBOT_YAML" ]; then
    echo "[run_gazebo_robot] REFUSED: profile '${profile_name}' names robot '${ROBOT_STEM}' with missing description '${ROBOT_YAML}'" >&2
    exit 2
fi
SIM_MODEL="$(gazebo_sim_model_for_profile "$ROBOT_YAML")" || exit 2
AVAILABLE_MODELS="$("${SIM_SCRIPTS}/run_gazebo_sim.sh" --list-models)" || exit 2
if ! grep -Fx "$SIM_MODEL" >/dev/null <<<"$AVAILABLE_MODELS"; then
    echo "[run_gazebo_robot] REFUSED: simulator module does not provide model '${SIM_MODEL}' (from '${ROBOT_YAML}')" >&2
    exit 2
fi

EXPECTED_MAP_WORLD=""
if [ -n "$MAP_FOLDER" ]; then
    if [ ! -d "$MAP_FOLDER" ]; then
        echo "[run_gazebo_robot] REFUSED: --map-folder '${MAP_FOLDER}' does not exist or is not a directory" >&2
        exit 2
    fi
    MAP_FOLDER="$(cd "$MAP_FOLDER" && pwd)"
    if [ ! -f "${MAP_FOLDER}/world.sha256" ] || [ ! -f "${MAP_FOLDER}/inputs.sha256" ]; then
        echo "[run_gazebo_robot] REFUSED: --map-folder '${MAP_FOLDER}' is missing world.sha256 or inputs.sha256" >&2
        exit 2
    fi
    EXPECTED_MAP_WORLD="$(awk 'NF >= 2 {print $2; exit}' "${MAP_FOLDER}/world.sha256" 2>/dev/null || true)"
    if [ "$WORLD_EXPLICIT" -eq 0 ] && [ -n "$EXPECTED_MAP_WORLD" ]; then
        WORLD_ARG="$EXPECTED_MAP_WORLD"
        echo "[run_gazebo_robot] NOTE: auto-selected --world ${WORLD_ARG} from ${MAP_FOLDER}/world.sha256" >&2
    fi
fi

if [ -z "$WORLD_ARG" ]; then
    if [ "$ROBOT_STEM" = "ulamr_a600_vesc" ]; then
        WORLD_ARG="rolltainer_pick.sdf"
    else
        WORLD_ARG="calibration_room.sdf"
    fi
fi

if [ "$CP_MODE" != "on" ] && [ "$CP_MODE" != "off" ]; then
    echo "[run_gazebo_robot] REFUSED: --cp must be 'on' or 'off' (got '${CP_MODE}')" >&2
    exit 2
fi
SIM_CART="$CART_PRESET"
if [ "$CART_PRESET" = "t_rax_83" ]; then
    SIM_CART="narrow_long"
elif [ "$CART_PRESET" != "reference" ] && [ "$CART_PRESET" != "narrow_long" ]; then
    echo "[run_gazebo_robot] REFUSED: --cart must be 'reference', 'narrow_long', or 't_rax_83' (got '${CART_PRESET}')" >&2
    exit 2
fi
if ! python3 -c 'import math, sys; v = float(sys.argv[1]); sys.exit(0 if math.isfinite(v) and 0.0 <= v <= 0.5 else 1)' "$CASTER_Z_OFFSET" 2>/dev/null; then
    echo "[run_gazebo_robot] REFUSED: --caster-z-offset must be a finite number in [0.0, 0.5] (got '${CASTER_Z_OFFSET}')" >&2
    exit 2
fi
if ! python3 -c 'import math, sys; v = float(sys.argv[1]); sys.exit(0 if math.isfinite(v) and v > 0.0 and v <= 600.0 else 1)' "$TIMEOUT_S" 2>/dev/null; then
    echo "[run_gazebo_robot] REFUSED: --timeout-s must be a finite number in (0, 600] (got '${TIMEOUT_S}')" >&2
    exit 2
fi

NEED_WEB=1
if [ "$SIM_ONLY" -eq 1 ] || [ -n "$SCREENSHOT_OUT" ]; then
    NEED_WEB=0
fi

if [ "$NEED_WEB" -eq 1 ]; then
    if [ "$WEB_PORT" = "auto" ] || [ "$WEB_PORT_EXPLICIT" -eq 0 ]; then
        AVAILABLE_PORT=$(python3 -B - <<'PY'
import socket
for p in range(9090, 9200):
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        try:
            s.bind(("", p))
            print(p)
            break
        except OSError:
            continue
PY
)
        if [ -z "$AVAILABLE_PORT" ]; then
            echo "[run_gazebo_robot] REFUSED: no free web port in 9090..9199; stop a running page or pass --port" >&2
            exit 2
        fi
        if [ "$AVAILABLE_PORT" != "9090" ] && [ "$WEB_PORT_EXPLICIT" -eq 0 ]; then
            echo "[run_gazebo_robot] NOTE: Default port 9090 is in use; automatically selected port ${AVAILABLE_PORT}"
            WEB_PORT="$AVAILABLE_PORT"
        elif [ "$WEB_PORT" = "auto" ]; then
            WEB_PORT="$AVAILABLE_PORT"
        fi
    fi
fi

if ! [[ "$WEB_PORT" =~ ^[0-9]+$ ]] || [ "$WEB_PORT" -lt 1 ] || [ "$WEB_PORT" -gt 65535 ]; then
    echo "[run_gazebo_robot] REFUSED: --port must be an integer in 1..65535 (got '${WEB_PORT}')" >&2
    exit 2
fi

WEB_BIN=""
if [ "$NEED_WEB" -eq 1 ]; then
    resolve_web_execution_mode "$AGENT_CONTAINER_ARG" "$WEB_IMAGE_ARG" "$WEB_IMAGE_EXPLICIT" "$CAN_LIFT_DECK" "$DRY_RUN" "run_gazebo_robot" || exit $?
    if [ "$DRY_RUN" -eq 0 ] && [ -z "$WEB_BIN_ARG" ] && [ -z "${AGENT_DRIVE_WEB_LIVE_BIN:-}" ]; then
        adapter_require_agent_drive_root "run_gazebo_robot" || exit $?
    elif [ "$DRY_RUN" -eq 0 ] && [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
        adapter_require_agent_drive_root "run_gazebo_robot" || exit $?
    fi
    resolve_gazebo_web_binary "$AGENT_DRIVE_ROOT" "$AGENT_CONTAINER" "$WEB_BIN_ARG" "$DRY_RUN" "run_gazebo_robot" || exit $?
fi

CHECK_PORTS="26550,26551,26560,26561,26570"
if [ "$ENABLE_ARM" -eq 1 ]; then
    CHECK_PORTS="${CHECK_PORTS},26582,26583"
fi
if [ "$ENABLE_CAMERAS" -eq 1 ]; then
    CHECK_PORTS="${CHECK_PORTS},26586,26587,26590"
fi
if [ "$ENABLE_DEPTH" -eq 1 ]; then
    CHECK_PORTS="${CHECK_PORTS},26575,26576"
fi
if [ "$ENABLE_SIM_CLOCK" -eq 1 ]; then
    CHECK_PORTS="${CHECK_PORTS},26549"
fi
if [ "$NEED_WEB" -eq 1 ]; then
    CHECK_PORTS="${CHECK_PORTS},${WEB_PORT}"
fi
python3 -B "${SIM_SCRIPTS}/checks/check_loopback_ports.py" --ports "$CHECK_PORTS"

RUN_DIR=""
CONT_RUN_DIR=""
LOG_DIR=""
CONT_LOG_DIR=""
AUTO_LOG_PARENT=""
WEB_CID_FILE=""
WEB_WATCHDOG_PID=""
SIM_PID=""
SPEED_PID=""
WEB_PID=""
SIGNAL_RC=0

on_sigint() { SIGNAL_RC=130; exit 130; }
on_sigterm() { SIGNAL_RC=143; exit 143; }
on_sighup() { SIGNAL_RC=129; exit 129; }

cleanup() {
    local rc=$?
    trap '' INT TERM HUP
    trap - EXIT
    local sim_rc=0 speed_rc=0
    [ "$SIGNAL_RC" -ne 0 ] && rc="$SIGNAL_RC"
    if [ -n "$SPEED_PID" ]; then kill -TERM "$SPEED_PID" 2>/dev/null || true; fi
    stop_web_process "$AGENT_CONTAINER" "$RUN_DIR" "$CONT_RUN_DIR" "$WEB_PID" "$WEB_CID_FILE"
    WEB_PID=""
    if [ -n "$WEB_WATCHDOG_PID" ]; then
        kill -TERM "$WEB_WATCHDOG_PID" 2>/dev/null || true
        wait "$WEB_WATCHDOG_PID" 2>/dev/null || true
        WEB_WATCHDOG_PID=""
    fi
    if sim_is_exiting; then
        wait "$SIM_PID" || sim_rc=$?
        if [ "$rc" -eq 0 ]; then rc="$sim_rc"; fi
        if [ -n "$SCREENSHOT_OUT" ] && [ -f "$GAZEBO_LOG" ]; then cat "$GAZEBO_LOG"; fi
    fi
    stop_sim_process "$RUN_DIR" "$SIM_PID"
    SIM_PID=""
    if [ -n "$SPEED_PID" ]; then
        wait "$SPEED_PID" || speed_rc=$?
        if [ "$rc" -eq 0 ]; then rc="$speed_rc"; fi
    fi
    [ -n "$RUN_DIR" ] && [ -d "$RUN_DIR" ] && rm -rf "$RUN_DIR"
    if [ -n "$LOG_DIR" ] && [ -d "$LOG_DIR" ] && [ "$DRY_RUN" -eq 0 ]; then
        local log_size="" log_note=""
        log_size="$(du -sh "$LOG_DIR" 2>/dev/null || true)"
        log_size="${log_size%%[[:space:]]*}"
        [ -n "$AUTO_LOG_PARENT" ] && log_note="; retention covers the current run and 9 inactive marked folders"
        echo "[run_gazebo_robot] Logs preserved in: ${LOG_DIR} (${log_size:-unknown}${log_note})" >&2
    fi
    exit "$rc"
}
trap on_sigint INT
trap on_sigterm TERM
trap on_sighup HUP
trap cleanup EXIT

# Ephemeral 0700 staging directory (removed on exit; persistent logs live in LOG_DIR).
WORKSPACE_PARENT="$(dirname "${AGENT_DRIVE_ROOT:-$SIM_DIR}")"
RUN_BASE="${TMPDIR:-/tmp}"
if [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_DRIVE_ROOT" ]; then
    RUN_BASE="$WORKSPACE_PARENT"
fi
checked_mktemp -d -p "$RUN_BASE" .gazebo_robot_run.XXXXXX || exit 1
RUN_DIR="$CHECKED_MKTEMP_PATH"
chmod 0700 "$RUN_DIR"

CONT_RUN_DIR="$RUN_DIR"
if [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
    CONT_RUN_DIR="/run/gazebo_robot"
elif [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_CONTAINER" ] && [ "$DRY_RUN" -eq 0 ]; then
    if docker exec "$AGENT_CONTAINER" test -d "$RUN_DIR" 2>/dev/null; then
        CONT_RUN_DIR="$RUN_DIR"
    elif docker exec "$AGENT_CONTAINER" test -d "/root/workspace/$(basename "$RUN_DIR")" 2>/dev/null; then
        CONT_RUN_DIR="/root/workspace/$(basename "$RUN_DIR")"
    else
        echo "[run_gazebo_robot] REFUSED: staging directory '${RUN_DIR}' is not visible inside container '${AGENT_CONTAINER}'" >&2
        exit 2
    fi
fi

# Canonicalize explicit --log-dir even in dry-run so absolute-path contract is always verifiable.
if [ -n "$LOG_DIR_ARG" ]; then
    LOG_DIR="$(python3 -B -c 'import os, sys; print(os.path.abspath(sys.argv[1]))' "$LOG_DIR_ARG")"
fi

# Persistent per-run log folder (survives Ctrl+C and shutdown so failures can be post-mortemed).
if [ "$DRY_RUN" -eq 0 ]; then
    LOG_DIR_CREATED=0
    if [ -n "$LOG_DIR_ARG" ]; then
        [ -d "$LOG_DIR" ] || LOG_DIR_CREATED=1
        mkdir -p "$LOG_DIR"
        LOG_DIR="$(cd "$LOG_DIR" && pwd)"
        if [ -f "${LOG_DIR}/.gazebo_robot_auto_log" ]; then
            rm -f -- "${LOG_DIR}/.gazebo_robot_auto_log"
        fi
    else
        AUTO_LOG_PARENT="${WORKSPACE_PARENT}/gazebo_robot_logs"
        LOG_DIR="${AUTO_LOG_PARENT}/${ROBOT_STEM}_$(date +%Y%m%d_%H%M%S)_$$"
        mkdir -p "$AUTO_LOG_PARENT"
        mkdir -m 0700 "$LOG_DIR"
        : > "${LOG_DIR}/.gazebo_robot_auto_log"
    fi
    mkdir -p "${LOG_DIR}/agent_drive_logs" "${LOG_DIR}/runtime_errors"
    if [ "$LOG_DIR_CREATED" -eq 1 ]; then
        chmod 0700 "$LOG_DIR"
    fi
    if [ -n "$AUTO_LOG_PARENT" ]; then
        prune_auto_log_dirs "$AUTO_LOG_PARENT" "$LOG_DIR" 10
    fi
    CONT_LOG_DIR="$LOG_DIR"
    if [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
        CONT_LOG_DIR="/run/gazebo_logs"
    elif [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_CONTAINER" ]; then
        if docker exec "$AGENT_CONTAINER" test -d "$LOG_DIR" 2>/dev/null; then
            CONT_LOG_DIR="$LOG_DIR"
        else
            LOG_REL="$(python3 -c 'import os, sys; print(os.path.relpath(sys.argv[1], sys.argv[2]))' "$LOG_DIR" "$RUN_BASE")"
            if [[ "$LOG_REL" != ..* ]] && docker exec "$AGENT_CONTAINER" test -d "/root/workspace/${LOG_REL}" 2>/dev/null; then
                CONT_LOG_DIR="/root/workspace/${LOG_REL}"
            else
                echo "[run_gazebo_robot] REFUSED: log directory '${LOG_DIR}' is not visible inside container '${AGENT_CONTAINER}' (choose a path under ${RUN_BASE})" >&2
                exit 2
            fi
        fi
    fi
    ln -s "${CONT_LOG_DIR}/agent_drive_logs" "${RUN_DIR}/logs"
fi

# Stage per-run profile and device-free tools folder (never mutating adapters/agent_drive/config/).
mkdir -p "${RUN_DIR}/profile" "${RUN_DIR}/tools" "${RUN_DIR}/maps"
STAGE_CMD=(
    python3 -B "${SCRIPT_DIR}/stage_robot_profile.py"
    --gazebo-dir "$GAZEBO_DIR"
    --sim-dir "$SIM_DIR"
    --profile "$profile_name"
    --robot "$ROBOT_STEM"
    --out-dir "${RUN_DIR}/profile"
)
[ "$ENABLE_CAMERAS" -eq 1 ] && STAGE_CMD+=(--enable-cameras)
[ "$ENABLE_DEPTH" -eq 1 ] && STAGE_CMD+=(--enable-depth)
[ "$ENABLE_ARM" -eq 1 ] && STAGE_CMD+=(--enable-arm)
[ "$CAN_LIFT_DECK" -eq 1 ] && STAGE_CMD+=(--can-lift-deck)
[ "$ALLOW_LIFT_MOTION" -eq 1 ] && STAGE_CMD+=(--allow-lift-motion)
[ "$ENABLE_IMU" -eq 1 ] && STAGE_CMD+=(--enable-imu)
[ "$DISABLE_IMU" -eq 1 ] && STAGE_CMD+=(--disable-imu)
[ "$ENABLE_WORKER_TRACK" -eq 1 ] && STAGE_CMD+=(--enable-worker-track)
[ -n "$WORKER_TRACK_MODEL" ] && STAGE_CMD+=(--worker-track-model "$WORKER_TRACK_MODEL")
[ -n "$WORKER_TRACK_CAMERA" ] && STAGE_CMD+=(--worker-track-camera "$WORKER_TRACK_CAMERA")
[ -n "$CAMERA_CALIB_DIR" ] && STAGE_CMD+=(--camera-calib-dir "$CAMERA_CALIB_DIR")
[ "$ENABLE_IO_BOARD" -eq 1 ] && STAGE_CMD+=(--enable-io-board)
[ "$ENABLE_BLOB_TRACKER" -eq 1 ] && STAGE_CMD+=(--enable-blob-tracker)
[ "$FUSION_MODE_EXPLICIT" -eq 1 ] && STAGE_CMD+=(--fusion-mode "$FUSION_MODE")
[ -n "${AGENT_DRIVE_ROOT:-}" ] && STAGE_CMD+=(--agent-drive-root "$AGENT_DRIVE_ROOT")
"${STAGE_CMD[@]}"
if [ -d "${RUN_DIR}/profile/tools" ]; then
    cp -R "${RUN_DIR}/profile/tools/." "${RUN_DIR}/tools/"
    rm -rf "${RUN_DIR}/profile/tools"
fi

# Resolve --world BEFORE checking rolltainer_pick.sdf so category/relative paths work identically.
RESOLVED_WORLD=""
IMAGE_BAKED_WORLD=0
if [ "$WORLD_ARG" = "jetty_demo.sdf" ] || [ "$WORLD_ARG" = "warehouse/jetty_demo.sdf" ]; then
    RESOLVED_WORLD="warehouse/jetty_demo.sdf"
    IMAGE_BAKED_WORLD=1
elif [ -f "$WORLD_ARG" ]; then
    RESOLVED_WORLD="$(cd "$(dirname "$WORLD_ARG")" && pwd)/$(basename "$WORLD_ARG")"
elif RESOLVED_WORLD="$("${SIM_SCRIPTS}/run_gazebo_sim.sh" --resolve-world "$WORLD_ARG" 2>/dev/null)" && [ -f "$RESOLVED_WORLD" ]; then
    :
else
    echo "[run_gazebo_robot] REFUSED: world SDF '${WORLD_ARG}' not found" >&2
    exit 2
fi

RESOLVED_BASENAME="$(basename "$RESOLVED_WORLD")"
EFFECTIVE_WORLD="$RESOLVED_WORLD"
NODES_STAGED=0
MAP_STEM="${RESOLVED_BASENAME%.sdf}"

if [ "$RESOLVED_BASENAME" = "rolltainer_pick.sdf" ]; then
    if [ -z "$MAP_FOLDER" ] || [ "$CART_SET" -eq 1 ] || [ "$CASTER_Z_SET" -eq 1 ]; then
        mkdir -p "${RUN_DIR}/tools/rolltainer_pose"
        python3 -B "${SIM_SCRIPTS}/generators/generate_world_map.py" \
            --cart "$SIM_CART" \
            --caster-z-offset "$CASTER_Z_OFFSET" \
            --write-world "${RUN_DIR}/world.sdf" \
            --write-tool-yaml "${RUN_DIR}/tools/rolltainer_pose/config.yaml" >/dev/null
        EFFECTIVE_WORLD="${RUN_DIR}/world.sdf"
    fi
    MAP_STEM="rolltainer_pick"
elif [ "$CART_SET" -eq 1 ] || [ "$CASTER_Z_SET" -eq 1 ]; then
    echo "[run_gazebo_robot] REFUSED: --cart and --caster-z-offset are only supported with rolltainer_pick.sdf (got --world '${WORLD_ARG}' -> '${RESOLVED_WORLD}')" >&2
    exit 2
fi

NODES_DST="${RUN_DIR}/maps/${MAP_STEM}_nodes.json"
rm -f -- "$NODES_DST"
stage_map_from_image() {
    local stage_image="$IMAGE"
    if [ "$IMAGE_EXPLICIT" -eq 0 ] && [ "$stage_image" = "gazebo_sim:local" ] &&
        ! docker image inspect "$stage_image" >/dev/null 2>&1 &&
        docker image inspect "rovifylab/gazebo_sim:latest" >/dev/null 2>&1; then
        stage_image="rovifylab/gazebo_sim:latest"
    fi
    local baked_pcd="/opt/gazebo_sim/worlds/warehouse/${MAP_STEM}.pcd"
    if [ "$IMAGE_BAKED_WORLD" -eq 1 ] || [ "$MAP_STEM" = "jetty_warehouse_dynamic" ]; then
        if docker run --rm --network=none --pull=never --user "$(id -u):$(id -g)" \
            --security-opt no-new-privileges:true --cap-drop ALL \
            "$stage_image" test -s "$baked_pcd" 2>/dev/null; then
            docker run --rm --network=none --pull=never --user "$(id -u):$(id -g)" \
                --security-opt no-new-privileges:true --cap-drop ALL \
                "$stage_image" cat "$baked_pcd" > "${RUN_DIR}/map.pcd"
            return 0
        fi
    fi
    local gen_cmd='python3 -B /opt/gazebo_sim/scripts/generate_world_map.py "$@"'
    if [ "$IMAGE_BAKED_WORLD" -eq 1 ]; then
        if docker run --rm --network=none --pull=never --user "$(id -u):$(id -g)" \
            --security-opt no-new-privileges:true --cap-drop ALL \
            "$stage_image" bash -c "$gen_cmd" _ \
            --world "/opt/gazebo_sim/worlds/${EFFECTIVE_WORLD}" \
            --resource-path /opt/gazebo_sim/models:/opt/gazebo_sim/models/jetty_demo \
            --ignore-unresolved-includes \
            --write-map - > "${RUN_DIR}/map.pcd" 2>/dev/null; then
            return 0
        fi
    else
        if docker run --rm --network=none --pull=never --user "$(id -u):$(id -g)" \
            --security-opt no-new-privileges:true --cap-drop ALL \
            -v "${EFFECTIVE_WORLD}:/run/world.sdf:ro" \
            "$stage_image" bash -c "$gen_cmd" _ \
            --world /run/world.sdf \
            --resource-path /opt/gazebo_sim/models:/opt/gazebo_sim/models/jetty_demo \
            --write-map - > "${RUN_DIR}/map.pcd" 2>/dev/null; then
            return 0
        fi
    fi
    python3 -B "${SIM_SCRIPTS}/generators/generate_world_map.py" \
        --world "$EFFECTIVE_WORLD" \
        --resource-path "${SIM_DIR}/models:${SIM_DIR}/models/jetty_demo" \
        --ignore-unresolved-includes \
        --write-map "${RUN_DIR}/map.pcd" >/dev/null 2>&1 || true
    if [ ! -s "${RUN_DIR}/map.pcd" ]; then
        echo "[run_gazebo_robot] REFUSED: no 2D map generated for world '${EFFECTIVE_WORLD}' (container and host generators both failed)" >&2
        return 1
    fi
}

MAP_OUT=""
MAP_FILE="maps/${MAP_STEM}.pcd"
if [ -n "$MAP_FOLDER" ]; then
    STAGE_MAP_ERR="${RUN_DIR}/stage_rolltainer_map.err"
    set +e
    staged="$(python3 -B "$SCRIPT_DIR/stage_rolltainer_map.py" "$MAP_FOLDER" "$EFFECTIVE_WORLD" "$RUN_DIR/maps" 2>"$STAGE_MAP_ERR")"
    STAGE_MAP_RC=$?
    set -e
    if [ "$STAGE_MAP_RC" -ne 0 ] || [ -z "$staged" ]; then
        _err_line="$(tail -n 1 "$STAGE_MAP_ERR" 2>/dev/null || echo "map staging failed")"
        if [ -n "$EXPECTED_MAP_WORLD" ]; then
            echo "[run_gazebo_robot] REFUSED: cannot stage --map-folder '${MAP_FOLDER}' for world '${RESOLVED_BASENAME}': ${_err_line} (expected world SDF: ${EXPECTED_MAP_WORLD})" >&2
        else
            echo "[run_gazebo_robot] REFUSED: cannot stage --map-folder '${MAP_FOLDER}': ${_err_line}" >&2
        fi
        exit 2
    fi
    MAP_FILE="${staged#"$RUN_DIR"/}"
    cp "$staged" "$RUN_DIR/map.pcd"
elif [ "$IMAGE_BAKED_WORLD" -eq 1 ] || [ "$MAP_STEM" = "jetty_warehouse_dynamic" ]; then
    stage_map_from_image || exit $?
else
    set +e
    MAP_ERR_FILE="${RUN_DIR}/generate_world_map.err"
    MAP_OUT="$(python3 -B "${SIM_SCRIPTS}/generators/generate_world_map.py" \
        --world "$EFFECTIVE_WORLD" \
        --write-map "${RUN_DIR}/map.pcd" \
        --write-nodes "$NODES_DST" 2>"$MAP_ERR_FILE")"
    MAP_RC=$?
    set -e
    if [ "$MAP_RC" -ne 0 ]; then
        if grep -q "unresolved <include>" "$MAP_ERR_FILE" 2>/dev/null && command -v docker >/dev/null 2>&1; then
            stage_map_from_image || exit $?
        else
            cat "$MAP_ERR_FILE" >&2 || true
            exit "$MAP_RC"
        fi
    fi
fi
if [ -z "$MAP_FOLDER" ]; then
    if [ "$BUILD_BLOB_MAP" -eq 1 ]; then
        MAP_DIR="${RUN_DIR}/maps/${MAP_STEM}"
        mkdir -p "${MAP_DIR}/blobs" "${MAP_DIR}/nav"
        cat > "${MAP_DIR}/map.yaml" <<YAML
format: agent_drive_map_folder
version: 1
name: ${MAP_STEM}
YAML
        cp "${RUN_DIR}/map.pcd" "${MAP_DIR}/${MAP_STEM}_2d.pcd"
        MAP_FILE="maps/${MAP_STEM}/${MAP_STEM}_2d.pcd"
        if [ -f "$NODES_DST" ]; then
            cp "$NODES_DST" "${MAP_DIR}/nav/${MAP_STEM}_2d_nodes.json"
            rm -f -- "$NODES_DST"
            NODES_DST="${MAP_DIR}/nav/${MAP_STEM}_2d_nodes.json"
        fi
        if [ "$IMAGE_BAKED_WORLD" -eq 0 ] && [ -f "$EFFECTIVE_WORLD" ]; then
            BLOB_GEN_ARGS=(
                --world "$EFFECTIVE_WORLD"
                --out-3d-pcd "${MAP_DIR}/${MAP_STEM}.pcd"
            )
            if [ "$NO_SEED_MARKERS" -eq 0 ]; then
                BLOB_GEN_ARGS+=(--out-blobs-txt "${MAP_DIR}/blobs/markers.txt")
            fi
            python3 -B "${SIM_SCRIPTS}/generators/generate_world_map.py" "${BLOB_GEN_ARGS[@]}" >/dev/null
        fi
    else
        cp "${RUN_DIR}/map.pcd" "${RUN_DIR}/$MAP_FILE"
    fi
fi
MAP_SHA256="$(sha256sum "${RUN_DIR}/map.pcd" | awk '{print $1}')"

if [ -f "$NODES_DST" ]; then
    NODES_STAGED=1
    NODES_SRC="$(awk 'sub(/^NODES_STAGED: src=/, "") { sub(/ dst=.*$/, ""); if (!seen++) print }' <<<"$MAP_OUT")"
    echo "[run_gazebo_robot] Nav graph staged: maps/${MAP_STEM}_nodes.json (from ${NODES_SRC:-${EFFECTIVE_WORLD}})"
fi

CP_FILE="${RUN_DIR}/profile/collision_prevention.json"
CP_STATE="absent"
if [ -f "$CP_FILE" ]; then
    python3 -B - "$CP_FILE" "$CP_MODE" <<'PY'
import json, sys
path, mode = sys.argv[1], sys.argv[2]
with open(path, encoding="utf-8") as fh:
    data = json.load(fh)
data["enabled"] = (mode == "on")
with open(path, "w", encoding="utf-8") as fh:
    json.dump(data, fh, indent=2)
    fh.write("\n")
PY
    CP_STATE="$CP_MODE"
fi
# Mirror staged profile (including model.stl and toggled CP file) under config/<profile_name>/
# so GET /api/models/<name>/mesh returns 200 in hardware mode without touching adapters/agent_drive/config/.
mkdir -p "${RUN_DIR}/config/${profile_name}"
cp -R "${RUN_DIR}/profile/." "${RUN_DIR}/config/${profile_name}/"

SIM_CMD=(
    "${SIM_SCRIPTS}/run_gazebo_sim.sh"
    "--${MODE}"
    --gpu "$GPU_ARG"
    --robot "$SIM_MODEL"
    --world "$EFFECTIVE_WORLD"
    --parent-pid "$$"
    --timeout-s "$TIMEOUT_S"
)
[ "$IMAGE_EXPLICIT" -eq 1 ] && SIM_CMD+=(--image "$IMAGE")
[ -n "$CAMERA_POSE" ] && SIM_CMD+=(--camera-pose "$CAMERA_POSE")
[ -n "$SCREENSHOT_OUT" ] && SIM_CMD+=(--screenshot-out "$SCREENSHOT_OUT")
[ -n "$SEED_ARG" ] && SIM_CMD+=(--seed "$SEED_ARG")
[ "$LOCAL_ASSETS" -eq 1 ] && SIM_CMD+=(--local-assets)
[ "$ENABLE_ARM" -eq 1 ] && SIM_CMD+=(--enable-arm)
[ "$ENABLE_CAMERAS" -eq 1 ] && SIM_CMD+=(--enable-cameras)
if [ "$ENABLE_GPU_DEPTH" -eq 1 ]; then
    SIM_CMD+=(--enable-gpu-depth)
elif [ "$ENABLE_DEPTH" -eq 1 ]; then
    SIM_CMD+=(--enable-depth)
    [ "$DEPTH_MODE_EXPLICIT" -eq 1 ] && SIM_CMD+=(--depth-mode "$DEPTH_MODE")
elif [ "$DEPTH_MODE_EXPLICIT" -eq 1 ]; then
    SIM_CMD+=(--depth-mode "$DEPTH_MODE")
fi
[ "$ENABLE_SIM_CLOCK" -eq 1 ] && SIM_CMD+=(--enable-sim-clock)
if [ "$CAN_LIFT_DECK" -eq 1 ]; then
    SIM_CMD+=(--can-lift-deck)
    if [ "$NEED_WEB" -eq 1 ]; then
        SIM_CMD+=(--web-relay-port "$WEB_PORT")
    fi
fi
[ "$ENABLE_JOYSTICK" -eq 1 ] && SIM_CMD+=(--joystick --joystick-device "$JOYSTICK_DEVICE")
CAM_LAUNCH_ARGS=()
[ -n "$CAMERA_WIDTH" ] && CAM_LAUNCH_ARGS+=("camera_width:=${CAMERA_WIDTH}")
[ -n "$CAMERA_HEIGHT" ] && CAM_LAUNCH_ARGS+=("camera_height:=${CAMERA_HEIGHT}")
[ -n "$CAMERA_FPS" ] && CAM_LAUNCH_ARGS+=("camera_fps:=${CAMERA_FPS}")
if [ "${#CAM_LAUNCH_ARGS[@]}" -gt 0 ]; then
    _HAS_SEP=0
    for _ea in "${EXTRA_SIM_ARGS[@]}"; do
        [ "$_ea" = "--" ] && _HAS_SEP=1
    done
    if [ "${#EXTRA_SIM_ARGS[@]}" -gt 0 ]; then
        SIM_CMD+=("${EXTRA_SIM_ARGS[@]}")
    fi
    if [ "$_HAS_SEP" -eq 0 ]; then
        SIM_CMD+=(--)
    fi
    SIM_CMD+=("${CAM_LAUNCH_ARGS[@]}")
elif [ "${#EXTRA_SIM_ARGS[@]}" -gt 0 ]; then
    SIM_CMD+=("${EXTRA_SIM_ARGS[@]}")
fi

if [ "$DRY_RUN" -eq 1 ]; then
    "${SIM_CMD[@]}" --dry-run
    ROBOT_JOYSTICK_SUMMARY="joystick=off"
    if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
        ROBOT_JOYSTICK_SUMMARY="joystick=on joystick_device=${JOYSTICK_DEVICE}"
    fi
    _container_label="${AGENT_CONTAINER:-$WEB_LAUNCH_MODE}"
    if [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
        _container_label="ephemeral:${WEB_IMAGE}"
    fi
    echo "DRY_RUN_ROBOT: PASS robot=${ROBOT_STEM} world=${EFFECTIVE_WORLD} cart=${CART_PRESET} caster_z_offset=${CASTER_Z_OFFSET} cp=${CP_STATE} map_sha256=${MAP_SHA256} port=${WEB_PORT} container=${_container_label} web_mode=${WEB_LAUNCH_MODE} can_lift_deck=${CAN_LIFT_DECK} enable_depth=${ENABLE_DEPTH} depth_mode=${DEPTH_MODE} enable_sim_clock=${ENABLE_SIM_CLOCK} enable_worker_track=${ENABLE_WORKER_TRACK} enable_io_board=${ENABLE_IO_BOARD} log_dir=${LOG_DIR:-auto} binary=${WEB_BIN:-none} ${ROBOT_JOYSTICK_SUMMARY} enable_blob_tracker=${ENABLE_BLOB_TRACKER} fusion_mode=${FUSION_MODE} build_blob_map=${BUILD_BLOB_MAP}"
    if [ "$NEED_WEB" -eq 1 ]; then
        if [ "$CAN_LIFT_DECK" -eq 1 ]; then
            echo "DRY_RUN_WEB_URL: http://127.0.0.1:${WEB_PORT} (loopback relay into isolated simulator container)"
        else
            echo "DRY_RUN_WEB_URL: http://127.0.0.1:${WEB_PORT} (note: web_live binds 0.0.0.0:${WEB_PORT})"
        fi
    fi
    exit 0
fi

SIM_CMD+=(--container-log "${LOG_DIR}/gazebo_sim_container.log")
SIM_CMD+=(--ready-file "${RUN_DIR}/gazebo.ready" --run-meta-file "${RUN_DIR}/gazebo.meta")
GAZEBO_LOG="${LOG_DIR}/gazebo.log"
WEB_LOG="${LOG_DIR}/web_live.log"

echo "[run_gazebo_robot] Starting Gazebo (${ROBOT_STEM}, world=${MAP_STEM}, cart=${CART_PRESET}, caster_z=${CASTER_Z_OFFSET} m, mode=${MODE}, gpu=${GPU_ARG})..."
setsid "${SIM_CMD[@]}" >"$GAZEBO_LOG" 2>&1 &
SIM_PID=$!

WAIT_TICKS="$(python3 -c 'import sys; print(max(10, int(float(sys.argv[1]) * 10)))' "$TIMEOUT_S")"
for _ in $(seq 1 "$WAIT_TICKS"); do
    [ -f "${RUN_DIR}/gazebo.ready" ] && break
    if [ ! -d "/proc/${SIM_PID}" ]; then
        echo "[run_gazebo_robot] FATAL: run_gazebo_sim.sh exited before becoming ready (see ${GAZEBO_LOG}):" >&2
        cat "$GAZEBO_LOG" >&2 || true
        exit 1
    fi
    sleep 0.1
done
if [ ! -f "${RUN_DIR}/gazebo.ready" ]; then
    echo "[run_gazebo_robot] FATAL: Gazebo did not reach READY within ${TIMEOUT_S} s (see ${GAZEBO_LOG}):" >&2
    cat "$GAZEBO_LOG" >&2 || true
    exit 1
fi
echo "[run_gazebo_robot] Gazebo READY ($(cat "${RUN_DIR}/gazebo.ready"))."

start_speed_monitor
kill -0 "$SPEED_PID" 2>/dev/null || exit 0

if [ "$NEED_WEB" -eq 0 ]; then
    if [ -z "$SCREENSHOT_OUT" ] && [ -n "$READY_FILE" ]; then
        printf 'READY mode=sim-only robot=%s world=%s map_sha256=%s log_dir=%s\n' \
            "$ROBOT_STEM" "$MAP_STEM" "$MAP_SHA256" "$LOG_DIR" >"${READY_FILE}.tmp.$$"
        mv "${READY_FILE}.tmp.$$" "$READY_FILE"
    fi
    while [ -d "/proc/${SPEED_PID}" ] && [ -d "/proc/${SIM_PID}" ]; do
        sleep 0.2
    done
    exit 0
fi

# Forward host-set log sink switches (from LOG_SAVE_KEYS) and the arm interlock into web_live.
LOG_ENV_ARGS=(-e "AGENT_DRIVE_RUNTIME_ERRORS_DIR=${CONT_LOG_DIR}/runtime_errors" -e "${ARM_INTERLOCK_KEY}=1")
for _log_key in "${LOG_SAVE_KEYS[@]}"; do
    if [ -n "${!_log_key:-}" ]; then
        LOG_ENV_ARGS+=(-e "${_log_key}=${!_log_key}")
    fi
done

echo "[run_gazebo_robot] Starting agent_drive_web_live (hardware mode, mode=${WEB_LAUNCH_MODE}, cp=${CP_STATE}, port=${WEB_PORT}, binary=${WEB_BIN})..."
if [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
    parse_gazebo_meta "${RUN_DIR}/gazebo.meta"
    WEB_NET_ARG=(--network host)
    if [ "$CAN_LIFT_DECK" -eq 1 ]; then
        if ! [[ "$META_CONTAINER_ID" =~ ^[0-9a-f]{12,64}$ ]]; then
            echo "[run_gazebo_robot] FATAL: missing simulator container_id in ${RUN_DIR}/gazebo.meta for --can-lift-deck" >&2
            exit 1
        fi
        WEB_NET_ARG=(--network "container:${META_CONTAINER_ID}")
    fi
    WEB_CID_FILE="${RUN_DIR}/web.cid"
    WEB_REAL_BIN="$(realpath -e -- "$WEB_BIN")"
    WEB_EXTRA_MOUNTS=()
    if [[ "$WEB_REAL_BIN" == "${AGENT_DRIVE_ROOT}/"* ]]; then
        CONT_WEB_BIN="/opt/agent_drive/${WEB_REAL_BIN#"$AGENT_DRIVE_ROOT/"}"
    else
        WEB_EXTRA_MOUNTS+=(--mount "type=bind,src=${WEB_REAL_BIN},dst=/run/agent_drive_web_live,readonly")
        CONT_WEB_BIN="/run/agent_drive_web_live"
    fi
    WEB_FRONTEND_ARGS=()
    if [ -d "${AGENT_DRIVE_ROOT}/web/frontend" ]; then
        WEB_FRONTEND_ARGS=(--frontend-dir=/opt/agent_drive/web/frontend)
    fi
    WEB_JOYSTICK_ARGS=()
    if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
        append_joystick_docker_args WEB_JOYSTICK_ARGS "$JOYSTICK_DEVICE"
    fi
    WEB_WATCHDOG_PID="$(start_ephemeral_web_watchdog "$$" "$WEB_CID_FILE")"
    docker run --rm --pull=never --cidfile "$WEB_CID_FILE" \
        "${WEB_NET_ARG[@]}" \
        --cap-drop ALL --security-opt no-new-privileges:true --user "$(id -u):$(id -g)" \
        "${WEB_JOYSTICK_ARGS[@]}" \
        --mount "type=bind,src=${AGENT_DRIVE_ROOT},dst=/opt/agent_drive,readonly" \
        --mount "type=bind,src=${RUN_DIR},dst=${CONT_RUN_DIR}" \
        --mount "type=bind,src=${LOG_DIR},dst=${CONT_LOG_DIR}" \
        "${WEB_EXTRA_MOUNTS[@]}" \
        "${LOG_ENV_ARGS[@]}" \
        --workdir "$CONT_RUN_DIR" \
        -e "HOME=${CONT_RUN_DIR}/home" \
        -e "AGENT_DRIVE_TOOLS_DIR=${CONT_RUN_DIR}/tools" \
        --entrypoint /bin/bash "$WEB_IMAGE" -ec '
            mkdir -p "$HOME"
            bin="$1"; main_yaml="$2"; port="$3"; shift 3
            exec "$bin" "$main_yaml" "--port=$port" "$@"
        ' _ "$CONT_WEB_BIN" "${CONT_RUN_DIR}/profile/main.yaml" "$WEB_PORT" "${WEB_FRONTEND_ARGS[@]}" >"$WEB_LOG" 2>&1 &
    WEB_PID=$!
elif [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_CONTAINER" ]; then
    if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
        if ! docker exec "$AGENT_CONTAINER" test -d /dev/input 2>/dev/null; then
            echo "[run_gazebo_robot] WARN: --joystick requested, but container '${AGENT_CONTAINER}' has no /dev/input mount; recreate it with '-v /dev/input:/dev/input --device-cgroup-rule=\"c 13:* rw\" --group-add <host_input_gid>' (not --privileged) for product-side joystick hotplug" >&2
        fi
    fi
    docker exec -i -u "$(id -u):$(id -g)" "${LOG_ENV_ARGS[@]}" "$AGENT_CONTAINER" bash -c '
        set -euo pipefail
        run_dir="$1"; web_bin="$2"; web_port="$3"
        mkdir -p "${run_dir}/home"
        export HOME="${run_dir}/home"
        cd "$run_dir"
        export AGENT_DRIVE_TOOLS_DIR="${run_dir}/tools"
        echo "$$" > "${run_dir}/agent_drive.pid"
        exec "$web_bin" "${run_dir}/profile/main.yaml" --port="$web_port"
    ' _ "$CONT_RUN_DIR" "$WEB_BIN" "$WEB_PORT" >"$WEB_LOG" 2>&1 &
    WEB_PID=$!
else
    (
        cd "$RUN_DIR"
        export AGENT_DRIVE_RUNTIME_ERRORS_DIR="${LOG_DIR}/runtime_errors"
        export "${ARM_INTERLOCK_KEY}=1"
        for _log_key in "${LOG_SAVE_KEYS[@]}"; do
            if [ -n "${!_log_key:-}" ]; then
                export "${_log_key}=${!_log_key}"
            fi
        done
        export AGENT_DRIVE_TOOLS_DIR="${RUN_DIR}/tools"
        exec "$WEB_BIN" "${RUN_DIR}/profile/main.yaml" --port="$WEB_PORT"
    ) >"$WEB_LOG" 2>&1 &
    WEB_PID=$!
fi

wait_for_web_and_robot "$WEB_PORT" "$TIMEOUT_S" "$WEB_PID" "$SIM_PID" "$WEB_LOG" "$GAZEBO_LOG" || exit 1
preselect_deterministic_map "$WEB_PORT" "$MAP_FILE" || exit 1
if [ "$NODES_STAGED" -eq 1 ]; then
    # Bind the staged map while SLAM is stopped so web_live loads maps/<stem>_nodes.json immediately.
    python3 -B - "$WEB_PORT" "$MAP_STEM" <<'PY' || exit 1
import json, sys, urllib.request
port, map_stem = sys.argv[1], sys.argv[2]
try:
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/status", timeout=5) as resp:
        status = json.loads(resp.read().decode("utf-8", errors="replace"))
    if str(status.get("state", "")).lower() != "stopped":
        sys.exit(0)
    req = urllib.request.Request(
        f"http://127.0.0.1:{port}/api/maps/preview",
        data=json.dumps({"name": map_stem}).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=10) as resp:
        body = resp.read().decode("utf-8", errors="replace")
        if resp.status != 200:
            print(f"[run_gazebo_robot] FATAL: map preview HTTP {resp.status}: {body}", file=sys.stderr)
            sys.exit(1)
        data = json.loads(body)
        if data.get("ok") is not True:
            print(f"[run_gazebo_robot] FATAL: map preview refused for {map_stem}: {body}", file=sys.stderr)
            sys.exit(1)
except Exception as exc:
    print(f"[run_gazebo_robot] FATAL: map preview failed for {map_stem}: {exc}", file=sys.stderr)
    sys.exit(1)
PY
fi
LOG_LIMIT_NOTE=""
[ -n "$AUTO_LOG_PARENT" ] && LOG_LIMIT_NOTE="; retention covers the current run and 9 inactive marked folders"

HOST_NAME="$(hostname 2>/dev/null || echo host)"
WEB_RUNTIME_DESC="$WEB_LAUNCH_MODE"
if [ "$WEB_LAUNCH_MODE" = "container" ]; then
    WEB_RUNTIME_DESC="container (${AGENT_CONTAINER})"
elif [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
    WEB_RUNTIME_DESC="ephemeral (${WEB_IMAGE})"
elif [ "$WEB_LAUNCH_MODE" = "host" ]; then
    WEB_RUNTIME_DESC="host (bare host process)"
fi
if [ "$CAN_LIFT_DECK" -eq 1 ]; then
    WEB_UI_LINE="http://127.0.0.1:${WEB_PORT} (loopback relay into --network container:${META_CONTAINER_ID})"
else
    WEB_UI_LINE="http://127.0.0.1:${WEB_PORT} (WARNING: web_live listens on 0.0.0.0:${WEB_PORT} on all host interfaces)"
fi
cat <<EOF
========================================================================
GAZEBO_ROBOT_RUNNING
  Robot:               ${ROBOT_STEM} (hardware mode: simulation_enabled=false; wheel link connected)
  World / Cart:        ${MAP_STEM} (cart=${CART_PRESET}, caster_z_offset=${CASTER_Z_OFFSET} m)
  Collision Prev:      ${CP_STATE}
  Web Runtime:         ${WEB_RUNTIME_DESC}
  Simulator Speed:     ${LOG_DIR}/sim_speed.log
  Deterministic Map:   ${MAP_FILE} (sha256=${MAP_SHA256})
  Web UI:              ${WEB_UI_LINE}
  SSH forward hint:    ssh -X -L ${WEB_PORT}:127.0.0.1:${WEB_PORT} ${USER:-rovi}@${HOST_NAME}
  Surviving Logs:      ${LOG_DIR}/ (gazebo.log, web_live.log, agent_drive_logs/${LOG_LIMIT_NOTE})
  Stop cleanly:        Press Ctrl+C
========================================================================
EOF

if [ -n "$READY_FILE" ]; then
    printf 'READY port=%s robot=%s world=%s cart=%s cp=%s map_sha256=%s log_dir=%s run_dir=%s cont_run_dir=%s\n' \
        "$WEB_PORT" "$ROBOT_STEM" "$MAP_STEM" "$CART_PRESET" "$CP_STATE" "$MAP_SHA256" "$LOG_DIR" "$RUN_DIR" "$CONT_RUN_DIR" \
        >"${READY_FILE}.tmp.$$"
    mv "${READY_FILE}.tmp.$$" "$READY_FILE"
fi

while [ -d "/proc/${SIM_PID}" ] && [ -d "/proc/${WEB_PID}" ] && [ -d "/proc/${SPEED_PID}" ]; do
    sleep 0.2
done

if [ ! -d "/proc/${SIM_PID}" ]; then
    echo "[run_gazebo_robot] Gazebo simulator stopped; shutting down agent_drive_web_live." >&2
fi
if [ ! -d "/proc/${WEB_PID}" ]; then
    echo "[run_gazebo_robot] agent_drive_web_live stopped; shutting down Gazebo simulator." >&2
    wait "$WEB_PID" || exit $?
fi
