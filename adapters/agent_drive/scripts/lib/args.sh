# Argument defaults, usage, CLI parsing, and validation for run_gazebo_robot.sh.
# Sourced under set -euo pipefail; not directly executable.

init_robot_defaults() {
    ROBOT_STEM="ulamr_a600_vesc"
    WORLD_ARG=""
    WORLD_EXPLICIT=0
    MAP_FOLDER=""
    MAP_PCD_ARG=""
    CART_PRESET="reference"
    CART_SET=0
    CASTER_Z_OFFSET="0.0"
    CASTER_Z_SET=0
    CP_MODE="on"
    MODE="gui"
    GPU_ARG="auto"
    GPU_RUNTIME_ARG="${GAZEBO_SIM_DOCKER_GPU_MODE:-auto}"
    LIDAR_BACKEND_ARG=""
    REALISM_ARG="${GAZEBO_SIM_REALISM:-}"
    WEB_PORT="9090"
    WEB_PORT_EXPLICIT=0
    WEB_BIN_ARG=""
    AGENT_DRIVE_ROOT_ARG=""
    AGENT_CONTAINER_ARG="auto"
    WEB_IMAGE_ARG="rovifylab/agent_drive_dev:latest"
    WEB_IMAGE_EXPLICIT=0
    WEB_NETWORK_ARG=""
    WEB_NETWORK="host"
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
    MANUAL_MODE=0
    SAVE_CONFIG_BACK=0
    SAVE_CONFIG_DIR=""
    LOCAL_ASSETS=0
    CAN_LIFT_DECK=0
    ALLOW_LIFT_MOTION=0
    ENABLE_ARM=0
    ENABLE_GRIPPER=0
    ENABLE_CAMERAS=0
    DISABLE_CAMERA_0=0
    CAMERA_4_LENS=""
    CAMERA_4_TILT_DEG=""
    CASTER_SWIVEL_PROFILE=""
    ENABLE_DEPTH=0
    ENABLE_GPU_DEPTH=0
    DEPTH_MODE="auto"
    DEPTH_MODE_EXPLICIT=0
    ENABLE_SIM_CLOCK=0
    CLOCK_MODE_ARG="${GAZEBO_SIM_CLOCK_MODE:-}"
    SIM_SPEED_ARG="${GAZEBO_SIM_SPEED:-}"
    MAX_PROVEN_SPEED_ARG="${GAZEBO_SIM_MAX_PROVEN_SPEED:-}"
    WAIT_FOR_UNPAUSE=0
    ENABLE_IMU=0
    DISABLE_IMU=0
    ENABLE_WORKER_TRACK=0
    WORKER_TRACK_MODEL=""
    WORKER_TRACK_CAMERA=""
    ALLOW_MISSING_WORKER_TRACK_MODEL=0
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
    SIM_SLOT="${GAZEBO_SIM_SLOT:-${BUILDPOOL_SIM_SLOT:-0}}"
    WEB_CPUSET_CPUS="${GZ_WEB_CPUSET:-}"
    WEB_DOCKER_LABELS=()
    DRY_RUN=0
    EXTRA_SIM_ARGS=()
    LOG_SAVE_KEYS=(LOG_SAVE SLAM_LOG_SAVE MOTOR_LOG_SAVE NAV_LOG_SAVE FMS_LOG_SAVE CALIB_LOG_SAVE DATASET_LOG_SAVE)
    ARM_INTERLOCK_KEY=ROBOT_MANIPULATOR_OBSERVE_ONLY
}

usage() {
    cat <<'EOF'
Usage: run_gazebo_robot.sh [options] [-- <extra run_gazebo_sim.sh args>]
Launches Gazebo Jetty + hardware-mode agent_drive_web_live (or --manual 2-terminal workflow)
with a per-run deterministic 2D map, staged profile, and device-free tool seeds.

  --robot <stem>              Profile name, robot descriptor, or simulator model stem (default: ulamr_a600_vesc)
  --agent-drive <path>        Alias for --agent-drive-root <path>
  --agent-drive-root <path>   Path to agent_drive checkout (overrides AGENT_DRIVE_ROOT and auto-detection)
  --manual                    Manual 2-terminal mode: start simulator + stage isolated config & env.sh,
                              wait for all streams live, print copy-pasteable Terminal 2/3 commands
  --save-config-back          In --manual mode, copy modified staged UI config files back on clean exit
  --save-config-dir <path>    Destination directory for --save-config-back (default: source profile dir)
  --map-folder <path>         Stage paired rolltainer map and SURGE tiles for this exact SDF
  --map <path.pcd>            Stage an existing SLAM-built .pcd map directly (no synthetic map or nodes)
  --world <sdf>               World SDF basename, category/name, or host path
  --cart reference|narrow_long|t_rax_83
                              Rolltainer preset for rolltainer_pick.sdf only (default: reference)
  --caster-z-offset <m>       Raise rolltainer + casters by Z metres on rolltainer_pick.sdf only
  --cp on|off                 Collision prevention toggle in staged profile copy (default: on)
  --gui                       Attach Gazebo GUI to DISPLAY (:N or ssh -X localhost:N.M; default)
  --headless                  Run Gazebo server headless (no GUI, no Xvfb)
  --gui-virtual               Run Gazebo GUI inside in-container Xvfb (proof/screenshot mode)
  --gpu cpu|nvidia|auto       GPU selection passed to run_gazebo_sim.sh (default: auto)
  --gpu-runtime <mode>        Docker GPU runtime mode: auto, gpus (--gpus all), or runtime (--runtime=nvidia)
  --lidar-backend <mode>      2D LiDAR backend: auto, swept, or gpu_lidar
  --realism <preset>          Physics/sensor realism preset: ideal/nominal, realistic/standard, harsh/field/high
  --seed <uint32|random>      Master RNG seed passed to run_gazebo_sim.sh
  --local-assets              Mount local models, worlds, and launch scripts read-only into simulator
  --port <N|auto>             HTTP port for agent_drive_web_live (default: 9090; 'auto' picks first free)
  --binary <path>             Path to BUILD_ROS_GAZEBO_SIM=ON agent_drive_web_live binary
  --agent-container <c|ephemeral|none|auto>
                              Execution target for agent_drive_web_live (default: auto)
  --web-image <tag|none>      Docker image for ephemeral agent_drive_web_live execution
  --log-dir <path>            Persistent log folder (canonicalized to absolute path)
  --image <tag>               Simulator image tag (default: $GAZEBO_SIM_IMAGE or gazebo_sim:local)
  --timeout-s <float>         Startup timeout in seconds for Gazebo and web_live (default: 45)
  --ready-file <path>         Write READY atomically once simulator (and web_live) are live
  --screenshot-out <path>     Capture Gazebo GUI screenshot PNG via run_gazebo_sim.sh and exit
  --camera-pose "<6>"         Optional GUI camera pose "x y z roll pitch yaw" for screenshot
  --sim-only                  Stage world + map and run Gazebo only (skip agent_drive_web_live)
  --can-lift-deck             Enable ORGO-30 physics lift on private can2
  --allow-lift-motion         Set allow_motion: true in staged can2 orgo_lift/config.yaml
  --enable-depth              Enable D455 depth relays (26575,26576) and stage camera_source: gazebo [-5,-6]
  --enable-gpu-depth          Enable full 848x480 OGRE2 GPU stereo depth (implies --enable-depth --depth-mode gpu)
  --depth-mode <cpu|gpu|auto> Depth camera backend forwarded to run_gazebo_sim.sh
  --enable-sim-clock          Enable simulated clock relay (26549) in single-robot mode
  --clock-mode <mode>         Clock pacing mode forwarded to run_gazebo_sim.sh: wall|fast_forward|lockstep
  --sim-speed <float>         Target real-time factor for --clock-mode fast_forward (0 = max CPU speed)
  --max-proven-speed <float>  Optional proven max speed ceiling forwarded to SIM_RUN_HEALTH (0 = unset)
  --wait-for-unpause          Keep Gazebo paused at t=0 until client sends GZST_OP_UNPAUSE
  --enable-arm, --moons-arm   Enable optional physics arm (26582,26583) and tool_capabilities.arm=true
  --enable-gripper            Enable optional physics gripper (26584,26585) and tool_capabilities.gripper=true
  --enable-cameras            Enable RGB/fisheye cameras (26586,26587,26590; requires GPU)
  --disable-camera-0          Disable unused camera_0 (IR ceiling camera) while keeping camera_4 active
  --camera-4-lens <profile>   Opt-in Smart-Cart camera_4 lens/tilt profile (default|measured_1230|measured_1231)
  --camera-4-tilt-deg <deg>   Optional Smart-Cart camera_4 upward tilt override in degrees (e.g. 36.0)
  --camera-width <W>          Override simulator RGB/fisheye camera width
  --camera-height <H>         Override simulator RGB/fisheye camera height
  --camera-fps <N>            Override simulator RGB/fisheye camera frame rate
  --enable-blob-tracker       Enable ceiling blob tracker (implies --enable-cameras and --build-blob-map)
  --fusion-mode <mode>        SLAM vision/LiDAR fusion mode: lidar|vision_lidar|vision_only
  --build-blob-map            Stage canonical map folder maps/<world>/
  --no-seed-markers           Omit blobs/markers.txt when staging maps/<world>/
  --enable-worker-track       Enable Gazebo cameras + stage vision.worker_track and motor.yaml follow
  --worker-track-model <path> Detector model path for vision.worker_track.model
  --worker-track-camera <id>  Camera device_id for vision.worker_track.camera
  --allow-missing-worker-track-model
                              Allow offline YAML-only staging when the worker_track ONNX file is absent
  --camera-calib-dir <dir>    Host directory with camera calibration JSON files to copy into staged profile
  --enable-io-board           Set tool_capabilities.io_board: true in staged main.yaml
  --enable-imu                Ensure Gazebo WT901 IMU and fuse odometry in staged main.yaml
  --disable-imu               Disable IMU (imu.vendor: none, odom_mode: wheel) in staged main.yaml
  --joystick                  Opt-in least-privilege host /dev/input/js* passthrough
  --joystick-device <path>    Host input device under /dev/input/* (implies --joystick)
  --slot <0..9>               Parallel simulation slot (default: $GAZEBO_SIM_SLOT / $BUILDPOOL_SIM_SLOT / 0; shifts GZS1 ports by slot*100)
  --cpuset-cpus <spec>        Optional Docker --cpuset-cpus pin for ephemeral web_live (default: $GZ_WEB_CPUSET)
  --dry-run                   Validate config/world/ports, stage+verify map, print commands, and exit 0
EOF
}

require_val() {
    if [ "$#" -lt 2 ] || [ -z "${2}" ]; then
        echo "[run_gazebo_robot] REFUSED: option '${1}' requires a non-empty argument" >&2
        exit 2
    fi
}

parse_robot_args() {
    while [ $# -gt 0 ]; do
        case "$1" in
            --robot) require_val "$@"; ROBOT_STEM="$2"; shift 2 ;;
            --agent-drive|--agent-drive-root) require_val "$@"; AGENT_DRIVE_ROOT_ARG="$2"; shift 2 ;;
            --manual) MANUAL_MODE=1; shift ;;
            --save-config-back) SAVE_CONFIG_BACK=1; shift ;;
            --save-config-dir) require_val "$@"; SAVE_CONFIG_BACK=1; SAVE_CONFIG_DIR="$2"; shift 2 ;;
            --map-folder) require_val "$@"; MAP_FOLDER="$2"; shift 2 ;;
            --map) require_val "$@"; MAP_PCD_ARG="$2"; shift 2 ;;
            --world) require_val "$@"; WORLD_ARG="$2"; WORLD_EXPLICIT=1; shift 2 ;;
            --cart) require_val "$@"; CART_PRESET="$2"; CART_SET=1; shift 2 ;;
            --caster-z-offset) require_val "$@"; CASTER_Z_OFFSET="$2"; CASTER_Z_SET=1; shift 2 ;;
            --cp) require_val "$@"; CP_MODE="$2"; shift 2 ;;
            --gui) MODE="gui"; shift ;;
            --headless) MODE="headless"; shift ;;
            --gui-virtual) MODE="gui-virtual"; shift ;;
            --gpu) require_val "$@"; GPU_ARG="$2"; shift 2 ;;
            --gpu-runtime) require_val "$@"; GPU_RUNTIME_ARG="${2,,}"; shift 2 ;;
            --lidar-backend) require_val "$@"; LIDAR_BACKEND_ARG="${2,,}"; shift 2 ;;
            --realism) require_val "$@"; REALISM_ARG="${2,,}"; shift 2 ;;
            --seed) require_val "$@"; SEED_ARG="$2"; shift 2 ;;
            --local-assets) LOCAL_ASSETS=1; shift ;;
            --port) require_val "$@"; WEB_PORT="$2"; WEB_PORT_EXPLICIT=1; shift 2 ;;
            --binary) require_val "$@"; WEB_BIN_ARG="$2"; shift 2 ;;
            --agent-container) require_val "$@"; AGENT_CONTAINER_ARG="$2"; shift 2 ;;
            --web-image) require_val "$@"; WEB_IMAGE_ARG="$2"; WEB_IMAGE_EXPLICIT=1; shift 2 ;;
            --web-network) require_val "$@"; WEB_NETWORK_ARG="${2,,}"; shift 2 ;;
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
            --enable-gripper) ENABLE_GRIPPER=1; shift ;;
            --enable-cameras) ENABLE_CAMERAS=1; shift ;;
            --disable-camera-0) DISABLE_CAMERA_0=1; shift ;;
            --camera-4-lens) require_val "$@"; CAMERA_4_LENS="${2,,}"; shift 2 ;;
            --camera-4-tilt-deg) require_val "$@"; CAMERA_4_TILT_DEG="$2"; shift 2 ;;
            --caster-swivel-profile) require_val "$@"; CASTER_SWIVEL_PROFILE="${2,,}"; shift 2 ;;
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
            --clock-mode) require_val "$@"; CLOCK_MODE_ARG="${2,,}"; shift 2 ;;
            --sim-speed) require_val "$@"; SIM_SPEED_ARG="$2"; shift 2 ;;
            --max-proven-speed) require_val "$@"; MAX_PROVEN_SPEED_ARG="$2"; shift 2 ;;
            --wait-for-unpause) WAIT_FOR_UNPAUSE=1; shift ;;
            --enable-worker-track) ENABLE_WORKER_TRACK=1; ENABLE_CAMERAS=1; shift ;;
            --worker-track-model) require_val "$@"; WORKER_TRACK_MODEL="$2"; shift 2 ;;
            --worker-track-camera) require_val "$@"; WORKER_TRACK_CAMERA="$2"; shift 2 ;;
            --allow-missing-worker-track-model) ALLOW_MISSING_WORKER_TRACK_MODEL=1; shift ;;
            --camera-calib-dir) require_val "$@"; CAMERA_CALIB_DIR="$2"; shift 2 ;;
            --enable-io-board) ENABLE_IO_BOARD=1; shift ;;
            --enable-imu) ENABLE_IMU=1; shift ;;
            --disable-imu) DISABLE_IMU=1; shift ;;
            --joystick) ENABLE_JOYSTICK=1; shift ;;
            --joystick-device) require_val "$@"; ENABLE_JOYSTICK=1; JOYSTICK_DEVICE="$2"; shift 2 ;;
            --slot) require_val "$@"; SIM_SLOT="$2"; shift 2 ;;
            --cpuset-cpus) require_val "$@"; WEB_CPUSET_CPUS="$2"; shift 2 ;;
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
}

validate_robot_args() {
    if [ "$ENABLE_IMU" -eq 1 ] && [ "$DISABLE_IMU" -eq 1 ]; then
        echo "[run_gazebo_robot] REFUSED: --enable-imu and --disable-imu are mutually exclusive" >&2; exit 2
    fi
    case "$FUSION_MODE" in
        lidar|vision_lidar|vision_only) ;;
        *) echo "[run_gazebo_robot] REFUSED: unsupported --fusion-mode '${FUSION_MODE}' (expected lidar|vision_lidar|vision_only)" >&2; exit 2 ;;
    esac
    if [ "$FUSION_MODE" != "lidar" ]; then
        ENABLE_BLOB_TRACKER=1; ENABLE_CAMERAS=1; BUILD_BLOB_MAP=1
    fi
    if [ -n "$LIDAR_BACKEND_ARG" ]; then
        case "$LIDAR_BACKEND_ARG" in
            auto|swept|gpu_lidar) ;;
            *) echo "[run_gazebo_robot] REFUSED: unsupported --lidar-backend '${LIDAR_BACKEND_ARG}' (expected auto|swept|gpu_lidar)" >&2; exit 2 ;;
        esac
    fi
    if [ -n "$REALISM_ARG" ]; then
        case "$REALISM_ARG" in
            ideal|nominal|realistic|standard|harsh|field|high|lifter_rig_1224|lifter_tim571_edge_1225|tb3_lds01_loss_1225|tb3_lds01_0102|cart_wall_texture_1228|trolley_cart_corridor_1228|lifter_rig_1229|lifter_rig_1230|lifter_rig_1231|lifter_rig_0102|smart_cart_1230|smart_cart_1231|smart_cart_0102|smart_cart_nov_15hz) ;;
            *) echo "[run_gazebo_robot] REFUSED: unsupported --realism '${REALISM_ARG}' (expected ideal|realistic|harsh|high|nominal|standard|field|lifter_rig_1224|lifter_tim571_edge_1225|tb3_lds01_loss_1225|tb3_lds01_0102|cart_wall_texture_1228|trolley_cart_corridor_1228|lifter_rig_1229|lifter_rig_1230|lifter_rig_1231|lifter_rig_0102|smart_cart_1230|smart_cart_1231|smart_cart_0102|smart_cart_nov_15hz)" >&2; exit 2 ;;
        esac
    fi
    if [ -n "$CLOCK_MODE_ARG" ]; then
        case "$CLOCK_MODE_ARG" in
            wall|fast_forward|lockstep) ;;
            *) echo "[run_gazebo_robot] REFUSED: unsupported --clock-mode '${CLOCK_MODE_ARG}' (expected wall|fast_forward|lockstep)" >&2; exit 2 ;;
        esac
        if [ "$CLOCK_MODE_ARG" != "wall" ]; then
            ENABLE_SIM_CLOCK=1
        fi
    fi
    if [ "$WAIT_FOR_UNPAUSE" -eq 1 ]; then
        ENABLE_SIM_CLOCK=1
    fi
    if [ -n "$SIM_SPEED_ARG" ] && ! [[ "$SIM_SPEED_ARG" =~ ^([0-9]+(\.[0-9]+)?|\.[0-9]+)$ ]]; then
        echo "[run_gazebo_robot] REFUSED: --sim-speed must be a finite non-negative number (got '${SIM_SPEED_ARG}')" >&2; exit 2
    fi
    if [ -n "$MAX_PROVEN_SPEED_ARG" ] && ! [[ "$MAX_PROVEN_SPEED_ARG" =~ ^([0-9]+(\.[0-9]+)?|\.[0-9]+)$ ]]; then
        echo "[run_gazebo_robot] REFUSED: --max-proven-speed must be a finite non-negative number (got '${MAX_PROVEN_SPEED_ARG}')" >&2; exit 2
    fi
    local _cam_kv _cam_k _cam_v
    for _cam_kv in "camera-width:${CAMERA_WIDTH}" "camera-height:${CAMERA_HEIGHT}" "camera-fps:${CAMERA_FPS}"; do
        _cam_k="${_cam_kv%%:*}"
        _cam_v="${_cam_kv#*:}"
        if [ -n "$_cam_v" ] && ! [[ "$_cam_v" =~ ^[1-9][0-9]*$ ]]; then
            echo "[run_gazebo_robot] REFUSED: --${_cam_k} must be a positive integer (got '${_cam_v}')" >&2; exit 2
        fi
    done
    case "$DEPTH_MODE" in
        auto|cpu|gpu) ;;
        *) echo "[run_gazebo_robot] REFUSED: unsupported --depth-mode '${DEPTH_MODE}' (expected cpu|gpu|auto)" >&2; exit 2 ;;
    esac
    if [ "$ENABLE_GPU_DEPTH" -eq 1 ]; then
        if [ "$DEPTH_MODE_EXPLICIT" -eq 1 ] && [ "$DEPTH_MODE" = "cpu" ]; then
            echo "[run_gazebo_robot] REFUSED: --enable-gpu-depth conflicts with --depth-mode cpu" >&2; exit 2
        fi
        DEPTH_MODE="gpu"
    fi
    if [ -n "$WORKER_TRACK_MODEL" ] && [ "$ENABLE_WORKER_TRACK" -eq 0 ]; then
        echo "[run_gazebo_robot] REFUSED: --worker-track-model requires --enable-worker-track" >&2; exit 2
    fi
    if [ -n "$WORKER_TRACK_CAMERA" ]; then
        if [ "$ENABLE_WORKER_TRACK" -eq 0 ]; then
            echo "[run_gazebo_robot] REFUSED: --worker-track-camera requires --enable-worker-track" >&2; exit 2
        fi
        if ! [[ "$WORKER_TRACK_CAMERA" =~ ^[0-9]+$ ]]; then
            echo "[run_gazebo_robot] REFUSED: --worker-track-camera must be a non-negative integer (got '${WORKER_TRACK_CAMERA}')" >&2; exit 2
        fi
    fi
    if [ -n "$CAMERA_CALIB_DIR" ]; then
        if [ ! -d "$CAMERA_CALIB_DIR" ]; then
            echo "[run_gazebo_robot] REFUSED: --camera-calib-dir '${CAMERA_CALIB_DIR}' does not exist or is not a directory" >&2; exit 2
        fi
        CAMERA_CALIB_DIR="$(cd "$CAMERA_CALIB_DIR" && pwd)"
    fi
    if ! [[ "$ROBOT_STEM" =~ ^[A-Za-z0-9_.-]+$ ]]; then
        echo "[run_gazebo_robot] REFUSED: invalid --robot '${ROBOT_STEM}'" >&2; exit 2
    fi
    if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
        validate_joystick_device_path "$JOYSTICK_DEVICE" "run_gazebo_robot" || exit $?
    fi
    if ! [[ "$SIM_SLOT" =~ ^[0-9]$ ]]; then
        echo "[run_gazebo_robot] REFUSED: invalid --slot '${SIM_SLOT}' (expected integer 0..9)" >&2; exit 2
    fi
    if [ -n "${BUILDPOOL_SIM_SLOT:-}" ] && [ "$SIM_SLOT" != "$BUILDPOOL_SIM_SLOT" ]; then
        echo "[run_gazebo_robot] REFUSED: --slot '${SIM_SLOT}' conflicts with leased BUILDPOOL_SIM_SLOT='${BUILDPOOL_SIM_SLOT}'" >&2; exit 2
    fi
    if [ -n "$WEB_CPUSET_CPUS" ] && ! [[ "$WEB_CPUSET_CPUS" =~ ^[0-9]+(-[0-9]+)?(,[0-9]+(-[0-9]+)?)*$ ]]; then
        echo "[run_gazebo_robot] REFUSED: invalid --cpuset-cpus '${WEB_CPUSET_CPUS}' (expected e.g. 0-7 or 0,2,4-7)" >&2; exit 2
    fi
    WEB_DOCKER_LABELS=()
    if [ -n "${GZ_WEB_DOCKER_LABELS:-}" ]; then
        if [[ "${GZ_WEB_DOCKER_LABELS}" == *$'\n'* ]] || [[ "${GZ_WEB_DOCKER_LABELS}" == *$'\r'* ]]; then
            echo "[run_gazebo_robot] REFUSED: GZ_WEB_DOCKER_LABELS must not contain newlines" >&2; exit 2
        fi
        local _raw_labels="${GZ_WEB_DOCKER_LABELS//,/ }"
        local -a _label_tokens=()
        IFS=$' \t' read -r -a _label_tokens <<< "$_raw_labels"
        local _lbl _lkey
        for _lbl in "${_label_tokens[@]}"; do
            [ -n "$_lbl" ] || continue
            if [[ "$_lbl" != *=* ]]; then
                echo "[run_gazebo_robot] REFUSED: invalid GZ_WEB_DOCKER_LABELS entry '${_lbl}' (expected key=value)" >&2; exit 2
            fi
            _lkey="${_lbl%%=*}"
            if ! [[ "$_lkey" =~ ^[A-Za-z0-9_./-]+$ ]]; then
                echo "[run_gazebo_robot] REFUSED: invalid GZ_WEB_DOCKER_LABELS key '${_lkey}' (expected [A-Za-z0-9_./-]+)" >&2; exit 2
            fi
            WEB_DOCKER_LABELS+=("$_lbl")
        done
    fi

    local selection
    selection="$(gazebo_profile_model "${GAZEBO_DIR}/config" "$ROBOT_STEM")" || exit 2
    read -r profile_name ROBOT_STEM <<< "$selection"
    PROFILE_SRC_DIR="${GAZEBO_DIR}/config/${profile_name}"
    ROBOT_YAML="${GAZEBO_DIR}/robots/${ROBOT_STEM}.robot.yaml"
    if [ ! -f "$ROBOT_YAML" ]; then
        echo "[run_gazebo_robot] REFUSED: profile '${profile_name}' names robot '${ROBOT_STEM}' with missing description '${ROBOT_YAML}'" >&2; exit 2
    fi
    SIM_MODEL="$(gazebo_sim_model_for_profile "$ROBOT_YAML")" || exit 2
    local available_models
    available_models="$("${SIM_SCRIPTS}/run_gazebo_sim.sh" --list-models)" || exit 2
    if ! grep -Fx "$SIM_MODEL" >/dev/null <<<"$available_models"; then
        echo "[run_gazebo_robot] REFUSED: simulator module does not provide model '${SIM_MODEL}' (from '${ROBOT_YAML}')" >&2; exit 2
    fi

    if [ -n "$MAP_PCD_ARG" ]; then
        if [ -n "$MAP_FOLDER" ]; then
            echo "[run_gazebo_robot] REFUSED: --map and --map-folder are mutually exclusive" >&2; exit 2
        fi
        if [ ! -f "$MAP_PCD_ARG" ] || [ ! -s "$MAP_PCD_ARG" ]; then
            echo "[run_gazebo_robot] REFUSED: --map '${MAP_PCD_ARG}' does not exist or is empty" >&2; exit 2
        fi
        if [[ "$MAP_PCD_ARG" != *.pcd ]]; then
            echo "[run_gazebo_robot] REFUSED: --map '${MAP_PCD_ARG}' must be a .pcd file" >&2; exit 2
        fi
        MAP_PCD_ARG="$(cd "$(dirname "$MAP_PCD_ARG")" && pwd)/$(basename "$MAP_PCD_ARG")"
    fi
    EXPECTED_MAP_WORLD=""
    if [ -n "$MAP_FOLDER" ]; then
        if [ ! -d "$MAP_FOLDER" ]; then
            echo "[run_gazebo_robot] REFUSED: --map-folder '${MAP_FOLDER}' does not exist or is not a directory" >&2; exit 2
        fi
        MAP_FOLDER="$(cd "$MAP_FOLDER" && pwd)"
        if [ ! -f "${MAP_FOLDER}/world.sha256" ] || [ ! -f "${MAP_FOLDER}/inputs.sha256" ]; then
            echo "[run_gazebo_robot] REFUSED: --map-folder '${MAP_FOLDER}' is missing world.sha256 or inputs.sha256" >&2; exit 2
        fi
        EXPECTED_MAP_WORLD="$(awk 'NF >= 2 {print $2; exit}' "${MAP_FOLDER}/world.sha256" 2>/dev/null || true)"
        if [ "$WORLD_EXPLICIT" -eq 0 ] && [ -n "$EXPECTED_MAP_WORLD" ]; then
            WORLD_ARG="$EXPECTED_MAP_WORLD"
            echo "[run_gazebo_robot] NOTE: auto-selected --world ${WORLD_ARG} from ${MAP_FOLDER}/world.sha256" >&2
        fi
    fi
    if [ -z "$WORLD_ARG" ]; then
        if [ "$ROBOT_STEM" = "ulamr_a600_vesc" ]; then WORLD_ARG="rolltainer_pick.sdf"; else WORLD_ARG="calibration_room.sdf"; fi
    fi
    if [ "$CP_MODE" != "on" ] && [ "$CP_MODE" != "off" ]; then
        echo "[run_gazebo_robot] REFUSED: --cp must be 'on' or 'off' (got '${CP_MODE}')" >&2; exit 2
    fi
    SIM_CART="$CART_PRESET"
    if [ "$CART_PRESET" = "t_rax_83" ]; then
        SIM_CART="narrow_long"
    elif [ "$CART_PRESET" != "reference" ] && [ "$CART_PRESET" != "narrow_long" ]; then
        echo "[run_gazebo_robot] REFUSED: --cart must be 'reference', 'narrow_long', or 't_rax_83' (got '${CART_PRESET}')" >&2; exit 2
    fi
    if ! python3 -c 'import math, sys; v = float(sys.argv[1]); sys.exit(0 if math.isfinite(v) and 0.0 <= v <= 0.5 else 1)' "$CASTER_Z_OFFSET" 2>/dev/null; then
        echo "[run_gazebo_robot] REFUSED: --caster-z-offset must be a finite number in [0.0, 0.5] (got '${CASTER_Z_OFFSET}')" >&2; exit 2
    fi
    if ! python3 -c 'import math, sys; v = float(sys.argv[1]); sys.exit(0 if math.isfinite(v) and v > 0.0 and v <= 600.0 else 1)' "$TIMEOUT_S" 2>/dev/null; then
        echo "[run_gazebo_robot] REFUSED: --timeout-s must be a finite number in (0, 600] (got '${TIMEOUT_S}')" >&2; exit 2
    fi

    NEED_WEB=1
    if [ "$SIM_ONLY" -eq 1 ] || [ "$MANUAL_MODE" -eq 1 ] || [ -n "$SCREENSHOT_OUT" ]; then
        NEED_WEB=0
    fi
    if [ "$NEED_WEB" -eq 1 ] || [ "$MANUAL_MODE" -eq 1 ]; then
        if [ "$WEB_PORT" = "auto" ] || [ "$WEB_PORT_EXPLICIT" -eq 0 ]; then
            local available_port
            available_port=$(python3 -B - <<'PY'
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
            if [ -z "$available_port" ]; then
                echo "[run_gazebo_robot] REFUSED: no free web port in 9090..9199; stop a running page or pass --port" >&2; exit 2
            fi
            if [ "$available_port" != "9090" ] && [ "$WEB_PORT_EXPLICIT" -eq 0 ]; then
                echo "[run_gazebo_robot] NOTE: Default port 9090 is in use; automatically selected port ${available_port}"
                WEB_PORT="$available_port"
            elif [ "$WEB_PORT" = "auto" ]; then
                WEB_PORT="$available_port"
            fi
        fi
    fi
    if ! [[ "$WEB_PORT" =~ ^[0-9]+$ ]] || [ "$WEB_PORT" -lt 1 ] || [ "$WEB_PORT" -gt 65535 ]; then
        echo "[run_gazebo_robot] REFUSED: --port must be an integer in 1..65535 (got '${WEB_PORT}')" >&2; exit 2
    fi

    if [ -n "$WEB_NETWORK_ARG" ] && [ "$WEB_NETWORK_ARG" != "host" ] && [ "$WEB_NETWORK_ARG" != "closed" ]; then
        echo "[run_gazebo_robot] REFUSED: --web-network must be host or closed (got '${WEB_NETWORK_ARG}')" >&2; exit 2
    fi
    if [ "$CAN_LIFT_DECK" -eq 1 ] && [ "$WEB_NETWORK_ARG" = "host" ]; then
        echo "[run_gazebo_robot] REFUSED: --web-network host is incompatible with --can-lift-deck (private can2 lives inside the simulator container)" >&2; exit 2
    fi
    if [ "$WEB_NETWORK_ARG" = "closed" ] && [ "$MANUAL_MODE" -eq 1 ]; then
        echo "[run_gazebo_robot] REFUSED: --web-network closed is incompatible with --manual (only ephemeral web mode can join --network container:<sim_cid>)" >&2; exit 2
    fi
    if [ "$WEB_NETWORK_ARG" = "closed" ] && [ "$NEED_WEB" -eq 0 ]; then
        echo "[run_gazebo_robot] REFUSED: --web-network closed requires ephemeral web mode (not --sim-only)" >&2; exit 2
    fi

    local _closed_net_mode=0
    if [ "$CAN_LIFT_DECK" -eq 1 ] || [ "$WEB_NETWORK_ARG" = "closed" ]; then
        _closed_net_mode=2
    elif [ -z "$WEB_NETWORK_ARG" ] && [ "${SIM_SLOT:-0}" -gt 0 ]; then
        _closed_net_mode=1
    fi

    WEB_BIN=""
    if [ "$NEED_WEB" -eq 1 ]; then
        resolve_web_execution_mode "$AGENT_CONTAINER_ARG" "$WEB_IMAGE_ARG" "$WEB_IMAGE_EXPLICIT" "$CAN_LIFT_DECK" "$DRY_RUN" "run_gazebo_robot" "$_closed_net_mode" || exit $?
        if [ "$CAN_LIFT_DECK" -eq 1 ] || [ "$WEB_NETWORK_ARG" = "closed" ]; then
            WEB_NETWORK="closed"
        elif [ "$WEB_NETWORK_ARG" = "host" ]; then
            WEB_NETWORK="host"
        elif [ "${SIM_SLOT:-0}" -gt 0 ]; then
            if [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
                WEB_NETWORK="closed"
            else
                WEB_NETWORK="host"
                echo "[run_gazebo_robot] NOTE: slot ${SIM_SLOT} keeps --web-network host because web_mode=${WEB_LAUNCH_MODE} (closed network requires ephemeral web mode)" >&2
            fi
        else
            WEB_NETWORK="host"
        fi
        if [ "$DRY_RUN" -eq 0 ] && [ -z "$WEB_BIN_ARG" ] && [ -z "${AGENT_DRIVE_WEB_LIVE_BIN:-}" ]; then
            adapter_require_agent_drive_root "run_gazebo_robot" || exit $?
        elif [ "$DRY_RUN" -eq 0 ] && [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
            adapter_require_agent_drive_root "run_gazebo_robot" || exit $?
        fi
        resolve_gazebo_web_binary "$AGENT_DRIVE_ROOT" "$AGENT_CONTAINER" "$WEB_BIN_ARG" "$DRY_RUN" "run_gazebo_robot" || exit $?
    elif [ "$MANUAL_MODE" -eq 1 ]; then
        if [ "$CAN_LIFT_DECK" -eq 1 ]; then
            WEB_NETWORK="closed"
        else
            WEB_NETWORK="host"
            if [ -z "$WEB_NETWORK_ARG" ] && [ "${SIM_SLOT:-0}" -gt 0 ]; then
                echo "[run_gazebo_robot] NOTE: slot ${SIM_SLOT} keeps --web-network host in --manual mode (closed network requires ephemeral web mode)" >&2
            fi
        fi
        # Best-effort detect running dev container for Terminal 2 banner & shared staging visibility.
        detect_manual_dev_container
    else
        WEB_NETWORK="host"
    fi

    local slot_offset=$((SIM_SLOT * 100))
    local -a check_port_list=(
        $((26550 + slot_offset)) $((26551 + slot_offset))
        $((26560 + slot_offset)) $((26561 + slot_offset))
        $((26570 + slot_offset))
    )
    if [ "$ENABLE_ARM" -eq 1 ]; then check_port_list+=($((26582 + slot_offset)) $((26583 + slot_offset))); fi
    if [ "$ENABLE_GRIPPER" -eq 1 ]; then check_port_list+=($((26584 + slot_offset)) $((26585 + slot_offset))); fi
    if [ "$ENABLE_CAMERAS" -eq 1 ]; then check_port_list+=($((26586 + slot_offset)) $((26587 + slot_offset)) $((26590 + slot_offset))); fi
    if [ "$ENABLE_DEPTH" -eq 1 ]; then check_port_list+=($((26575 + slot_offset)) $((26576 + slot_offset))); fi
    if [ "$ENABLE_SIM_CLOCK" -eq 1 ]; then check_port_list+=($((26549 + slot_offset))); fi
    if [ "$NEED_WEB" -eq 1 ]; then check_port_list+=("$WEB_PORT"); fi
    if [ "$CAN_LIFT_DECK" -eq 1 ] && { [ "$NEED_WEB" -eq 1 ] || [ "$MANUAL_MODE" -eq 1 ]; }; then
        check_port_list+=($((5610 + slot_offset)) $((5611 + slot_offset)))
    fi
    local check_ports
    check_ports="$(IFS=,; printf '%s' "${check_port_list[*]}")"
    python3 -B "${SIM_SCRIPTS}/checks/check_loopback_ports.py" --ports "$check_ports"
}
