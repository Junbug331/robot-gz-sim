# Argument defaults, CLI usage, parsing, and validation for run_gazebo_sim.sh.
# Sourced under set -euo pipefail; not directly executable.

init_sim_defaults() {
    MODE="headless"
    TRANSPORT_MODE="gzs1"
    ROS_DOMAIN_ID_ARG="77"
    REALISM_PRESET="${GAZEBO_SIM_REALISM:-nominal}"
    REALISM_EXPLICIT=0
    if [ -n "${GAZEBO_SIM_REALISM:-}" ]; then REALISM_EXPLICIT=1; fi
    GPU_ARG="auto"
    GPU_RUNTIME_ARG="${GAZEBO_SIM_DOCKER_GPU_MODE:-auto}"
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
    DISABLE_CAMERA_0=0
    CAMERA_4_LENS=""
    CAMERA_4_TILT_DEG=""
    LIDAR_TURN_SEAM=""
    LIDAR_CUT_LEFT_DEG=""
    LIDAR_CUT_RIGHT_DEG=""
    CASTER_SWIVEL_PROFILE="${GAZEBO_SIM_CASTER_SWIVEL_PROFILE:-fitted_uniform}"
    PAYLOAD_MASS_KG="${GAZEBO_SIM_PAYLOAD_MASS_KG:-}"
    WRIST_CAMERA_MODEL=""
    LIDAR_BACKEND="swept"
    NATIVE_LIDAR_IPC=0
    CLOCK_PEER_CONTAINER=""
    WHEEL_CMD_TRACE_HOST_PATH=""
    ENABLE_BUMPER_CONTACT=0
    LOCAL_ASSETS=0
    ALLOW_IMAGE_MISMATCH=0
    ALLOW_CLOSE_ACTOR_SPAWN=0
    ACTOR_SPAWN_MARGIN="0.20"
    ENABLE_DEPTH=0
    ENABLE_GPU_DEPTH=0
    MODEL_GPU_ONLY_DEPTH=0
    MODEL_FRONT_DEPTH_MODEL=""
    DEPTH_MODE="auto"
    DEPTH_MODE_EXPLICIT=0
    EXPLICIT_DEPTH_SOURCE=""
    ENABLE_SIM_CLOCK=0
    ENABLE_SIM_CLOCK_EXPLICIT=0
    WAIT_FOR_UNPAUSE=0
    CLOCK_MODE="${GAZEBO_SIM_CLOCK_MODE:-wall}"
    SIM_SPEED="${GAZEBO_SIM_SPEED:-}"
    MAX_PROVEN_SPEED="${GAZEBO_SIM_MAX_PROVEN_SPEED:-}"
    CAN_LIFT_DECK=0
    SIM_SLOT="${GAZEBO_SIM_SLOT:-${BUILDPOOL_SIM_SLOT:-0}}"
    CPUSET_CPUS="${GAZEBO_SIM_CPUSET_CPUS:-${GZ_SIM_CPUSET:-${BUILDPOOL_SIM_CPUSET:-}}}"
    DOCKER_LABELS=()
    ENABLE_JOYSTICK=0
    JOYSTICK_DEVICE="$JOYSTICK_DEFAULT_DEVICE"
    WEB_RELAY_PORT=""
    EXTRA_RELAY_PORTS=()
    DRY_RUN=0
    MIN_RTF=""
    SCREENSHOT_OUT=""
    CAMERA_POSE=""
    CHECK_MODE=""
    if [ -n "${GAZEBO_SIM_IMAGE:-}" ]; then
        IMAGE="${GAZEBO_SIM_IMAGE}"
        IMAGE_EXPLICIT=1
    elif [ -n "${BUILDPOOL_IMAGE:-}" ]; then
        IMAGE="${BUILDPOOL_IMAGE}"
        IMAGE_EXPLICIT=1
    else
        IMAGE="gazebo_sim:local"
        IMAGE_EXPLICIT=0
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
}

usage() {
    cat <<'EOF'
Usage: run_gazebo_sim.sh [options] [-- <extra ros2 launch args>]
  --headless                 Run gz sim server headless (default; never starts Xvfb)
  --gui                      Attach GUI viewer to real local (:N) or ssh -X (localhost:N.M) display
  --gui-virtual              Run GUI viewer inside in-container Xvfb virtual display (proof mode only)
  --transport <mode>         Client transport: gzs1 (default, isolated --network=none + loopback UDS relay), ros2 (standard ROS 2 topics on loopback DDS), or both
  --ros2                     Shorthand for --transport ros2 (standard ROS 2 Nav2 / slam_toolbox / RViz2 mode)
  --ros-domain-id <77>       ROS_DOMAIN_ID for --transport ros2|both (pinned to 77 by localhost confinement policy)
  --realism <preset>         Physics/sensor realism preset: nominal/ideal (default), standard/realistic, or field/harsh/high
  --gpu cpu|nvidia|auto      GPU selection (default: auto; fail-closed gate, CPU fallback logged in one line)
  --gpu-runtime <mode>       Docker GPU runtime mode: auto (default), gpus (--gpus all), or runtime (--runtime=nvidia)
  --rmw zenoh|fastrtps       ROS 2 RMW implementation (default: auto -> zenoh when rmw_zenoh_cpp is installed)
  --seed <uint32|random>     Master RNG seed (default: 0/random = fresh OS entropy; 1..4294967295 = deterministic)
  --world <sdf>              World SDF category/name, short name, or host path (default: calibration_room.sdf)
  --robot <stem>             Built-in model stem under models/ (default: generic_diff_drive)
  --fleet <fleet.yaml>       Opt-in multi-robot fleet mode (schema v1, N >= 2)
  --fleet-bind-ip <ip>       Opt-in fleet-only host relay bind IP (explicit RFC1918 IPv4 only)
  --version                  Print module, wire protocol, and model schema versions and exit 0
  --list-models              List built-in model stems under models/ and exit 0 (alias: --list-robots)
  --list-robots              Alias for --list-models
  --list-worlds              List built-in world SDF paths under worlds/ (pass --json for JSON) and exit 0
  --describe-models          Print built-in model specs (pass --json for machine-readable JSON) and exit 0
  --export-urdf <model>      Expand built-in model URDF via xacro into --out <path> and exit 0
  --out <path>               Output path for --export-urdf
  --resolve-world <name>     Print absolute path of a built-in world SDF and exit 0
  --print-resource-path      Print GZ_SIM_RESOURCE_PATH for local native runs and exit 0
  --local-assets             Mount local models, worlds and launch scripts read-only
  --allow-image-mismatch     Opt-in bypass for checkout-vs-image model extrinsics SHA-256 guard
  --allow-close-actor-spawn  Opt-in bypass for launch-time dynamic actor-vs-robot spawn clearance guard
  --enable-depth             Relay front and rear depth in single-robot mode (26575/26576)
  --enable-gpu-depth         Enable full 848x480 OGRE2 GPU stereo depth + noisy stereo processor (requires GPU)
  --depth-mode <mode>        Depth camera backend: auto, cpu (analytic), or gpu (OGRE2 stereo depth)
  --enable-sim-clock         Relay the simulated clock in single-robot mode (26549)
  --wait-for-unpause         Keep Gazebo paused at t=0 (streaming 20 Hz paused=1 heartbeats) until client sends GZST_OP_UNPAUSE on 26594 (implies --enable-sim-clock)
  --clock-mode <mode>        Clock pacing mode: wall (default 1x), fast_forward (pure sim-time), or lockstep (pure sim-time + GZST step RPC on 26594)
  --sim-speed <float>        Target real-time factor for --clock-mode fast_forward (0 = max CPU speed, default in fast_forward/lockstep)
  --max-proven-speed <float> Optional proven speed ceiling for SIM_RUN_HEALTH (0 = unset; > 0 voids runs faster than proven)
  --enable-arm               Enable optional physics manipulator arm and relay ports 26582/26583
  --enable-gripper           Enable optional physics gripper and relay ports 26584/26585
  --enable-cameras           Enable optional robot RGB/fisheye cameras and relay GZS1 ports 26586/26587/26590 (requires GPU)
  --disable-camera-0         Disable unused camera_0 (IR ceiling camera) while keeping camera_4 active (cuts CPU/GPU load on worker-follow runs)
  --camera-4-lens <profile>  Opt-in Smart-Cart camera_4 lens/tilt profile: default (calibrated), measured_1230 (564.66 px / 50 deg up / 760 px circle), or measured_1231 (560.68x560.57 px / 49.09 deg up / 760 px circle)
  --camera-4-tilt-deg <deg>  Optional Smart-Cart camera_4 upward tilt override in degrees (finite float in [-10, 85], rotates camera_4 about cart +Y axis; e.g. 36.0 beside measured_1230)
  --caster-swivel-profile <p> Rolltainer caster swivel dynamics: fitted_uniform (default, 1cb7cee 0.018 Nm / 0.040 Nms), fitted_c_1229 (opt-in: one real rack C whose free wheels swing, not racks in general), or loose_spread_est (opt-in estimate)
  --payload-mass-kg <kg>     Optional static payload mass mounted on cargo deck in kg (default: 0 = disabled; finite float in 0..500)
  --wrist-camera <model>     Swappable TB3 wrist camera: realsense_d435 (default) or orbbec_gemini_336 (aliases: d435, gemini_336)
  --lidar-backend <mode>     2D LiDAR backend: swept (default, CPU rolling-sweep), gpu_lidar (OGRE2 GPU LiDAR), or auto (gpu_lidar on GPU, swept on CPU)
  --lidar-turn-seam <mode>   Opt-in STL-27L scan-turn seam: default (legacy 180 deg), device_zero (0.0 deg, real 448/452), view_end (159.35 deg for feat/scan-turn-from-view-end-0102), or explicit float in [0, 360)
  --lidar-cut-left-deg <d>   Optional left FoV cut [deg] used with --lidar-turn-seam view_end (default: 24.0)
  --lidar-cut-right-deg <d>  Optional right FoV cut [deg] used with --lidar-turn-seam view_end (default: 0.0)
  --native-lidar-ipc         Opt-in private native ZeroMQ ipc:// LiDAR publisher + pre-startup kernel boot_id and /proc/self/ns/time check (swept/gzs1 single-robot only; no new host ports)
  --clock-peer-container <c> Optional receiver container name/ID to verify same boot_id & time namespace against at launch (requires --native-lidar-ipc)
  --enable-bumper-contact    Enable opt-in front bumper contact sensor (<sensor type="contact"> + gz-sim-contact-system)
  --can-lift-deck            Enable simulated CAN lift deck on private can2 (requires capabilities.can_lift_deck=true and vcan)
  --joystick                 Opt-in least-privilege host /dev/input/js* passthrough + USB hotplug
  --joystick-device <p>      Host input device under /dev/input/(js*|event*|by-id/*|by-path/*) (implies --joystick)
  --web-relay-port <N>       Relay an external HTTP port to loopback when --can-lift-deck is active
  --extra-relay-port <N>     Relay an extra loopback TCP port when --can-lift-deck is active (repeatable)
  --slot <0..9>              Parallel simulation slot (default: 0; shifts single-robot host relay ports by slot*100)
  --cpuset-cpus <spec>       Optional Docker --cpuset-cpus pin (e.g. 0-7) for multi-slot CPU isolation
  --docker-label <k=v>       Optional extra Docker --label (repeatable; BUILDPOOL_SIM_RUN_ID also adds buildpool_run=<id>)
  --expose-ground-truth      Expose loopback TCP 127.0.0.1:26595 for verification harnesses
  --wheel-cmd-trace <path>   Opt-in loss-accounted pre-filter GZ_WHEEL_CMD receive trace JSONL path (GZS1 single-robot only)
  --dry-run                  Validate world/preflight/ports and print exact container + relay arguments
  --min-rtf <float>          Minimum real-time factor before VOID exit 3
  --screenshot-out <path>    Save Gazebo GUI screenshot PNG (with --gui-virtual or --gui)
  --camera-pose "<6>"        Optional GUI camera pose "x y z roll pitch yaw" applied before screenshot
  --check-mode <mode>        Run scripted check (parity, swept_lidar, wheel_drift, watchdog, imu_and_faults, ...)
  --image <tag>              Simulator container image tag (default: $GAZEBO_SIM_IMAGE or gazebo_sim:local)
  --timeout-s <float>        Startup/stream timeout in seconds (default: 30)
  --ready-file <path>        Write READY atomically once relay + container are ready
  --parent-pid <pid>         Remove the simulator container when this launcher parent dies
  --container-log <path>     Save Docker stdout and stderr before container removal
  --run-meta-file <path>     Write container_id/run_id/relay_pids/uds/xauth metadata before docker run
  --run-id <id>              Pre-assigned gazebo_sim_run_id label (6..64 chars [A-Za-z0-9_.-])
EOF
}

require_arg() {
    if [ "$#" -lt 2 ] || [ -z "$2" ]; then
        echo "[run_gazebo_sim] REFUSED: $1 requires a value" >&2
        usage >&2
        exit 2
    fi
}

emit_sim_fail() {
    local fail_class="$1"
    shift
    echo "SIM_FAIL[${fail_class}]: $*" >&2
}

parse_sim_args() {
    while [ $# -gt 0 ]; do
        case "$1" in
            --headless) MODE="headless"; shift ;;
            --gui) MODE="gui"; shift ;;
            --gui-virtual) MODE="gui-virtual"; shift ;;
            --transport) require_arg "$1" "${2:-}"; TRANSPORT_MODE="${2,,}"; shift 2 ;;
            --ros2) TRANSPORT_MODE="ros2"; shift ;;
            --ros-domain-id) require_arg "$1" "${2:-}"; ROS_DOMAIN_ID_ARG="$2"; shift 2 ;;
            --realism) require_arg "$1" "${2:-}"; REALISM_PRESET="${2,,}"; REALISM_EXPLICIT=1; shift 2 ;;
            --gpu) require_arg "$1" "${2:-}"; GPU_ARG="$2"; shift 2 ;;
            --gpu-runtime) require_arg "$1" "${2:-}"; GPU_RUNTIME_ARG="${2,,}"; shift 2 ;;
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
            --allow-image-mismatch) ALLOW_IMAGE_MISMATCH=1; shift ;;
            --allow-close-actor-spawn) ALLOW_CLOSE_ACTOR_SPAWN=1; shift ;;
            --actor-spawn-margin)
                require_arg "$1" "${2:-}"
                if ! [[ "$2" =~ ^([0-9]+(\.[0-9]+)?|\.[0-9]+)$ ]]; then
                    echo "[run_gazebo_sim] REFUSED: --actor-spawn-margin must be a finite non-negative number in metres (got '$2')" >&2
                    exit 2
                fi
                ACTOR_SPAWN_MARGIN="$2"
                shift 2
                ;;
            --enable-depth) ENABLE_DEPTH=1; shift ;;
            --enable-gpu-depth) ENABLE_GPU_DEPTH=1; ENABLE_DEPTH=1; shift ;;
            --depth-mode) require_arg "$1" "${2:-}"; DEPTH_MODE="${2,,}"; DEPTH_MODE_EXPLICIT=1; shift 2 ;;
            --enable-sim-clock) ENABLE_SIM_CLOCK=1; ENABLE_SIM_CLOCK_EXPLICIT=1; shift ;;
            --wait-for-unpause) WAIT_FOR_UNPAUSE=1; shift ;;
            --clock-mode) require_arg "$1" "${2:-}"; CLOCK_MODE="${2,,}"; shift 2 ;;
            --sim-speed) require_arg "$1" "${2:-}"; SIM_SPEED="$2"; shift 2 ;;
            --max-proven-speed) require_arg "$1" "${2:-}"; MAX_PROVEN_SPEED="$2"; shift 2 ;;
            --enable-arm) ENABLE_ARM=1; shift ;;
            --enable-gripper) ENABLE_GRIPPER=1; shift ;;
            --enable-cameras) ENABLE_CAMERAS=1; shift ;;
            --disable-camera-0) DISABLE_CAMERA_0=1; shift ;;
            --camera-4-lens) require_arg "$1" "${2:-}"; CAMERA_4_LENS="${2,,}"; shift 2 ;;
            --camera-4-tilt-deg) require_arg "$1" "${2:-}"; CAMERA_4_TILT_DEG="$2"; shift 2 ;;
            --caster-swivel-profile) require_arg "$1" "${2:-}"; CASTER_SWIVEL_PROFILE="${2,,}"; shift 2 ;;
            --payload-mass-kg) require_arg "$1" "${2:-}"; PAYLOAD_MASS_KG="$2"; shift 2 ;;
            --wrist-camera) require_arg "$1" "${2:-}"; WRIST_CAMERA_MODEL="${2,,}"; shift 2 ;;
            --lidar-backend) require_arg "$1" "${2:-}"; LIDAR_BACKEND="${2,,}"; shift 2 ;;
            --lidar-turn-seam) require_arg "$1" "${2:-}"; LIDAR_TURN_SEAM="$2"; shift 2 ;;
            --lidar-cut-left-deg) require_arg "$1" "${2:-}"; LIDAR_CUT_LEFT_DEG="$2"; shift 2 ;;
            --lidar-cut-right-deg) require_arg "$1" "${2:-}"; LIDAR_CUT_RIGHT_DEG="$2"; shift 2 ;;
            --native-lidar-ipc) NATIVE_LIDAR_IPC=1; shift ;;
            --clock-peer-container) require_arg "$1" "${2:-}"; CLOCK_PEER_CONTAINER="$2"; shift 2 ;;
            --wheel-cmd-trace) require_arg "$1" "${2:-}"; WHEEL_CMD_TRACE_HOST_PATH="$2"; shift 2 ;;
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
            --extra-relay-port) require_arg "$1" "${2:-}"; EXTRA_RELAY_PORTS+=("$2"); shift 2 ;;
            --slot) require_arg "$1" "${2:-}"; SIM_SLOT="$2"; shift 2 ;;
            --cpuset-cpus) require_arg "$1" "${2:-}"; CPUSET_CPUS="$2"; shift 2 ;;
            --docker-label) require_arg "$1" "${2:-}"; DOCKER_LABELS+=("$2"); shift 2 ;;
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
}

validate_sim_args() {
    case "$TRANSPORT_MODE" in
        gzs1|ros2|both) ;;
        *) echo "[run_gazebo_sim] REFUSED: unsupported --transport '${TRANSPORT_MODE}' (expected gzs1|ros2|both)" >&2; exit 2 ;;
    esac
    if [ "$ROS_DOMAIN_ID_ARG" != "77" ]; then
        echo "[run_gazebo_sim] REFUSED: --ros-domain-id '${ROS_DOMAIN_ID_ARG}' refused by localhost confinement policy (required: 77 so sim DDS never reaches real robots)" >&2
        exit 2
    fi
    case "$REALISM_PRESET" in
        ideal) REALISM_PRESET="nominal" ;;
        realistic) REALISM_PRESET="standard" ;;
        harsh|high) REALISM_PRESET="field" ;;
        nominal|standard|field|lifter_rig_1224|lifter_tim571_edge_1225|tb3_lds01_loss_1225|tb3_lds01_0102|cart_wall_texture_1228|trolley_cart_corridor_1228|lifter_rig_1229|lifter_rig_1230|lifter_rig_1231|lifter_rig_0102|smart_cart_1230|smart_cart_1231|smart_cart_0102|smart_cart_nov_15hz) ;;
        *) echo "[run_gazebo_sim] REFUSED: unsupported --realism '${REALISM_PRESET}' (expected nominal|standard|field|ideal|realistic|harsh|high|lifter_rig_1224|lifter_tim571_edge_1225|tb3_lds01_loss_1225|tb3_lds01_0102|cart_wall_texture_1228|trolley_cart_corridor_1228|lifter_rig_1229|lifter_rig_1230|lifter_rig_1231|lifter_rig_0102|smart_cart_1230|smart_cart_1231|smart_cart_0102|smart_cart_nov_15hz)" >&2; exit 2 ;;
    esac
    case "$GPU_RUNTIME_ARG" in
        auto|gpus|runtime) ;;
        *) echo "[run_gazebo_sim] REFUSED: unsupported --gpu-runtime '${GPU_RUNTIME_ARG}' (expected auto|gpus|runtime)" >&2; exit 2 ;;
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
        swept|gpu_lidar|auto) ;;
        *) echo "[run_gazebo_sim] REFUSED: unsupported --lidar-backend '${LIDAR_BACKEND}' (expected swept|gpu_lidar|auto)" >&2; exit 2 ;;
    esac
    if [ -n "$WRIST_CAMERA_MODEL" ]; then
        local _wcam_resolved
        _wcam_resolved="$(resolve_wrist_camera_from_registry "$WRIST_CAMERA_MODEL")" || exit $?
        IFS=$'\t' read -r WRIST_CAMERA_MODEL _ <<<"$_wcam_resolved"
    fi
    case "$DEPTH_MODE" in
        auto|cpu|gpu) ;;
        *) echo "[run_gazebo_sim] REFUSED: unsupported --depth-mode '${DEPTH_MODE}' (expected cpu|gpu|auto)" >&2; exit 2 ;;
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
        local _seed_trimmed="${SEED_ARG#"${SEED_ARG%%[!0]*}"}"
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

    case "$CLOCK_MODE" in
        wall|fast_forward|lockstep) ;;
        *) echo "[run_gazebo_sim] REFUSED: unsupported --clock-mode '${CLOCK_MODE}' (expected wall|fast_forward|lockstep)" >&2; exit 2 ;;
    esac
    if [ -n "$SIM_SPEED" ]; then
        if ! [[ "$SIM_SPEED" =~ ^([0-9]+(\.[0-9]+)?|\.[0-9]+)$ ]]; then
            echo "[run_gazebo_sim] REFUSED: --sim-speed must be a finite non-negative number (got '${SIM_SPEED}')" >&2; exit 2
        fi
        if [ "$CLOCK_MODE" = "wall" ] && [ "$SIM_SPEED" != "1" ] && [ "$SIM_SPEED" != "1.0" ]; then
            echo "[run_gazebo_sim] REFUSED: --sim-speed '${SIM_SPEED}' requires --clock-mode fast_forward" >&2; exit 2
        fi
    fi
    if [ -n "$MAX_PROVEN_SPEED" ] && ! [[ "$MAX_PROVEN_SPEED" =~ ^([0-9]+(\.[0-9]+)?|\.[0-9]+)$ ]]; then
        echo "[run_gazebo_sim] REFUSED: --max-proven-speed must be a finite non-negative number (got '${MAX_PROVEN_SPEED}')" >&2; exit 2
    fi
    if [ -n "$PAYLOAD_MASS_KG" ]; then
        if ! [[ "$PAYLOAD_MASS_KG" =~ ^([0-9]+(\.[0-9]+)?|\.[0-9]+)$ ]] || ! awk -v v="$PAYLOAD_MASS_KG" 'BEGIN { exit !(v >= 0.0 && v <= 500.0) }'; then
            echo "[run_gazebo_sim] REFUSED: --payload-mass-kg must be a finite number in [0, 500] kg (got '${PAYLOAD_MASS_KG}')" >&2; exit 2
        fi
    fi

    local transport_mode="$TRANSPORT_MODE" arg value enabled _has_extra_payload_mass=0
    if [ "${#EXTRA_LAUNCH_ARGS[@]}" -gt 0 ]; then
        for arg in "${EXTRA_LAUNCH_ARGS[@]}"; do
            value="${arg#*:=}"
            case "${arg%%:=*}" in
                enable_depth|enable_sim_clock|enable_gpu_depth|wait_for_unpause)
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
                            ENABLE_GPU_DEPTH=1; ENABLE_DEPTH=1; DEPTH_MODE="gpu"
                        fi
                    elif [[ "$arg" == wait_for_unpause:=* ]]; then
                        WAIT_FOR_UNPAUSE=$enabled
                        [ "$enabled" -eq 1 ] && ENABLE_SIM_CLOCK=1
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
                            DEPTH_MODE="${value,,}"; DEPTH_MODE_EXPLICIT=1 ;;
                        *) echo "[run_gazebo_sim] REFUSED: unsupported depth_mode '${value}' (expected cpu|gpu|auto)" >&2; exit 2 ;;
                    esac ;;
                depth_source)
                    case "${value,,}" in
                        analytic|rgbd|stereo_depth|d455|realsense) EXPLICIT_DEPTH_SOURCE="${value,,}" ;;
                        *) echo "[run_gazebo_sim] REFUSED: unsupported depth_source '${value}' (expected analytic|rgbd|stereo_depth|d455|realsense)" >&2; exit 2 ;;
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
                clock_mode)
                    case "${value,,}" in
                        wall|fast_forward|lockstep) CLOCK_MODE="${value,,}" ;;
                        *) echo "[run_gazebo_sim] REFUSED: unsupported clock_mode '${value}' (expected wall|fast_forward|lockstep)" >&2; exit 2 ;;
                    esac ;;
                sim_speed)
                    if [ -n "$value" ] && ! [[ "$value" =~ ^([0-9]+(\.[0-9]+)?|\.[0-9]+)$ ]]; then
                        echo "[run_gazebo_sim] REFUSED: sim_speed must be a finite non-negative number (got '${value}')" >&2; exit 2
                    fi
                    SIM_SPEED="$value" ;;
                max_allowed_rtf)
                    if [ -n "$value" ] && ! [[ "$value" =~ ^([0-9]+(\.[0-9]+)?|\.[0-9]+)$ ]]; then
                        echo "[run_gazebo_sim] REFUSED: max_allowed_rtf must be a finite non-negative number (got '${value}')" >&2; exit 2
                    fi
                    MAX_PROVEN_SPEED="$value" ;;
                payload_mass_kg)
                    if [ -n "$value" ]; then
                        if ! [[ "$value" =~ ^([0-9]+(\.[0-9]+)?|\.[0-9]+)$ ]] || ! awk -v v="$value" 'BEGIN { exit !(v >= 0.0 && v <= 500.0) }'; then
                            echo "[run_gazebo_sim] REFUSED: payload_mass_kg must be a finite number in [0, 500] kg (got '${value}')" >&2; exit 2
                        fi
                    fi
                    _has_extra_payload_mass=1 ;;
            esac
        done
    fi
    if [ -n "$PAYLOAD_MASS_KG" ]; then
        if [ -n "$FLEET_YAML" ]; then
            echo "[run_gazebo_sim] REFUSED: --payload-mass-kg requires single-robot mode (not --fleet)" >&2; exit 2
        fi
        if [ "$_has_extra_payload_mass" -eq 0 ]; then
            EXTRA_LAUNCH_ARGS+=("payload_mass_kg:=${PAYLOAD_MASS_KG}")
        fi
    fi
    if [ -z "$FLEET_YAML" ] && { [ "$CLOCK_MODE" != "wall" ] || [ "$WAIT_FOR_UNPAUSE" -eq 1 ]; }; then
        if [ "$transport_mode" = "gzs1" ] || [ "$transport_mode" = "both" ]; then
            ENABLE_SIM_CLOCK=1
        fi
    fi
    case "${CAMERA_4_LENS}" in
        ""|default|measured_1230|measured_1231) ;;
        *)
            echo "[run_gazebo_sim] REFUSED: unsupported --camera-4-lens '${CAMERA_4_LENS}' (expected default|measured_1230|measured_1231)" >&2
            exit 2
            ;;
    esac
    if [ -n "${CAMERA_4_TILT_DEG}" ]; then
        if ! [[ "${CAMERA_4_TILT_DEG}" =~ ^-?[0-9]+([.][0-9]+)?$ ]] || ! awk -v v="${CAMERA_4_TILT_DEG}" 'BEGIN { exit !(v >= -10.0 && v <= 85.0) }'; then
            echo "[run_gazebo_sim] REFUSED: invalid --camera-4-tilt-deg '${CAMERA_4_TILT_DEG}' (expected finite float in [-10, 85])" >&2
            exit 2
        fi
    fi
    if [ -n "${LIDAR_TURN_SEAM}" ]; then
        case "${LIDAR_TURN_SEAM,,}" in
            default|device_zero|view_end) LIDAR_TURN_SEAM="${LIDAR_TURN_SEAM,,}" ;;
            *)
                if ! [[ "${LIDAR_TURN_SEAM}" =~ ^[0-9]+([.][0-9]+)?$ ]] || ! awk -v v="${LIDAR_TURN_SEAM}" 'BEGIN { exit !(v >= 0.0 && v < 360.0) }'; then
                    echo "[run_gazebo_sim] REFUSED: invalid --lidar-turn-seam '${LIDAR_TURN_SEAM}' (expected default|device_zero|view_end or finite float in [0, 360))" >&2
                    exit 2
                fi
                ;;
        esac
    fi
    if [ -n "${LIDAR_CUT_LEFT_DEG}" ]; then
        if ! [[ "${LIDAR_CUT_LEFT_DEG}" =~ ^[0-9]+([.][0-9]+)?$ ]] || ! awk -v v="${LIDAR_CUT_LEFT_DEG}" 'BEGIN { exit !(v >= 0.0 && v < 360.0) }'; then
            echo "[run_gazebo_sim] REFUSED: invalid --lidar-cut-left-deg '${LIDAR_CUT_LEFT_DEG}' (expected finite float in [0, 360))" >&2
            exit 2
        fi
    fi
    if [ -n "${LIDAR_CUT_RIGHT_DEG}" ]; then
        if ! [[ "${LIDAR_CUT_RIGHT_DEG}" =~ ^[0-9]+([.][0-9]+)?$ ]] || ! awk -v v="${LIDAR_CUT_RIGHT_DEG}" 'BEGIN { exit !(v >= 0.0 && v < 360.0) }'; then
            echo "[run_gazebo_sim] REFUSED: invalid --lidar-cut-right-deg '${LIDAR_CUT_RIGHT_DEG}' (expected finite float in [0, 360))" >&2
            exit 2
        fi
    fi
    case "${CASTER_SWIVEL_PROFILE}" in
        fitted_uniform|loose_spread_est|fitted_c_1229) ;;
        *)
            echo "[run_gazebo_sim] REFUSED: unsupported --caster-swivel-profile '${CASTER_SWIVEL_PROFILE}' (expected fitted_uniform|fitted_c_1229|loose_spread_est)" >&2
            exit 2
            ;;
    esac
    if [ "$ENABLE_GPU_DEPTH" -eq 1 ] && [ "$ENABLE_DEPTH" -eq 0 ]; then
        echo "[run_gazebo_sim] REFUSED: --enable-gpu-depth conflicts with enable_depth:=false" >&2; exit 2
    fi
    if [ "$EXPLICIT_DEPTH_SOURCE" = "analytic" ] && { [ "$ENABLE_GPU_DEPTH" -eq 1 ] || [ "$DEPTH_MODE" = "gpu" ]; }; then
        echo "[run_gazebo_sim] REFUSED: depth_source:=analytic conflicts with GPU depth mode" >&2; exit 2
    fi
    if [ "$EXPLICIT_DEPTH_SOURCE" = "rgbd" ] || [ "$EXPLICIT_DEPTH_SOURCE" = "stereo_depth" ] || [ "$EXPLICIT_DEPTH_SOURCE" = "d455" ] || [ "$EXPLICIT_DEPTH_SOURCE" = "realsense" ]; then
        if [ "$DEPTH_MODE_EXPLICIT" -eq 1 ] && [ "$DEPTH_MODE" = "cpu" ]; then
            echo "[run_gazebo_sim] REFUSED: depth_source:=${EXPLICIT_DEPTH_SOURCE} conflicts with --depth-mode cpu" >&2; exit 2
        fi
    fi
    if (( ENABLE_SIM_CLOCK )) && [[ "$transport_mode" != gzs1 && "$transport_mode" != both ]]; then
        echo "[run_gazebo_sim] REFUSED: sim-clock relay (--enable-sim-clock) requires GZS1 (transport_mode:=gzs1 or both)" >&2; exit 2
    fi
    if (( ENABLE_DEPTH )) && [ "$TRANSPORT_MODE" != "ros2" ] && [[ "$transport_mode" != gzs1 && "$transport_mode" != both ]]; then
        echo "[run_gazebo_sim] REFUSED: depth and clock relays require GZS1 (transport_mode:=gzs1 or both)" >&2; exit 2
    fi
    if [ -n "$FLEET_YAML" ] && (( ENABLE_DEPTH || ENABLE_SIM_CLOCK_EXPLICIT )); then
        echo "[run_gazebo_sim] REFUSED: depth/clock relays require single-robot mode" >&2; exit 2
    fi
    if [ -n "$CLOCK_PEER_CONTAINER" ]; then
        if [ "$NATIVE_LIDAR_IPC" -ne 1 ]; then
            echo "[run_gazebo_sim] REFUSED: --clock-peer-container requires --native-lidar-ipc" >&2; exit 2
        fi
        if ! [[ "$CLOCK_PEER_CONTAINER" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]{0,127}$ ]]; then
            echo "[run_gazebo_sim] REFUSED: invalid --clock-peer-container '${CLOCK_PEER_CONTAINER}'" >&2; exit 2
        fi
    fi
    if [ "$NATIVE_LIDAR_IPC" -eq 1 ]; then
        if [ -n "$FLEET_YAML" ]; then
            echo "[run_gazebo_sim] REFUSED: --native-lidar-ipc requires single-robot mode (not --fleet)" >&2; exit 2
        fi
        if [ "$TRANSPORT_MODE" = "ros2" ] || [[ "$transport_mode" != gzs1 && "$transport_mode" != both ]]; then
            echo "[run_gazebo_sim] REFUSED: --native-lidar-ipc requires GZS1 transport (got '${transport_mode}')" >&2; exit 2
        fi
        if [ "$LIDAR_BACKEND" != "swept" ]; then
            echo "[run_gazebo_sim] REFUSED: --native-lidar-ipc requires --lidar-backend swept (got '${LIDAR_BACKEND}')" >&2; exit 2
        fi
        if [ "${#EXTRA_LAUNCH_ARGS[@]}" -gt 0 ]; then
            for arg in "${EXTRA_LAUNCH_ARGS[@]}"; do
                if [[ "$arg" == lidar_backend:=* ]] && [ "${arg#lidar_backend:=}" != "swept" ]; then
                    echo "[run_gazebo_sim] REFUSED: --native-lidar-ipc requires lidar_backend:=swept (got '${arg}')" >&2; exit 2
                fi
            done
        fi
    fi
    if [ -n "$WEB_RELAY_PORT" ] && { ! [[ "$WEB_RELAY_PORT" =~ ^[1-9][0-9]{0,4}$ ]] || (( WEB_RELAY_PORT > 65535 )); }; then
        echo "[run_gazebo_sim] REFUSED: invalid --web-relay-port '${WEB_RELAY_PORT}' (expected integer 1..65535)" >&2; exit 2
    fi
    if [ "${#EXTRA_RELAY_PORTS[@]}" -gt 0 ]; then
        local _ep _seen_ep=","
        for _ep in "${EXTRA_RELAY_PORTS[@]}"; do
            if ! [[ "$_ep" =~ ^[1-9][0-9]{0,4}$ ]] || (( _ep > 65535 )); then
                echo "[run_gazebo_sim] REFUSED: invalid --extra-relay-port '${_ep}' (expected integer 1..65535)" >&2; exit 2
            fi
            if [ -n "$WEB_RELAY_PORT" ] && [ "$_ep" = "$WEB_RELAY_PORT" ]; then
                echo "[run_gazebo_sim] REFUSED: --extra-relay-port '${_ep}' duplicates --web-relay-port" >&2; exit 2
            fi
            if [[ "$_seen_ep" == *",${_ep},"* ]]; then
                echo "[run_gazebo_sim] REFUSED: duplicate --extra-relay-port '${_ep}'" >&2; exit 2
            fi
            _seen_ep="${_seen_ep}${_ep},"
        done
    fi
    if [ -n "$RUN_ID_ARG" ] && ! [[ "$RUN_ID_ARG" =~ ^[A-Za-z0-9_.-]{6,64}$ ]]; then
        echo "[run_gazebo_sim] REFUSED: invalid --run-id '${RUN_ID_ARG}' (expected 6..64 chars [A-Za-z0-9_.-])" >&2; exit 2
    fi
    if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
        validate_joystick_device_path "$JOYSTICK_DEVICE" "run_gazebo_sim" || exit $?
        validate_joystick_host_state "$JOYSTICK_DEVICE" "$DRY_RUN" "run_gazebo_sim" || exit $?
    fi
    if [ -z "$MIN_RTF" ]; then
        MIN_RTF="$(python3 -B "${CHECKS_DIR}/zmtp_parity_check.py" --print-default-min-rtf)"
    fi
    if [ -z "$FLEET_YAML" ] && [ -n "$FLEET_BIND_IP" ]; then
        echo "[run_gazebo_sim] REFUSED: --fleet-bind-ip is allowed in --fleet mode only (single-robot mode is loopback-only)" >&2; exit 2
    fi
    if ! [[ "$SIM_SLOT" =~ ^[0-9]$ ]]; then
        echo "[run_gazebo_sim] REFUSED: invalid --slot '${SIM_SLOT}' (expected integer 0..9)" >&2; exit 2
    fi
    if [ -n "${BUILDPOOL_SIM_SLOT:-}" ] && [ "$SIM_SLOT" != "$BUILDPOOL_SIM_SLOT" ]; then
        echo "[run_gazebo_sim] REFUSED: --slot '${SIM_SLOT}' conflicts with leased BUILDPOOL_SIM_SLOT='${BUILDPOOL_SIM_SLOT}'" >&2; exit 2
    fi
    if [ "$SIM_SLOT" -gt 0 ]; then
        if [ -n "$FLEET_YAML" ]; then
            echo "[run_gazebo_sim] REFUSED: --slot > 0 is for single-robot mode only (use distinct fleet.yaml ports for --fleet)" >&2; exit 2
        fi
        if [ "$TRANSPORT_MODE" != "gzs1" ]; then
            echo "[run_gazebo_sim] REFUSED: --slot > 0 requires --transport gzs1 (got '${TRANSPORT_MODE}')" >&2; exit 2
        fi
        if [ "$CHECK_MODE" = "parity" ]; then
            echo "[run_gazebo_sim] REFUSED: --check-mode parity requires --slot 0" >&2; exit 2
        fi
    fi
    if [ -n "$CPUSET_CPUS" ] && ! [[ "$CPUSET_CPUS" =~ ^[0-9]+(-[0-9]+)?(,[0-9]+(-[0-9]+)?)*$ ]]; then
        echo "[run_gazebo_sim] REFUSED: invalid --cpuset-cpus '${CPUSET_CPUS}' (expected e.g. 0-7 or 0,2,4-7)" >&2; exit 2
    fi
    if [ "${#DOCKER_LABELS[@]}" -gt 0 ]; then
        local _dl _dl_key _dl_val
        for _dl in "${DOCKER_LABELS[@]}"; do
            if [[ "$_dl" != *=* ]]; then
                echo "[run_gazebo_sim] REFUSED: invalid --docker-label '${_dl}' (expected key=value)" >&2; exit 2
            fi
            _dl_key="${_dl%%=*}"
            _dl_val="${_dl#*=}"
            if ! [[ "$_dl_key" =~ ^[A-Za-z0-9_./-]+$ ]] || [[ "$_dl_val" == *$'\n'* ]] || [[ "$_dl_val" == *$'\r'* ]]; then
                echo "[run_gazebo_sim] REFUSED: invalid --docker-label '${_dl}' (expected key=value with key [A-Za-z0-9_./-]+)" >&2; exit 2
            fi
        done
    fi
    if [ -n "${BUILDPOOL_SIM_RUN_ID:-}" ] && ! [[ "${BUILDPOOL_SIM_RUN_ID}" =~ ^[A-Za-z0-9_.:-]+$ ]]; then
        echo "[run_gazebo_sim] REFUSED: invalid BUILDPOOL_SIM_RUN_ID '${BUILDPOOL_SIM_RUN_ID}'" >&2; exit 2
    fi
}
