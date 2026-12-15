#!/usr/bin/env bash
# Standing -DBUILD_ROS_GAZEBO_SIM=ON -DBUILD_TESTS=ON build, seam-test, and live link-smoke gate.
# Intended to run inside the agent_drive build container (NetworkMode=host) while the isolated
# --network=none simulator + host tcp_uds_relay.py serves 127.0.0.1:26550..26570.
# On shared build hosts, run build invocations through the host build-slot wrapper.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

BUILD_DIR=""
JOBS="6"
AGENT_DRIVE_ROOT_ARG=""
RUN_LIVE_SMOKE=1
BUILD_SHIPPED_APPS=1
KEEP_BUILD=0

usage() {
    cat <<'EOF'
Usage: verify_agent_drive_on_gate.sh [options]
  --agent-drive-root <path>   Path to agent_drive checkout (overrides AGENT_DRIVE_ROOT env,
                              nested parent, and sibling ../agent_drive auto-detection)
  --build-dir <dir>           Owned build directory (refuses existing non-gate build trees)
  --jobs <N>                  Parallel build/ctest jobs (default: 6)
  --skip-live-smoke           Skip live gazebo_serial_bridge + gazebo_live_link_smoke check
  --skip-shipped-apps         Skip building agent_drive_web_live / agent_drive_slam_only / client_dev_mock
  --keep-build                Keep owned build directory on exit
  -h, --help                  Show this usage and exit 0
EOF
}

require_val() {
    if [ "$#" -lt 2 ] || [ -z "${2}" ]; then
        echo "[verify_agent_drive_on_gate] REFUSED: option '${1}' requires a non-empty argument" >&2
        exit 2
    fi
}

while [ $# -gt 0 ]; do
    case "$1" in
        --agent-drive-root) require_val "$@"; AGENT_DRIVE_ROOT_ARG="$2"; shift 2 ;;
        --build-dir) require_val "$@"; BUILD_DIR="$2"; shift 2 ;;
        --jobs) require_val "$@"; JOBS="$2"; shift 2 ;;
        --skip-live-smoke) RUN_LIVE_SMOKE=0; shift ;;
        --skip-shipped-apps) BUILD_SHIPPED_APPS=0; shift ;;
        --keep-build) KEEP_BUILD=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *)
            echo "[verify_agent_drive_on_gate] REFUSED: unknown option '$1'" >&2
            usage >&2
            exit 2
            ;;
    esac
done

if ! [[ "$JOBS" =~ ^[1-9][0-9]*$ ]]; then
    echo "[verify_agent_drive_on_gate] REFUSED: --jobs must be a positive integer (got '${JOBS}')" >&2
    exit 2
fi

# shellcheck source=./adapter_workspace.sh
source "${SCRIPT_DIR}/adapter_workspace.sh"
adapter_resolve_workspace "$AGENT_DRIVE_ROOT_ARG" "verify_agent_drive_on_gate" || exit $?
adapter_require_agent_drive_root "verify_agent_drive_on_gate" || exit $?

# shellcheck source=../../../scripts/runtime/checked_mktemp.sh
source "${SIM_SCRIPTS}/runtime/checked_mktemp.sh"
# shellcheck source=../../../scripts/runtime/pid_guard.sh
source "${SIM_SCRIPTS}/runtime/pid_guard.sh"

TMP_BASE="${TMPDIR:-/tmp}"
OWN_BUILD_DIR=0
OWNED_SENTINEL=".gazebo_on_gate_owned"
LOCK_NAME=".gazebo_on_gate.lock"
if [ -z "$BUILD_DIR" ]; then
    checked_mktemp -d -p "$TMP_BASE" gazebo_on_gate_build.XXXXXX || exit 1
    BUILD_DIR="$CHECKED_MKTEMP_PATH"
    OWN_BUILD_DIR=1
    exec 9>"${BUILD_DIR}/${LOCK_NAME}"
    if ! flock -n 9; then
        OWN_BUILD_DIR=0
        echo "[verify_agent_drive_on_gate] REFUSED: --build-dir '${BUILD_DIR}' is locked by another active run" >&2
        exit 2
    fi
    touch "${BUILD_DIR}/${OWNED_SENTINEL}"
else
    mkdir -p "$(dirname "$BUILD_DIR")"
    if mkdir "$BUILD_DIR" 2>/dev/null; then
        OWN_BUILD_DIR=1
        exec 9>"${BUILD_DIR}/${LOCK_NAME}"
        if ! flock -n 9; then
            OWN_BUILD_DIR=0
            echo "[verify_agent_drive_on_gate] REFUSED: --build-dir '${BUILD_DIR}' is locked by another active run" >&2
            exit 2
        fi
        touch "${BUILD_DIR}/${OWNED_SENTINEL}"
    else
        if [ ! -d "$BUILD_DIR" ] || [ ! -f "${BUILD_DIR}/${OWNED_SENTINEL}" ]; then
            echo "[verify_agent_drive_on_gate] REFUSED: --build-dir '${BUILD_DIR}' already exists and is not owned by this gate (missing ${OWNED_SENTINEL}); refusing to overwrite an existing build cache" >&2
            exit 2
        fi
        exec 9>"${BUILD_DIR}/${LOCK_NAME}"
        if ! flock -n 9; then
            OWN_BUILD_DIR=0
            echo "[verify_agent_drive_on_gate] REFUSED: --build-dir '${BUILD_DIR}' is locked by another active run" >&2
            exit 2
        fi
    fi
fi

checked_mktemp -d -p "$TMP_BASE" gazebo_on_gate_pty.XXXXXX || exit 1
PTY_DIR="$CHECKED_MKTEMP_PATH"
chmod 0700 "$PTY_DIR"

BRIDGE_PID=""
SIGNAL_RC=0

on_sigint() { SIGNAL_RC=130; exit 130; }
on_sigterm() { SIGNAL_RC=143; exit 143; }

cleanup() {
    local rc=$?
    trap - EXIT INT TERM
    [ "$SIGNAL_RC" -ne 0 ] && rc="$SIGNAL_RC"
    if [ -n "$BRIDGE_PID" ]; then
        stop_pid_if_cmdline_matches "$BRIDGE_PID" 20 "gazebo_serial_bridge" "$PTY_DIR"
        BRIDGE_PID=""
    fi
    rm -rf "$PTY_DIR"
    if [ "$OWN_BUILD_DIR" -eq 1 ] && [ "$KEEP_BUILD" -eq 0 ]; then
        rm -rf "$BUILD_DIR"
    fi
    exit "$rc"
}
trap on_sigint INT
trap on_sigterm TERM
trap cleanup EXIT

ROS_SETUP="${GAZEBO_SIM_ROS_SETUP:-/opt/ros/lyrical/setup.bash}"
EXTRA_CMAKE_ARGS=()
if [ ! -f "$ROS_SETUP" ]; then
    echo "GAZEBO_ON_GATE: ${ROS_SETUP} not present; configuring adapter-only (-DGAZEBO_SIM_BUILD_SIMULATOR=OFF)"
    EXTRA_CMAKE_ARGS+=(-DGAZEBO_SIM_BUILD_SIMULATOR=OFF)
fi
echo "GAZEBO_ON_GATE: configure source=${REPO_ROOT} build=${BUILD_DIR} jobs=${JOBS}"
CMAKE_SIM_FLAG="-DBUILD_ROS_GAZEBO_SIM=ON"
if grep -q 'option(BUILD_SIM_DEVICES' "${REPO_ROOT}/CMakeLists.txt" 2>/dev/null; then
    CMAKE_SIM_FLAG="-DBUILD_SIM_DEVICES=ON"
fi

nice -n 10 cmake -G Ninja -S "$REPO_ROOT" -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE=Release \
    "$CMAKE_SIM_FLAG" \
    "${EXTRA_CMAKE_ARGS[@]}" \
    -DBUILD_TESTS=ON \
    -DBUILD_WITH_DINKEY=OFF \
    -DBUILD_WITH_LICENSE_KEY=OFF

TARGETS=(
    test_gazebo_sim_link
    test_gazebo_sim_golden
    test_gazebo_serial_bridge
    test_gazebo_lidar_driver
    test_gazebo_imu_source
    test_gazebo_motor
    test_gazebo_arm_driver
    gazebo_serial_bridge
    gazebo_live_link_smoke
    gazebo_stop_bound_oracle
    test_imu_vendor_answers
    test_imu_source_rows
    test_imu_validate_profile
    test_lidar_math
    test_lidar_models
    test_factory_composition
    test_motor_backend
)

# Discover optional ON-mode seam targets registered in this tree (depth/web/app tests).
NINJA_TARGETS="$(ninja -C "$BUILD_DIR" -t targets all 2>/dev/null || true)"
if [ "$BUILD_SHIPPED_APPS" -eq 1 ]; then
    for app_target in agent_drive_web_live agent_drive_slam_only client_dev_mock; do
        if grep -q "^${app_target}:" <<<"$NINJA_TARGETS"; then
            TARGETS+=("$app_target")
        fi
    done
fi
for opt_target in test_gazebo_depth_sdk_camera test_imu_sources_json test_operator_sensor_fields test_config_refusal test_sim_imu_producer_orientation; do
    if grep -q "^${opt_target}:" <<<"$NINJA_TARGETS"; then
        TARGETS+=("$opt_target")
    fi
done

echo "GAZEBO_ON_GATE: build targets (${#TARGETS[@]}): ${TARGETS[*]}"
nice -n 10 cmake --build "$BUILD_DIR" --target "${TARGETS[@]}" -j "$JOBS"

echo "GAZEBO_ON_GATE: run ON-only seam + golden + ROS boundary ctests"
CTEST_REGEX='^(Gazebo|gazebo_sim_|ImuVendorAnswers|ImuSource|ImuValidate|LidarMath|LidarModels|FactoryComposition|MotorBackend|OperatorSensorFields|ConfigRefusal|SimImuProducer|ros_boundary_law|ros_boundary_binaries_law|gazebo_sim_fidelity_registers_law)'
if [ "$BUILD_SHIPPED_APPS" -eq 0 ]; then
    CTEST_REGEX='^(Gazebo|gazebo_sim_|ImuVendorAnswers|ImuSource|ImuValidate|LidarMath|LidarModels|FactoryComposition|MotorBackend|OperatorSensorFields|ConfigRefusal|SimImuProducer|ros_boundary_law|ros_boundary_binaries_law_selftest|gazebo_sim_fidelity_registers_law)'
fi
nice -n 10 ctest --test-dir "$BUILD_DIR" --output-on-failure --no-tests=error -j "$JOBS" -R "$CTEST_REGEX"

if [ -d "${BUILD_DIR}/drivers/sim_devices" ]; then
    CLIENT_BUILD_DIR="${BUILD_DIR}/drivers/sim_devices"
elif [ -d "${BUILD_DIR}/drivers/gazebo_sim_client" ]; then
    CLIENT_BUILD_DIR="${BUILD_DIR}/drivers/gazebo_sim_client"
else
    CLIENT_BUILD_DIR="${BUILD_DIR}/sim/robot-gz-sim/adapters/agent_drive"
fi

echo "GAZEBO_ON_GATE: verify zero ROS/Gazebo ELF linkage in Gazebo binaries (client_dir=${CLIENT_BUILD_DIR})"
python3 -B "${REPO_ROOT}/tools/verify/check_ros_boundary_binaries.py" \
    --expected-count 3 \
    --binary "${CLIENT_BUILD_DIR}/gazebo_serial_bridge" \
    --binary "${CLIENT_BUILD_DIR}/tests/gazebo_live_link_smoke" \
    --binary "${CLIENT_BUILD_DIR}/tests/gazebo_stop_bound_oracle"

if [ "$RUN_LIVE_SMOKE" -eq 1 ]; then
    echo "GAZEBO_ON_GATE: start shipped gazebo_serial_bridge (wt901 PTY) against live 127.0.0.1:26570"
    WT_PTY="${PTY_DIR}/wt901"
    ROBOT_MANIPULATOR_OBSERVE_ONLY=1 "${CLIENT_BUILD_DIR}/gazebo_serial_bridge" \
        --link-root "${PTY_DIR}/" \
        --device "wt901,tcp://127.0.0.1:26570,${WT_PTY}" \
        > "${PTY_DIR}/serial_bridge.log" 2>&1 &
    BRIDGE_PID=$!

    for _ in $(seq 1 50); do
        if [ -L "$WT_PTY" ]; then
            break
        fi
        if [ ! -d "/proc/${BRIDGE_PID}" ]; then
            echo "[verify_agent_drive_on_gate] FAIL: gazebo_serial_bridge exited early:" >&2
            cat "${PTY_DIR}/serial_bridge.log" >&2
            exit 1
        fi
        sleep 0.1
    done
    if [ ! -L "$WT_PTY" ]; then
        echo "[verify_agent_drive_on_gate] FAIL: wt901 PTY symlink did not appear" >&2
        cat "${PTY_DIR}/serial_bridge.log" >&2
        exit 1
    fi

    echo "GAZEBO_ON_GATE: run gazebo_live_link_smoke (GazeboLidarDriver + GazeboImuSource + GazeboMotorStack + real WT901 PTY)"
    ROBOT_MANIPULATOR_OBSERVE_ONLY=1 "${CLIENT_BUILD_DIR}/tests/gazebo_live_link_smoke" \
        --config-dir "${GAZEBO_DIR}/config/gazebo_generic" \
        --wt901-pty "$WT_PTY"
    cat "${PTY_DIR}/serial_bridge.log"
fi

echo "GAZEBO_ON_GATE: PASS"
