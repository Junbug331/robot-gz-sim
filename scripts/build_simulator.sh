#!/usr/bin/env bash
# Build the Gazebo Jetty plugins and ROS 2 Lyrical bridge of robot-gz-sim in a private subshell.
# Sources ROS_SETUP only inside this script so parent ROS-free CMake builds stay completely isolated.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
SRC_DIR="$(cd "${SCRIPT_DIR}/.." && pwd -P)"
BUILD_ROOT="${SRC_DIR}/build_simulator"
INSTALL_ROOT="${SRC_DIR}/install_simulator"
ROS_SETUP="/opt/ros/lyrical/setup.bash"
BUILD_TYPE="Release"
JOBS="$(nproc 2>/dev/null || echo 4)"
WITH_TESTS=0

usage() {
    cat <<'EOF'
Usage: build_simulator.sh [options]
  --source-dir <dir>    Path to robot-gz-sim root (default: parent of scripts/)
  --build-root <dir>    Build directory for policy, plugins, and ros2_ws
  --install-root <dir>  Install prefix root (plugins/ and ros2_ws/ subdirs)
  --ros-setup <file>    ROS 2 Lyrical setup.bash (default: /opt/ros/lyrical/setup.bash)
  --build-type <type>   CMake build type (default: Release)
  --jobs <N>            Parallel build jobs (default: nproc)
  --with-tests          Also run plugin ctest and ros2_ws colcon test
EOF
}

require_arg() {
    if [ "$#" -lt 2 ] || [ -z "$2" ]; then
        echo "[gazebo_sim] REFUSED: $1 requires a value" >&2
        usage >&2
        exit 2
    fi
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --source-dir)
            require_arg "$1" "${2:-}"; SRC_DIR="$2"; shift 2 ;;
        --build-root)
            require_arg "$1" "${2:-}"; BUILD_ROOT="$2"; shift 2 ;;
        --install-root)
            require_arg "$1" "${2:-}"; INSTALL_ROOT="$2"; shift 2 ;;
        --ros-setup)
            require_arg "$1" "${2:-}"; ROS_SETUP="$2"; shift 2 ;;
        --build-type)
            require_arg "$1" "${2:-}"; BUILD_TYPE="$2"; shift 2 ;;
        --jobs)
            require_arg "$1" "${2:-}"; JOBS="$2"; shift 2 ;;
        --with-tests)
            WITH_TESTS=1; shift ;;
        -h|--help)
            usage; exit 0 ;;
        *)
            echo "[gazebo_sim] REFUSED: unknown option '$1'" >&2
            usage >&2
            exit 2 ;;
    esac
done

if [ ! -f "$ROS_SETUP" ] || [ ! -r "$ROS_SETUP" ]; then
    echo "[gazebo_sim] REFUSED: ROS 2 setup script not readable: ${ROS_SETUP}" >&2
    exit 2
fi

mkdir -p "$BUILD_ROOT" "$INSTALL_ROOT"

# ROS setup.bash references optional shell variables that may be unset under set -u.
set +u
# shellcheck source=/dev/null
source "$ROS_SETUP"
set -u

for tool in cmake ninja colcon; do
    if ! command -v "$tool" >/dev/null 2>&1; then
        echo "[gazebo_sim] REFUSED: required build tool '${tool}' not found in PATH after sourcing ${ROS_SETUP}" >&2
        exit 2
    fi
done

BUILD_TESTING_FLAG="OFF"
if [ "$WITH_TESTS" -eq 1 ]; then
    BUILD_TESTING_FLAG="ON"
fi

echo "[gazebo_sim] Step 1/3: configure & install policy -> ${INSTALL_ROOT}/plugins"
cmake -G Ninja -S "${SRC_DIR}/policy" -B "${BUILD_ROOT}/policy" \
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
    -DCMAKE_INSTALL_PREFIX="${INSTALL_ROOT}/plugins"
cmake --install "${BUILD_ROOT}/policy"

echo "[gazebo_sim] Step 2/3: build & install Gazebo Jetty plugins -> ${INSTALL_ROOT}/plugins"
CMAKE_PREFIX_PATH="${INSTALL_ROOT}/plugins:${CMAKE_PREFIX_PATH:-}" \
cmake -G Ninja -S "${SRC_DIR}/plugins" -B "${BUILD_ROOT}/plugins" \
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
    -DBUILD_TESTING="${BUILD_TESTING_FLAG}" \
    -DCMAKE_INSTALL_PREFIX="${INSTALL_ROOT}/plugins"
cmake --build "${BUILD_ROOT}/plugins" -j "${JOBS}"
if [ "$WITH_TESTS" -eq 1 ]; then
    ctest --test-dir "${BUILD_ROOT}/plugins" --output-on-failure --no-tests=error
fi
cmake --install "${BUILD_ROOT}/plugins"

echo "[gazebo_sim] Step 3/3: build ROS 2 bridge workspace -> ${INSTALL_ROOT}/ros2_ws"
mkdir -p "${BUILD_ROOT}/colcon_log"
COLCON_LOG_PATH="${BUILD_ROOT}/colcon_log" \
CMAKE_PREFIX_PATH="${INSTALL_ROOT}/plugins:${CMAKE_PREFIX_PATH:-}" \
CMAKE_BUILD_PARALLEL_LEVEL="${JOBS}" \
colcon build \
    --base-paths "${SRC_DIR}/ros2_ws/src" \
    --build-base "${BUILD_ROOT}/ros2_ws" \
    --install-base "${INSTALL_ROOT}/ros2_ws" \
    --merge-install \
    --executor sequential \
    --cmake-args "-DCMAKE_BUILD_TYPE=${BUILD_TYPE}" "-DBUILD_TESTING=${BUILD_TESTING_FLAG}"

if [ "$WITH_TESTS" -eq 1 ]; then
    COLCON_LOG_PATH="${BUILD_ROOT}/colcon_log" \
    GZS1_GOLDEN_FRAMES_JSON="${SRC_DIR}/cpp/tests/golden_frames.json" \
    colcon test \
        --base-paths "${SRC_DIR}/ros2_ws/src" \
        --build-base "${BUILD_ROOT}/ros2_ws" \
        --install-base "${INSTALL_ROOT}/ros2_ws" \
        --merge-install \
        --return-code-on-test-failure \
        --event-handlers console_direct+
fi

echo "[gazebo_sim] OK: plugins=${INSTALL_ROOT}/plugins/lib ros2_setup=${INSTALL_ROOT}/ros2_ws/setup.bash"
