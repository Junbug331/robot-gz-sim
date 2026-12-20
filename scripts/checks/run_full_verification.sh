#!/usr/bin/env bash
# Unified single-command verification entrypoint for robot-gz-sim.
#
# Runs (fail-closed):
#   1. Shell syntax checks (bash -n) on core scripts, docker scripts, and discovered adapter scripts.
#   2. Host Python unit & contract test suites (scripts/tests + discovered adapters/*/tests).
#   3. Discovered adapter profile parity checks (adapters/*/scripts/check_adapter_profile_parity.py).
#   4. Optional (--image <tag>) bounded in-container binary/plugin/asset sanity check.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"

SKIP_HOST=0
IMAGE=""
DOCKER_TIMEOUT_S="${GAZEBO_SIM_DOCKER_TIMEOUT_S:-30}"
VERBOSE=0

usage() {
    cat <<'EOF'
Usage: run_full_verification.sh [OPTIONS]

Run the full robot-gz-sim verification suite (shell syntax, host Python unit/contract
tests, discovered adapter parity checks, and optional bounded container image checks).

Options:
  --skip-host          Skip host shell/Python/adapter checks (requires --image).
  --image <tag>        Also verify a built Docker image (plugins, libjpeg, assets, wire codec).
  --timeout-s <N>      Timeout in seconds for the bounded --image probe (default: 30).
  --verbose            Show verbose unittest output.
  -h, --help           Show this help text and exit.
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --skip-host) SKIP_HOST=1; shift ;;
        --image)
            [ $# -ge 2 ] || { echo "[verify] ERROR: --image requires a value" >&2; exit 2; }
            IMAGE="$2"; shift 2 ;;
        --timeout-s)
            [ $# -ge 2 ] || { echo "[verify] ERROR: --timeout-s requires a value" >&2; exit 2; }
            DOCKER_TIMEOUT_S="$2"; shift 2 ;;
        --verbose) VERBOSE=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "[verify] ERROR: unknown option '$1'" >&2; usage >&2; exit 2 ;;
    esac
done

if [ "$SKIP_HOST" -eq 1 ] && [ -z "$IMAGE" ]; then
    echo "[verify] ERROR: --skip-host requires --image <tag>" >&2
    exit 2
fi
if ! [[ "$DOCKER_TIMEOUT_S" =~ ^[1-9][0-9]*$ ]]; then
    echo "[verify] ERROR: --timeout-s must be a positive integer (got '${DOCKER_TIMEOUT_S}')" >&2
    exit 2
fi

PASS_STAGES=()
FAIL_STAGES=()

run_stage() {
    local label="$1"
    shift
    echo "=== [verify] ${label} ==="
    if "$@"; then
        PASS_STAGES+=("$label")
    else
        FAIL_STAGES+=("$label")
        echo "[verify] FAILED: ${label}" >&2
    fi
}

check_shell_syntax() {
    local -a sh_files=()
    local f
    while IFS= read -r f; do
        [ -n "$f" ] && sh_files+=("$f")
    done < <(find "${REPO_ROOT}/scripts" "${REPO_ROOT}/docker" -maxdepth 3 -type f -name '*.sh' | sort)
    if [ -d "${REPO_ROOT}/adapters" ]; then
        while IFS= read -r f; do
            [ -n "$f" ] && sh_files+=("$f")
        done < <(find "${REPO_ROOT}/adapters" -maxdepth 4 -type f -name '*.sh' | sort)
    fi
    if [ "${#sh_files[@]}" -eq 0 ]; then
        echo "[verify] ERROR: no shell scripts discovered" >&2
        return 1
    fi
    for f in "${sh_files[@]}"; do
        bash -n "$f"
    done
    echo "SHELL_SYNTAX: PASS (${#sh_files[@]} scripts)"
}

check_host_python_tests() {
    local py_verbose=()
    [ "$VERBOSE" -eq 1 ] && py_verbose=(-v)

    local -a test_files=()
    local f base rel
    while IFS= read -r f; do
        [ -n "$f" ] || continue
        base="$(basename -- "$f")"
        # test_stop_bound.py requires the compiled C++ oracle binary inside the container
        # unless GAZEBO_STOP_BOUND_ORACLE is explicitly exported on the host.
        if [ "$base" = "test_stop_bound.py" ] && [ -z "${GAZEBO_STOP_BOUND_ORACLE:-}" ]; then
            continue
        fi
        rel="${f#"${REPO_ROOT}/"}"
        test_files+=("$rel")
    done < <(find "${REPO_ROOT}/scripts/tests" -maxdepth 1 -type f -name 'test_*.py' | sort)

    if [ -d "${REPO_ROOT}/adapters" ]; then
        while IFS= read -r f; do
            [ -n "$f" ] || continue
            rel="${f#"${REPO_ROOT}/"}"
            test_files+=("$rel")
        done < <(find "${REPO_ROOT}/adapters" -path '*/tests/test_*.py' -type f | sort)
    fi

    if [ "${#test_files[@]}" -eq 0 ]; then
        echo "[verify] ERROR: no Python test files discovered" >&2
        return 1
    fi
    echo "[verify] running ${#test_files[@]} Python test modules..."
    (cd "$REPO_ROOT" && python3 -B -m unittest "${py_verbose[@]}" "${test_files[@]}")
}

check_adapter_parity() {
    local -a checkers=()
    local c
    if [ -d "${REPO_ROOT}/adapters" ]; then
        while IFS= read -r c; do
            [ -n "$c" ] && checkers+=("$c")
        done < <(find "${REPO_ROOT}/adapters" -path '*/scripts/check_adapter_profile_parity.py' -type f | sort)
    fi
    if [ "${#checkers[@]}" -eq 0 ]; then
        echo "ADAPTER_PARITY: SKIP (no adapter parity checker discovered)"
        return 0
    fi
    for c in "${checkers[@]}"; do
        python3 -B "$c"
    done
}

check_container_image() {
    if ! command -v docker >/dev/null 2>&1; then
        echo "[verify] ERROR: docker CLI not found for --image '${IMAGE}'" >&2
        return 1
    fi
    local cname="gz_verify_img_$$_$(date +%s)"
    local -a dcmd=(
        docker run --rm --pull=never --network=none
        --name "$cname"
        --label "buildpool_run=${BUILDPOOL_SIM_RUN_ID:-verify_img}"
        "$IMAGE"
        bash -lc '
set -euo pipefail
for so in libDiffDriveFidelityPlugin.so libSweptLidarPlugin.so libFisheyeCameraPlugin.so libDepthCameraPlugin.so libContactMonitorPlugin.so; do
    test -f "/opt/gazebo_sim_install/lib/${so}" || { echo "MISSING_SO: ${so}" >&2; exit 1; }
done
ldd /opt/gazebo_sim_ws/install/lib/gazebo_sim_bridge/gazebo_sim_link_bridge_node | grep -q "libjpeg\.so" || { echo "MISSING_LIBJPEG" >&2; exit 1; }
test -x /opt/gazebo_sim_ws/install/lib/gazebo_sim_bridge/gazebo_sim_link_bridge_node
test -x /opt/gazebo_sim_ws/install/lib/gazebo_sim_bridge/ros2_standard_adapter_node
test -x /opt/gazebo_sim_ws/install/lib/gazebo_sim_bridge/imu_noise_delay_node
if [ -d /opt/gazebo_sim/worlds/docking ]; then
    pcd_count="$(find /opt/gazebo_sim/worlds/docking -name "*.pcd" | wc -l)"
    [ "$pcd_count" -eq 0 ] || { echo "UNEXPECTED_DOCKING_PCD: ${pcd_count}" >&2; exit 1; }
fi
if [ -f /opt/gazebo_sim/models/model_fingerprints.sha256 ]; then
    (cd /opt/gazebo_sim/models && sha256sum -c model_fingerprints.sha256 >/dev/null)
fi
echo "IMAGE_SANITY: PASS image_plugins=5 ros2_nodes=3 docking_pcd=0"
'
    )
    local rc=0
    set +e
    timeout --kill-after=5s "${DOCKER_TIMEOUT_S}s" "${dcmd[@]}"
    rc=$?
    set -e
    if [ "$rc" -eq 124 ] || [ "$rc" -eq 137 ]; then
        timeout 5 docker rm -f "$cname" >/dev/null 2>&1 || true
        echo "SIM_FAIL[DOCKER_RUN_TIMEOUT]: image verification timed out after ${DOCKER_TIMEOUT_S}s for ${IMAGE}" >&2
        return 124
    fi
    return "$rc"
}

if [ "$SKIP_HOST" -eq 0 ]; then
    run_stage "shell_syntax" check_shell_syntax
    run_stage "host_python_tests" check_host_python_tests
    run_stage "adapter_profile_parity" check_adapter_parity
fi

if [ -n "$IMAGE" ]; then
    run_stage "container_image_sanity" check_container_image
fi

echo "=== [verify] SUMMARY: passed=${#PASS_STAGES[@]} failed=${#FAIL_STAGES[@]} ==="
if [ "${#FAIL_STAGES[@]}" -gt 0 ]; then
    echo "[verify] FAILED STAGES: ${FAIL_STAGES[*]}" >&2
    exit 1
fi
echo "FULL_VERIFICATION: PASS"
