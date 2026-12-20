#!/usr/bin/env bash
# Unified launcher for the isolated Gazebo Jetty simulator (--network=none + loopback UDS relay).
# Modes: --headless (default), --gui (real display local or ssh -X), --gui-virtual (in-container Xvfb proof only).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUNTIME_DIR="${SCRIPT_DIR}/runtime"
CHECKS_DIR="${SCRIPT_DIR}/checks"
SIM_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
if [ -d "${SCRIPT_DIR}/lib" ]; then
    LIB_DIR="${SCRIPT_DIR}/lib"
else
    LIB_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)/lib"
fi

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

# shellcheck source=./lib/args.sh
source "${LIB_DIR}/args.sh"
# shellcheck source=./lib/preflight.sh
source "${LIB_DIR}/preflight.sh"
# shellcheck source=./lib/docker_run.sh
source "${LIB_DIR}/docker_run.sh"
# shellcheck source=./lib/lifecycle.sh
source "${LIB_DIR}/lifecycle.sh"

init_sim_defaults
parse_sim_args "$@"

MODULE_VERSION="$(read_module_version)"
handle_sim_query_cli

validate_sim_args
validate_model_or_fleet
resolve_world_paths
check_docker_and_image
check_world_primitives_guard
check_actor_spawn_clearance_guard
run_gpu_preflight_guard
resolve_gpu_sensor_modes
check_target_ports

# Per-run ephemeral 0700 socket folder (and optional per-run 0600 Xauth file).
TMP_BASE="${TMPDIR:-/tmp}"
checked_mktemp -d -p "$TMP_BASE" gazebo_sim_uds.XXXXXX || exit 1
UDS_DIR="$CHECKED_MKTEMP_PATH"
chmod 0700 "$UDS_DIR"

XAUTH_DIR=""
XAUTH_FILE=""
RUN_ID="${RUN_ID_ARG:-${UDS_DIR##*.}_${$}}"
CONTAINER_NAME="gazebo_sim_${$}_$(date +%s)"
if [ "$SIM_SLOT" -gt 0 ]; then
    CONTAINER_NAME="${CONTAINER_NAME}_s${SIM_SLOT}"
fi
CONTAINER_ID=""
CONTAINER_STARTED=0
CONTROL_DIR=""
HOST_RELAY_PID=""
X11_RELAY_PID=""
DOCKER_WAIT_PID=""
RELAY_PIDS=()
SIGNAL_RC=0

on_sighup() { SIGNAL_RC=129; exit 129; }

trap on_sigint INT
trap on_sigterm TERM
trap on_sighup HUP
trap 'CONTAINER_LOG=""; exit 143' USR1
trap cleanup EXIT

prepare_gui_display_args
assemble_docker_run_args
build_host_relay_cmds

if [ "$DRY_RUN" -eq 1 ]; then
    print_dry_run_summary
    exit 0
fi

if [ -n "$PARENT_PID" ]; then
    watch_sim_parent "$PARENT_PID" "$$" "$RUN_ID" &
    WATCH_PID=$!
elif [ ! -t 0 ] && [ "${PPID:-1}" -gt 1 ] && [ "${GAZEBO_SIM_NO_PPID_WATCH:-0}" != "1" ]; then
    watch_sim_parent "$PPID" "$$" "$RUN_ID" &
    WATCH_PID=$!
fi

start_sim_container_and_relays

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
