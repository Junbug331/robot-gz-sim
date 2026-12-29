#!/usr/bin/env bash
# Unified one-command launcher for a Gazebo Jetty robot + hardware-mode agent_drive_web_live
# (or first-class --manual 2-terminal workflow).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -d "${SCRIPT_DIR}/lib" ]; then
    LIB_DIR="${SCRIPT_DIR}/lib"
else
    LIB_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)/lib"
fi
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
                echo "[${caller}] REFUSED: invalid joystick device path '${dev}'" >&2; return 2 ;;
        esac
        if [[ "$dev" =~ ^/dev/input/(js|event)[0-9]+$ ]]; then return 0; fi
        if [[ "$dev" =~ ^/dev/input/(by-id|by-path)/([A-Za-z0-9._:+-]+)$ ]]; then
            local leaf="${BASH_REMATCH[2]}"
            if [ "$leaf" != "." ] && [ "$leaf" != ".." ] && [[ "$leaf" != *..* ]]; then return 0; fi
        fi
        echo "[${caller}] REFUSED: invalid joystick device path '${dev}'" >&2
        return 2
    }
fi

# shellcheck source=./lib/args.sh
source "${LIB_DIR}/args.sh"
# shellcheck source=./lib/staging.sh
source "${LIB_DIR}/staging.sh"
# shellcheck source=./lib/manual_mode.sh
source "${LIB_DIR}/manual_mode.sh"

init_robot_defaults
parse_robot_args "$@"

adapter_resolve_workspace "$AGENT_DRIVE_ROOT_ARG" "run_gazebo_robot" || exit $?
# shellcheck source=../../../scripts/runtime/checked_mktemp.sh
source "${SIM_SCRIPTS}/runtime/checked_mktemp.sh"
# shellcheck source=../../../scripts/runtime/pid_guard.sh
source "${SIM_SCRIPTS}/runtime/pid_guard.sh"

validate_robot_args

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
    if [ "$SIGNAL_RC" -ne 0 ]; then rc="$SIGNAL_RC"; fi
    if [ "$MANUAL_MODE" -eq 1 ] && [ "$SAVE_CONFIG_BACK" -eq 1 ]; then
        save_back_modified_config || true
    fi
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
    if [ -n "$RUN_DIR" ] && [ -d "$RUN_DIR" ]; then rm -rf "$RUN_DIR"; fi
    if [ -n "$LOG_DIR" ] && [ -d "$LOG_DIR" ] && [ "$DRY_RUN" -eq 0 ]; then
        local log_size="" log_note=""
        log_size="$(du -sh "$LOG_DIR" 2>/dev/null || true)"
        log_size="${log_size%%[[:space:]]*}"
        if [ -n "$AUTO_LOG_PARENT" ]; then
            log_note="; retention covers the current run and 9 inactive marked folders"
        fi
        echo "[run_gazebo_robot] Logs preserved in: ${LOG_DIR} (${log_size:-unknown}${log_note})" >&2
    fi
    exit "$rc"
}
trap on_sigint INT
trap on_sigterm TERM
trap on_sighup HUP
trap cleanup EXIT

setup_run_and_log_dirs
stage_profile_and_tools
check_web_binary_sim_plugins
resolve_and_stage_world_and_map
if [ "$MANUAL_MODE" -eq 1 ]; then
    snapshot_staged_config_checksums
fi
assemble_sim_cmd

if [ "$DRY_RUN" -eq 1 ]; then
    "${SIM_CMD[@]}"
    ROBOT_JOYSTICK_SUMMARY="joystick=off"
    if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
        ROBOT_JOYSTICK_SUMMARY="joystick=on joystick_device=${JOYSTICK_DEVICE}"
    fi
    _container_label="${AGENT_CONTAINER:-$WEB_LAUNCH_MODE}"
    if [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
        _container_label="ephemeral:${WEB_IMAGE}"
    elif [ "$MANUAL_MODE" -eq 1 ]; then
        _container_label="manual:${MANUAL_DEV_CONTAINER:-host}"
    fi
    echo "DRY_RUN_ROBOT: PASS robot=${ROBOT_STEM} world=${EFFECTIVE_WORLD} cart=${CART_PRESET} caster_z_offset=${CASTER_Z_OFFSET} cp=${CP_STATE} map_sha256=${MAP_SHA256} port=${WEB_PORT} container=${_container_label} web_mode=${WEB_LAUNCH_MODE} manual=${MANUAL_MODE} save_config_back=${SAVE_CONFIG_BACK} can_lift_deck=${CAN_LIFT_DECK} enable_depth=${ENABLE_DEPTH} depth_mode=${DEPTH_MODE} enable_sim_clock=${ENABLE_SIM_CLOCK} enable_worker_track=${ENABLE_WORKER_TRACK} enable_io_board=${ENABLE_IO_BOARD} slot=${SIM_SLOT} camera_endpoint=${GAZEBO_CAMERA_CONTROL_ENDPOINT} cpuset=${WEB_CPUSET_CPUS:-none} log_dir=${LOG_DIR:-auto} binary=${WEB_BIN:-none} ${ROBOT_JOYSTICK_SUMMARY} enable_blob_tracker=${ENABLE_BLOB_TRACKER} fusion_mode=${FUSION_MODE} build_blob_map=${BUILD_BLOB_MAP}"
    if [ "$NEED_WEB" -eq 1 ]; then
        if [ "$CAN_LIFT_DECK" -eq 1 ] || [ "${WEB_NETWORK:-host}" = "closed" ]; then
            echo "DRY_RUN_WEB_URL: http://127.0.0.1:${WEB_PORT} (loopback relay into isolated simulator container)"
        else
            echo "DRY_RUN_WEB_URL: http://127.0.0.1:${WEB_PORT} (note: web_live binds 0.0.0.0:${WEB_PORT})"
        fi
    elif [ "$MANUAL_MODE" -eq 1 ]; then
        echo "DRY_RUN_MANUAL: env_sh=${RUN_DIR}/env.sh config=${RUN_DIR}/profile/main.yaml tools=${RUN_DIR}/tools map=${MAP_FILE} port=${WEB_PORT}"
    fi
    exit 0
fi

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

if [ "$MANUAL_MODE" -eq 1 ]; then
    run_manual_mode_session
fi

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

LOG_ENV_ARGS=(
    -e "AGENT_DRIVE_RUNTIME_ERRORS_DIR=${CONT_LOG_DIR}/runtime_errors"
    -e "AGENT_DRIVE_GAZEBO_CAMERA_ENDPOINT=${GAZEBO_CAMERA_CONTROL_ENDPOINT}"
    -e "${ARM_INTERLOCK_KEY}=1"
    -e "OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}"
    -e "OMP_WAIT_POLICY=${OMP_WAIT_POLICY:-passive}"
)
for _log_key in "${LOG_SAVE_KEYS[@]}"; do
    if [ -n "${!_log_key:-}" ]; then
        LOG_ENV_ARGS+=(-e "${_log_key}=${!_log_key}")
    fi
done

echo "[run_gazebo_robot] Starting agent_drive_web_live (hardware mode, mode=${WEB_LAUNCH_MODE}, cp=${CP_STATE}, port=${WEB_PORT}, binary=${WEB_BIN})..."
if [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
    parse_gazebo_meta "${RUN_DIR}/gazebo.meta"
    WEB_NET_ARG=(--network host)
    if [ "$CAN_LIFT_DECK" -eq 1 ] || [ "${WEB_NETWORK:-host}" = "closed" ]; then
        if ! [[ "$META_CONTAINER_ID" =~ ^[0-9a-f]{12,64}$ ]]; then
            echo "[run_gazebo_robot] FATAL: missing simulator container_id in ${RUN_DIR}/gazebo.meta for closed web network" >&2
            exit 1
        fi
        WEB_NET_ARG=(--network "container:${META_CONTAINER_ID}")
    fi
    WEB_CID_FILE="${RUN_DIR}/web.cid"
    WEB_REAL_BIN="$(realpath -e -- "$WEB_BIN")"
    WEB_EXTRA_MOUNTS=()
    append_ephemeral_web_binary_mounts WEB_EXTRA_MOUNTS "$WEB_REAL_BIN" "$AGENT_DRIVE_ROOT"
    CONT_WEB_BIN="/run/agent_drive_web_live"
    WEB_FRONTEND_ARGS=()
    if [ -d "${AGENT_DRIVE_ROOT}/web/frontend" ]; then
        WEB_FRONTEND_ARGS=(--frontend-dir=/opt/agent_drive/web/frontend)
    fi
    WEB_JOYSTICK_ARGS=()
    if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
        append_joystick_docker_args WEB_JOYSTICK_ARGS "$JOYSTICK_DEVICE"
    fi
    WEB_DOCKER_EXTRA_ARGS=()
    if [ -n "$WEB_CPUSET_CPUS" ]; then
        WEB_DOCKER_EXTRA_ARGS+=(--cpuset-cpus "$WEB_CPUSET_CPUS")
    fi
    if [ "${#WEB_DOCKER_LABELS[@]}" -gt 0 ]; then
        for _web_lbl in "${WEB_DOCKER_LABELS[@]}"; do
            WEB_DOCKER_EXTRA_ARGS+=(--label "$_web_lbl")
        done
    fi
    WEB_WATCHDOG_PID="$(start_ephemeral_web_watchdog "$$" "$WEB_CID_FILE")"
    docker run --rm --pull=never --cidfile "$WEB_CID_FILE" \
        "${WEB_NET_ARG[@]}" \
        --cap-drop ALL --security-opt no-new-privileges:true --user "$(id -u):$(id -g)" \
        "${WEB_DOCKER_EXTRA_ARGS[@]}" \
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
            echo "[run_gazebo_robot] WARN: --joystick requested, but container '${AGENT_CONTAINER}' has no /dev/input mount" >&2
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
        export AGENT_DRIVE_GAZEBO_CAMERA_ENDPOINT="${GAZEBO_CAMERA_CONTROL_ENDPOINT}"
        export "${ARM_INTERLOCK_KEY}=1"
        export OMP_NUM_THREADS="${OMP_NUM_THREADS:-4}"
        export OMP_WAIT_POLICY="${OMP_WAIT_POLICY:-passive}"
        for _log_key in "${LOG_SAVE_KEYS[@]}"; do
            if [ -n "${!_log_key:-}" ]; then export "${_log_key}=${!_log_key}"; fi
        done
        export AGENT_DRIVE_TOOLS_DIR="${RUN_DIR}/tools"
        exec "$WEB_BIN" "${RUN_DIR}/profile/main.yaml" --port="$WEB_PORT"
    ) >"$WEB_LOG" 2>&1 &
    WEB_PID=$!
fi

wait_for_web_and_robot "$WEB_PORT" "$TIMEOUT_S" "$WEB_PID" "$SIM_PID" "$WEB_LOG" "$GAZEBO_LOG" || exit 1
python3 -B "${SCRIPT_DIR}/check_boot_footprint.py" \
    --web-log "$WEB_LOG" \
    --profile "${RUN_DIR}/profile/main.yaml" || exit 1
preselect_deterministic_map "$WEB_PORT" "$MAP_FILE" || exit 1
if [ "$NODES_STAGED" -eq 1 ]; then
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
        if resp.status != 200 or json.loads(body).get("ok") is not True:
            print(f"[run_gazebo_robot] FATAL: map preview refused for {map_stem}: {body}", file=sys.stderr)
            sys.exit(1)
except Exception as exc:
    print(f"[run_gazebo_robot] FATAL: map preview failed for {map_stem}: {exc}", file=sys.stderr)
    sys.exit(1)
PY
fi

LOG_LIMIT_NOTE=""
if [ -n "$AUTO_LOG_PARENT" ]; then
    LOG_LIMIT_NOTE="; retention covers the current run and 9 inactive marked folders"
fi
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
    RGR_LINKS_LINE="  RGR Fleet Links:     node=127.0.0.1:$((5610 + SIM_SLOT * 100))  action=127.0.0.1:$((5611 + SIM_SLOT * 100)) (loopback relay)"
elif [ "${WEB_NETWORK:-host}" = "closed" ]; then
    WEB_UI_LINE="http://127.0.0.1:${WEB_PORT} (loopback relay into --network container:${META_CONTAINER_ID})"
    RGR_LINKS_LINE="  RGR Fleet Links:     node=127.0.0.1:$((5610 + SIM_SLOT * 100))  action=127.0.0.1:$((5611 + SIM_SLOT * 100))"
else
    WEB_UI_LINE="http://127.0.0.1:${WEB_PORT} (WARNING: web_live listens on 0.0.0.0:${WEB_PORT} on all host interfaces)"
    RGR_LINKS_LINE="  RGR Fleet Links:     node=127.0.0.1:$((5610 + SIM_SLOT * 100))  action=127.0.0.1:$((5611 + SIM_SLOT * 100))"
fi
cat <<EOF
========================================================================
GAZEBO_ROBOT_RUNNING
  Robot:               ${ROBOT_STEM} (hardware mode: simulation_enabled=false; wheel link connected)
  Profile Source:      ${STAGED_AGENT_DRIVE_ROOT:-none} (rev=${STAGED_AGENT_DRIVE_REV:-unknown}, via=${STAGED_AGENT_DRIVE_RESOLUTION:-unknown})
  World / Cart:        ${MAP_STEM} (cart=${CART_PRESET}, caster_z_offset=${CASTER_Z_OFFSET} m)
  Collision Prev:      ${CP_STATE}
  Web Runtime:         ${WEB_RUNTIME_DESC}
  Simulator Speed:     ${LOG_DIR}/sim_speed.log
  Deterministic Map:   ${MAP_FILE} (sha256=${MAP_SHA256})
  Web UI:              ${WEB_UI_LINE}
${RGR_LINKS_LINE}
  SSH forward hint:    ssh -X -L ${WEB_PORT}:127.0.0.1:${WEB_PORT} ${USER:-rovi}@${HOST_NAME}
  Surviving Logs:      ${LOG_DIR}/ (gazebo.log, web_live.log, agent_drive_logs/${LOG_LIMIT_NOTE})
  Stop cleanly:        Press Ctrl+C
========================================================================
EOF

if [ -n "$READY_FILE" ]; then
    printf 'READY port=%s robot=%s world=%s cart=%s cp=%s map_sha256=%s agent_drive_root=%s agent_drive_rev=%s log_dir=%s run_dir=%s cont_run_dir=%s\n' \
        "$WEB_PORT" "$ROBOT_STEM" "$MAP_STEM" "$CART_PRESET" "$CP_STATE" "$MAP_SHA256" \
        "${STAGED_AGENT_DRIVE_ROOT:-none}" "${STAGED_AGENT_DRIVE_REV:-unknown}" \
        "$LOG_DIR" "$RUN_DIR" "$CONT_RUN_DIR" \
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
