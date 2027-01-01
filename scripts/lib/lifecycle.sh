# Container startup, relay synchronization, checks, and signal-safe cleanup for run_gazebo_sim.sh.
# Sourced under set -euo pipefail; not directly executable.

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

graceful_stop_bridge_and_wait_health() {
    [[ "$CONTAINER_ID" =~ ^[0-9a-f]{12,64}$ ]] || return 0
    [ "${TRANSPORT_MODE:-gzs1}" != "ros2" ] || return 0
    local running
    running="$(timeout 2 docker inspect -f '{{.State.Running}}' "$CONTAINER_ID" 2>/dev/null || echo false)"
    [ "$running" = "true" ] || return 0
    # Send SIGINT cleanly to gazebo_sim_link_bridge so its destructor emits the
    # kGzs1HeaderFlagSimShutdown clock frame and flushes SIM_RUN_HEALTH: OK|VOID
    # before container logs are captured and the container is removed.
    timeout 2 docker exec "$CONTAINER_ID" pkill -INT -f gazebo_sim_link_bridge >/dev/null 2>&1 || return 0
    local _i
    for _i in $(seq 1 30); do
        if timeout 2 docker logs --tail 25 "$CONTAINER_ID" 2>&1 | grep -q 'SIM_RUN_HEALTH:'; then
            return 0
        fi
        if ! timeout 2 docker exec "$CONTAINER_ID" pgrep -f gazebo_sim_link_bridge >/dev/null 2>&1; then
            sleep 0.1
            return 0
        fi
        sleep 0.1
    done
    return 0
}

cleanup() {
    local rc=$?
    trap - EXIT
    trap '' INT TERM USR1
    if [ -n "$RUN_META_FILE" ]; then : > "${RUN_META_FILE}.stopping"; fi
    if [ "$SIGNAL_RC" -ne 0 ]; then rc="$SIGNAL_RC"; fi
    if [ -n "$WATCH_PID" ]; then
        kill "$WATCH_PID" 2>/dev/null || true
        wait "$WATCH_PID" 2>/dev/null || true
    fi
    if [ -n "$DOCKER_WAIT_PID" ]; then
        kill "$DOCKER_WAIT_PID" 2>/dev/null || true
        wait "$DOCKER_WAIT_PID" 2>/dev/null || true
    fi
    graceful_stop_bridge_and_wait_health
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
    if [ -n "$XAUTH_FILE" ] && [ -f "$XAUTH_FILE" ]; then rm -f "$XAUTH_FILE"; fi
    if [ -n "$XAUTH_DIR" ] && [ -d "$XAUTH_DIR" ]; then rm -rf "$XAUTH_DIR"; fi
    if [ -n "$UDS_DIR" ] && [ -d "$UDS_DIR" ]; then rm -rf "$UDS_DIR"; fi
    if [ -n "$CONTROL_DIR" ]; then rm -rf "$CONTROL_DIR"; fi
    exit "$rc"
}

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

write_run_meta() {
    [ -z "$RUN_META_FILE" ] && return 0
    {
        printf 'run_id=%s\ncontainer=%s\ncontainer_id=%s\nuds_dir=%s\nxauth_file=%s\nxauth_dir=%s\nhost_relay_pid=%s\nx11_relay_pid=%s\n' \
            "$RUN_ID" "$CONTAINER_NAME" "$CONTAINER_ID" "$UDS_DIR" "$XAUTH_FILE" "$XAUTH_DIR" \
            "$HOST_RELAY_PID" "$X11_RELAY_PID"
        printf 'realism=%s\nlidar_turn_seam=%s\n' "${REALISM_PRESET:-}" "${LIDAR_TURN_SEAM:-auto}"
        if [ -n "${NATIVE_LIDAR0_IPC:-}" ]; then
            printf 'native_lidar0_ipc=%s\n' "$NATIVE_LIDAR0_IPC"
        fi
        if [ -n "${NATIVE_LIDAR1_IPC:-}" ]; then
            printf 'native_lidar1_ipc=%s\n' "$NATIVE_LIDAR1_IPC"
        fi
        if [ -n "${CLOCK_PROVENANCE_JSON:-}" ]; then
            printf 'clock_provenance_json=%s\nclock_proof=%s\nclock_boot_id=%s\nclock_sim_time_ns=%s\nclock_receiver_time_ns=%s\n' \
                "$CLOCK_PROVENANCE_JSON" "${CLOCK_PROOF:-}" "${CLOCK_BOOT_ID:-}" "${CLOCK_SIM_TIME_NS:-}" "${CLOCK_RECEIVER_TIME_NS:-}"
        fi
    } > "${RUN_META_FILE}.tmp.$$"
    mv "${RUN_META_FILE}.tmp.$$" "$RUN_META_FILE"
}

start_sim_container_and_relays() {
    if [ "${#X11_HOST_RELAY_CMD[@]}" -gt 0 ]; then
        "${X11_HOST_RELAY_CMD[@]}" &
        X11_RELAY_PID=$!
        RELAY_PIDS+=("$X11_RELAY_PID")
        wait_host_relay_ready "${UDS_DIR}/x11_host_relay.ready" "$X11_RELAY_PID" "host X11 UDS relay"
    fi

    write_run_meta
    CONTAINER_STARTED=1
    local control_base="$TMP_BASE"
    if [ -n "$RUN_META_FILE" ]; then control_base="$(dirname -- "$RUN_META_FILE")"; fi
    checked_mktemp -d -p "$control_base" gazebo_sim_control.XXXXXX || exit 1
    CONTROL_DIR="$CHECKED_MKTEMP_PATH"
    local docker_err_file="${CONTROL_DIR}/docker_run.err"
    local docker_timeout_s="${GAZEBO_SIM_DOCKER_TIMEOUT_S:-30}"
    if ! [[ "$docker_timeout_s" =~ ^[1-9][0-9]*$ ]]; then
        docker_timeout_s=30
    fi
    local docker_rc=0
    set +e
    CONTAINER_ID="$(timeout --kill-after=5s "${docker_timeout_s}s" "${DOCKER_ARGS[@]}" 2>"$docker_err_file")"
    docker_rc=$?
    set -e
    if [ "$docker_rc" -eq 124 ] || [ "$docker_rc" -eq 137 ]; then
        timeout 5 docker rm -f "$CONTAINER_NAME" >/dev/null 2>&1 || true
        local host_tag
        host_tag="$(hostname 2>/dev/null || echo unknown)"
        echo "[run_gazebo_sim] FATAL: docker run -d timed out after ${docker_timeout_s}s on ${host_tag} (image=${IMAGE}, gpu=${RESOLVED_GPU}, container=${CONTAINER_NAME}); dockerd/containerd may be stalled (check 'docker ps -a' for Created containers)." >&2
        emit_sim_fail DOCKER_RUN_TIMEOUT "docker run -d timed out after ${docker_timeout_s}s on ${host_tag} (image=${IMAGE}, gpu=${RESOLVED_GPU})"
        exit 124
    fi
    if [ "$docker_rc" -ne 0 ]; then
        local docker_err gpu_cause
        docker_err="$(tr '\r\n' '  ' <"$docker_err_file" | sed 's/  */ /g; s/^ //; s/ $//')"
        if [ "$RESOLVED_GPU" = "nvidia" ] && [ "$MODE" != "gui-virtual" ]; then
            gpu_cause="$("${RUNTIME_DIR}/sim_gpu_preflight.sh" --image "$IMAGE" --diagnose-error "$docker_err" 2>/dev/null || true)"
            echo "[run_gazebo_sim] REFUSED: ${gpu_cause:-GPU container start failed (see docker error)}" >&2
            echo "[run_gazebo_sim] FATAL: docker run exited ${docker_rc}: ${docker_err}" >&2
            emit_sim_fail GPU_GATE "${gpu_cause:-GPU container start failed} (rc=${docker_rc})"
        else
            echo "[run_gazebo_sim] FATAL: docker run exited ${docker_rc}: ${docker_err}" >&2
            emit_sim_fail BRIDGE_READY_TIMEOUT "docker run exited ${docker_rc}: ${docker_err}"
        fi
        exit "$docker_rc"
    fi
    if [ -s "$docker_err_file" ]; then cat "$docker_err_file" >&2; fi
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
        local ros2_wait_ticks status ros2_ready=0
        ros2_wait_ticks="$(python3 -B -c 'import math,sys
try:
    t = float(sys.argv[1])
    t = t if math.isfinite(t) and t > 0 else 10.0
except Exception:
    t = 10.0
print(max(4, int(math.ceil(t * 4.0))))
' "$TIMEOUT_S")"
        for _ in $(seq 1 "$ros2_wait_ticks"); do
            status="$(docker inspect -f '{{.State.Running}}' "$CONTAINER_ID" 2>/dev/null || echo false)"
            if [ "$status" != "true" ]; then
                emit_sim_fail BRIDGE_READY_TIMEOUT "ROS 2 simulator container exited early"
                echo "[run_gazebo_sim] FATAL: ROS 2 simulator container exited early:" >&2
                docker logs "$CONTAINER_ID" >&2 || true
                exit 1
            fi
            if docker exec "$CONTAINER_ID" /usr/local/bin/gazebo_sim_entrypoint.sh \
                bash -lc 'pgrep -f ros2_standard_adapter_node >/dev/null 2>&1 && timeout 2 gz topic -e -n 1 -t /clock >/dev/null 2>&1' \
                >/dev/null 2>&1; then
                ros2_ready=1
                break
            fi
            sleep 0.25
        done
        if [ "$ros2_ready" -ne 1 ]; then
            emit_sim_fail BRIDGE_READY_TIMEOUT "timed out waiting ${TIMEOUT_S}s for ROS 2 bridge and Gazebo /clock readiness"
            echo "[run_gazebo_sim] FATAL: timed out waiting ${TIMEOUT_S}s for ROS 2 bridge and Gazebo /clock readiness:" >&2
            docker logs "$CONTAINER_ID" >&2 || true
            exit 1
        fi
        if [ -n "$READY_FILE" ]; then
            printf 'READY version=%s protocol_version=%s transport=ros2 ros_domain_id=%s container=%s container_id=%s run_id=%s\n' \
                "$MODULE_VERSION" "$EXPECTED_PROTOCOL_VERSION" "$ROS_DOMAIN_ID_ARG" "$CONTAINER_NAME" "$CONTAINER_ID" "$RUN_ID" > "${READY_FILE}.tmp.$$"
            mv "${READY_FILE}.tmp.$$" "$READY_FILE"
        fi
        echo "GAZEBO_SIM_RUNNING: container=${CONTAINER_NAME} container_id=${CONTAINER_ID} mode=${MODE} transport=ros2 realism=${REALISM_PRESET} caster_swivel_profile=${CASTER_SWIVEL_PROFILE} ros_domain_id=${ROS_DOMAIN_ID_ARG} gpu=${RESOLVED_GPU} network=host(localhost-dds)"
        return 0
    fi

    local relay_wait_ticks status port
    relay_wait_ticks="$(python3 -B -c 'import math,sys
try:
    t = float(sys.argv[1])
    t = t if math.isfinite(t) and t > 0 else 10.0
except Exception:
    t = 10.0
print(max(100, int(math.ceil(t * 10.0))))
' "$TIMEOUT_S")"
    for _ in $(seq 1 "$relay_wait_ticks"); do
        [ -f "${UDS_DIR}/container_relay.ready" ] && break
        status="$(docker inspect -f '{{.State.Running}}' "$CONTAINER_ID" 2>/dev/null || echo false)"
        if [ "$status" != "true" ]; then
            emit_sim_fail BRIDGE_READY_TIMEOUT "simulator container exited before container relay became ready"
            echo "[run_gazebo_sim] FATAL: simulator container exited early:" >&2
            docker logs "$CONTAINER_ID" >&2 || true
            exit 1
        fi
        sleep 0.1
    done
    if [ ! -f "${UDS_DIR}/container_relay.ready" ]; then
        emit_sim_fail BRIDGE_READY_TIMEOUT "container relay did not become ready within $((relay_wait_ticks / 10)) s"
        echo "[run_gazebo_sim] FATAL: container relay did not become ready within $((relay_wait_ticks / 10)) s" >&2
        docker logs "$CONTAINER_ID" >&2 || true
        exit 1
    fi
    local _active_ports=()
    local _dropped_optional_port=0
    for port in "${TARGET_PORTS[@]}"; do
        if [ ! -S "${UDS_DIR}/${port}.sock" ]; then
            if [ "$port" = "26594" ] && [ "$ENABLE_SIM_CLOCK" -eq 1 ]; then
                echo "[run_gazebo_sim] WARN: image '${IMAGE}' did not create optional clock-sync relay socket 26594 (older pinned image); omitting 26594 from host relay" >&2
                _dropped_optional_port=1
                continue
            fi
            emit_sim_fail BRIDGE_READY_TIMEOUT "image did not create relay socket for port ${port}"
            echo "[run_gazebo_sim] FATAL: image did not create the relay socket for port $port" >&2
            exit 1
        fi
        _active_ports+=("$port")
    done
    if [ "$_dropped_optional_port" -eq 1 ]; then
        TARGET_PORTS=("${_active_ports[@]}")
        refresh_host_target_ports
        build_host_relay_cmds
    fi

    "${HOST_RELAY_CMD[@]}" &
    HOST_RELAY_PID=$!
    RELAY_PIDS+=("$HOST_RELAY_PID")
    write_run_meta
    wait_host_relay_ready "${UDS_DIR}/host_relay.ready" "$HOST_RELAY_PID" "host TCP->UDS relay"

    NATIVE_LIDAR0_IPC=""
    NATIVE_LIDAR1_IPC=""
    CLOCK_PROVENANCE_JSON=""
    CLOCK_PROOF=""
    CLOCK_BOOT_ID=""
    CLOCK_SIM_TIME_NS=""
    CLOCK_RECEIVER_TIME_NS=""
    if [ "$NATIVE_LIDAR_IPC" -eq 1 ]; then
        local ipc_ready=0
        for _ in $(seq 1 "$relay_wait_ticks"); do
            if [ -S "${UDS_DIR}/lidar0_native.ipc" ]; then
                ipc_ready=1
                break
            fi
            status="$(docker inspect -f '{{.State.Running}}' "$CONTAINER_ID" 2>/dev/null || echo false)"
            if [ "$status" != "true" ]; then
                emit_sim_fail CLOCK_PROVENANCE "simulator container exited before native ipc:// LiDAR socket bound"
                echo "[run_gazebo_sim] FATAL: simulator container exited before native ipc:// LiDAR socket bound:" >&2
                docker logs "$CONTAINER_ID" >&2 || true
                exit 1
            fi
            sleep 0.1
        done
        if [ "$ipc_ready" -ne 1 ]; then
            emit_sim_fail CLOCK_PROVENANCE "native ipc:// LiDAR socket ${UDS_DIR}/lidar0_native.ipc did not bind within $((relay_wait_ticks / 10)) s"
            echo "[run_gazebo_sim] FATAL: native ipc:// LiDAR socket did not bind in time:" >&2
            docker logs "$CONTAINER_ID" >&2 || true
            exit 1
        fi
        NATIVE_LIDAR0_IPC="ipc://${UDS_DIR}/lidar0_native.ipc"
        local -a clock_verify_cmd=(
            python3 -B "${RUNTIME_DIR}/verify_same_clock_ipc.py"
            --sim-container "$CONTAINER_ID"
            --ipc-endpoint "$NATIVE_LIDAR0_IPC"
            --proof-out "${UDS_DIR}/clock_provenance.json"
        )
        if [ -S "${UDS_DIR}/lidar1_native.ipc" ]; then
            NATIVE_LIDAR1_IPC="ipc://${UDS_DIR}/lidar1_native.ipc"
            clock_verify_cmd+=(--ipc-endpoint "$NATIVE_LIDAR1_IPC")
        fi
        if [ -n "$CLOCK_PEER_CONTAINER" ]; then
            clock_verify_cmd+=(--receiver-container "$CLOCK_PEER_CONTAINER")
        fi
        if ! "${clock_verify_cmd[@]}"; then
            echo "[run_gazebo_sim] FATAL: same-clock / native ipc:// qualification check failed" >&2
            exit 1
        fi
        CLOCK_PROVENANCE_JSON="${UDS_DIR}/clock_provenance.json"
        read -r CLOCK_PROOF CLOCK_BOOT_ID CLOCK_SIM_TIME_NS CLOCK_RECEIVER_TIME_NS < <(
            python3 -B -c 'import json,sys; d=json.load(open(sys.argv[1])); print(d["clock_proof"], d["boot_id"], d["sim_time_ns"], d["receiver_time_ns"])' \
                "$CLOCK_PROVENANCE_JSON"
        )
        write_run_meta
    fi

    if [ -n "$READY_FILE" ]; then
        local ready_extra=""
        if [ -n "$NATIVE_LIDAR0_IPC" ]; then
            ready_extra=" native_lidar0_ipc=${NATIVE_LIDAR0_IPC}"
            if [ -n "$NATIVE_LIDAR1_IPC" ]; then
                ready_extra="${ready_extra} native_lidar1_ipc=${NATIVE_LIDAR1_IPC}"
            fi
            ready_extra="${ready_extra} clock_provenance_json=${CLOCK_PROVENANCE_JSON} clock_proof=${CLOCK_PROOF} clock_boot_id=${CLOCK_BOOT_ID} clock_sim_time_ns=${CLOCK_SIM_TIME_NS} clock_receiver_time_ns=${CLOCK_RECEIVER_TIME_NS}"
        fi
        printf 'READY version=%s protocol_version=%s slot=%s container=%s container_id=%s run_id=%s uds_dir=%s host_relay_pid=%s host_ports=%s%s\n' \
            "$MODULE_VERSION" "$EXPECTED_PROTOCOL_VERSION" "$SIM_SLOT" "$CONTAINER_NAME" "$CONTAINER_ID" "$RUN_ID" "$UDS_DIR" "$HOST_RELAY_PID" "$HOST_PORTS_CSV" "$ready_extra" > "${READY_FILE}.tmp.$$"
        mv "${READY_FILE}.tmp.$$" "$READY_FILE"
    fi

    if [ -n "$CHECK_MODE" ]; then
        local check_rc=0
        if [ "$CHECK_MODE" = "parity" ]; then
            set +e
            python3 -B "${CHECKS_DIR}/zmtp_parity_check.py" \
                --host 127.0.0.1 \
                --mode-label "$MODE" \
                --min-rtf "$MIN_RTF" \
                --timeout-s "$TIMEOUT_S"
            check_rc=$?
            set -e
        else
            set +e
            docker exec "$CONTAINER_ID" /usr/local/bin/gazebo_sim_entrypoint.sh python3 -B \
                /opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/scripts/verify_sim_gates.py \
                --mode "$CHECK_MODE" \
                --world-path "$WORLD_CONT_PATH" \
                --timeout-s "$TIMEOUT_S"
            check_rc=$?
            set -e
        fi
        if [ "$check_rc" -ne 0 ]; then emit_sim_fail STREAM_STALE "check_mode=${CHECK_MODE} failed (rc=${check_rc})"; fi
        if [ -n "$SCREENSHOT_OUT" ] && [ "$check_rc" -eq 0 ]; then capture_gui_screenshot "$SCREENSHOT_OUT"; fi
        exit "$check_rc"
    fi

    if [ -n "$SCREENSHOT_OUT" ]; then
        capture_gui_screenshot "$SCREENSHOT_OUT"
        exit 0
    fi

    echo "GAZEBO_SIM_RUNNING: container=${CONTAINER_NAME} container_id=${CONTAINER_ID} slot=${SIM_SLOT} mode=${MODE} transport=${TRANSPORT_MODE} realism=${REALISM_PRESET} caster_swivel_profile=${CASTER_SWIVEL_PROFILE} gpu=${RESOLVED_GPU} docker_gpu_mode=${GPU_DOCKER_MODE:-none} lidar_backend=${LIDAR_BACKEND} ports=${HOST_PORTS_CSV} network=${DOCKER_NET_ARG#--network=}"
}
