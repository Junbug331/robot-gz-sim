#!/usr/bin/env bash
# Health-gated virtual CAN (can2) setup in the simulator's isolated network namespace.
# Verifies container liveness, NetworkMode=none, /sys/module/vcan, and actual netlink UP+vcan state.
setup_orgo_vcan() {
    local cid="$1"
    local running=""
    local net_mode=""
    local exec_err=""
    local exec_rc=0

    for _ in $(seq 1 50); do
        running="$(docker inspect -f '{{.State.Running}}' "$cid" 2>/dev/null || echo "")"
        if [ "$running" = "true" ]; then
            break
        fi
        local status=""
        status="$(docker inspect -f '{{.State.Status}}' "$cid" 2>/dev/null || echo "")"
        if [ "$status" = "exited" ] || [ "$status" = "dead" ]; then
            echo "SIM_FAIL[VCAN_SETUP]: simulator container '${cid}' exited before vcan setup (status=${status})" >&2
            echo "[Gazebo/OrgoDeck] simulator container exited before private can2 setup" >&2
            return 1
        fi
        sleep 0.1
    done
    if [ "$running" != "true" ]; then
        echo "SIM_FAIL[VCAN_SETUP]: simulator container '${cid}' not running before vcan setup" >&2
        echo "[Gazebo/OrgoDeck] simulator container is not running" >&2
        return 1
    fi

    net_mode="$(docker inspect -f '{{.HostConfig.NetworkMode}}' "$cid" 2>/dev/null || echo "")"
    if [ "$net_mode" != "none" ]; then
        echo "SIM_FAIL[VCAN_SETUP]: private can2 requires NetworkMode=none (got '${net_mode}')" >&2
        echo "[Gazebo/OrgoDeck] private can2 requires an isolated simulator" >&2
        return 1
    fi

    set +e
    exec_err="$(docker exec --user 0 "$cid" sh -ec '
        if [ ! -d /sys/module/vcan ]; then
            echo "SIM_FAIL[VCAN_SETUP]: vcan kernel module is unavailable on host" >&2
            echo "[Gazebo/OrgoDeck] vcan kernel module is unavailable" >&2
            exit 1
        fi
        if ip link show dev can2 >/dev/null 2>&1; then
            if ! ip -d -o link show dev can2 2>/dev/null | grep -qw vcan; then
                echo "SIM_FAIL[VCAN_SETUP]: existing interface can2 is not a vcan link" >&2
                exit 1
            fi
        else
            if ! ip link add dev can2 type vcan; then
                echo "SIM_FAIL[VCAN_SETUP]: ip link add dev can2 type vcan failed (verify CAP_NET_ADMIN)" >&2
                exit 1
            fi
        fi
        if ! ip link set dev can2 up; then
            echo "SIM_FAIL[VCAN_SETUP]: ip link set dev can2 up failed" >&2
            exit 1
        fi
        link="$(ip -d -o link show up dev can2 2>/dev/null || true)"
        if [ ! -e /sys/class/net/can2 ] || ! printf "%s" "$link" | grep -qw can2 || ! printf "%s" "$link" | grep -qw vcan; then
            echo "SIM_FAIL[VCAN_SETUP]: can2 netlink health readback failed (got: ${link})" >&2
            exit 1
        fi
    ' 2>&1)"
    exec_rc=$?
    set -e
    if [ "$exec_rc" -ne 0 ]; then
        if [ -n "$exec_err" ]; then
            printf '%s\n' "$exec_err" >&2
        fi
        if ! grep -Fq 'SIM_FAIL[VCAN_SETUP]:' <<<"$exec_err"; then
            echo "SIM_FAIL[VCAN_SETUP]: docker exec failed while configuring can2 (rc=${exec_rc})" >&2
        fi
        return "$exec_rc"
    fi

    running="$(docker inspect -f '{{.State.Running}}' "$cid" 2>/dev/null || echo false)"
    if [ "$running" != "true" ]; then
        echo "SIM_FAIL[VCAN_SETUP]: simulator container '${cid}' exited during vcan setup" >&2
        echo "[Gazebo/OrgoDeck] simulator container exited during private can2 setup" >&2
        return 1
    fi
    return 0
}
