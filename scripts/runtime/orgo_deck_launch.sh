#!/usr/bin/env bash
# Set up the CAN lift deck only in the simulator's newly created network namespace.
setup_orgo_vcan() {
    local cid=$1
    if [ "$(docker inspect -f '{{.HostConfig.NetworkMode}}' "$cid")" != none ]; then
        echo "[Gazebo/OrgoDeck] private can2 requires an isolated simulator" >&2
        return 1
    fi
    docker exec --user 0 "$cid" sh -ec '
        test -d /sys/module/vcan || { echo "[Gazebo/OrgoDeck] vcan kernel module is unavailable" >&2; exit 1; }
        ip link add dev can2 type vcan
        ip link set dev can2 up
    '
}
