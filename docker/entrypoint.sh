#!/usr/bin/env bash
set -euo pipefail

enforce_pinned_env() {
    local var_name="$1"
    local required_val="$2"
    if [ -n "${!var_name+x}" ] && [ "${!var_name}" != "$required_val" ]; then
        echo "[gazebo_sim_entrypoint] FATAL: refused network confinement override ${var_name}='${!var_name}' (required '${required_val}')" >&2
        exit 1
    fi
    export "${var_name}=${required_val}"
}

forbid_env() {
    local var_name="$1"
    if [ -n "${!var_name+x}" ] && [ -n "${!var_name}" ]; then
        echo "[gazebo_sim_entrypoint] FATAL: refused forbidden network variable ${var_name}='${!var_name}'" >&2
        exit 1
    fi
    unset "$var_name"
}

enforce_pinned_env ROS_AUTOMATIC_DISCOVERY_RANGE "LOCALHOST"
enforce_pinned_env ROS_DOMAIN_ID "77"
enforce_pinned_env GZ_IP "127.0.0.1"
enforce_pinned_env GZ_PARTITION "gazebo_sim_local"

for forbidden in \
    ROS_STATIC_PEERS \
    ROS_DISCOVERY_SERVER \
    GZ_RELAY \
    GZ_DISCOVERY_SERVER \
    FASTRTPS_DEFAULT_PROFILES_FILE \
    FASTDDS_DEFAULT_PROFILES_FILE \
    RMW_FASTRTPS_USE_QOS_FROM_XML \
    CYCLONEDDS_URI \
    NDDS_QOS_PROFILES \
    ZENOH_CONFIG_OVERRIDE
do
    forbid_env "$forbidden"
done

PINNED_ZENOH_ROUTER_CFG="/opt/gazebo_sim/zenoh/router_local.json5"
PINNED_ZENOH_SESSION_CFG="/opt/gazebo_sim/zenoh/session_local.json5"

if [ -n "${RMW_IMPLEMENTATION:-}" ]; then
    case "${RMW_IMPLEMENTATION}" in
        rmw_fastrtps_cpp|rmw_zenoh_cpp) ;;
        *)
            echo "[gazebo_sim_entrypoint] FATAL: refused unsupported RMW_IMPLEMENTATION='${RMW_IMPLEMENTATION}' (allowed: rmw_fastrtps_cpp, rmw_zenoh_cpp)" >&2
            exit 1
            ;;
    esac
fi

if [ -n "${ZENOH_ROUTER_CONFIG_URI:-}" ] && [ "${ZENOH_ROUTER_CONFIG_URI}" != "${PINNED_ZENOH_ROUTER_CFG}" ]; then
    echo "[gazebo_sim_entrypoint] FATAL: refused external ZENOH_ROUTER_CONFIG_URI='${ZENOH_ROUTER_CONFIG_URI}' (required '${PINNED_ZENOH_ROUTER_CFG}')" >&2
    exit 1
fi

if [ -n "${ZENOH_SESSION_CONFIG_URI:-}" ] && [ "${ZENOH_SESSION_CONFIG_URI}" != "${PINNED_ZENOH_SESSION_CFG}" ]; then
    echo "[gazebo_sim_entrypoint] FATAL: refused external ZENOH_SESSION_CONFIG_URI='${ZENOH_SESSION_CONFIG_URI}' (required '${PINNED_ZENOH_SESSION_CFG}')" >&2
    exit 1
fi

set +u
source /opt/ros/lyrical/setup.bash
if [ -f /opt/gazebo_sim_ws/install/setup.bash ]; then
    source /opt/gazebo_sim_ws/install/setup.bash
fi
set -u

export GZ_SIM_SYSTEM_PLUGIN_PATH="/opt/gazebo_sim_install/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:${GZ_SIM_SYSTEM_PLUGIN_PATH}}"
_GZ_RES="/opt/gazebo_sim/models:/opt/gazebo_sim/models/simready:/opt/gazebo_sim/models/jetty_demo:/opt/gazebo_sim/worlds"
if [ -d /opt/gazebo_sim/worlds ]; then
    for _wdir in /opt/gazebo_sim/worlds/*; do
        [ -d "$_wdir" ] || continue
        _GZ_RES="${_GZ_RES}:${_wdir}"
    done
fi
export GZ_SIM_RESOURCE_PATH="${_GZ_RES}${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}"

exec "$@"
