#!/usr/bin/env bash
# In-container launcher for Gazebo Jetty under --network=none.
# Starts container-side uds-to-tcp relay (and optional ssh -X tcp-to-uds relay),
# starts Xvfb ONLY when GAZEBO_SIM_MODE=gui-virtual, and launches ROS 2 + gz sim.
set -euo pipefail

MODE="${GAZEBO_SIM_MODE:-headless}"
WORLD="${GAZEBO_SIM_WORLD:-/opt/gazebo_sim/worlds/basic/calibration_room.sdf}"
resolve_container_world() {
    local w="$1"
    if [ -f "$w" ]; then
        printf '%s\n' "$w"
        return 0
    fi
    if [ -f "/opt/gazebo_sim/worlds/${w}" ]; then
        printf '%s\n' "/opt/gazebo_sim/worlds/${w}"
        return 0
    fi
    local base="${w##*/}"
    local matches=()
    local cand
    for cand in /opt/gazebo_sim/worlds/*/"${base}"; do
        [ -f "$cand" ] && matches+=("$cand")
    done
    if [ "${#matches[@]}" -eq 1 ]; then
        printf '%s\n' "${matches[0]}"
        return 0
    fi
    printf '%s\n' "$w"
}
WORLD="$(resolve_container_world "$WORLD")"
CASTER_SWIVEL_PROFILE="${GAZEBO_SIM_CASTER_SWIVEL_PROFILE:-fitted_uniform}"
if [ "$CASTER_SWIVEL_PROFILE" != "fitted_uniform" ]; then
    _CSP_SCRIPT="/opt/gazebo_sim/scripts/apply_caster_swivel_profile.py"
    if [ ! -f "$_CSP_SCRIPT" ]; then
        echo "SIM_FAIL[CASTER_PROFILE]: missing ${_CSP_SCRIPT} for profile=${CASTER_SWIVEL_PROFILE}" >&2
        exit 2
    fi
    _CSP_WORLD="/tmp/gazebo_world_caster_profile_$$.sdf"
    python3 -B "$_CSP_SCRIPT" --in "$WORLD" --out "$_CSP_WORLD" --profile "$CASTER_SWIVEL_PROFILE"
    WORLD="$_CSP_WORLD"
fi
ROBOT="${GAZEBO_SIM_ROBOT:-generic_diff_drive}"
EXPOSE_GT="${GAZEBO_SIM_EXPOSE_GT:-0}"
ENABLE_ARM="${GAZEBO_SIM_ENABLE_ARM:-0}"
ENABLE_GRIPPER="${GAZEBO_SIM_ENABLE_GRIPPER:-0}"
ENABLE_CAMERAS="${GAZEBO_SIM_ENABLE_CAMERAS:-0}"
ENABLE_SIM_CLOCK="${GAZEBO_SIM_ENABLE_SIM_CLOCK:-0}"
CLOCK_MODE="${GAZEBO_SIM_CLOCK_MODE:-wall}"
SIM_SPEED="${GAZEBO_SIM_SPEED:-}"
ENABLE_DEPTH="${GAZEBO_SIM_ENABLE_DEPTH:-0}"
LIDAR_BACKEND="${GAZEBO_SIM_LIDAR_BACKEND:-swept}"
NATIVE_LIDAR_IPC="${GAZEBO_SIM_NATIVE_LIDAR_IPC:-0}"
ENABLE_BUMPER_CONTACT="${GAZEBO_SIM_ENABLE_BUMPER_CONTACT:-0}"
FLEET_JSON="${GAZEBO_SIM_FLEET_JSON:-}"
RAW_RMW="${GAZEBO_SIM_RMW:-auto}"
SIM_SEED="${GAZEBO_SIM_SEED:-0}"
BRIDGE_DIR="${GAZEBO_SIM_BRIDGE_DIR:-/run/gazebo_sim_bridge}"
X11_RELAY_PORT="${GAZEBO_SIM_X11_RELAY_PORT:-}"
GEN_VIS_DIR=""

emit_sim_fail() {
    local fail_class="$1"
    shift
    echo "SIM_FAIL[${fail_class}]: $*" >&2
}

# Ensure writable container-local home/runtime dirs for any non-root --user uid:gid.
export HOME="/tmp/gazebo_home_$$"
export XDG_RUNTIME_DIR="/tmp/gazebo_xdg_$$"
export ROS_HOME="/tmp/gazebo_ros_$$"
_GZ_RES="/opt/gazebo_sim/models:/opt/gazebo_sim/models/simready:/opt/gazebo_sim/models/jetty_demo:/opt/gazebo_sim/worlds"
if [ -d /opt/gazebo_sim/worlds ]; then
    for _wdir in /opt/gazebo_sim/worlds/*; do
        [ -d "$_wdir" ] || continue
        _GZ_RES="${_GZ_RES}:${_wdir}"
    done
fi
export GZ_SIM_RESOURCE_PATH="${_GZ_RES}${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}"
mkdir -p "$HOME" "$XDG_RUNTIME_DIR" "$ROS_HOME"
chmod 0700 "$HOME" "$XDG_RUNTIME_DIR" "$ROS_HOME"

# If running a newer local jetty_demo world on a pre-rebuild image whose baked jetty_demo_dart/
# lacks newly added warehouse accent props (e.g. Generator, Dumpster_Large, Ladder), build a
# fast temporary DART-simplified overlay in /tmp using symlinks to image-baked GLBs.
JETTY_DART_OVERLAY=""
if [ -d /opt/gazebo_sim/models/jetty_demo/Generator ] && [ ! -d /opt/gazebo_sim/models/jetty_demo_dart/Generator ]; then
    _SJC_SCRIPT="/opt/gazebo_sim/scripts/simplify_jetty_collisions.py"
    if [ -f /opt/gazebo_sim/local_scripts/simplify_jetty_collisions.py ]; then
        _SJC_SCRIPT="/opt/gazebo_sim/local_scripts/simplify_jetty_collisions.py"
    fi
    if [ -f "$_SJC_SCRIPT" ]; then
        JETTY_DART_OVERLAY="/tmp/gazebo_jetty_dart_$$"
        mkdir -p "$JETTY_DART_OVERLAY"
        python3 -B "$_SJC_SCRIPT" \
            --src /opt/gazebo_sim/models/jetty_demo \
            --dst "${JETTY_DART_OVERLAY}/jetty_demo_dart" >/dev/null
        export GZ_SIM_RESOURCE_PATH="${JETTY_DART_OVERLAY}:${GZ_SIM_RESOURCE_PATH}"
    fi
fi

# shellcheck source=/usr/local/bin/pid_guard.sh
source /usr/local/bin/pid_guard.sh

CHILD_PIDS=()
CHILD_NEEDLE1=()
CHILD_NEEDLE2=()
SIGNAL_RC=0

record_child() {
    CHILD_PIDS+=("$1")
    CHILD_NEEDLE1+=("$2")
    CHILD_NEEDLE2+=("$3")
}

on_sigint() {
    SIGNAL_RC=130
    exit 130
}

on_sigterm() {
    SIGNAL_RC=143
    exit 143
}

cleanup() {
    local rc=$?
    trap - EXIT INT TERM
    if [ "$SIGNAL_RC" -ne 0 ]; then
        rc="$SIGNAL_RC"
    fi
    local idx
    for ((idx = ${#CHILD_PIDS[@]} - 1; idx >= 0; idx--)); do
        stop_pid_if_cmdline_matches "${CHILD_PIDS[$idx]}" 10 "${CHILD_NEEDLE1[$idx]}" "${CHILD_NEEDLE2[$idx]}"
    done
    rm -f "${BRIDGE_DIR}/container_relay.ready" "${BRIDGE_DIR}/x11_container_relay.ready"
    [ -n "$GEN_VIS_DIR" ] && [ -d "$GEN_VIS_DIR" ] && rm -rf "$GEN_VIS_DIR"
    [ -n "${JETTY_DART_OVERLAY:-}" ] && [ -d "$JETTY_DART_OVERLAY" ] && rm -rf "$JETTY_DART_OVERLAY"
    exit "$rc"
}
trap on_sigint INT
trap on_sigterm TERM
trap cleanup EXIT

if [ ! -d "$BRIDGE_DIR" ]; then
    emit_sim_fail BRIDGE_READY_TIMEOUT "bridge socket dir '${BRIDGE_DIR}' is not mounted"
    echo "[gazebo_sim_container_launch] FATAL: bridge socket dir '${BRIDGE_DIR}' is not mounted" >&2
    exit 1
fi

if [ -z "$FLEET_JSON" ] && [ ! -f "$WORLD" ]; then
    emit_sim_fail WORLD_MISSING "world SDF '${WORLD}' not found inside container"
    echo "[gazebo_sim_container_launch] FATAL: world SDF '${WORLD}' not found" >&2
    exit 1
fi

RELAY_ARGS=(
    --mode uds-to-tcp
    --parent-pid "$$"
    --ready-file "${BRIDGE_DIR}/container_relay.ready"
)
if [ -n "$FLEET_JSON" ]; then
    if [ ! -f "$FLEET_JSON" ]; then
        echo "[gazebo_sim_container_launch] FATAL: GAZEBO_SIM_FLEET_JSON '${FLEET_JSON}' not found" >&2
        exit 1
    fi
    while IFS= read -r _p; do
        [ -n "$_p" ] && RELAY_ARGS+=(--map "${BRIDGE_DIR}/${_p}.sock=127.0.0.1:${_p}")
    done < <(python3 -B -c 'import json,sys; [print(p) for p in json.load(open(sys.argv[1]))["all_active_ports"]]' "$FLEET_JSON")
else
    RELAY_ARGS+=(
        --map "${BRIDGE_DIR}/26550.sock=127.0.0.1:26550"
        --map "${BRIDGE_DIR}/26551.sock=127.0.0.1:26551"
        --map "${BRIDGE_DIR}/26560.sock=127.0.0.1:26560"
        --map "${BRIDGE_DIR}/26561.sock=127.0.0.1:26561"
        --map "${BRIDGE_DIR}/26570.sock=127.0.0.1:26570"
    )
fi
if [ "${GAZEBO_SIM_ORGO_DECK:-false}" = true ]; then
    private_can2_is_up() {
        local link
        link="$(ip -d -o link show up dev can2 2>/dev/null)" || return 1
        [[ "$link" == *can2* ]] && [[ "$link" == *vcan* ]]
    }
    for _ in $(seq 1 100); do
        [ -e /sys/class/net/can2 ] && private_can2_is_up && break
        sleep 0.1
    done
    if ! private_can2_is_up; then
        emit_sim_fail VCAN_SETUP "private vcan interface can2 did not reach UP state within 10 s"
        echo "[Gazebo/OrgoDeck] private can2 is unavailable" >&2
        exit 1
    fi
fi
if [ -n "${GAZEBO_SIM_WEB_PORT:-}" ]; then
    RELAY_ARGS+=(--map "${BRIDGE_DIR}/${GAZEBO_SIM_WEB_PORT}.sock=127.0.0.1:${GAZEBO_SIM_WEB_PORT}")
fi
if [ -n "${GAZEBO_SIM_EXTRA_RELAY_PORTS:-}" ]; then
    IFS=',' read -r -a _extra_relays <<< "${GAZEBO_SIM_EXTRA_RELAY_PORTS}"
    for _ep in "${_extra_relays[@]}"; do
        if [[ "$_ep" =~ ^[1-9][0-9]{0,4}$ ]] && (( _ep <= 65535 )); then
            RELAY_ARGS+=(--map "${BRIDGE_DIR}/${_ep}.sock=127.0.0.1:${_ep}")
        fi
    done
fi
if [ -z "$FLEET_JSON" ]; then
    if [ "$EXPOSE_GT" = "1" ]; then
        RELAY_ARGS+=(--map "${BRIDGE_DIR}/26595.sock=127.0.0.1:26595")
    fi
    if [ "$ENABLE_ARM" = "1" ]; then
        RELAY_ARGS+=(
            --map "${BRIDGE_DIR}/26582.sock=127.0.0.1:26582"
            --map "${BRIDGE_DIR}/26583.sock=127.0.0.1:26583"
        )
    fi
    if [ "$ENABLE_GRIPPER" = "1" ]; then
        RELAY_ARGS+=(
            --map "${BRIDGE_DIR}/26584.sock=127.0.0.1:26584"
            --map "${BRIDGE_DIR}/26585.sock=127.0.0.1:26585"
        )
    fi
    if [ "$ENABLE_CAMERAS" = "1" ]; then
        RELAY_ARGS+=(
            --map "${BRIDGE_DIR}/26586.sock=127.0.0.1:26586"
            --map "${BRIDGE_DIR}/26587.sock=127.0.0.1:26587"
            --map "${BRIDGE_DIR}/26590.sock=127.0.0.1:26590"
        )
    fi
    if [ "$ENABLE_SIM_CLOCK" = "1" ]; then
        RELAY_ARGS+=(
            --map "${BRIDGE_DIR}/26549.sock=127.0.0.1:26549"
            --map "${BRIDGE_DIR}/26594.sock=127.0.0.1:26594"
        )
    fi
    if [ "$ENABLE_DEPTH" = "1" ]; then
        RELAY_ARGS+=(
            --map "${BRIDGE_DIR}/26575.sock=127.0.0.1:26575"
            --map "${BRIDGE_DIR}/26576.sock=127.0.0.1:26576"
        )
    fi
fi

python3 -B /usr/local/bin/tcp_uds_relay.py "${RELAY_ARGS[@]}" &
RELAY_PID=$!
record_child "$RELAY_PID" "tcp_uds_relay.py" "${BRIDGE_DIR}/container_relay.ready"

for _ in $(seq 1 50); do
    if [ -f "${BRIDGE_DIR}/container_relay.ready" ]; then
        break
    fi
    if [ ! -d "/proc/${RELAY_PID}" ]; then
        emit_sim_fail BRIDGE_READY_TIMEOUT "container UDS relay exited before binding"
        echo "[gazebo_sim_container_launch] FATAL: container UDS relay exited before binding" >&2
        exit 1
    fi
    sleep 0.1
done
if [ ! -f "${BRIDGE_DIR}/container_relay.ready" ]; then
    emit_sim_fail BRIDGE_READY_TIMEOUT "container UDS relay did not reach ready state"
    echo "[gazebo_sim_container_launch] FATAL: container UDS relay did not reach ready state" >&2
    exit 1
fi

if [ -n "$X11_RELAY_PORT" ]; then
    python3 -B /usr/local/bin/tcp_uds_relay.py \
        --mode tcp-to-uds \
        --parent-pid "$$" \
        --ready-file "${BRIDGE_DIR}/x11_container_relay.ready" \
        --map "127.0.0.1:${X11_RELAY_PORT}=${BRIDGE_DIR}/x11.sock" &
    X11_RELAY_PID=$!
    record_child "$X11_RELAY_PID" "tcp_uds_relay.py" "${BRIDGE_DIR}/x11_container_relay.ready"
    for _ in $(seq 1 50); do
        if [ -f "${BRIDGE_DIR}/x11_container_relay.ready" ]; then
            break
        fi
        if [ ! -d "/proc/${X11_RELAY_PID}" ]; then
            emit_sim_fail BRIDGE_READY_TIMEOUT "container X11 relay exited before binding"
            echo "[gazebo_sim_container_launch] FATAL: container X11 relay exited before binding" >&2
            exit 1
        fi
        sleep 0.1
    done
    if [ ! -f "${BRIDGE_DIR}/x11_container_relay.ready" ]; then
        emit_sim_fail BRIDGE_READY_TIMEOUT "container X11 relay did not reach ready state"
        echo "[gazebo_sim_container_launch] FATAL: container X11 relay did not reach ready state" >&2
        exit 1
    fi
fi

HEADLESS_BOOL="true"
if [ "$MODE" = "gui" ]; then
    HEADLESS_BOOL="false"
elif [ "$MODE" = "gui-virtual" ]; then
    HEADLESS_BOOL="false"
    # Xvfb is started ONLY in --gui-virtual proof mode, never in --headless or real --gui.
    Xvfb :99 -screen 0 1280x800x24 -nolisten tcp &
    XVFB_PID=$!
    record_child "$XVFB_PID" "Xvfb" ":99"
    for _ in $(seq 1 50); do
        if [ -S /tmp/.X11-unix/X99 ]; then
            break
        fi
        if [ ! -d "/proc/${XVFB_PID}" ]; then
            echo "[gazebo_sim_container_launch] FATAL: Xvfb exited before creating :99" >&2
            exit 1
        fi
        sleep 0.1
    done
    if [ ! -S /tmp/.X11-unix/X99 ]; then
        echo "[gazebo_sim_container_launch] FATAL: Xvfb did not create /tmp/.X11-unix/X99" >&2
        exit 1
    fi
    export DISPLAY=":99"
    # Xvfb provides software GLX; select Mesa GLX/EGL inside virtual proof mode.
    export LIBGL_ALWAYS_SOFTWARE=1
    export __GLX_VENDOR_LIBRARY_NAME=mesa
    unset __NV_PRIME_RENDER_OFFLOAD __EGL_VENDOR_LIBRARY_FILENAMES
elif [ "$MODE" != "headless" ]; then
    echo "[gazebo_sim_container_launch] FATAL: unsupported GAZEBO_SIM_MODE='${MODE}'" >&2
    exit 2
fi

if [ "${LIBGL_ALWAYS_SOFTWARE:-}" = "1" ]; then
    export LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
fi

ZENOH_ROUTER_CFG="/opt/gazebo_sim/zenoh/router_local.json5"
ZENOH_SESSION_CFG="/opt/gazebo_sim/zenoh/session_local.json5"
find_zenohd_bin() {
    local prefix
    prefix="$(ros2 pkg prefix rmw_zenoh_cpp 2>/dev/null || true)"
    if [ -n "$prefix" ] && [ -x "${prefix}/lib/rmw_zenoh_cpp/rmw_zenohd" ]; then
        printf '%s\n' "${prefix}/lib/rmw_zenoh_cpp/rmw_zenohd"
        return 0
    fi
    return 1
}
has_rmw_fastrtps() {
    ros2 pkg prefix rmw_fastrtps_cpp >/dev/null 2>&1
}

SIM_RMW=""
ZENOHD_BIN=""
case "$RAW_RMW" in
    ""|auto)
        if ZENOHD_BIN="$(find_zenohd_bin)" && [ -f "$ZENOH_ROUTER_CFG" ] && [ -f "$ZENOH_SESSION_CFG" ]; then
            SIM_RMW="zenoh"
        elif has_rmw_fastrtps; then
            SIM_RMW="fastrtps"
            echo "[gazebo_sim_container_launch] WARN: rmw_zenoh_cpp unavailable; falling back to rmw_fastrtps_cpp" >&2
        else
            emit_sim_fail RMW_ROUTER "neither rmw_zenoh_cpp nor rmw_fastrtps_cpp is installed"
            echo "[gazebo_sim_container_launch] FATAL: neither rmw_zenoh_cpp nor rmw_fastrtps_cpp is installed" >&2
            exit 1
        fi
        ;;
    zenoh)
        if ! ZENOHD_BIN="$(find_zenohd_bin)"; then
            emit_sim_fail RMW_ROUTER "requested RMW 'zenoh' unavailable: rmw_zenoh_cpp / rmw_zenohd not installed"
            echo "[gazebo_sim_container_launch] FATAL: rmw_zenoh_cpp / rmw_zenohd not found" >&2
            exit 1
        fi
        if [ ! -f "$ZENOH_ROUTER_CFG" ] || [ ! -f "$ZENOH_SESSION_CFG" ]; then
            emit_sim_fail RMW_ROUTER "requested RMW 'zenoh' unavailable: missing loopback zenoh config in /opt/gazebo_sim/zenoh/"
            echo "[gazebo_sim_container_launch] FATAL: missing zenoh loopback config files" >&2
            exit 1
        fi
        SIM_RMW="zenoh"
        ;;
    fastrtps)
        if ! has_rmw_fastrtps; then
            emit_sim_fail RMW_ROUTER "requested RMW 'fastrtps' unavailable: rmw_fastrtps_cpp not installed"
            echo "[gazebo_sim_container_launch] FATAL: rmw_fastrtps_cpp not found" >&2
            exit 1
        fi
        SIM_RMW="fastrtps"
        ;;
    *)
        emit_sim_fail RMW_ROUTER "unsupported GAZEBO_SIM_RMW='${RAW_RMW}' (expected zenoh|fastrtps|auto)"
        echo "[gazebo_sim_container_launch] FATAL: unsupported GAZEBO_SIM_RMW='${RAW_RMW}' (expected zenoh|fastrtps|auto)" >&2
        exit 2
        ;;
esac

if [ "$SIM_RMW" = "zenoh" ]; then
    export ZENOH_ROUTER_CONFIG_URI="$ZENOH_ROUTER_CFG"
    export ZENOH_SESSION_CONFIG_URI="$ZENOH_SESSION_CFG"
    export RMW_IMPLEMENTATION="rmw_zenoh_cpp"
    "$ZENOHD_BIN" &
    ZENOH_PID=$!
    record_child "$ZENOH_PID" "rmw_zenohd" "rmw_zenoh_cpp"
    ZENOH_READY=0
    for _ in $(seq 1 50); do
        if python3 -B -c "import socket; s=socket.create_connection(('127.0.0.1', 7447), 0.2); s.close()" 2>/dev/null; then
            ZENOH_READY=1
            break
        fi
        if [ ! -d "/proc/${ZENOH_PID}" ]; then
            emit_sim_fail RMW_ROUTER "rmw_zenohd exited before listening on 127.0.0.1:7447"
            echo "[gazebo_sim_container_launch] FATAL: rmw_zenohd exited before listening on 127.0.0.1:7447" >&2
            exit 1
        fi
        sleep 0.1
    done
    if [ "$ZENOH_READY" != "1" ]; then
        emit_sim_fail RMW_ROUTER "rmw_zenohd did not listen on 127.0.0.1:7447 within 5 s"
        echo "[gazebo_sim_container_launch] FATAL: rmw_zenohd did not listen on 127.0.0.1:7447" >&2
        exit 1
    fi
else
    export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
fi
echo "[gazebo_sim_container_launch] RMW=${SIM_RMW} (${RMW_IMPLEMENTATION}) seed=${SIM_SEED}"

if [ -n "$FLEET_JSON" ]; then
    FLEET_LAUNCH_EXTRA=()
    HAS_FLEET_LIDAR_BACKEND_ARG=0
    HAS_FLEET_CLOCK_MODE_ARG=0
    HAS_FLEET_SIM_SPEED_ARG=0
    HAS_FLEET_REALISM_ARG=0
    for _a in "$@"; do
        case "$_a" in
            lidar_backend:=*) HAS_FLEET_LIDAR_BACKEND_ARG=1 ;;
            clock_mode:=*) HAS_FLEET_CLOCK_MODE_ARG=1 ;;
            sim_speed:=*) HAS_FLEET_SIM_SPEED_ARG=1 ;;
            realism:=*) HAS_FLEET_REALISM_ARG=1 ;;
        esac
    done
    if [ "$LIDAR_BACKEND" != "swept" ] && [ "$HAS_FLEET_LIDAR_BACKEND_ARG" -eq 0 ]; then
        FLEET_LAUNCH_EXTRA+=("lidar_backend:=${LIDAR_BACKEND}")
    fi
    if [ "$HAS_FLEET_CLOCK_MODE_ARG" -eq 0 ] && [ "$CLOCK_MODE" != "wall" ]; then
        FLEET_LAUNCH_EXTRA+=("clock_mode:=${CLOCK_MODE}")
    fi
    if [ "$HAS_FLEET_SIM_SPEED_ARG" -eq 0 ] && [ -n "$SIM_SPEED" ]; then
        FLEET_LAUNCH_EXTRA+=("sim_speed:=${SIM_SPEED}")
    fi
    SIM_REALISM="${GAZEBO_SIM_REALISM:-}"
    if [ "$HAS_FLEET_REALISM_ARG" -eq 0 ] && [ -n "$SIM_REALISM" ] && [ "$SIM_REALISM" != "nominal" ] && [ "$SIM_REALISM" != "ideal" ]; then
        FLEET_LAUNCH_EXTRA+=("realism:=${SIM_REALISM}")
    fi
    ros2 launch gazebo_sim_bridge fleet_sim.launch.py \
        "fleet_json:=${FLEET_JSON}" \
        "world:=${WORLD}" \
        "headless:=${HEADLESS_BOOL}" \
        "${FLEET_LAUNCH_EXTRA[@]}" \
        "$@" &
    LAUNCH_PID=$!
    record_child "$LAUNCH_PID" "ros2" "fleet_sim.launch.py"
else
    LAUNCH_EXTRA=()
    if [ "$ENABLE_SIM_CLOCK" = "1" ]; then
        LAUNCH_EXTRA+=("enable_sim_clock:=true")
    fi
    if [ "$ENABLE_DEPTH" = "1" ]; then
        LAUNCH_EXTRA+=("enable_depth:=true")
    fi
    if [ "$ENABLE_ARM" = "1" ]; then
        LAUNCH_EXTRA+=("enable_arm:=true")
    fi
    if [ "$ENABLE_GRIPPER" = "1" ]; then
        LAUNCH_EXTRA+=("enable_gripper:=true")
    fi
    if [ "$ENABLE_CAMERAS" = "1" ]; then
        LAUNCH_EXTRA+=("enable_cameras:=true")
    fi
    HAS_LIDAR_BACKEND_ARG=0
    HAS_BUMPER_ARG=0
    for _a in "$@"; do
        case "$_a" in
            lidar_backend:=*) HAS_LIDAR_BACKEND_ARG=1 ;;
            enable_bumper_contact:=*) HAS_BUMPER_ARG=1 ;;
        esac
    done
    if [ "$LIDAR_BACKEND" != "swept" ] && [ "$HAS_LIDAR_BACKEND_ARG" -eq 0 ]; then
        LAUNCH_EXTRA+=("lidar_backend:=${LIDAR_BACKEND}")
    fi
    if [ "$ENABLE_BUMPER_CONTACT" = "1" ] && [ "$HAS_BUMPER_ARG" -eq 0 ]; then
        LAUNCH_EXTRA+=("enable_bumper_contact:=true")
    fi
    if [ "$NATIVE_LIDAR_IPC" = "1" ]; then
        if [ "$LIDAR_BACKEND" != "swept" ]; then
            emit_sim_fail CLOCK_PROVENANCE "GAZEBO_SIM_NATIVE_LIDAR_IPC=1 requires swept LiDAR backend (got '${LIDAR_BACKEND}')"
            echo "[gazebo_sim_container_launch] REFUSED: GAZEBO_SIM_NATIVE_LIDAR_IPC=1 requires swept LiDAR backend" >&2
            exit 2
        fi
        LAUNCH_EXTRA+=(
            "lidar0_ipc_endpoint:=ipc://${BRIDGE_DIR}/lidar0_native.ipc"
            "lidar1_ipc_endpoint:=ipc://${BRIDGE_DIR}/lidar1_native.ipc"
        )
    fi
    DEFAULTS_FILE="/opt/gazebo_sim/models/${ROBOT}/launch_defaults.yaml"
    if [ -f "$DEFAULTS_FILE" ]; then
        VIS_SPEC="$(python3 -B - "$DEFAULTS_FILE" <<'PY'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
if d.get("requires_body_visual_xacro"):
    gen = str(d.get("body_visual_generator", "")).strip()
    out = str(d.get("body_visual_output", "")).strip()
    if not gen or not out or "/" in gen or "\\" in gen or "/" in out or "\\" in out or gen in (".", "..") or out in (".", ".."):
        sys.exit(f"invalid body_visual_generator/output in {sys.argv[1]}")
    print(f"{gen}\t{out}")
PY
)"
        if [ -n "$VIS_SPEC" ]; then
            VIS_GEN="${VIS_SPEC%%	*}"
            VIS_OUT="${VIS_SPEC#*	}"
            GEN_VIS_DIR="/tmp/gazebo_body_vis_$$"
            mkdir -p "$GEN_VIS_DIR"
            chmod 0700 "$GEN_VIS_DIR"
            python3 -B "/opt/gazebo_sim/models/${ROBOT}/${VIS_GEN}" \
                --out-dir "$GEN_VIS_DIR"
            LAUNCH_EXTRA+=("body_visual_xacro:=${GEN_VIS_DIR}/${VIS_OUT}")
        fi
    fi

    HAS_SIM_SEED_ARG=0
    HAS_TRANSPORT_ARG=0
    HAS_REALISM_ARG=0
    HAS_CLOCK_MODE_ARG=0
    HAS_SIM_SPEED_ARG=0
    for _a in "$@"; do
        case "$_a" in
            sim_seed:=*) HAS_SIM_SEED_ARG=1 ;;
            transport_mode:=*) HAS_TRANSPORT_ARG=1 ;;
            realism:=*) HAS_REALISM_ARG=1 ;;
            clock_mode:=*) HAS_CLOCK_MODE_ARG=1 ;;
            sim_speed:=*) HAS_SIM_SPEED_ARG=1 ;;
        esac
    done
    if [ "$HAS_SIM_SEED_ARG" -eq 0 ]; then
        LAUNCH_EXTRA+=("sim_seed:=${SIM_SEED}")
    fi
    if [ "$HAS_CLOCK_MODE_ARG" -eq 0 ] && [ "$CLOCK_MODE" != "wall" ]; then
        LAUNCH_EXTRA+=("clock_mode:=${CLOCK_MODE}")
    fi
    if [ "$HAS_SIM_SPEED_ARG" -eq 0 ] && [ -n "$SIM_SPEED" ]; then
        LAUNCH_EXTRA+=("sim_speed:=${SIM_SPEED}")
    fi
    SIM_TRANSPORT="${GAZEBO_SIM_TRANSPORT:-gzs1}"
    if [ "$HAS_TRANSPORT_ARG" -eq 0 ] && [ "$SIM_TRANSPORT" != "gzs1" ]; then
        LAUNCH_EXTRA+=("transport_mode:=${SIM_TRANSPORT}")
    fi
    SIM_REALISM="${GAZEBO_SIM_REALISM:-}"
    if [ "$HAS_REALISM_ARG" -eq 0 ] && [ -n "$SIM_REALISM" ] && [ "$SIM_REALISM" != "nominal" ] && [ "$SIM_REALISM" != "ideal" ]; then
        LAUNCH_EXTRA+=("realism:=${SIM_REALISM}")
    fi

    ros2 launch gazebo_sim_bridge generic_diff_drive_sim.launch.py \
        "world:=${WORLD}" \
        "robot:=${ROBOT}" \
        "headless:=${HEADLESS_BOOL}" \
        "${LAUNCH_EXTRA[@]}" \
        "$@" &
    LAUNCH_PID=$!
    record_child "$LAUNCH_PID" "ros2" "generic_diff_drive_sim.launch.py"
fi

wait "$LAUNCH_PID"
