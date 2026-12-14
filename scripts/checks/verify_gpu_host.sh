#!/usr/bin/env bash
# Short (<= 45 s) multi-host GPU verification gate for Gazebo Jetty simulator.
# Proves: NVIDIA EGL preflight, NetworkMode=none, host 4-table /proc/net socket diff,
# RTF >= min-rtf (VOID exit 3 if below), VRAM < max-vram-mb, and zero leftovers (on exit/error/INT/TERM plus label reclaim).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUNTIME_DIR="$(cd "${SCRIPT_DIR}/../runtime" && pwd)"

# shellcheck source=../runtime/checked_mktemp.sh
source "${RUNTIME_DIR}/checked_mktemp.sh"
# shellcheck source=../runtime/pid_guard.sh
source "${RUNTIME_DIR}/pid_guard.sh"

IMAGE="${GAZEBO_SIM_IMAGE:-gazebo_sim:local}"
GPU_MODE="cpu"
MIN_RTF=""
MAX_VRAM_MB="500"
WORLD="calibration_room.sdf"
TIMEOUT_S="30"

usage() {
    echo "Usage: verify_gpu_host.sh [--image <tag>] [--gpu cpu|nvidia|auto] [--min-rtf <float>] [--max-vram-mb 500] [--world calibration_room.sdf] [--timeout-s <float>]"
}

require_arg() {
    if [ "$#" -lt 2 ] || [ -z "$2" ]; then
        echo "[verify_gpu_host] REFUSED: $1 requires a value" >&2
        usage >&2
        exit 2
    fi
}

while [ $# -gt 0 ]; do
    case "$1" in
        --image) require_arg "$1" "${2:-}"; IMAGE="$2"; shift 2 ;;
        --gpu) require_arg "$1" "${2:-}"; GPU_MODE="$2"; shift 2 ;;
        --min-rtf) require_arg "$1" "${2:-}"; MIN_RTF="$2"; shift 2 ;;
        --max-vram-mb) require_arg "$1" "${2:-}"; MAX_VRAM_MB="$2"; shift 2 ;;
        --world) require_arg "$1" "${2:-}"; WORLD="$2"; shift 2 ;;
        --timeout-s) require_arg "$1" "${2:-}"; TIMEOUT_S="$2"; shift 2 ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "[verify_gpu_host] REFUSED: unknown option '$1'" >&2
            usage >&2
            exit 2
            ;;
    esac
done

if [ -z "$MIN_RTF" ]; then
    MIN_RTF="$(python3 -B "${SCRIPT_DIR}/zmtp_parity_check.py" --print-default-min-rtf)"
fi

TMP_BASE="${TMPDIR:-/tmp}"
checked_mktemp -d -p "$TMP_BASE" gazebo_gpu_verify.XXXXXX || exit 1
WORK_DIR="$CHECKED_MKTEMP_PATH"
chmod 0700 "$WORK_DIR"
READY_PATH="${WORK_DIR}/sim.ready"
RUN_META_PATH="${WORK_DIR}/run.meta"
LAUNCHER_PID=""
RUN_ID="gpuverify_${$}_$(date +%s%N)"
CONT_NAME=""
CONT_ID=""
RUN_UDS_DIR=""
RUN_XAUTH_FILE=""
RUN_XAUTH_DIR=""
RUN_HOST_RELAY_PID=""
RUN_X11_RELAY_PID=""
SIGNAL_RC=0
DOCKER_QUERY_OK=1

on_sigint() { SIGNAL_RC=130; exit 130; }
on_sigterm() { SIGNAL_RC=143; exit 143; }

load_run_meta() {
    if [ -f "$RUN_META_PATH" ]; then
        local r c cid u x xd hr xr
        r="$(sed -n 's/^run_id=//p' "$RUN_META_PATH" | sed -n '1,1p')"
        c="$(sed -n 's/^container=//p' "$RUN_META_PATH" | sed -n '1,1p')"
        cid="$(sed -n 's/^container_id=//p' "$RUN_META_PATH" | sed -n '1,1p')"
        u="$(sed -n 's/^uds_dir=//p' "$RUN_META_PATH" | sed -n '1,1p')"
        x="$(sed -n 's/^xauth_file=//p' "$RUN_META_PATH" | sed -n '1,1p')"
        xd="$(sed -n 's/^xauth_dir=//p' "$RUN_META_PATH" | sed -n '1,1p')"
        hr="$(sed -n 's/^host_relay_pid=//p' "$RUN_META_PATH" | sed -n '1,1p')"
        xr="$(sed -n 's/^x11_relay_pid=//p' "$RUN_META_PATH" | sed -n '1,1p')"
        [ -n "$r" ] && RUN_ID="$r"
        [ -n "$c" ] && CONT_NAME="$c"
        [ -n "$cid" ] && CONT_ID="$cid"
        [ -n "$u" ] && RUN_UDS_DIR="$u"
        [ -n "$x" ] && RUN_XAUTH_FILE="$x"
        [ -n "$xd" ] && RUN_XAUTH_DIR="$xd"
        [ -n "$hr" ] && RUN_HOST_RELAY_PID="$hr"
        [ -n "$xr" ] && RUN_X11_RELAY_PID="$xr"
    fi
    if [ -z "$CONT_ID" ] && [ -f "$READY_PATH" ]; then
        CONT_ID="$(sed -n 's/.*container_id=\([^ ]*\).*/\1/p' "$READY_PATH" | sed -n '1,1p')"
    fi
    if [ -z "$RUN_ID" ] && [ -f "$READY_PATH" ]; then
        RUN_ID="$(sed -n 's/.*run_id=\([^ ]*\).*/\1/p' "$READY_PATH" | sed -n '1,1p')"
    fi
}

list_own_container_ids() {
    local filt="" out="" rc=0
    DOCKER_QUERY_OK=1
    if [[ "$CONT_ID" =~ ^[0-9a-f]{12,64}$ ]]; then
        filt="id=${CONT_ID}"
    elif [ -n "$RUN_ID" ]; then
        filt="label=gazebo_sim_run_id=${RUN_ID}"
    else
        return 0
    fi
    set +e
    out="$(docker ps -a -q --no-trunc --filter "$filt" 2>&1)"
    rc=$?
    set -e
    if [ "$rc" -ne 0 ]; then
        DOCKER_QUERY_OK=0
        echo "[verify_gpu_host] FAIL: docker ps query failed (rc=${rc}): ${out}" >&2
        return 1
    fi
    printf '%s\n' "$out"
}

stop_launcher() {
    if [ -n "$LAUNCHER_PID" ]; then
        stop_pid_if_cmdline_matches "$LAUNCHER_PID" 100 "run_gazebo_sim.sh" "$READY_PATH"
        LAUNCHER_PID=""
    fi
}

reclaim_run_artifacts() {
    local settle="${1:-0}" cids="" cid=""
    load_run_meta
    if cids="$(list_own_container_ids)"; then
        while IFS= read -r cid; do
            [ -n "$cid" ] && docker rm -f "$cid" >/dev/null 2>&1 || true
        done <<<"$cids"
    fi
    if [ "$settle" = "1" ]; then
        sleep 0.5
        if cids="$(list_own_container_ids)"; then
            while IFS= read -r cid; do
                [ -n "$cid" ] && docker rm -f "$cid" >/dev/null 2>&1 || true
            done <<<"$cids"
        fi
    fi
    if [ -n "$RUN_UDS_DIR" ]; then
        [ -n "$RUN_HOST_RELAY_PID" ] && stop_pid_if_cmdline_matches "$RUN_HOST_RELAY_PID" 20 "tcp_uds_relay.py" "$RUN_UDS_DIR"
        [ -n "$RUN_X11_RELAY_PID" ] && stop_pid_if_cmdline_matches "$RUN_X11_RELAY_PID" 20 "tcp_uds_relay.py" "$RUN_UDS_DIR"
    fi
    if [ -n "$RUN_XAUTH_FILE" ] && [ -f "$RUN_XAUTH_FILE" ] \
        && [[ "$(basename "$RUN_XAUTH_FILE")" == xauth.* ]] \
        && [[ "$(basename "$(dirname "$RUN_XAUTH_FILE")")" == gazebo_sim_xauth.* ]]; then
        rm -f "$RUN_XAUTH_FILE"
    fi
    if [ -n "$RUN_XAUTH_DIR" ] && [ -d "$RUN_XAUTH_DIR" ] && [[ "$(basename "$RUN_XAUTH_DIR")" == gazebo_sim_xauth.* ]]; then
        rm -rf "$RUN_XAUTH_DIR"
    fi
    if [ -n "$RUN_UDS_DIR" ] && [ -d "$RUN_UDS_DIR" ] && [[ "$(basename "$RUN_UDS_DIR")" == gazebo_sim_uds.* ]]; then
        rm -rf "$RUN_UDS_DIR"
    fi
}

count_leftover_relays() {
    local n=0 pid
    if [ -n "$RUN_UDS_DIR" ]; then
        for pid in "$RUN_HOST_RELAY_PID" "$RUN_X11_RELAY_PID"; do
            if [ -n "$pid" ] && _pid_cmdline_matches "$pid" "tcp_uds_relay.py" "$RUN_UDS_DIR"; then
                n=$((n + 1))
            fi
        done
    fi
    echo "$n"
}

cleanup() {
    local rc=$? settle=0 cids="" left=0 left_relays=0
    trap - EXIT INT TERM
    [ "$SIGNAL_RC" -ne 0 ] && rc="$SIGNAL_RC"
    [ "$rc" -ne 0 ] && settle=1
    stop_launcher
    reclaim_run_artifacts "$settle"
    if [ -n "$CONT_ID" ] || [ -n "$RUN_ID" ]; then
        if cids="$(list_own_container_ids)"; then
            left="$(printf '%s\n' "$cids" | sed '/^$/d' | wc -l)"
        else
            left=1
            rc=1
        fi
        left_relays="$(count_leftover_relays)"
        if [ "$left" -ne 0 ] || [ "$left_relays" -ne 0 ]; then
            echo "[verify_gpu_host] FAIL: leftover artifacts id=${CONT_ID:-none} run_id=${RUN_ID:-none} containers=${left} relays=${left_relays}" >&2
            rc=1
        fi
    fi
    rm -rf "$WORK_DIR"
    exit "$rc"
}
trap on_sigint INT
trap on_sigterm TERM
trap cleanup EXIT

snapshot_sockets() {
    local out_json="$1"
    python3 -B - "$out_json" <<'PY'
import json
import sys

def parse_table(path, proto, is_v6):
    rows = []
    try:
        lines = open(path, encoding="utf-8", errors="replace").readlines()[1:]
    except OSError:
        return rows
    for line in lines:
        fields = line.split()
        if len(fields) < 4:
            continue
        state = fields[3]
        if proto.startswith("tcp") and state != "0A":
            continue
        addr_hex, port_hex = fields[1].split(":", 1)
        port = int(port_hex, 16)
        if not is_v6:
            octets = [str(int(addr_hex[i:i+2], 16)) for i in (6, 4, 2, 0)]
            addr = ".".join(octets)
        else:
            addr = addr_hex
        rows.append([proto, addr, port, state])
    rows.sort()
    return rows

snap = {
    "tcp": parse_table("/proc/net/tcp", "tcp", False),
    "tcp6": parse_table("/proc/net/tcp6", "tcp6", True),
    "udp": parse_table("/proc/net/udp", "udp", False),
    "udp6": parse_table("/proc/net/udp6", "udp6", True),
}
with open(sys.argv[1], "w", encoding="utf-8") as fh:
    json.dump(snap, fh)
PY
}

diff_sockets() {
    local before_json="$1"
    local other_json="$2"
    local label="$3"
    local allowed_ports_csv="$4"
    python3 -B - "$before_json" "$other_json" "$label" "$allowed_ports_csv" <<'PY'
import json
import sys

before = json.load(open(sys.argv[1], encoding="utf-8"))
other = json.load(open(sys.argv[2], encoding="utf-8"))
label = sys.argv[3]
allowed = {int(p) for p in sys.argv[4].split(",") if p}

new_tcp = []
wildcard_tcp = []
unexpected_tcp = []
new_udp = []

for tbl in ("tcp", "tcp6"):
    bset = {tuple(r) for r in before[tbl]}
    for r in other[tbl]:
        t = tuple(r)
        if t not in bset:
            new_tcp.append(t)
            _, addr, port, _ = t
            if addr in ("0.0.0.0", "00000000000000000000000000000000"):
                wildcard_tcp.append(t)
            elif addr != "127.0.0.1" or port not in allowed:
                unexpected_tcp.append(t)

for tbl in ("udp", "udp6"):
    bset = {tuple(r) for r in before[tbl]}
    for r in other[tbl]:
        t = tuple(r)
        if t not in bset:
            new_udp.append(t)

ports_found = sorted({t[2] for t in new_tcp if t[1] == "127.0.0.1"})
print(
    f"SOCKET_DIFF[{label}]: new_tcp={len(new_tcp)} loopback_ports={ports_found} "
    f"wildcard_tcp={len(wildcard_tcp)} unexpected_tcp={len(unexpected_tcp)} new_udp={len(new_udp)}",
    flush=True,
)
if wildcard_tcp or unexpected_tcp or new_udp:
    print(f"SOCKET_DIFF_DETAIL[{label}]: wildcard={wildcard_tcp} unexpected={unexpected_tcp} udp={new_udp}", file=sys.stderr)
    sys.exit(1)
PY
}

read_gpu_vram_mb() {
    if ! command -v nvidia-smi >/dev/null 2>&1; then
        echo "0"
        return 0
    fi
    local val
    val="$(nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits 2>/dev/null | sed -n '1,1p' | tr -d ' ')"
    echo "${val:-0}"
}

HOST_NAME="$(hostname)"
HOST_LOAD="$(cut -d' ' -f1-3 /proc/loadavg)"
echo "GPU_HOST_VERIFY_START: host=${HOST_NAME} load=\"${HOST_LOAD}\" gpu=${GPU_MODE} min_rtf=${MIN_RTF} image=${IMAGE}"

# Step 1: Preflight (with DISPLAY="" for headless surfaceless EGL probe proof).
DISPLAY="" "${RUNTIME_DIR}/sim_gpu_preflight.sh" --gpu "$GPU_MODE" --image "$IMAGE" --check-container-egl

# Step 2: Baseline 4-table host socket & VRAM snapshot.
snapshot_sockets "${WORK_DIR}/sock_before.json"
VRAM_BEFORE_MB="$(read_gpu_vram_mb)"

# Step 3: Start isolated launcher in background and wait for READY.
DISPLAY="" "${SCRIPT_DIR}/../run_gazebo_sim.sh" \
    --headless \
    --gpu "$GPU_MODE" \
    --world "$WORLD" \
    --image "$IMAGE" \
    --expose-ground-truth \
    --ready-file "$READY_PATH" \
    --run-meta-file "$RUN_META_PATH" \
    --run-id "$RUN_ID" \
    > "${WORK_DIR}/launcher.log" 2>&1 &
LAUNCHER_PID=$!

for _ in $(seq 1 120); do
    if [ -f "$READY_PATH" ]; then
        break
    fi
    if [ ! -d "/proc/${LAUNCHER_PID}" ]; then
        echo "[verify_gpu_host] FAIL: launcher exited before ready:" >&2
        cat "${WORK_DIR}/launcher.log" >&2
        exit 1
    fi
    sleep 0.25
done
if [ ! -f "$READY_PATH" ]; then
    echo "[verify_gpu_host] FAIL: timed out waiting for launcher ready" >&2
    cat "${WORK_DIR}/launcher.log" >&2
    exit 1
fi

load_run_meta
if ! [[ "$CONT_ID" =~ ^[0-9a-f]{12,64}$ ]]; then
    echo "[verify_gpu_host] FAIL: launcher did not record a valid container_id (got '${CONT_ID}')" >&2
    exit 1
fi
NET_MODE="$(docker inspect -f '{{.HostConfig.NetworkMode}}' "$CONT_ID")"
echo "CONTAINER_INSPECT: name=${CONT_NAME} id=${CONT_ID} NetworkMode=${NET_MODE}"
if [ "$NET_MODE" != "none" ]; then
    echo "[verify_gpu_host] FAIL: expected NetworkMode=none, got '${NET_MODE}'" >&2
    exit 1
fi

# Step 4: During-run 4-table socket diff + parity/RTF gate + VRAM peak check.
snapshot_sockets "${WORK_DIR}/sock_during.json"
diff_sockets "${WORK_DIR}/sock_before.json" "${WORK_DIR}/sock_during.json" "during" "26550,26551,26560,26561,26570,26595"

set +e
python3 -B "${SCRIPT_DIR}/zmtp_parity_check.py" \
    --host 127.0.0.1 \
    --mode-label "headless_${GPU_MODE}" \
    --min-rtf "$MIN_RTF" \
    --timeout-s "$TIMEOUT_S"
PARITY_RC=$?
set -e

VRAM_DURING_MB="$(read_gpu_vram_mb)"
VRAM_DELTA_MB=$((VRAM_DURING_MB - VRAM_BEFORE_MB))
if [ "$VRAM_DELTA_MB" -lt 0 ]; then
    VRAM_DELTA_MB=0
fi
echo "GPU_VRAM: before_mb=${VRAM_BEFORE_MB} during_mb=${VRAM_DURING_MB} delta_mb=${VRAM_DELTA_MB} max_mb=${MAX_VRAM_MB}"

# Step 5: Stop launcher cleanly and verify zero leftover containers, relays, and ephemeral directories.
stop_launcher
reclaim_run_artifacts 0
sleep 0.5
snapshot_sockets "${WORK_DIR}/sock_after.json"
diff_sockets "${WORK_DIR}/sock_before.json" "${WORK_DIR}/sock_after.json" "after" ""

LEFT_CONT_QUERY_OK=1
if LEFT_CONT_OUT="$(list_own_container_ids)"; then
    LEFT_CONT="$(printf '%s\n' "$LEFT_CONT_OUT" | sed '/^$/d' | wc -l)"
else
    LEFT_CONT_QUERY_OK=0
    LEFT_CONT=1
fi
LEFT_RELAYS="$(count_leftover_relays)"
LEFT_UDS=0
if [ -n "$RUN_UDS_DIR" ] && [ -d "$RUN_UDS_DIR" ]; then
    LEFT_UDS=1
fi
LEFT_XAUTH=0
if [ -n "$RUN_XAUTH_DIR" ] && [ -d "$RUN_XAUTH_DIR" ]; then
    LEFT_XAUTH=1
fi
echo "TEARDOWN_CHECK: docker_query_ok=${LEFT_CONT_QUERY_OK} leftover_containers=${LEFT_CONT} leftover_relays=${LEFT_RELAYS} leftover_uds_dirs=${LEFT_UDS} leftover_xauth_dirs=${LEFT_XAUTH}"
if [ "$LEFT_CONT_QUERY_OK" -ne 1 ] || [ "$LEFT_CONT" -ne 0 ] || [ "$LEFT_RELAYS" -ne 0 ] || [ "$LEFT_UDS" -ne 0 ] || [ "$LEFT_XAUTH" -ne 0 ]; then
    echo "[verify_gpu_host] FAIL: teardown verification failed or artifacts left behind (id=${CONT_ID} uds=${RUN_UDS_DIR} xauth=${RUN_XAUTH_DIR})" >&2
    exit 1
fi

if [ "$PARITY_RC" -eq 3 ]; then
    echo "GPU_HOST_VERIFY: VOID host=${HOST_NAME} load=\"$(cut -d' ' -f1-3 /proc/loadavg)\" vram_delta_mb=${VRAM_DELTA_MB}"
    exit 3
fi
if [ "$PARITY_RC" -ne 0 ]; then
    echo "GPU_HOST_VERIFY: FAIL host=${HOST_NAME} parity_rc=${PARITY_RC}"
    exit "$PARITY_RC"
fi
if [ "$GPU_MODE" = "nvidia" ] && [ "$VRAM_DELTA_MB" -ge "$MAX_VRAM_MB" ]; then
    echo "GPU_HOST_VERIFY: FAIL host=${HOST_NAME} vram_delta_mb=${VRAM_DELTA_MB} >= ${MAX_VRAM_MB}"
    exit 1
fi

echo "GPU_HOST_VERIFY: PASS host=${HOST_NAME} gpu=${GPU_MODE} network=none vram_delta_mb=${VRAM_DELTA_MB} leftovers=0"
