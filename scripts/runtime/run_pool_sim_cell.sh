#!/usr/bin/env bash
# Wrapper for running a simulator command inside a buildpool --kind sim lease.
# Usage: run_pool_sim_cell.sh -- <command...>
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./pid_guard.sh
source "${SCRIPT_DIR}/pid_guard.sh"

usage() {
    cat <<'EOF'
Usage: run_pool_sim_cell.sh [--] <command...>

Buildpool --kind sim cell wrapper:
  - Exports GZ_SIM_CPUSET and GZ_WEB_CPUSET from BUILDPOOL_SIM_CPUSET (when set)
  - Exports GZ_WEB_DOCKER_LABELS="buildpool_run=${BUILDPOOL_SIM_RUN_ID}" (when set)
  - Writes an initial "<unix_s> idle" heartbeat to BUILDPOOL_SIM_RTF_FILE (when set)
  - Runs pool_sim_rtf_heartbeat.py in the background and stops it cleanly on EXIT
  - Runs <command...> and returns its exit code
EOF
}

if [ $# -eq 0 ]; then
    usage >&2
    exit 2
fi

case "$1" in
    -h|--help)
        usage
        exit 0
        ;;
    --)
        shift
        ;;
esac

if [ $# -eq 0 ]; then
    echo "[run_pool_sim_cell] REFUSED: missing command after --" >&2
    usage >&2
    exit 2
fi

if [ -n "${BUILDPOOL_SIM_CPUSET:-}" ]; then
    export GZ_SIM_CPUSET="${BUILDPOOL_SIM_CPUSET}"
    export GZ_WEB_CPUSET="${BUILDPOOL_SIM_CPUSET}"
    if [ "${GZ_SIM_CPUSET_NO_SPLIT:-0}" != "1" ] && [ -f "${SCRIPT_DIR}/split_cpuset_by_core.py" ]; then
        _split_out=""
        if _split_out="$(python3 -B "${SCRIPT_DIR}/split_cpuset_by_core.py" "${BUILDPOOL_SIM_CPUSET}" 2>/dev/null)"; then
            read -r _sim_set _web_set <<< "$_split_out"
            if [ -n "${_sim_set:-}" ] && [ -n "${_web_set:-}" ]; then
                export GZ_SIM_CPUSET="${_sim_set}"
                export GZ_WEB_CPUSET="${_web_set}"
            fi
        fi
    fi
fi
if [ -n "${BUILDPOOL_SIM_RUN_ID:-}" ]; then
    export GZ_WEB_DOCKER_LABELS="buildpool_run=${BUILDPOOL_SIM_RUN_ID}"
fi

RTF_FILE="${BUILDPOOL_SIM_RTF_FILE:-}"
SIM_SLOT="${BUILDPOOL_SIM_SLOT:-0}"
HEARTBEAT_PID=""
WATCH_PID=""
CMD_PID=""
SIGNAL_RC=0

watch_cell_parent() {
    exec python3 -B - "$@" <<'PYCELLWATCH'
import os, select, signal, sys
cell = os.pidfd_open(int(sys.argv[2]))
try:
    parent = os.pidfd_open(int(sys.argv[1]))
except ProcessLookupError:
    pass
else:
    select.select([parent], [], [])
try:
    signal.pidfd_send_signal(cell, signal.SIGTERM)
except ProcessLookupError:
    pass
PYCELLWATCH
}

write_idle_heartbeat() {
    [ -n "$RTF_FILE" ] || return 0
    local rtf_dir tmp_file
    rtf_dir="$(dirname -- "$RTF_FILE")"
    mkdir -p "$rtf_dir"
    tmp_file="${rtf_dir}/.$(basename -- "$RTF_FILE").tmp.$$"
    printf '%s idle\n' "$(date +%s)" > "$tmp_file"
    mv -f "$tmp_file" "$RTF_FILE"
}

cleanup() {
    local rc=$?
    trap - EXIT
    trap '' INT TERM HUP
    if [ "$SIGNAL_RC" -ne 0 ]; then
        rc="$SIGNAL_RC"
    fi
    if [ -n "$WATCH_PID" ]; then
        kill "$WATCH_PID" 2>/dev/null || true
        wait "$WATCH_PID" 2>/dev/null || true
    fi
    if [ -n "$CMD_PID" ] && kill -0 "$CMD_PID" 2>/dev/null; then
        kill -TERM "$CMD_PID" 2>/dev/null || true
        wait "$CMD_PID" 2>/dev/null || true
    fi
    if [ -n "$HEARTBEAT_PID" ]; then
        stop_pid_if_cmdline_matches "$HEARTBEAT_PID" 20 "pool_sim_rtf_heartbeat.py" "$RTF_FILE"
        wait "$HEARTBEAT_PID" 2>/dev/null || true
    fi
    if [ -n "$RTF_FILE" ] && [ -e "$RTF_FILE" ]; then
        write_idle_heartbeat || true
    fi
    exit "$rc"
}

on_signal() {
    local sig="$1" code="$2"
    SIGNAL_RC="$code"
    if [ -n "$CMD_PID" ] && kill -0 "$CMD_PID" 2>/dev/null; then
        kill "-${sig}" "$CMD_PID" 2>/dev/null || true
    fi
    exit "$code"
}

trap 'on_signal INT 130' INT
trap 'on_signal TERM 143' TERM
trap 'on_signal HUP 129' HUP
trap cleanup EXIT

if [ ! -t 0 ] && [ "${PPID:-1}" -gt 1 ] && [ "${POOL_SIM_CELL_NO_PPID_WATCH:-0}" != "1" ]; then
    watch_cell_parent "$PPID" "$$" &
    WATCH_PID=$!
fi

if [ -n "$RTF_FILE" ]; then
    write_idle_heartbeat
    python3 -B "${SCRIPT_DIR}/pool_sim_rtf_heartbeat.py" \
        --slot "$SIM_SLOT" \
        --rtf-file "$RTF_FILE" \
        --parent-pid "$$" &
    HEARTBEAT_PID=$!
fi

"$@" &
CMD_PID=$!
CMD_RC=0
wait "$CMD_PID" || CMD_RC=$?
CMD_PID=""
exit "$CMD_RC"
