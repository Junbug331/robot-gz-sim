#!/usr/bin/env bash
# Shared single-PID teardown helper enforcing command-line verification before every signal.
# Usage: source pid_guard.sh; stop_pid_if_cmdline_matches <pid> <timeout_tenths> <needle1> [needle2 ...]

_pid_cmdline_matches() {
    local pid="$1"
    shift
    if [ -z "$pid" ] || [ ! -r "/proc/${pid}/cmdline" ]; then
        return 1
    fi
    local cmdline=""
    cmdline="$(tr '\0' ' ' < "/proc/${pid}/cmdline" 2>/dev/null || true)"
    if [ -z "$cmdline" ]; then
        return 1
    fi
    local needle
    for needle in "$@"; do
        if [[ "$cmdline" != *"$needle"* ]]; then
            return 1
        fi
    done
    return 0
}

stop_pid_if_cmdline_matches() {
    local pid="$1"
    local timeout_tenths="$2"
    shift 2
    if [ -z "$pid" ] || [ ! -d "/proc/${pid}" ]; then
        return 0
    fi
    if ! _pid_cmdline_matches "$pid" "$@"; then
        echo "[pid_guard] REFUSED: pid=${pid} cmdline does not match expected needles; not signaling" >&2
        return 0
    fi
    kill -TERM "$pid" 2>/dev/null || true
    local tick=0
    while [ "$tick" -lt "$timeout_tenths" ]; do
        if [ ! -d "/proc/${pid}" ]; then
            return 0
        fi
        sleep 0.1
        tick=$((tick + 1))
    done
    if [ -d "/proc/${pid}" ]; then
        if ! _pid_cmdline_matches "$pid" "$@"; then
            echo "[pid_guard] REFUSED: pid=${pid} cmdline changed before SIGKILL; not signaling" >&2
            return 0
        fi
        kill -KILL "$pid" 2>/dev/null || true
    fi
}

watch_sim_parent() {
    # pidfds observe exit even if the parent is a zombie or its PID is reused.
    exec python3 -B - "$@" <<'PYWATCH'
import os, re, select, signal, subprocess, sys
launcher = os.pidfd_open(int(sys.argv[2]))
try:
    parent = os.pidfd_open(int(sys.argv[1]))
except ProcessLookupError:
    pass
else:
    select.select([parent], [], [])
try:
    signal.pidfd_send_signal(launcher, signal.SIGUSR1)
except ProcessLookupError:
    sys.exit(0)
# Bash defers its trap during a foreground command.
owned = subprocess.check_output(["docker", "ps", "-aq", "--no-trunc", "--filter",
                                 "label=gazebo_sim_run_id=" + sys.argv[3]], text=True)
for cid in owned.splitlines():
    if re.fullmatch(r"[0-9a-f]{64}", cid):
        subprocess.run(["docker", "rm", "-f", cid], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
PYWATCH
}
