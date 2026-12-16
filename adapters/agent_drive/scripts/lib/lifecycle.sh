# Process lifecycle, container teardown, readiness polling, and log pruning for adapter launchers.
# Sourced by gazebo_robot_helpers.sh under set -euo pipefail; not directly executable.

prune_auto_log_dirs() {
    local log_parent="$1" keep_dir="$2" max_keep="$3" marker_name="${4:-.gazebo_robot_auto_log}"
    [ -d "$log_parent" ] || return 0
    python3 -B - "$log_parent" "$keep_dir" "$max_keep" "${GAZEBO_DIR}/robots" "$marker_name" <<'PY'
import os, re, shutil, sys
parent = os.path.abspath(sys.argv[1])
keep = os.path.abspath(sys.argv[2])
max_keep = max(1, int(sys.argv[3]))
robots_dir = sys.argv[4]
marker_name = sys.argv[5]
own_pat = re.compile(r"^[A-Za-z0-9_.-]+_[0-9]{8}_[0-9]{6}_([0-9]+)$")
entries = []
for name in os.listdir(parent):
    m = own_pat.match(name)
    if not m:
        continue
    path = os.path.join(parent, name)
    if os.path.islink(path) or not os.path.isdir(path):
        continue
    stem = name.rsplit("_", 3)[0]
    marker = os.path.join(path, marker_name)
    if marker_name == ".gazebo_robot_auto_log" and not os.path.isfile(os.path.join(robots_dir, stem + ".robot.yaml")):
        continue
    if os.path.islink(marker) or not os.path.isfile(marker):
        continue
    if path == keep or os.path.isdir(f"/proc/{m.group(1)}"):
        continue
    try:
        mtime = os.path.getmtime(path)
    except OSError:
        continue
    entries.append((mtime, path))
entries.sort(key=lambda item: item[0], reverse=True)
for _, path in entries[max(0, max_keep - 1):]:
    shutil.rmtree(path, ignore_errors=True)
PY
}

start_speed_monitor() {
    parse_gazebo_meta "${RUN_DIR}/gazebo.meta"
    : > "${LOG_DIR}/sim_speed.log"
    python3 -uB "${SIM_SCRIPTS:-${SCRIPT_DIR}/../../../scripts}/checks/sim_clock_ratio.py" --container "$META_CONTAINER_ID" \
        --startup-timeout-s "$TIMEOUT_S" --stopping-file "${RUN_DIR}/gazebo.meta.stopping" \
        --monitor "${LOG_DIR}/sim_speed.log" >&2 &
    SPEED_PID=$!
    while [ ! -s "${LOG_DIR}/sim_speed.log" ] && kill -0 "$SPEED_PID" 2>/dev/null; do
        sleep 0.1
    done
}

sim_is_exiting() {
    [ -n "$SIM_PID" ] || return 1
    if [ -f "${RUN_DIR}/gazebo.meta.stopping" ] || ! kill -0 "$SIM_PID" 2>/dev/null; then
        return 0
    fi
    parse_gazebo_meta "${RUN_DIR}/gazebo.meta"
    [[ "$META_CONTAINER_ID" =~ ^[0-9a-f]{12,64}$ ]] || return 1
    local running
    running="$(docker inspect -f '{{.State.Running}}' "$META_CONTAINER_ID" 2>/dev/null)" || return 1
    [ "$running" = false ]
}

META_CONTAINER_ID=""
META_CONTAINER_NAME=""
META_RUN_ID=""
META_UDS_DIR=""
META_XAUTH_FILE=""
META_XAUTH_DIR=""
META_HOST_RELAY_PID=""
META_X11_RELAY_PID=""

parse_gazebo_meta() {
    local meta_file="$1"
    META_CONTAINER_ID=""
    META_CONTAINER_NAME=""
    META_RUN_ID=""
    META_UDS_DIR=""
    META_XAUTH_FILE=""
    META_XAUTH_DIR=""
    META_HOST_RELAY_PID=""
    META_X11_RELAY_PID=""
    [ -f "$meta_file" ] || return 0
    local key val
    while IFS='=' read -r key val; do
        case "$key" in
            container) META_CONTAINER_NAME="$val" ;;
            container_id) META_CONTAINER_ID="$val" ;;
            run_id) META_RUN_ID="$val" ;;
            uds_dir) META_UDS_DIR="$val" ;;
            xauth_file) META_XAUTH_FILE="$val" ;;
            xauth_dir) META_XAUTH_DIR="$val" ;;
            host_relay_pid) META_HOST_RELAY_PID="$val" ;;
            x11_relay_pid) META_X11_RELAY_PID="$val" ;;
        esac
    done <"$meta_file"
}

docker_rm_checked() {
    local cid="$1"
    local err=""
    if ! err="$(docker rm -f "$cid" 2>&1 >/dev/null)"; then
        case "$err" in
            *"No such container"*|*"already in progress"*) ;;
            *) echo "[run_gazebo_robot] WARN: docker rm -f ${cid} failed: ${err}" >&2 ;;
        esac
    fi
}

stop_ephemeral_web_container() {
    local cid_file="$1"
    [ -n "$cid_file" ] && [ -s "$cid_file" ] || return 0
    local cid=""
    cid="$(tr -d ' \t\r\n' <"$cid_file" 2>/dev/null || true)"
    if [[ "$cid" =~ ^[0-9a-f]{12,64}$ ]]; then
        timeout -k 2 10 docker stop -t 5 "$cid" >/dev/null 2>&1 || true
        docker_rm_checked "$cid"
    fi
}

start_ephemeral_web_watchdog() {
    local parent_pid="$1" cid_file="$2"
    python3 -B - "$parent_pid" "$cid_file" >/dev/null 2>&1 <<'PY' &
import os, select, subprocess, sys, time
ppid = int(sys.argv[1])
cid_file = sys.argv[2]
try:
    fd = os.pidfd_open(ppid)
except OSError:
    sys.exit(0)
try:
    select.select([fd], [], [])
finally:
    os.close(fd)
for _ in range(5):
    if os.path.isfile(cid_file) and os.path.getsize(cid_file) > 0:
        break
    time.sleep(0.05)
if os.path.isfile(cid_file):
    try:
        cid = open(cid_file, encoding="utf-8").read().strip()
    except OSError:
        cid = ""
    if cid:
        subprocess.run(["docker", "stop", "-t", "5", cid], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
        subprocess.run(["docker", "rm", "-f", cid], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
PY
    echo "$!"
}

stop_child_with_exec_grace() {
    local pid="$1" timeout_tenths="$2"
    shift 2
    [ -n "$pid" ] && [ -d "/proc/${pid}" ] || return 0
    local i cmd
    for i in 1 2 3 4 5; do
        [ -r "/proc/${pid}/cmdline" ] || return 0
        cmd="$(tr '\0' ' ' <"/proc/${pid}/cmdline" 2>/dev/null || true)"
        case "$cmd" in
            *run_gazebo_robot.sh*|*run_gazebo_fleet.sh*) sleep 0.1 ;;
            *) break ;;
        esac
    done
    stop_pid_if_cmdline_matches "$pid" "$timeout_tenths" "$@"
}

stop_web_process() {
    local container="$1" run_dir="$2" cont_run_dir="$3" web_pid="$4" web_cid_file="${5:-}"
    local needle="${cont_run_dir}/profile/main.yaml"
    if [ -n "$web_cid_file" ]; then
        stop_ephemeral_web_container "$web_cid_file"
    fi
    if [ -n "$container" ] && [ -n "$run_dir" ]; then
        local cpid=""
        if [ -f "${run_dir}/agent_drive.pid" ]; then
            cpid="$(tr -dc '0-9' <"${run_dir}/agent_drive.pid" 2>/dev/null || true)"
        fi
        docker exec "$container" bash -c '
            cpid="$1"; needle="$2"
            kill_pid() {
                local p="$1"
                [ -r "/proc/${p}/cmdline" ] || return 0
                local cmd
                cmd="$(tr "\0" " " <"/proc/${p}/cmdline" 2>/dev/null || true)"
                case "$cmd" in *"$needle"*) ;; *) return 0 ;; esac
                kill -TERM "$p" 2>/dev/null || true
                for _ in $(seq 1 30); do
                    [ ! -d "/proc/${p}" ] && return 0
                    sleep 0.1
                done
                [ -r "/proc/${p}/cmdline" ] || return 0
                cmd="$(tr "\0" " " <"/proc/${p}/cmdline" 2>/dev/null || true)"
                case "$cmd" in *"$needle"*) kill -KILL "$p" 2>/dev/null || true ;; esac
            }
            [ -n "$cpid" ] && kill_pid "$cpid"
            for entry in /proc/[0-9]*; do
                p="${entry#/proc/}"
                [ "$p" = "$$" ] && continue
                [ "$p" = "$cpid" ] && continue
                kill_pid "$p"
            done
        ' _ "$cpid" "$needle" || echo "[run_gazebo_robot] WARN: failed to stop web_live in container ${container}" >&2
    fi
    if [ -n "$web_pid" ]; then
        if [ -n "$web_cid_file" ]; then
            stop_child_with_exec_grace "$web_pid" 30 "docker" "$web_cid_file"
        elif [ -n "$container" ]; then
            stop_child_with_exec_grace "$web_pid" 30 "$container" "$cont_run_dir"
        else
            stop_child_with_exec_grace "$web_pid" 30 "main.yaml" "$cont_run_dir"
        fi
    fi
}

stop_sim_process() {
    local run_dir="$1" sim_pid="$2"
    if [ -n "$sim_pid" ]; then
        stop_child_with_exec_grace "$sim_pid" 200 "run_gazebo_sim.sh" "$run_dir"
    fi
    [ -n "$run_dir" ] || return 0
    parse_gazebo_meta "${run_dir}/gazebo.meta"
    if [[ "$META_CONTAINER_ID" =~ ^[0-9a-f]{12,64}$ ]]; then
        docker_rm_checked "$META_CONTAINER_ID"
    fi
    if [[ "$META_RUN_ID" =~ ^[A-Za-z0-9_.-]{6,64}$ ]]; then
        local ps_out="" cid=""
        if ps_out="$(docker ps -a -q --no-trunc --filter "label=gazebo_sim_run_id=${META_RUN_ID}" 2>&1)"; then
            while IFS= read -r cid; do
                if [[ "$cid" =~ ^[0-9a-f]{12,64}$ ]]; then
                    docker_rm_checked "$cid"
                elif [ -n "$cid" ]; then
                    echo "[run_gazebo_robot] WARN: ignoring non-ID docker ps line: ${cid}" >&2
                fi
            done <<< "$ps_out"
        else
            echo "[run_gazebo_robot] WARN: docker ps leftover sweep failed for run_id=${META_RUN_ID}: ${ps_out}" >&2
        fi
    fi
    if [ -n "$META_UDS_DIR" ]; then
        if [ -n "$META_HOST_RELAY_PID" ]; then
            stop_pid_if_cmdline_matches "$META_HOST_RELAY_PID" 20 "tcp_uds_relay.py" "$META_UDS_DIR"
        fi
        if [ -n "$META_X11_RELAY_PID" ]; then
            stop_pid_if_cmdline_matches "$META_X11_RELAY_PID" 20 "tcp_uds_relay.py" "$META_UDS_DIR"
        fi
    fi
    if [ -n "$META_XAUTH_FILE" ] && [ -f "$META_XAUTH_FILE" ] && [[ "$(basename "$META_XAUTH_FILE")" == xauth.* ]]; then
        rm -f "$META_XAUTH_FILE"
    fi
    if [ -n "$META_XAUTH_DIR" ] && [ -d "$META_XAUTH_DIR" ] && [[ "$(basename "$META_XAUTH_DIR")" == gazebo_sim_xauth.* ]]; then
        rm -rf "$META_XAUTH_DIR"
    fi
    if [ -n "$META_UDS_DIR" ] && [ -d "$META_UDS_DIR" ] && [[ "$(basename "$META_UDS_DIR")" == gazebo_sim_uds.* ]]; then
        rm -rf "$META_UDS_DIR"
    fi
}

wait_for_web_and_robot() {
    local web_port="$1" timeout_s="$2" web_pid="$3" sim_pid="$4" web_log="$5" sim_log="$6"
    local deadline_s now_s http_ok=0
    deadline_s="$(python3 -c 'import sys, time; print(f"{time.monotonic() + float(sys.argv[1]):.3f}")' "$timeout_s")"
    while true; do
        if [ ! -d "/proc/${web_pid}" ]; then
            echo "[run_gazebo_robot] FATAL: agent_drive_web_live exited before becoming ready (see ${web_log}):" >&2
            tail -n 80 "$web_log" >&2 || true
            return 1
        fi
        if [ ! -d "/proc/${sim_pid}" ]; then
            echo "[run_gazebo_robot] FATAL: Gazebo exited while waiting for agent_drive_web_live (see ${sim_log}):" >&2
            tail -n 80 "$sim_log" >&2 || true
            return 1
        fi
        if [ "$http_ok" -eq 0 ]; then
            if python3 -c 'import sys, urllib.request
try:
    with urllib.request.urlopen(f"http://127.0.0.1:{sys.argv[1]}/api/tools", timeout=0.5) as r:
        sys.exit(0 if r.status == 200 else 1)
except Exception:
    sys.exit(1)' "$web_port" 2>/dev/null; then
                http_ok=1
            fi
        fi
        if [ "$http_ok" -eq 1 ]; then
            if python3 -c 'import json, sys, urllib.request
try:
    with urllib.request.urlopen(f"http://127.0.0.1:{sys.argv[1]}/api/motor/status", timeout=0.5) as r:
        data = json.loads(r.read().decode("utf-8"))
        sys.exit(0 if data.get("motor_connected") is True else 1)
except Exception:
    sys.exit(1)' "$web_port" 2>/dev/null; then
                return 0
            fi
        fi
        now_s="$(python3 -c 'import time; print(f"{time.monotonic():.3f}")')"
        if python3 -c 'import sys; sys.exit(0 if float(sys.argv[1]) >= float(sys.argv[2]) else 1)' "$now_s" "$deadline_s"; then
            if [ "$http_ok" -eq 0 ]; then
                echo "[run_gazebo_robot] FATAL: agent_drive_web_live did not answer HTTP on 127.0.0.1:${web_port} within ${timeout_s} s (see ${web_log}):" >&2
            else
                echo "[run_gazebo_robot] FATAL: Gazebo robot did not connect GZ_WHEEL_STATE to web_live within ${timeout_s} s (see ${sim_log} and ${web_log}):" >&2
            fi
            tail -n 80 "$web_log" >&2 || true
            return 1
        fi
        sleep 0.2
    done
}

preselect_deterministic_map() {
    local web_port="$1" map_rel="$2"
    python3 -B - "$web_port" "$map_rel" <<'PY'
import json, sys, urllib.request
port, map_rel = sys.argv[1], sys.argv[2]
req = urllib.request.Request(
    f"http://127.0.0.1:{port}/api/maps/mode",
    data=json.dumps({"mode": "load", "file": map_rel}).encode("utf-8"),
    headers={"Content-Type": "application/json"},
    method="POST",
)
try:
    with urllib.request.urlopen(req, timeout=5) as resp:
        body = resp.read().decode("utf-8", errors="replace")
        if resp.status != 200:
            print(f"[run_gazebo_robot] FATAL: map pre-select HTTP {resp.status}: {body}", file=sys.stderr)
            sys.exit(1)
        data = json.loads(body)
        if data.get("ok") is False or data.get("error"):
            print(f"[run_gazebo_robot] FATAL: map pre-select refused: {body}", file=sys.stderr)
            sys.exit(1)
        print(f"[run_gazebo_robot] Map pre-selected: {map_rel} ({body.strip()})")
except Exception as exc:
    print(f"[run_gazebo_robot] FATAL: map pre-select failed for {map_rel}: {exc}", file=sys.stderr)
    sys.exit(1)
PY
}
