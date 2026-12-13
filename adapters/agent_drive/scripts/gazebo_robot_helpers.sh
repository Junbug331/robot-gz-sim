#!/usr/bin/env bash
# Shared helper functions for run_gazebo_robot.sh (sourced under set -euo pipefail).

gazebo_profile_model() {
    python3 -B - "$@" <<'PY'
import re
import sys
from pathlib import Path

try:
    import yaml
except ImportError:
    print("[run_gazebo_robot] REFUSED: PyYAML (python3-yaml) is required on the host to read profile YAML", file=sys.stderr)
    sys.exit(2)

root, requested = Path(sys.argv[1]), sys.argv[2]
profiles = sorted(root.glob("*/main.yaml"))

def refuse(message):
    print(f"[run_gazebo_robot] REFUSED: {message}", file=sys.stderr)
    sys.exit(2)

def model_name(path):
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
        refuse(f"cannot read profile '{path.parent.name}': {exc}")
    robot = data.get("robot") if isinstance(data, dict) else None
    name = robot.get("description") if isinstance(robot, dict) else None
    return name.strip() if isinstance(name, str) else ""

selected = root / requested / "main.yaml"
if selected.is_file():
    model = model_name(selected)
    if not model:
        refuse(f"profile '{requested}' is missing robot.description")
    if not re.fullmatch(r"[A-Za-z0-9_.-]+", model) or model in (".", ".."):
        refuse(f"profile '{requested}' has invalid robot.description '{model}'")
    print(requested, model)
else:
    robots_dir = root.parent / "robots"
    staged_yaml = robots_dir / f"{requested}.robot.yaml"
    if staged_yaml.is_file():
        try:
            rdata = yaml.safe_load(staged_yaml.read_text(encoding="utf-8")) or {}
        except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
            refuse(f"cannot read robot descriptor '{staged_yaml}': {exc}")
        base_prof = str(rdata.get("base_profile", "")).strip() if isinstance(rdata, dict) else ""
        if base_prof and (root / base_prof / "main.yaml").is_file():
            print(requested, requested)
            sys.exit(0)
    matches = [p.parent.name for p in profiles if model_name(p) == requested]
    if matches:
        if len(matches) > 1:
            refuse(f"model '{requested}' matches multiple profiles: {' '.join(matches)}")
        print(matches[0], requested)
        sys.exit(0)
    if robots_dir.is_dir():
        for r_yaml in sorted(robots_dir.glob("*.robot.yaml")):
            try:
                r_data = yaml.safe_load(r_yaml.read_text(encoding="utf-8")) or {}
                if isinstance(r_data, dict) and r_data.get("sim_model") == requested:
                    matches.append(r_yaml.name[:-len(".robot.yaml")])
            except Exception:
                pass
    if len(matches) > 1:
        direct_matches = [m for m in matches if (root / m / "main.yaml").is_file()]
        if len(direct_matches) == 1:
            matches = direct_matches
        else:
            refuse(f"model '{requested}' matches multiple profiles: {' '.join(matches)}")
    if not matches:
        staged_names = sorted(
            p.name[:-len(".robot.yaml")]
            for p in robots_dir.glob("*.robot.yaml")
            if isinstance((yaml.safe_load(p.read_text(encoding="utf-8")) or {}), dict)
            and (yaml.safe_load(p.read_text(encoding="utf-8")) or {}).get("base_profile")
        ) if robots_dir.is_dir() else []
        all_names = sorted({p.parent.name for p in profiles} | set(staged_names))
        refuse(f"unknown profile or model '{requested}' (profiles: {' '.join(all_names)})")
    print(matches[0], matches[0])
PY
}

gazebo_sim_model_for_profile() {
    python3 -B - "$1" <<'PY'
import re, sys, yaml
path = sys.argv[1]
try:
    data = yaml.safe_load(open(path, encoding="utf-8"))
except Exception as exc:
    print(f"[run_gazebo_robot] REFUSED: cannot read '{path}': {exc}", file=sys.stderr)
    sys.exit(2)
val = data.get("sim_model") if isinstance(data, dict) else None
if not isinstance(val, str) or not re.fullmatch(r"[A-Za-z0-9_.-]+", val) or val in (".", ".."):
    print(f"[run_gazebo_robot] REFUSED: '{path}' missing valid sim_model mapping", file=sys.stderr)
    sys.exit(2)
print(val)
PY
}

gazebo_build_hint() {
    local repo_root="$1" container="$2"
    local repo_name src_dir
    repo_name="$(basename "$repo_root")"
    if [ -n "$container" ]; then
        if [ "$repo_name" = "agent_drive" ] &&
            docker exec "$container" test -f /root/agent_drive/CMakeLists.txt 2>/dev/null; then
            src_dir="/root/agent_drive"
        else
            src_dir="/root/workspace/${repo_name}"
        fi
        cat <<EOF
Build a Gazebo-ON agent_drive_web_live for this checkout inside container '${container}':
  docker exec ${container} bash -lc 'cmake -G Ninja -S ${src_dir} -B ${src_dir}/build_gazebo \\
    -DCMAKE_BUILD_TYPE=Release -DBUILD_ROS_GAZEBO_SIM=ON \\
    -DBUILD_WITH_DINKEY=OFF -DBUILD_WITH_LICENSE_KEY=OFF && \\
    cmake --build ${src_dir}/build_gazebo --target agent_drive_web_live -j "\$(nproc)"'
  (In a non-ROS container without /opt/ros/lyrical/setup.bash, also pass -DGAZEBO_SIM_BUILD_SIMULATOR=OFF.)
EOF
    else
        src_dir="$repo_root"
        cat <<EOF
Build a Gazebo-ON agent_drive_web_live into ${src_dir}/build_gazebo/:
  cmake -G Ninja -S ${src_dir} -B ${src_dir}/build_gazebo \\
    -DCMAKE_BUILD_TYPE=Release -DBUILD_ROS_GAZEBO_SIM=ON \\
    -DBUILD_WITH_DINKEY=OFF -DBUILD_WITH_LICENSE_KEY=OFF && \\
  cmake --build ${src_dir}/build_gazebo --target agent_drive_web_live -j "\$(nproc)"
  (Without /opt/ros/lyrical/setup.bash, also pass -DGAZEBO_SIM_BUILD_SIMULATOR=OFF.)
EOF
    fi
}

# Keep at most max_keep inactive launcher-created folders matching <robot>_YYYYmmdd_HHMMSS_<pid>.
# Foreign folders, symlinks, keep_dir, and any folder whose trailing PID is still alive are untouched.
prune_auto_log_dirs() {
    local log_parent="$1" keep_dir="$2" max_keep="$3"
    [ -d "$log_parent" ] || return 0
    python3 -B - "$log_parent" "$keep_dir" "$max_keep" "${GAZEBO_DIR}/robots" <<'PY'
import os, re, shutil, sys
parent = os.path.abspath(sys.argv[1])
keep = os.path.abspath(sys.argv[2])
max_keep = max(1, int(sys.argv[3]))
own_pat = re.compile(r"^[A-Za-z0-9_-]+_[0-9]{8}_[0-9]{6}_([0-9]+)$")
entries = []
for name in os.listdir(parent):
    m = own_pat.match(name)
    if not m:
        continue
    path = os.path.join(parent, name)
    if os.path.islink(path) or not os.path.isdir(path):
        continue
    stem = name.rsplit("_", 3)[0]
    marker = os.path.join(path, ".gazebo_robot_auto_log")
    if not os.path.isfile(os.path.join(sys.argv[4], stem + ".robot.yaml")):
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
# Reserve one slot for keep_dir so total kept automatic folders (including the live run) stays <= max_keep.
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

# Detect compiled Gazebo Sim wheel + LiDAR backends in an ELF binary (never guess from filename).
is_gazebo_on_binary() {
    local container="$1" bin_path="$2"
    local probe='import sys
with open(sys.argv[1], "rb") as fh:
    data = fh.read()
ok = (b"Gazebo Sim wheels (the motor file\x27s gazebo: block)" in data) and (b"[LiDAR-Gazebo]" in data)
sys.exit(0 if ok else 1)'
    if [ -n "$container" ]; then
        docker exec "$container" python3 -c "$probe" "$bin_path" 2>/dev/null
    else
        python3 -c "$probe" "$bin_path" 2>/dev/null
    fi
}

# Resolve a verified BUILD_ROS_GAZEBO_SIM=ON agent_drive_web_live binary, or refuse with the exact build command.
resolve_gazebo_web_binary() {
    local repo_root="$1" container="$2" explicit_bin="$3" dry_run="$4"
    local repo_name
    repo_name="$(basename "$repo_root")"

    local candidates=()
    local explicit=0
    if [ -n "$explicit_bin" ]; then
        candidates+=("$explicit_bin")
        explicit=1
    elif [ -n "${AGENT_DRIVE_WEB_LIVE_BIN:-}" ]; then
        candidates+=("${AGENT_DRIVE_WEB_LIVE_BIN}")
        explicit=1
    else
        candidates+=(
            "${repo_root}/build_gazebo/app/agent_drive_web_live"
            "${repo_root}/build/app/agent_drive_web_live"
            "${repo_root}/build/agent_drive_web_live"
        )
        if [ -n "$container" ]; then
            candidates+=(
                "/root/workspace/${repo_name}/build_gazebo/app/agent_drive_web_live"
                "/root/workspace/${repo_name}/build/app/agent_drive_web_live"
            )
            if [ "$repo_name" = "agent_drive" ]; then
                candidates+=(
                    "/root/agent_drive/build_gazebo/app/agent_drive_web_live"
                    "/root/agent_drive/build/app/agent_drive_web_live"
                    "/root/agent_drive/build/agent_drive_web_live"
                )
            fi
        fi
    fi

    WEB_BIN=""
    local off_bins=()
    local cand
    for cand in "${candidates[@]}"; do
        local is_exec=0
        if [ -n "$container" ]; then
            docker exec "$container" test -x "$cand" 2>/dev/null && is_exec=1 || true
        else
            [ -x "$cand" ] && is_exec=1 || true
        fi
        if [ "$is_exec" -eq 1 ]; then
            if is_gazebo_on_binary "$container" "$cand"; then
                WEB_BIN="$cand"
                return 0
            fi
            off_bins+=("$cand")
        fi
    done

    if [ -z "$container" ] && [ "$explicit" -eq 0 ] && command -v agent_drive_web_live >/dev/null 2>&1; then
        cand="$(command -v agent_drive_web_live)"
        if is_gazebo_on_binary "" "$cand"; then
            WEB_BIN="$cand"
            return 0
        fi
        off_bins+=("$cand")
    fi

    if [ "$explicit" -eq 1 ]; then
        if [ "${#off_bins[@]}" -gt 0 ]; then
            echo "[run_gazebo_robot] REFUSED: '${off_bins[0]}' was built with BUILD_ROS_GAZEBO_SIM=OFF (missing Gazebo wheel/LiDAR backends; booting it would fail on can.interface)." >&2
        else
            echo "[run_gazebo_robot] REFUSED: specified --binary '${candidates[0]}' is not executable in ${container:-host}." >&2
        fi
        gazebo_build_hint "$repo_root" "$container" >&2
        return 2
    fi

    if [ "$dry_run" -eq 1 ]; then
        WEB_BIN="(unbuilt; needs BUILD_ROS_GAZEBO_SIM=ON)"
        if [ "${#off_bins[@]}" -gt 0 ]; then
            echo "[run_gazebo_robot] NOTE: skipped BUILD_ROS_GAZEBO_SIM=OFF binary(ies): ${off_bins[*]}" >&2
        fi
        return 0
    fi

    if [ "${#off_bins[@]}" -gt 0 ]; then
        echo "[run_gazebo_robot] REFUSED: only BUILD_ROS_GAZEBO_SIM=OFF agent_drive_web_live binary(ies) found (${off_bins[*]}). Refusing to launch into a CAN error." >&2
    else
        echo "[run_gazebo_robot] REFUSED: no BUILD_ROS_GAZEBO_SIM=ON agent_drive_web_live found in ${container:-host} (checked: ${candidates[*]})." >&2
    fi
    gazebo_build_hint "$repo_root" "$container" >&2
    return 2
}

# Parse key=value lines from gazebo.meta without external pipes (safe under set -o pipefail).
META_CONTAINER_ID=""
META_RUN_ID=""
META_UDS_DIR=""
META_XAUTH_FILE=""
META_XAUTH_DIR=""
META_HOST_RELAY_PID=""
META_X11_RELAY_PID=""

parse_gazebo_meta() {
    local meta_file="$1"
    META_CONTAINER_ID=""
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

# Remove a Docker container by ID, reporting unexpected errors instead of silencing them.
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

# Wait briefly if a freshly forked child has not yet exec'd past run_gazebo_robot.sh.
stop_child_with_exec_grace() {
    local pid="$1" timeout_tenths="$2"
    shift 2
    [ -n "$pid" ] && [ -d "/proc/${pid}" ] || return 0
    local i cmd
    for i in 1 2 3 4 5; do
        [ -r "/proc/${pid}/cmdline" ] || return 0
        cmd="$(tr '\0' ' ' <"/proc/${pid}/cmdline" 2>/dev/null || true)"
        case "$cmd" in
            *run_gazebo_robot.sh*) sleep 0.1 ;;
            *) break ;;
        esac
    done
    stop_pid_if_cmdline_matches "$pid" "$timeout_tenths" "$@"
}

stop_web_process() {
    local container="$1" run_dir="$2" cont_run_dir="$3" web_pid="$4"
    local needle="${cont_run_dir}/profile/main.yaml"
    if [ -n "$container" ] && [ -n "$run_dir" ]; then
        local cpid=""
        if [ -f "${run_dir}/agent_drive.pid" ]; then
            cpid="$(tr -dc '0-9' <"${run_dir}/agent_drive.pid" 2>/dev/null || true)"
        fi
        # Signal recorded PID if present, and also sweep any early-boot process matching this run's profile path.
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
        if [ -n "$container" ]; then
            stop_child_with_exec_grace "$web_pid" 30 "$container" "$cont_run_dir"
        else
            stop_child_with_exec_grace "$web_pid" 30 "profile/main.yaml" "$cont_run_dir"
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
        [ -n "$META_HOST_RELAY_PID" ] && stop_pid_if_cmdline_matches "$META_HOST_RELAY_PID" 20 "tcp_uds_relay.py" "$META_UDS_DIR"
        [ -n "$META_X11_RELAY_PID" ] && stop_pid_if_cmdline_matches "$META_X11_RELAY_PID" 20 "tcp_uds_relay.py" "$META_UDS_DIR"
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

# Wait within timeout_s for web_live HTTP readiness AND live robot wheel connection (proving spawn completed).
wait_for_web_and_robot() {
    local web_port="$1" timeout_s="$2" web_pid="$3" sim_pid="$4" web_log="$5" sim_log="$6"
    local deadline_s now_s http_ok=0 motor_ok=0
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
                motor_ok=1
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

# Pre-select the generated deterministic 2D map and verify the server accepted it (never silenced).
preselect_deterministic_map() {
    local web_port="$1" map_rel="$2"
    python3 -B - "$web_port" "$map_rel" <<'PY'
import json, sys, urllib.error, urllib.request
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
