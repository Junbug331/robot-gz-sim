# Shared helper functions for run_gazebo_robot.sh, run_gazebo_fleet.sh, and run_orgo_deck.sh
# (sourced under set -euo pipefail; not directly executable).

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
            others = [m for m in matches if m != direct_matches[0]]
            print(
                f"[run_gazebo_robot] NOTE: model '{requested}' resolved to default profile '{direct_matches[0]}' "
                f"(pass --robot {others[0]} for non-default variant)",
                file=sys.stderr,
            )
            matches = direct_matches
        else:
            refuse(f"model '{requested}' matches multiple profiles: {' '.join(matches)}")
    if not matches:
        staged_names = []
        if robots_dir.is_dir():
            for p in sorted(robots_dir.glob("*.robot.yaml")):
                try:
                    d = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
                except Exception:
                    d = {}
                if isinstance(d, dict) and d.get("base_profile"):
                    staged_names.append(p.name[:-len(".robot.yaml")])
        all_names = sorted({p.parent.name for p in profiles} | set(staged_names))
        refuse(f"unknown profile or model '{requested}' (profiles: {' '.join(all_names)})")
    stem = matches[0]
    cfg_for_stem = [p.parent.name for p in profiles if model_name(p) == stem]
    if (root / stem / "main.yaml").is_file():
        print(stem, stem)
    elif len(cfg_for_stem) == 1:
        print(cfg_for_stem[0], stem)
    else:
        print(stem, stem)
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

gazebo_container_src_dir() {
    local container="$1" repo_root="$2"
    local repo_name
    repo_name="$(basename "${repo_root:-agent_drive}")"
    if [ -n "${AGENT_DRIVE_CONTAINER_SRC:-}" ]; then
        printf '%s\n' "${AGENT_DRIVE_CONTAINER_SRC}"
        return 0
    fi
    if [ -n "$container" ]; then
        local mount_dest=""
        if [ -n "$repo_root" ]; then
            mount_dest="$(docker inspect -f '{{range .Mounts}}{{println .Source "|" .Destination}}{{end}}' "$container" 2>/dev/null \
                | awk -F'|' -v src="$repo_root" '$1 == src {print $2; exit}')"
        fi
        if [ -n "$mount_dest" ] && docker exec "$container" test -f "${mount_dest}/CMakeLists.txt" 2>/dev/null; then
            printf '%s\n' "$mount_dest"
            return 0
        fi
        local cand
        for cand in "${AGENT_DRIVE_CONTAINER_SRC:-/root/agent_drive}" "/root/workspace/${repo_name}"; do
            if docker exec "$container" test -f "${cand}/CMakeLists.txt" 2>/dev/null; then
                printf '%s\n' "$cand"
                return 0
            fi
        done
    fi
    printf '%s\n' "${repo_root:-${AGENT_DRIVE_CONTAINER_SRC:-/root/agent_drive}}"
}

gazebo_build_hint() {
    local repo_root="$1" container="$2"
    local src_dir
    if [ -z "$repo_root" ]; then
        src_dir="${AGENT_DRIVE_CONTAINER_SRC:-<agent_drive_root>}"
        cat <<EOF
Pass --agent-drive-root <path> (or set AGENT_DRIVE_ROOT=<path>) pointing to your agent_drive checkout,
then build a Gazebo-ON agent_drive_web_live into <agent_drive>/build_gazebo/:
  cmake -G Ninja -S ${src_dir} -B ${src_dir}/build_gazebo \\
    -DCMAKE_BUILD_TYPE=Release -DBUILD_ROS_GAZEBO_SIM=ON \\
    -DGAZEBO_SIM_BUILD_SIMULATOR=OFF -DBUILD_WITH_DINKEY=OFF -DBUILD_WITH_LICENSE_KEY=OFF && \\
  cmake --build ${src_dir}/build_gazebo --target agent_drive_web_live -j "\$(nproc)"
EOF
        return 0
    fi
    if [ -n "$container" ]; then
        src_dir="$(gazebo_container_src_dir "$container" "$repo_root")"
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

# Resolve how agent_drive_web_live will be executed: container | ephemeral | host.
# Sets WEB_LAUNCH_MODE, AGENT_CONTAINER, and WEB_IMAGE.
WEB_LAUNCH_MODE="host"
AGENT_CONTAINER=""
WEB_IMAGE=""

resolve_web_execution_mode() {
    local agent_container_arg="$1"
    local web_image_arg="$2"
    local web_image_explicit="$3"
    local can_lift_deck="$4"
    local dry_run="$5"
    local caller="${6:-run_gazebo_robot}"

    WEB_LAUNCH_MODE="host"
    AGENT_CONTAINER=""
    WEB_IMAGE=""

    local has_docker=0
    command -v docker >/dev/null 2>&1 && has_docker=1 || true

    if [ "$can_lift_deck" -eq 1 ]; then
        if [ "$agent_container_arg" != "auto" ] && [ "$agent_container_arg" != "ephemeral" ]; then
            echo "[${caller}] REFUSED: --can-lift-deck requires ephemeral --web-image in --network container:<sim_cid> (incompatible with --agent-container '${agent_container_arg}' because private can2 lives inside the simulator container)" >&2
            return 2
        fi
        if [ -z "$web_image_arg" ] || [ "$web_image_arg" = "none" ]; then
            echo "[${caller}] REFUSED: --can-lift-deck requires a local --web-image (got '${web_image_arg}') so agent_drive_web_live can join --network container:<sim_cid>" >&2
            return 2
        fi
        if [ "$dry_run" -eq 0 ]; then
            if [ "$has_docker" -eq 0 ]; then
                echo "[${caller}] REFUSED: docker command not found in PATH (required for --can-lift-deck ephemeral container)" >&2
                return 2
            fi
            if ! docker image inspect "$web_image_arg" >/dev/null 2>&1; then
                echo "[${caller}] REFUSED: --web-image '${web_image_arg}' is not present locally (pull or build it first, or pass --web-image <tag>)" >&2
                return 2
            fi
        fi
        WEB_LAUNCH_MODE="ephemeral"
        AGENT_CONTAINER=""
        WEB_IMAGE="$web_image_arg"
        return 0
    fi

    if [ "$agent_container_arg" = "ephemeral" ]; then
        if [ -z "$web_image_arg" ] || [ "$web_image_arg" = "none" ]; then
            echo "[${caller}] REFUSED: --agent-container ephemeral requires a valid --web-image (got '${web_image_arg}')" >&2
            return 2
        fi
        if [ "$dry_run" -eq 0 ]; then
            if [ "$has_docker" -eq 0 ] || ! docker image inspect "$web_image_arg" >/dev/null 2>&1; then
                echo "[${caller}] REFUSED: --web-image '${web_image_arg}' is not present locally" >&2
                return 2
            fi
        fi
        WEB_LAUNCH_MODE="ephemeral"
        AGENT_CONTAINER=""
        WEB_IMAGE="$web_image_arg"
        return 0
    fi

    if [ "$agent_container_arg" = "none" ]; then
        if [ "$web_image_explicit" -eq 1 ] && [ -n "$web_image_arg" ] && [ "$web_image_arg" != "none" ]; then
            echo "[${caller}] REFUSED: --agent-container none conflicts with --web-image '${web_image_arg}' (omit --agent-container or pass --agent-container ephemeral for Docker, or omit --web-image for bare host)" >&2
            return 2
        fi
        WEB_LAUNCH_MODE="host"
        AGENT_CONTAINER=""
        WEB_IMAGE=""
        return 0
    fi

    if [ "$agent_container_arg" = "auto" ]; then
        if [ "$web_image_explicit" -eq 1 ] && [ -n "$web_image_arg" ] && [ "$web_image_arg" != "none" ]; then
            if [ "$dry_run" -eq 0 ] && { [ "$has_docker" -eq 0 ] || ! docker image inspect "$web_image_arg" >/dev/null 2>&1; }; then
                echo "[${caller}] REFUSED: --web-image '${web_image_arg}' is not present locally" >&2
                return 2
            fi
            WEB_LAUNCH_MODE="ephemeral"
            AGENT_CONTAINER=""
            WEB_IMAGE="$web_image_arg"
            return 0
        fi
        if [ "$has_docker" -eq 1 ]; then
            local _cand_c _running _net_mode
            for _cand_c in agent_drive agent_drive_dev; do
                _running="$(docker inspect -f '{{.State.Running}}' "$_cand_c" 2>/dev/null || echo false)"
                if [ "$_running" = "true" ]; then
                    _net_mode="$(docker inspect -f '{{.HostConfig.NetworkMode}}' "$_cand_c" 2>/dev/null || echo "")"
                    if [ "$_net_mode" = "host" ]; then
                        AGENT_CONTAINER="$_cand_c"
                        WEB_LAUNCH_MODE="container"
                        WEB_IMAGE=""
                        return 0
                    fi
                    echo "[${caller}] NOTE: skipping running container '${_cand_c}' because NetworkMode='${_net_mode}' (requires 'host' to reach loopback relays)" >&2
                fi
            done
            if [ -n "$web_image_arg" ] && [ "$web_image_arg" != "none" ] &&
                docker image inspect "$web_image_arg" >/dev/null 2>&1; then
                WEB_LAUNCH_MODE="ephemeral"
                AGENT_CONTAINER=""
                WEB_IMAGE="$web_image_arg"
                return 0
            fi
        fi
        WEB_LAUNCH_MODE="host"
        AGENT_CONTAINER=""
        WEB_IMAGE=""
        return 0
    fi

    # Explicit external container name.
    AGENT_CONTAINER="$agent_container_arg"
    WEB_LAUNCH_MODE="container"
    if [ "$dry_run" -eq 0 ]; then
        if [ "$has_docker" -eq 0 ]; then
            echo "[${caller}] REFUSED: docker command not found in PATH for --agent-container '${AGENT_CONTAINER}'" >&2
            return 2
        fi
        if [ "$(docker inspect -f '{{.State.Running}}' "$AGENT_CONTAINER" 2>/dev/null || echo false)" != "true" ]; then
            echo "[${caller}] REFUSED: --agent-container '${AGENT_CONTAINER}' is not running" >&2
            return 2
        fi
        local _net_mode
        _net_mode="$(docker inspect -f '{{.HostConfig.NetworkMode}}' "$AGENT_CONTAINER" 2>/dev/null || echo "")"
        if [ "$_net_mode" != "host" ]; then
            echo "[${caller}] REFUSED: --agent-container '${AGENT_CONTAINER}' has HostConfig.NetworkMode='${_net_mode}' (requires 'host' so agent_drive_web_live reaches 127.0.0.1 GZS1 relays and exposes 127.0.0.1 web port; omit --agent-container to use ephemeral --web-image instead)" >&2
            return 2
        fi
    fi
    return 0
}

# Keep at most max_keep inactive launcher-created folders matching <prefix>_YYYYmmdd_HHMMSS_<pid>.
# Foreign folders, symlinks, keep_dir, and any folder whose trailing PID is still alive are untouched.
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
    local repo_root="$1" container="$2" explicit_bin="$3" dry_run="$4" caller="${5:-run_gazebo_robot}"
    local repo_name=""
    [ -n "$repo_root" ] && repo_name="$(basename "$repo_root")"

    local candidates=()
    local explicit=0
    if [ -n "$explicit_bin" ]; then
        if [ -z "$container" ] && [ ! -e "$explicit_bin" ] && [ -n "$repo_root" ] && [ -e "${repo_root}/${explicit_bin}" ]; then
            candidates+=("${repo_root}/${explicit_bin}")
        else
            candidates+=("$explicit_bin")
        fi
        explicit=1
    elif [ -n "${AGENT_DRIVE_WEB_LIVE_BIN:-}" ]; then
        candidates+=("${AGENT_DRIVE_WEB_LIVE_BIN}")
        explicit=1
    else
        if [ -n "$repo_root" ]; then
            candidates+=(
                "${repo_root}/build_gazebo/app/agent_drive_web_live"
                "${repo_root}/build/app/agent_drive_web_live"
                "${repo_root}/build/agent_drive_web_live"
            )
        fi
        if [ -n "$container" ]; then
            local c_src
            c_src="$(gazebo_container_src_dir "$container" "$repo_root")"
            if [ -n "$c_src" ]; then
                candidates+=(
                    "${c_src}/build_gazebo/app/agent_drive_web_live"
                    "${c_src}/build/app/agent_drive_web_live"
                    "${c_src}/build/agent_drive_web_live"
                )
            fi
            if [ -n "$repo_name" ]; then
                candidates+=(
                    "/root/workspace/${repo_name}/build_gazebo/app/agent_drive_web_live"
                    "/root/workspace/${repo_name}/build/app/agent_drive_web_live"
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
            echo "[${caller}] REFUSED: '${off_bins[0]}' was built with BUILD_ROS_GAZEBO_SIM=OFF (missing Gazebo wheel/LiDAR backends; booting it would fail on can.interface)." >&2
        else
            echo "[${caller}] REFUSED: specified --binary '${candidates[0]}' is not executable in ${container:-host}." >&2
        fi
        gazebo_build_hint "$repo_root" "$container" >&2
        return 2
    fi

    if [ "$dry_run" -eq 1 ]; then
        WEB_BIN="(unbuilt; needs BUILD_ROS_GAZEBO_SIM=ON)"
        if [ "${#off_bins[@]}" -gt 0 ]; then
            echo "[${caller}] NOTE: skipped BUILD_ROS_GAZEBO_SIM=OFF binary(ies): ${off_bins[*]}" >&2
        fi
        return 0
    fi

    if [ "${#off_bins[@]}" -gt 0 ]; then
        echo "[${caller}] REFUSED: only BUILD_ROS_GAZEBO_SIM=OFF agent_drive_web_live binary(ies) found (${off_bins[*]}). Refusing to launch into a CAN error." >&2
    else
        echo "[${caller}] REFUSED: no BUILD_ROS_GAZEBO_SIM=ON agent_drive_web_live found in ${container:-host} (checked: ${candidates[*]:-none})." >&2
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

# Background pidfd watcher: if parent_pid dies (even via SIGKILL), reap the ephemeral container in cid_file.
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
