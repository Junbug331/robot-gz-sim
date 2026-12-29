# Shared helper functions for run_gazebo_robot.sh, run_gazebo_fleet.sh, and run_orgo_deck.sh
# (sourced under set -euo pipefail; not directly executable).

_HELPERS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -d "${_HELPERS_DIR}/lib" ]; then
    _HELPERS_LIB_DIR="${_HELPERS_DIR}/lib"
else
    _HELPERS_LIB_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)/lib"
fi
# shellcheck source=./lib/lifecycle.sh
source "${_HELPERS_LIB_DIR}/lifecycle.sh"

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
then build a sim-devices-ON agent_drive_web_live into <agent_drive>/build_gazebo/:
  cmake -G Ninja -S ${src_dir} -B ${src_dir}/build_gazebo \\
    -DCMAKE_BUILD_TYPE=Release -DBUILD_SIM_DEVICES=ON \\
    -DBUILD_WITH_DINKEY=OFF -DBUILD_WITH_LICENSE_KEY=OFF && \\
  cmake --build ${src_dir}/build_gazebo --target agent_drive_web_live -j "\$(nproc)"
EOF
        return 0
    fi
    if [ -n "$container" ]; then
        src_dir="$(gazebo_container_src_dir "$container" "$repo_root")"
        cat <<EOF
Build a sim-devices-ON agent_drive_web_live for this checkout inside container '${container}':
  docker exec ${container} bash -lc 'cmake -G Ninja -S ${src_dir} -B ${src_dir}/build_gazebo \\
    -DCMAKE_BUILD_TYPE=Release -DBUILD_SIM_DEVICES=ON \\
    -DBUILD_WITH_DINKEY=OFF -DBUILD_WITH_LICENSE_KEY=OFF && \\
    cmake --build ${src_dir}/build_gazebo --target agent_drive_web_live -j "\$(nproc)"'
EOF
    else
        src_dir="$repo_root"
        cat <<EOF
Build a sim-devices-ON agent_drive_web_live into ${src_dir}/build_gazebo/:
  cmake -G Ninja -S ${src_dir} -B ${src_dir}/build_gazebo \\
    -DCMAKE_BUILD_TYPE=Release -DBUILD_SIM_DEVICES=ON \\
    -DBUILD_WITH_DINKEY=OFF -DBUILD_WITH_LICENSE_KEY=OFF && \\
  cmake --build ${src_dir}/build_gazebo --target agent_drive_web_live -j "\$(nproc)"
EOF
    fi
}

WEB_LAUNCH_MODE="host"
AGENT_CONTAINER=""
WEB_IMAGE=""

resolve_web_execution_mode() {
    local agent_container_arg="$1" web_image_arg="$2" web_image_explicit="$3"
    local can_lift_deck="$4" dry_run="$5" caller="${6:-run_gazebo_robot}"
    local closed_net_mode="${7:-0}"  # 0=none, 1=prefer_closed (default slot>=1), 2=require_closed (explicit)
    WEB_LAUNCH_MODE="host"
    AGENT_CONTAINER=""
    WEB_IMAGE=""

    local has_docker=0
    command -v docker >/dev/null 2>&1 && has_docker=1 || true

    if [ "$can_lift_deck" -eq 1 ] || [ "$closed_net_mode" -eq 2 ]; then
        local _why_flag="--web-network closed"
        local _why_detail="because web_live joins --network container:<sim_cid>"
        if [ "$can_lift_deck" -eq 1 ]; then
            _why_flag="--can-lift-deck"
            _why_detail="because private can2 lives inside the simulator container"
        fi
        if [ "$agent_container_arg" != "auto" ] && [ "$agent_container_arg" != "ephemeral" ]; then
            echo "[${caller}] REFUSED: ${_why_flag} requires ephemeral --web-image in --network container:<sim_cid> (incompatible with --agent-container '${agent_container_arg}' ${_why_detail})" >&2
            return 2
        fi
        if [ -z "$web_image_arg" ] || [ "$web_image_arg" = "none" ]; then
            echo "[${caller}] REFUSED: ${_why_flag} requires a local --web-image (got '${web_image_arg}') so agent_drive_web_live can join --network container:<sim_cid>" >&2
            return 2
        fi
        if [ "$dry_run" -eq 0 ]; then
            if [ "$has_docker" -eq 0 ]; then
                echo "[${caller}] REFUSED: docker command not found in PATH (required for ${_why_flag} ephemeral container)" >&2
                return 2
            fi
            if ! docker image inspect "$web_image_arg" >/dev/null 2>&1; then
                echo "[${caller}] REFUSED: --web-image '${web_image_arg}' is not present locally (pull or build it first, or pass --web-image <tag>)" >&2
                return 2
            fi
        fi
        WEB_LAUNCH_MODE="ephemeral"; WEB_IMAGE="$web_image_arg"; return 0
    fi

    if [ "$closed_net_mode" -eq 1 ] && [ "$agent_container_arg" = "auto" ] && [ -n "$web_image_arg" ] && [ "$web_image_arg" != "none" ]; then
        if [ "$dry_run" -eq 1 ] || { [ "$has_docker" -eq 1 ] && docker image inspect "$web_image_arg" >/dev/null 2>&1; }; then
            WEB_LAUNCH_MODE="ephemeral"; WEB_IMAGE="$web_image_arg"; return 0
        fi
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
        WEB_LAUNCH_MODE="ephemeral"; WEB_IMAGE="$web_image_arg"; return 0
    fi

    if [ "$agent_container_arg" = "none" ]; then
        if [ "$web_image_explicit" -eq 1 ] && [ -n "$web_image_arg" ] && [ "$web_image_arg" != "none" ]; then
            echo "[${caller}] REFUSED: --agent-container none conflicts with --web-image '${web_image_arg}' (omit --agent-container or pass --agent-container ephemeral for Docker, or omit --web-image for bare host)" >&2
            return 2
        fi
        WEB_LAUNCH_MODE="host"; return 0
    fi

    if [ "$agent_container_arg" = "auto" ]; then
        if [ "$web_image_explicit" -eq 1 ] && [ -n "$web_image_arg" ] && [ "$web_image_arg" != "none" ]; then
            if [ "$dry_run" -eq 0 ] && { [ "$has_docker" -eq 0 ] || ! docker image inspect "$web_image_arg" >/dev/null 2>&1; }; then
                echo "[${caller}] REFUSED: --web-image '${web_image_arg}' is not present locally" >&2
                return 2
            fi
            WEB_LAUNCH_MODE="ephemeral"; WEB_IMAGE="$web_image_arg"; return 0
        fi
        if [ "$has_docker" -eq 1 ]; then
            local _cand_c _running _net_mode
            for _cand_c in agent_drive agent_drive_dev; do
                _running="$(docker inspect -f '{{.State.Running}}' "$_cand_c" 2>/dev/null || echo false)"
                if [ "$_running" = "true" ]; then
                    _net_mode="$(docker inspect -f '{{.HostConfig.NetworkMode}}' "$_cand_c" 2>/dev/null || echo "")"
                    if [ "$_net_mode" = "host" ]; then
                        AGENT_CONTAINER="$_cand_c"; WEB_LAUNCH_MODE="container"; return 0
                    fi
                    echo "[${caller}] NOTE: skipping running container '${_cand_c}' because NetworkMode='${_net_mode}' (requires 'host' to reach loopback relays)" >&2
                fi
            done
            if [ -n "$web_image_arg" ] && [ "$web_image_arg" != "none" ] && docker image inspect "$web_image_arg" >/dev/null 2>&1; then
                WEB_LAUNCH_MODE="ephemeral"; WEB_IMAGE="$web_image_arg"; return 0
            fi
        fi
        WEB_LAUNCH_MODE="host"; return 0
    fi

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

resolve_host_device_plugins_dir() {
    local real_bin="$1"
    local bin_dir
    bin_dir="$(dirname "$real_bin")"
    if [ -d "${bin_dir}/device_plugins" ]; then
        realpath -e -- "${bin_dir}/device_plugins"
        return 0
    fi
    if [ -d "${bin_dir}/../device_plugins" ]; then
        realpath -e -- "${bin_dir}/../device_plugins"
        return 0
    fi
    return 1
}

append_ephemeral_web_binary_mounts() {
    local _arr_name="$1"
    local _real_bin="$2"
    local _ad_root="${3:-}"
    local -n _mounts_ref="$_arr_name"
    local _bin_dir _dp_dir=""
    _bin_dir="$(dirname "$_real_bin")"
    _mounts_ref+=(--mount "type=bind,src=${_real_bin},dst=/run/agent_drive_web_live,readonly")
    if _dp_dir="$(resolve_host_device_plugins_dir "$_real_bin" 2>/dev/null)" && [ -n "$_dp_dir" ]; then
        _mounts_ref+=(--mount "type=bind,src=${_dp_dir},dst=/run/device_plugins,readonly")
    fi
    if [ -d "${_bin_dir}/lib" ]; then
        _mounts_ref+=(--mount "type=bind,src=$(realpath -e -- "${_bin_dir}/lib"),dst=/run/lib,readonly")
    elif [ -n "$_ad_root" ] && [ -d "${_ad_root}/config/lib" ]; then
        _mounts_ref+=(--mount "type=bind,src=$(realpath -e -- "${_ad_root}/config/lib"),dst=/run/lib,readonly")
    fi
}

is_gazebo_on_binary() {
    local container="$1" bin_path="$2"
    local probe='import os, sys
p = os.path.realpath(sys.argv[1])
with open(p, "rb") as fh:
    data = fh.read()
has_wheel = b"Gazebo Sim wheels (the motor file\x27s gazebo: block)" in data
has_lidar = b"[LiDAR-Gazebo]" in data
if has_wheel and not has_lidar:
    bdir = os.path.dirname(p)
    cand_dirs = [
        os.path.join(bdir, "device_plugins"),
        os.path.join(bdir, "..", "device_plugins"),
    ]
    for d in cand_dirs:
        so_p = os.path.join(d, "sim_devices_lidar_plugin.so")
        drv_p = os.path.join(d, "sim_devices_lidar_plugin.driver")
        if os.path.isfile(so_p) and os.path.isfile(drv_p) and not os.path.islink(drv_p):
            with open(so_p, "rb") as pfh:
                if b"[LiDAR-Gazebo]" in pfh.read():
                    has_lidar = True
                    break
sys.exit(0 if (has_wheel and has_lidar) else 1)'
    if [ -n "$container" ]; then
        docker exec "$container" python3 -c "$probe" "$bin_path" 2>/dev/null
    else
        python3 -c "$probe" "$bin_path" 2>/dev/null
    fi
}

resolve_gazebo_web_binary() {
    local repo_root="$1" container="$2" explicit_bin="$3" dry_run="$4" caller="${5:-run_gazebo_robot}"
    local repo_name=""
    if [ -n "$repo_root" ]; then repo_name="$(basename "$repo_root")"; fi

    local -a candidates=()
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
    local -a off_bins=()
    local cand is_exec
    for cand in "${candidates[@]}"; do
        is_exec=0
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
