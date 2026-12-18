#!/usr/bin/env bash
# Hardware-mode ORGO-30 lift exerciser. The real web application shares only Gazebo's network namespace.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./adapter_workspace.sh
source "${SCRIPT_DIR}/adapter_workspace.sh"
# shellcheck source=./gazebo_robot_helpers.sh
source "${SCRIPT_DIR}/gazebo_robot_helpers.sh"

_BOOT_SIM_SCRIPTS="$(cd "${SCRIPT_DIR}/../../../scripts" && pwd)"
# shellcheck source=../../../scripts/runtime/joystick_passthrough.sh
source "${_BOOT_SIM_SCRIPTS}/runtime/joystick_passthrough.sh"

port=9090
mode=--headless
gpu=auto
world=rolltainer_pick.sdf
sim_image="${GAZEBO_SIM_IMAGE:-gazebo_sim:local}"
sim_image_explicit=0
if [ -n "${GAZEBO_SIM_IMAGE:-}" ]; then
    sim_image_explicit=1
fi
web_image=rovifylab/agent_drive_dev:latest
binary=""
agent_drive_root_arg=""
map_folder=""
allow_lift_motion=0
startup_timeout_s=45
enable_joystick=0
joystick_device="$JOYSTICK_DEFAULT_DEVICE"
min_timeout_s=0.1
max_timeout_s=600
kill_grace_s=2
stop_grace_s=10

usage() {
    cat <<'EOF'
Usage: run_orgo_deck.sh [options]
Launches Gazebo Jetty (lifter_amr with private SocketCAN can2) + hardware-mode
agent_drive_web_live in --network container:<sim_id> with a fully staged ulamr_a600_vesc
profile, model.stl, device-free tool seeds, and optional --map-folder.

  --headless|--gui|--gui-virtual  Simulator display mode (default: --headless)
  --gpu cpu|nvidia|auto           GPU selection (default: auto)
  --world <sdf>                   World SDF basename, category/name, or host path
                                  (default: rolltainer_pick.sdf)
  --map-folder <path>             Optional paired rolltainer map + SURGE folder to stage
  --agent-drive-root <path>       Path to agent_drive checkout (overrides AGENT_DRIVE_ROOT env,
                                  nested parent, and sibling ../agent_drive auto-detection)
  --image <tag>                   Simulator image tag (default: $GAZEBO_SIM_IMAGE or gazebo_sim:local)
  --web-image <tag>               Docker image for agent_drive_web_live (default: rovifylab/agent_drive_dev:latest)
  --binary <path>                 Path (absolute or checkout-relative) to BUILD_ROS_GAZEBO_SIM=ON
                                  agent_drive_web_live (default: auto build_gazebo/ then build/)
  --allow-lift-motion             Seed allow_motion: true in can2 orgo_lift/config.yaml (default: false)
  --port <N>                      Host loopback HTTP port relayed to container (default: 9090)
  --timeout-s <float>             Startup timeout seconds in [0.1, 600] (default: 45)
  --joystick                      Opt-in least-privilege host /dev/input/js* passthrough
  --joystick-device <path>        Host input device path under /dev/input/* (implies --joystick)
EOF
}

require_opt_val() {
    if [ "$1" -lt 2 ] || [ -z "${3:-}" ]; then
        echo "[Gazebo/OrgoDeck] REFUSED: $2 requires a non-empty value" >&2
        exit 2
    fi
}

while (($#)); do
    case "$1" in
        --headless|--gui|--gui-virtual) mode="$1"; shift ;;
        --image) require_opt_val $# "$1" "${2:-}"; sim_image="$2"; sim_image_explicit=1; shift 2 ;;
        --web-image) require_opt_val $# "$1" "${2:-}"; web_image="$2"; shift 2 ;;
        --binary) require_opt_val $# "$1" "${2:-}"; binary="$2"; shift 2 ;;
        --agent-drive-root) require_opt_val $# "$1" "${2:-}"; agent_drive_root_arg="$2"; shift 2 ;;
        --map-folder) require_opt_val $# "$1" "${2:-}"; map_folder="$2"; shift 2 ;;
        --allow-lift-motion) allow_lift_motion=1; shift ;;
        --gpu) require_opt_val $# "$1" "${2:-}"; gpu="$2"; shift 2 ;;
        --world) require_opt_val $# "$1" "${2:-}"; world="$2"; shift 2 ;;
        --port) require_opt_val $# "$1" "${2:-}"; port="$2"; shift 2 ;;
        --timeout-s) require_opt_val $# "$1" "${2:-}"; startup_timeout_s="$2"; shift 2 ;;
        --joystick) enable_joystick=1; shift ;;
        --joystick-device) require_opt_val $# "$1" "${2:-}"; enable_joystick=1; joystick_device="$2"; shift 2 ;;
        --help|-h) usage; exit 0 ;;
        *) echo "[Gazebo/OrgoDeck] REFUSED: unknown option '$1'" >&2; exit 2 ;;
    esac
done

adapter_resolve_workspace "$agent_drive_root_arg" "Gazebo/OrgoDeck" || exit $?
# shellcheck source=../../../scripts/runtime/checked_mktemp.sh
source "${SIM_SCRIPTS}/runtime/checked_mktemp.sh"

if ! [[ "$port" =~ ^[1-9][0-9]{0,4}$ ]] || (( port > 65535 )); then
    echo "[Gazebo/OrgoDeck] REFUSED: --port must be an integer in 1..65535 (got '${port}')" >&2
    exit 2
fi
if [ "$enable_joystick" -eq 1 ]; then
    validate_joystick_device_path "$joystick_device" "Gazebo/OrgoDeck" || exit $?
    validate_joystick_host_state "$joystick_device" 0 "Gazebo/OrgoDeck" || exit $?
fi
if ! command -v python3 >/dev/null 2>&1; then
    echo "[Gazebo/OrgoDeck] REFUSED: python3 command not found in PATH" >&2
    exit 2
fi
if ! command -v docker >/dev/null 2>&1; then
    echo "[Gazebo/OrgoDeck] REFUSED: docker command not found in PATH" >&2
    exit 2
fi
if ! command -v curl >/dev/null 2>&1; then
    echo "[Gazebo/OrgoDeck] REFUSED: curl command not found in PATH" >&2
    exit 2
fi
if ! parsed_timeout="$(python3 -c '
import math, re, sys
s, lo, hi = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
if not re.fullmatch(r"(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)", s):
    sys.exit(1)
v = float(s)
if not (math.isfinite(v) and lo <= v <= hi):
    sys.exit(1)
print(f"{v:.6f}".rstrip("0").rstrip("."))
' "$startup_timeout_s" "$min_timeout_s" "$max_timeout_s" 2>/dev/null)"; then
    echo "[Gazebo/OrgoDeck] REFUSED: --timeout-s must be an unsigned decimal number in [${min_timeout_s}, ${max_timeout_s}] (got '${startup_timeout_s}')" >&2
    exit 2
fi
startup_timeout_s="$parsed_timeout"
case "$gpu" in
    cpu|nvidia|auto) ;;
    *)
        echo "[Gazebo/OrgoDeck] REFUSED: --gpu must be cpu, nvidia, or auto (got '${gpu}')" >&2
        exit 2
        ;;
esac
if [ -z "$world" ]; then
    echo "[Gazebo/OrgoDeck] REFUSED: --world must not be empty" >&2
    exit 2
fi
if [ -z "$sim_image" ]; then
    echo "[Gazebo/OrgoDeck] REFUSED: --image must not be empty" >&2
    exit 2
fi
if [ -z "$web_image" ]; then
    echo "[Gazebo/OrgoDeck] REFUSED: --web-image must not be empty" >&2
    exit 2
fi

adapter_require_agent_drive_root "Gazebo/OrgoDeck" || exit $?
repo="$AGENT_DRIVE_ROOT"
if [[ "$repo" == *,* ]]; then
    echo "[Gazebo/OrgoDeck] REFUSED: checkout path must not contain ',' (got '${repo}')" >&2
    exit 2
fi

# Resolve and verify BUILD_ROS_GAZEBO_SIM=ON binary (preferring build_gazebo/ before build/).
resolve_gazebo_web_binary "$repo" "" "$binary" 0 "Gazebo/OrgoDeck" || exit $?
web_bin="$(realpath -e -- "$WEB_BIN")"
web_extra_mounts=()
if [[ "$web_bin" == "${repo}/"* ]]; then
    cont_web_bin="/opt/agent_drive/${web_bin#"$repo/"}"
else
    web_extra_mounts+=(--mount "type=bind,src=${web_bin},dst=/run/agent_drive_web_live,readonly")
    cont_web_bin="/run/agent_drive_web_live"
fi

# Validate world & optional map folder before spawning Docker.
resolved_world=""
if [ -f "$world" ]; then
    resolved_world="$(cd "$(dirname "$world")" && pwd)/$(basename "$world")"
elif resolved_world="$("${SIM_SCRIPTS}/run_gazebo_sim.sh" --resolve-world "$world" 2>/dev/null)" && [ -f "$resolved_world" ]; then
    :
else
    echo "[Gazebo/OrgoDeck] REFUSED: world SDF '${world}' not found" >&2
    exit 2
fi
if [ -n "$map_folder" ]; then
    if [ ! -d "$map_folder" ]; then
        echo "[Gazebo/OrgoDeck] REFUSED: --map-folder '${map_folder}' does not exist" >&2
        exit 2
    fi
    map_folder="$(cd "$map_folder" && pwd)"
fi

checked_mktemp -d -p "${TMPDIR:-/tmp}" gazebo_orgo.XXXXXXXX
run="$CHECKED_MKTEMP_PATH"
chmod 0700 "$run"

sim_pid=""
exec_pid=""
probe_pid=""
web_pid=""
cleanup_done=0
monotonic_deadline() {
    python3 -c 'import sys, time; print(f"{time.monotonic() + float(sys.argv[1]):.3f}")' "$1"
}
deadline_reached() {
    python3 -c 'import sys, time; sys.exit(0 if time.monotonic() >= float(sys.argv[1]) else 1)' "$1"
}
pid_alive() {
    local stat
    stat="$(ps -o stat= -p "$1" 2>/dev/null | tr -d ' ' || true)"
    [ -n "$stat" ] && [[ "$stat" != Z* ]]
}
signal_target() {
    local sig="$1" pid="$2" pgid
    pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ' || true)"
    if [ -n "$pgid" ] && [ "$pgid" = "$pid" ] && [ "$pid" != "$$" ]; then
        kill "-$sig" -- "-$pid" 2>/dev/null || true
    fi
    kill "-$sig" "$pid" 2>/dev/null || true
}
stop_pid() {
    local pid="$1" grace_s="${2:-$kill_grace_s}" waited=0 ticks
    [ -n "$pid" ] || return 0
    ticks=$((grace_s * 10))
    signal_target TERM "$pid"
    while pid_alive "$pid" && [ "$waited" -lt "$ticks" ]; do
        sleep 0.1
        waited=$((waited + 1))
    done
    if pid_alive "$pid"; then
        signal_target KILL "$pid"
    fi
    wait "$pid" 2>/dev/null || true
}
cleanup() {
    local rc=$?
    trap '' INT TERM HUP
    trap - EXIT
    if [ "$cleanup_done" -ne 0 ]; then
        exit "$rc"
    fi
    cleanup_done=1
    stop_pid "$exec_pid" "$kill_grace_s"
    exec_pid=""
    stop_pid "$probe_pid" "$kill_grace_s"
    probe_pid=""
    if [ -s "$run/web.cid" ]; then
        timeout -k "$kill_grace_s" "$stop_grace_s" docker stop -t 5 "$(cat "$run/web.cid")" >/dev/null 2>&1 || true
    fi
    stop_pid "$web_pid" "$stop_grace_s"
    web_pid=""
    stop_pid "$sim_pid" "$stop_grace_s"
    sim_pid=""
    rm -rf "$run"
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

# Stage full ulamr_a600_vesc profile, model.stl, device-free tool seeds (can2 orgo_lift), and map.
mkdir -p "$run/profile" "$run/tools" "$run/maps" "$run/home" "$run/config/ulamr_a600_vesc"
stage_cmd=(
    python3 -B "${SCRIPT_DIR}/stage_robot_profile.py"
    --gazebo-dir "$GAZEBO_DIR"
    --sim-dir "$SIM_DIR"
    --profile ulamr_a600_vesc
    --robot ulamr_a600_vesc
    --out-dir "$run/profile"
    --can-lift-deck
)
[ "$allow_lift_motion" -eq 1 ] && stage_cmd+=(--allow-lift-motion)
"${stage_cmd[@]}"
if [ -d "$run/profile/tools" ]; then
    cp -R "$run/profile/tools/." "$run/tools/"
    rm -rf "$run/profile/tools"
fi
cp -R "$run/profile/." "$run/config/ulamr_a600_vesc/"

if [ -n "$map_folder" ]; then
    staged_map="$(python3 -B "${SCRIPT_DIR}/stage_rolltainer_map.py" "$map_folder" "$resolved_world" "$run/maps")" || exit 2
    cp "$staged_map" "$run/map.pcd"
else
    python3 -B "${SIM_SCRIPTS}/generators/generate_world_map.py" \
        --world "$resolved_world" \
        --write-map "$run/map.pcd" >/dev/null 2>&1 || true
    if [ -s "$run/map.pcd" ]; then
        world_stem="$(basename "$resolved_world" .sdf)"
        cp "$run/map.pcd" "$run/maps/${world_stem}.pcd"
    fi
fi

# Parse staged motor.yaml directly on host Python (no docker exec round-trip).
motor_yaml="$run/profile/motor.yaml"
if [ ! -f "$motor_yaml" ] || [ ! -r "$motor_yaml" ]; then
    echo "[Gazebo/OrgoDeck] REFUSED: staged motor config is missing or unreadable (got '${motor_yaml}')" >&2
    exit 2
fi
read -r wheel_endpoint wheel_port < <(python3 -B - "$motor_yaml" <<'PY'
import sys
from urllib.parse import urlsplit
import yaml

path = sys.argv[1]
try:
    with open(path, "r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
except Exception as exc:
    sys.stderr.write(f"[Gazebo/OrgoDeck] REFUSED: malformed YAML in motor config: {exc}\n")
    sys.exit(2)
if not isinstance(data, dict):
    sys.stderr.write(f"[Gazebo/OrgoDeck] REFUSED: motor config root must be a YAML mapping (got {type(data).__name__})\n")
    sys.exit(2)
gazebo = data.get("gazebo")
if not isinstance(gazebo, dict):
    sys.stderr.write(f"[Gazebo/OrgoDeck] REFUSED: motor config missing gazebo mapping (got {type(gazebo).__name__})\n")
    sys.exit(2)
ep = gazebo.get("state_endpoint")
if not isinstance(ep, str) or not ep or any(c.isspace() for c in ep) or not ep.startswith("tcp://"):
    sys.stderr.write(f"[Gazebo/OrgoDeck] REFUSED: invalid gazebo.state_endpoint {ep!r} (expected tcp://<127.0.0.1|localhost>:<1..65535>)\n")
    sys.exit(2)
u = urlsplit(ep)
try:
    port_num = u.port
except ValueError:
    port_num = None
if not u.hostname or port_num is None or not (1 <= port_num <= 65535) or ep != f"tcp://{u.hostname}:{port_num}":
    sys.stderr.write(f"[Gazebo/OrgoDeck] REFUSED: invalid gazebo.state_endpoint {ep!r} (expected tcp://<127.0.0.1|localhost>:<1..65535>)\n")
    sys.exit(2)
if u.hostname not in ("127.0.0.1", "localhost"):
    sys.stderr.write(f"[Gazebo/OrgoDeck] REFUSED: gazebo.state_endpoint must use a loopback host (127.0.0.1 or localhost), got host {u.hostname!r} in {ep!r}\n")
    sys.exit(2)
print(ep, port_num)
PY
) || exit 2

sim_joystick_args=()
web_joystick_args=()
if [ "$enable_joystick" -eq 1 ]; then
    sim_joystick_args=(--joystick --joystick-device "$joystick_device")
    append_joystick_docker_args web_joystick_args "$joystick_device"
fi
sim_image_args=()
[ "$sim_image_explicit" -eq 1 ] && sim_image_args=(--image "$sim_image")
"$SIM_SCRIPTS/run_gazebo_sim.sh" "$mode" --gpu "$gpu" --robot lifter_amr \
    --world "$resolved_world" --can-lift-deck --web-relay-port "$port" \
    --parent-pid "$$" \
    --timeout-s "$startup_timeout_s" \
    "${sim_image_args[@]}" --ready-file "$run/sim.ready" "${sim_joystick_args[@]}" &
sim_pid=$!

deadline="$(monotonic_deadline "$startup_timeout_s")"
while [ ! -s "$run/sim.ready" ]; do
    if ! kill -0 "$sim_pid" 2>/dev/null; then
        set +e
        wait "$sim_pid"
        sim_rc=$?
        set -e
        sim_pid=""
        echo "[Gazebo/OrgoDeck] REFUSED: simulator exited before ready (rc=${sim_rc})" >&2
        exit 1
    fi
    if deadline_reached "$deadline"; then
        echo "[Gazebo/OrgoDeck] REFUSED: timed out after ${startup_timeout_s}s waiting for simulator relay" >&2
        exit 1
    fi
    sleep 0.1
done
sim_id="$(sed -n 's/.* container_id=\([^ ]*\).*/\1/p; T; q' "$run/sim.ready")"
if ! [[ "$sim_id" =~ ^[0-9a-f]{64}$ ]]; then
    echo "[Gazebo/OrgoDeck] REFUSED: simulator ready file missing valid 64-hex container_id (got '${sim_id}')" >&2
    exit 1
fi
timeout -k "$kill_grace_s" "$startup_timeout_s" docker inspect -f '{{.HostConfig.NetworkMode}}' "$sim_id" >"$run/net_mode" 2>"$run/net_mode.err" &
exec_pid=$!
set +e
wait "$exec_pid"
inspect_rc=$?
set -e
exec_pid=""
if [ "$inspect_rc" -eq 124 ] || [ "$inspect_rc" -eq 137 ]; then
    echo "[Gazebo/OrgoDeck] REFUSED: docker inspect timed out after ${startup_timeout_s}s for container '${sim_id}' (rc=${inspect_rc})" >&2
    exit 1
elif [ "$inspect_rc" -ne 0 ]; then
    inspect_err="$(tr '\r\n' ' ' <"$run/net_mode.err" 2>/dev/null || true)"
    echo "[Gazebo/OrgoDeck] REFUSED: docker inspect failed (rc=${inspect_rc}) for container '${sim_id}': ${inspect_err}" >&2
    exit 1
fi
net_mode="$(tr -d '\r\n' <"$run/net_mode")"
if [ "$net_mode" != "none" ]; then
    echo "[Gazebo/OrgoDeck] REFUSED: simulator container '${sim_id}' must use NetworkMode=none (got '${net_mode}')" >&2
    exit 1
fi

PYTHONPATH="$SIM_SCRIPTS/checks" python3 -B - "$wheel_endpoint" "$wheel_port" "$sim_pid" "$startup_timeout_s" <<'PY' &
import os, select, struct, sys, time
from contextlib import closing
from zmtp_parity_check import CannotRunError, ZmtpClient, decode_wheel_state

endpoint, port_s, sim_pid, timeout_s = sys.argv[1:]
port = int(port_s)
deadline = time.monotonic() + float(timeout_s)
try:
    sim = os.pidfd_open(int(sim_pid))
except OSError as exc:
    sys.exit(f"[Gazebo/OrgoDeck] REFUSED: cannot watch simulator pid {sim_pid} before wheel readiness: {exc}")

def remaining():
    if select.select([sim], [], [], 0)[0]:
        sys.exit(f"[Gazebo/OrgoDeck] REFUSED: simulator pid {sim_pid} exited before wheel readiness")
    left = deadline - time.monotonic()
    if left <= 0:
        sys.exit(f"[Gazebo/OrgoDeck] REFUSED: timed out after {timeout_s}s waiting for GZ_WHEEL_STATE on {endpoint}")
    return left

while True:
    try:
        with closing(ZmtpClient("127.0.0.1", port, "SUB", min(0.5, remaining()))) as sub:
            while True:
                frame = sub.recv_message(min(0.25, remaining()))
                if frame is not None:
                    try:
                        decode_wheel_state(frame)
                        break
                    except (ValueError, struct.error):
                        continue
        print(f"[Gazebo/OrgoDeck] received GZ_WHEEL_STATE on {endpoint}")
        break
    except (CannotRunError, OSError):
        continue
PY
probe_pid=$!
set +e
wait "$probe_pid"
probe_rc=$?
set -e
probe_pid=""
if [ "$probe_rc" -ne 0 ]; then
    exit "$probe_rc"
fi

web_frontend_args=()
if [ -d "$repo/web/frontend" ]; then
    web_frontend_args=(--frontend-dir=/opt/agent_drive/web/frontend)
fi

docker run --rm --pull=never --cidfile "$run/web.cid" --network "container:$sim_id" \
    --cap-drop ALL --security-opt no-new-privileges:true --user "$(id -u):$(id -g)" \
    "${web_joystick_args[@]}" \
    --mount "type=bind,src=$repo,dst=/opt/agent_drive,readonly" \
    --mount "type=bind,src=$run,dst=/run/orgo-deck" \
    "${web_extra_mounts[@]}" \
    --workdir /run/orgo-deck -e ROBOT_MANIPULATOR_OBSERVE_ONLY=1 \
    -e "OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}" -e "OMP_WAIT_POLICY=${OMP_WAIT_POLICY:-passive}" \
    -e HOME=/run/orgo-deck/home -e AGENT_DRIVE_TOOLS_DIR=/run/orgo-deck/tools \
    --entrypoint /bin/bash "$web_image" -ec '
        bin="$1"; port="$2"; shift 2
        exec "$bin" /run/orgo-deck/profile/main.yaml "--port=$port" "$@"
    ' _ "$cont_web_bin" "$port" "${web_frontend_args[@]}" &
web_pid=$!

deadline="$(monotonic_deadline "$startup_timeout_s")"
while true; do
    for pid in "$sim_pid" "$web_pid"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            set +e
            wait "$pid"
            child_rc=$?
            set -e
            [ "$pid" = "$sim_pid" ] && sim_pid=""
            [ "$pid" = "$web_pid" ] && web_pid=""
            echo "[Gazebo/OrgoDeck] REFUSED: child pid ${pid} exited before web readiness (rc=${child_rc})" >&2
            exit 1
        fi
    done
    if curl --fail --silent --max-time 1 --noproxy '*' "http://127.0.0.1:$port/api/status" >/dev/null; then break; fi
    if deadline_reached "$deadline"; then echo "[Gazebo/OrgoDeck] REFUSED: timed out after ${startup_timeout_s}s waiting for /api/status on port ${port}" >&2; exit 1; fi
    sleep 0.1
done
echo "[Gazebo/OrgoDeck] web UI at http://127.0.0.1:$port, simulator $sim_id"
wait -n "$web_pid" "$sim_pid"
