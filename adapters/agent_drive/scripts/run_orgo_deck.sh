#!/usr/bin/env bash
# Hardware-mode lift exerciser. The real web application shares only Gazebo's network namespace.
set -euo pipefail

script_dir="$(cd "$(dirname "$0")" && pwd)"
repo="$(cd "$script_dir/../../../../.." && pwd)"
sim_scripts="$repo/sim/robot-gz-sim/scripts"
# shellcheck source=../../../scripts/runtime/joystick_passthrough.sh
source "$(cd "$script_dir/../../../scripts" && pwd)/runtime/joystick_passthrough.sh"
port=9090
mode=--headless
gpu=auto
world=rolltainer_pick.sdf
sim_image=gazebo_sim:local
web_image=rovifylab/agent_drive_dev:latest
binary=build/app/agent_drive_web_live
startup_timeout_s=45
enable_joystick=0
joystick_device="$JOYSTICK_DEFAULT_DEVICE"
min_timeout_s=0.1
max_timeout_s=600
kill_grace_s=2
stop_grace_s=10
require_opt_val() {
    if [ "$1" -lt 2 ]; then
        echo "[Gazebo/OrgoDeck] REFUSED: $2 requires a value" >&2
        exit 2
    fi
}
while (($#)); do
    case "$1" in
        --headless|--gui|--gui-virtual) mode="$1"; shift ;;
        --image) require_opt_val $# "$1"; sim_image="$2"; shift 2 ;;
        --web-image) require_opt_val $# "$1"; web_image="$2"; shift 2 ;;
        --binary) require_opt_val $# "$1"; binary="$2"; shift 2 ;;
        --gpu) require_opt_val $# "$1"; gpu="$2"; shift 2 ;;
        --world) require_opt_val $# "$1"; world="$2"; shift 2 ;;
        --port) require_opt_val $# "$1"; port="$2"; shift 2 ;;
        --timeout-s) require_opt_val $# "$1"; startup_timeout_s="$2"; shift 2 ;;
        --joystick) enable_joystick=1; shift ;;
        --joystick-device) require_opt_val $# "$1"; enable_joystick=1; joystick_device="$2"; shift 2 ;;
        --help|-h) echo "Usage: run_orgo_deck.sh [--headless|--gui|--gui-virtual] [--gpu cpu|nvidia|auto] [--world rolltainer_pick.sdf] [--image TAG] [--web-image TAG] [--binary checkout/relative/path] [--port 9090] [--timeout-s 45] [--joystick] [--joystick-device /dev/input/js0]"; exit ;;
        *) echo "[Gazebo/OrgoDeck] REFUSED: unknown option '$1'" >&2; exit 2 ;;
    esac
done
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
if [[ "$repo" == *,* ]]; then
    echo "[Gazebo/OrgoDeck] REFUSED: checkout path must not contain ',' (got '${repo}')" >&2
    exit 2
fi
if [ -z "$binary" ] || ! web_bin="$(realpath -e -- "$repo/$binary" 2>/dev/null)" || [[ "$web_bin" != "$repo/"* ]] || [ ! -f "$web_bin" ] || [ ! -x "$web_bin" ]; then
    echo "[Gazebo/OrgoDeck] REFUSED: --binary must be an executable built in this checkout with BUILD_ROS_GAZEBO_SIM=ON (got '${binary}')" >&2
    exit 2
fi
web_rel="${web_bin#"$repo/"}"
motor_yaml="$repo/sim/robot-gz-sim/adapters/agent_drive/config/ulamr_a600_vesc/motor.yaml"
if [ ! -f "$motor_yaml" ] || [ ! -r "$motor_yaml" ]; then
    echo "[Gazebo/OrgoDeck] REFUSED: motor config is missing or unreadable (got '${motor_yaml}')" >&2
    exit 2
fi
source "$repo/tools/shell/checked_mktemp.sh"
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

sim_joystick_args=()
web_joystick_args=()
if [ "$enable_joystick" -eq 1 ]; then
    sim_joystick_args=(--joystick --joystick-device "$joystick_device")
    append_joystick_docker_args web_joystick_args "$joystick_device"
fi
"$sim_scripts/run_gazebo_sim.sh" "$mode" --gpu "$gpu" --robot lifter_amr \
    --world "$world" --can-lift-deck --web-relay-port "$port" \
    --timeout-s "$startup_timeout_s" \
    --image "$sim_image" --ready-file "$run/sim.ready" "${sim_joystick_args[@]}" &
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
timeout -k "$kill_grace_s" "$startup_timeout_s" docker exec -i "$sim_id" python3 -c '
import sys
try:
    import yaml
    data = yaml.safe_load(sys.stdin)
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
endpoint = gazebo.get("state_endpoint")
if not isinstance(endpoint, str) or not endpoint:
    sys.stderr.write(f"[Gazebo/OrgoDeck] REFUSED: motor config gazebo.state_endpoint must be a non-empty string (got {endpoint!r})\n")
    sys.exit(2)
print(endpoint)
' 2>"$run/wheel_endpoint.err" >"$run/wheel_endpoint" < "$motor_yaml" &
exec_pid=$!
set +e
wait "$exec_pid"
exec_rc=$?
set -e
exec_pid=""
if [ "$exec_rc" -eq 124 ] || [ "$exec_rc" -eq 137 ]; then
    echo "[Gazebo/OrgoDeck] REFUSED: docker exec timed out after ${startup_timeout_s}s reading '${motor_yaml}' on container '${sim_id}' (rc=${exec_rc})" >&2
    exit 1
elif [ "$exec_rc" -ne 0 ]; then
    if grep -q '^\[Gazebo/OrgoDeck\] REFUSED:' "$run/wheel_endpoint.err" 2>/dev/null; then
        cat "$run/wheel_endpoint.err" >&2
    else
        exec_err="$(tr '\r\n' ' ' <"$run/wheel_endpoint.err" 2>/dev/null || true)"
        echo "[Gazebo/OrgoDeck] REFUSED: docker exec failed (rc=${exec_rc}) reading '${motor_yaml}' on container '${sim_id}': ${exec_err}" >&2
    fi
    exit "$exec_rc"
fi
if ! wheel_port="$(python3 -c '
import sys
from urllib.parse import urlsplit
raw = open(sys.argv[1], "r", encoding="utf-8", errors="surrogateescape").read()
ep = raw[:-1] if raw.endswith("\n") else raw
if not ep or any(c.isspace() for c in ep) or not ep.startswith("tcp://"):
    sys.stderr.write(f"[Gazebo/OrgoDeck] REFUSED: invalid gazebo.state_endpoint {ep!r} (expected tcp://<127.0.0.1|localhost>:<1..65535>)\n")
    sys.exit(2)
u = urlsplit(ep)
try:
    port = u.port
except ValueError:
    port = None
if not u.hostname or port is None or not (1 <= port <= 65535) or ep != f"tcp://{u.hostname}:{port}":
    sys.stderr.write(f"[Gazebo/OrgoDeck] REFUSED: invalid gazebo.state_endpoint {ep!r} (expected tcp://<127.0.0.1|localhost>:<1..65535>)\n")
    sys.exit(2)
if u.hostname not in ("127.0.0.1", "localhost"):
    sys.stderr.write(f"[Gazebo/OrgoDeck] REFUSED: gazebo.state_endpoint must use a loopback host (127.0.0.1 or localhost), got host {u.hostname!r} in {ep!r}\n")
    sys.exit(2)
print(port)
' "$run/wheel_endpoint")"; then
    exit 2
fi
wheel_endpoint="$(cat "$run/wheel_endpoint")"
PYTHONPATH="$sim_scripts/checks" python3 -B - "$wheel_endpoint" "$wheel_port" "$sim_pid" "$startup_timeout_s" <<'PY' &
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
# The profile is a read-only input to the application. Its writable tool settings are per run.
docker run --rm --pull=never --cidfile "$run/web.cid" --network "container:$sim_id" \
    --cap-drop ALL --security-opt no-new-privileges:true --user "$(id -u):$(id -g)" \
    "${web_joystick_args[@]}" \
    --mount "type=bind,src=$repo,dst=/opt/agent_drive,readonly" \
    --tmpfs "/run/orgo-deck:uid=$(id -u),gid=$(id -g),mode=0700" \
    --workdir /run/orgo-deck -e ROBOT_MANIPULATOR_OBSERVE_ONLY=1 \
    -e HOME=/run/orgo-deck -e AGENT_DRIVE_TOOLS_DIR=/run/orgo-deck/tools \
    --entrypoint /bin/bash "$web_image" -ec '
        mkdir -p "$AGENT_DRIVE_TOOLS_DIR/orgo_lift"
        printf "interface: \"can2\"\nallow_motion: false\nmodel: \"ORGO-30\"\nmove_timeout_s: 30\nstart_at_boot: true\n" \
            >"$AGENT_DRIVE_TOOLS_DIR/orgo_lift/config.yaml"
        exec "/opt/agent_drive/$1" /opt/agent_drive/sim/robot-gz-sim/adapters/agent_drive/config/ulamr_a600_vesc/main.yaml "--port=$2" --frontend-dir=/opt/agent_drive/web/frontend
    ' _ "$web_rel" "$port" &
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
