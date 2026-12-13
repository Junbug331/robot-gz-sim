#!/usr/bin/env bash
# Multi-robot fleet launcher for Gazebo Jetty + separate hardware-mode agent_drive_web_live instances.
# Stages per-robot profile copies inside an ephemeral run folder (never touching adapters/agent_drive/config/),
# rewrites only the staged copies' GZS1/HTTP/D2D ports per robot port block, and isolates failures so
# one agent_drive exiting never stops Gazebo or the remaining robots.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GAZEBO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
SIM_DIR="$(cd "${GAZEBO_DIR}/../.." && pwd)"
SIM_SCRIPTS="${SIM_DIR}/scripts"
# shellcheck source=../../../scripts/runtime/joystick_passthrough.sh
source "${SIM_SCRIPTS}/runtime/joystick_passthrough.sh"

FLEET_YAML=""
MODE="headless"
GPU_ARG="auto"
BIND_IP=""
IMAGE="gazebo_sim:local"
WEB_BIN=""
AGENT_CONTAINER="none"
SIM_ONLY=0
ENABLE_JOYSTICK=0
JOYSTICK_DEVICE="${JOYSTICK_DEFAULT_DEVICE}"
DRY_RUN=0
LOG_DIR_ARG=""
TIMEOUT_S="60"

usage() {
    cat <<'EOF'
Usage: run_gazebo_fleet.sh --fleet <fleet.yaml> [options]
  --fleet <path>           Fleet YAML config (schema v1, N >= 2 robots)
  --headless|--gui         Simulator mode (default: headless)
  --gpu cpu|nvidia|auto    GPU mode passed to run_gazebo_sim.sh (default: auto)
  --fleet-bind-ip <ip>     Optional single RFC1918 IPv4 bind override for multi-host fleet mode
  --image <tag>            Simulator image tag (default: gazebo_sim:local)
  --binary <path>          Path to hardware-mode agent_drive_web_live binary
  --agent-container <c>    Docker container name to exec agent_drive_web_live in (default: none = host)
  --log-dir <path>         Persistent log folder (default: per-run temp dir under workspace)
  --timeout-s <float>      Startup wait timeout seconds (default: 60)
  --sim-only               Launch Gazebo fleet container only (skip local agent_drive instances)
  --joystick               Opt-in least-privilege host /dev/input/js* passthrough + USB hotplug
  --joystick-device <path> Host input device under /dev/input/(js*|event*|by-id/*|by-path/*) (implies --joystick)
  --dry-run                Validate fleet.yaml, stage per-robot profiles, print commands, and exit 0
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --fleet) FLEET_YAML="${2:-}"; shift 2 ;;
        --headless) MODE="headless"; shift ;;
        --gui) MODE="gui"; shift ;;
        --gpu) GPU_ARG="${2:-}"; shift 2 ;;
        --fleet-bind-ip) BIND_IP="${2:-}"; shift 2 ;;
        --image) IMAGE="${2:-}"; shift 2 ;;
        --binary) WEB_BIN="${2:-}"; shift 2 ;;
        --agent-container) AGENT_CONTAINER="${2:-}"; shift 2 ;;
        --log-dir) LOG_DIR_ARG="${2:-}"; shift 2 ;;
        --timeout-s) TIMEOUT_S="${2:-}"; shift 2 ;;
        --sim-only) SIM_ONLY=1; shift ;;
        --joystick) ENABLE_JOYSTICK=1; shift ;;
        --joystick-device)
            if [ $# -lt 2 ] || [ -z "${2:-}" ]; then
                echo "[run_gazebo_fleet] REFUSED: --joystick-device requires a non-empty /dev/input/* path" >&2
                exit 2
            fi
            ENABLE_JOYSTICK=1
            JOYSTICK_DEVICE="$2"
            shift 2
            ;;
        --dry-run) DRY_RUN=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "[run_gazebo_fleet] REFUSED: unknown option '$1'" >&2; exit 2 ;;
    esac
done

if [ -z "$FLEET_YAML" ] || [ ! -f "$FLEET_YAML" ]; then
    echo "[run_gazebo_fleet] REFUSED: --fleet <fleet.yaml> is required and must exist" >&2
    exit 2
fi
if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
    validate_joystick_device_path "$JOYSTICK_DEVICE" "run_gazebo_fleet" || exit $?
fi

RUN_BASE="${TMPDIR:-$(dirname "$SIM_DIR")}"
RUN_DIR="$(mktemp -d -p "$RUN_BASE" .gazebo_fleet_run.XXXXXX)"
chmod 0700 "$RUN_DIR"
LOG_DIR="${LOG_DIR_ARG:-${RUN_DIR}/logs}"
mkdir -p "$LOG_DIR"

SIM_PID=""
declare -A ROBOT_PIDS=()

cleanup() {
    local rc=$?
    trap - EXIT INT TERM
    for rname in "${!ROBOT_PIDS[@]}"; do
        local pid="${ROBOT_PIDS[$rname]}"
        if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
            kill -TERM "$pid" 2>/dev/null || true
        fi
    done
    if [ -n "$SIM_PID" ] && kill -0 "$SIM_PID" 2>/dev/null; then
        kill -TERM "$SIM_PID" 2>/dev/null || true
        wait "$SIM_PID" 2>/dev/null || true
    fi
    rm -rf "$RUN_DIR"
    exit "$rc"
}
trap cleanup EXIT INT TERM

CHECK_ARGS=("$FLEET_YAML" --sim-dir "$SIM_DIR" --json)
[ -z "$BIND_IP" ] || CHECK_ARGS+=(--bind-host "$BIND_IP")
RESOLVED_JSON="${RUN_DIR}/fleet_resolved.json"
python3 -B "${SIM_SCRIPTS}/checks/check_fleet_config.py" "${CHECK_ARGS[@]}" > "$RESOLVED_JSON"

# Stage per-robot profile copies with rewritten GZS1 endpoints (zero edits to adapters/agent_drive/config/).
python3 -B - "$RESOLVED_JSON" "$GAZEBO_DIR" "$SIM_DIR" "$RUN_DIR" <<'PY'
import json
import os
import shutil
import sys
import yaml

resolved = json.load(open(sys.argv[1], encoding="utf-8"))
gazebo_dir, sim_dir, run_dir = sys.argv[2], sys.argv[3], sys.argv[4]
bind_host = resolved["network"]["bind_host"]

for idx, robot in enumerate(resolved["robots"]):
    name = robot["name"]
    profile = robot.get("profile") or ""
    model = robot["model"]
    if not profile:
        continue
    dst_profile = os.path.join(run_dir, "robots", name, "config", profile)
    os.makedirs(os.path.dirname(dst_profile), exist_ok=True)
    os.makedirs(os.path.join(run_dir, "robots", name, "home"), exist_ok=True)
    os.makedirs(os.path.join(run_dir, "robots", name, "tools"), exist_ok=True)
    os.makedirs(os.path.join(run_dir, "robots", name, "maps"), exist_ok=True)
    import subprocess
    subprocess.run(
        [
            sys.executable, "-B", os.path.join(gazebo_dir, "scripts", "stage_robot_profile.py"),
            "--gazebo-dir", gazebo_dir,
            "--sim-dir", sim_dir,
            "--profile", profile,
            "--robot", profile,
            "--out-dir", dst_profile,
        ],
        check=True,
    )

    ports = robot["ports"]
    target_ip = "127.0.0.1" if robot["host"] == "local" else bind_host

    main_path = os.path.join(dst_profile, "main.yaml")
    if os.path.isfile(main_path):
        main_cfg = yaml.safe_load(open(main_path, encoding="utf-8")) or {}
        lidar = main_cfg.get("lidar")
        if isinstance(lidar, dict):
            if isinstance(lidar.get("lidar_0"), dict):
                lidar["lidar_0"]["lidar_ip"] = target_ip
                lidar["lidar_0"]["lidar_port"] = int(ports["lidar_0"])
            if isinstance(lidar.get("lidar_1"), dict) and robot["enable_lidar_1"]:
                lidar["lidar_1"]["lidar_ip"] = target_ip
                lidar["lidar_1"]["lidar_port"] = int(ports["lidar_1"])
        imu = main_cfg.get("imu")
        if isinstance(imu, dict) and isinstance(imu.get("gazebo"), dict):
            imu["gazebo"]["endpoint"] = f"tcp://{target_ip}:{int(ports['imu'])}"
        main_cfg["zmq"] = {
            "pub_endpoint": f"tcp://127.0.0.1:{5556 + idx * 100}",
            "sub_endpoint": f"tcp://127.0.0.1:{5557 + idx * 100}",
        }
        with open(main_path, "w", encoding="utf-8") as fh:
            yaml.safe_dump(main_cfg, fh, sort_keys=False)

    motor_path = os.path.join(dst_profile, "motor.yaml")
    if os.path.isfile(motor_path):
        motor_cfg = yaml.safe_load(open(motor_path, encoding="utf-8")) or {}
        gz_blk = motor_cfg.get("gazebo")
        if isinstance(gz_blk, dict):
            gz_blk["state_endpoint"] = f"tcp://{target_ip}:{int(ports['wheel_state'])}"
            gz_blk["command_endpoint"] = f"tcp://{target_ip}:{int(ports['wheel_cmd'])}"
        with open(motor_path, "w", encoding="utf-8") as fh:
            yaml.safe_dump(motor_cfg, fh, sort_keys=False)

    print(
        f"[run_gazebo_fleet] STAGED robot={name} profile={profile} host={robot['host']} "
        f"wheels={ports['wheel_state']}/{ports['wheel_cmd']} lidar0={ports['lidar_0']} "
        f"imu={ports['imu']} web={robot['web_port']} dir={dst_profile}"
    )
PY

SIM_CMD=(
    bash "${SIM_SCRIPTS}/run_gazebo_sim.sh"
    "--${MODE}"
    --gpu "$GPU_ARG"
    --fleet "$FLEET_YAML"
    --image "$IMAGE"
    --ready-file "${RUN_DIR}/sim.ready"
)
[ -z "$BIND_IP" ] || SIM_CMD+=(--fleet-bind-ip "$BIND_IP")
[ "$ENABLE_JOYSTICK" -eq 1 ] && SIM_CMD+=(--joystick --joystick-device "$JOYSTICK_DEVICE")

if [ "$DRY_RUN" -eq 1 ]; then
    "${SIM_CMD[@]}" --dry-run
    exit 0
fi

"${SIM_CMD[@]}" >"${LOG_DIR}/gazebo_fleet.log" 2>&1 &
SIM_PID=$!

for _ in $(seq 1 $(( ${TIMEOUT_S%.*} * 10 ))); do
    [ -f "${RUN_DIR}/sim.ready" ] && break
    if ! kill -0 "$SIM_PID" 2>/dev/null; then
        echo "[run_gazebo_fleet] FATAL: Gazebo fleet exited early" >&2
        cat "${LOG_DIR}/gazebo_fleet.log" >&2 || true
        exit 1
    fi
    sleep 0.1
done
[ -f "${RUN_DIR}/sim.ready" ] || { echo "[run_gazebo_fleet] FATAL: Gazebo fleet did not become ready" >&2; exit 1; }
echo "[run_gazebo_fleet] SIM_READY: $(cat "${RUN_DIR}/sim.ready")"

if [ "$SIM_ONLY" -eq 1 ] || [ -z "$WEB_BIN" ]; then
    wait "$SIM_PID"
    exit $?
fi

# Launch local agent_drive_web_live instances with failure isolation (one dying never kills Gazebo or peers).
while IFS=$'\t' read -r rname rprofile rweb rhost; do
    [ "$rhost" = "local" ] || continue
    [ -n "$rprofile" ] || continue
    rdir="${RUN_DIR}/robots/${rname}"
    rlog="${LOG_DIR}/web_${rname}.log"
    rmain="${rdir}/config/${rprofile}/main.yaml"
    if [ "$AGENT_CONTAINER" != "none" ]; then
        docker exec -i -u "$(id -u):$(id -g)" "$AGENT_CONTAINER" bash -c '
            set -euo pipefail
            cd "$1"
            export HOME="$1/home"
            export AGENT_DRIVE_TOOLS_DIR="$1/tools"
            exec "$2" "$3" --port="$4"
        ' _ "$rdir" "$WEB_BIN" "$rmain" "$rweb" >"$rlog" 2>&1 &
    else
        (
            cd "$rdir"
            export HOME="${rdir}/home"
            export AGENT_DRIVE_TOOLS_DIR="${rdir}/tools"
            exec "$WEB_BIN" "$rmain" --port="$rweb"
        ) >"$rlog" 2>&1 &
    fi
    ROBOT_PIDS["$rname"]=$!
    echo "[run_gazebo_fleet] STARTED_AGENT robot=${rname} pid=${ROBOT_PIDS[$rname]} port=${rweb} log=${rlog}"
done < <(python3 -B -c 'import json,sys; d=json.load(open(sys.argv[1])); [print(f"{r[\"name\"]}\t{r[\"profile\"]}\t{r[\"web_port\"]}\t{r[\"host\"]}") for r in d["robots"]]' "$RESOLVED_JSON")

# Monitor loop: log any exited agent_drive without tearing down Gazebo or surviving robots.
while kill -0 "$SIM_PID" 2>/dev/null; do
    for rname in "${!ROBOT_PIDS[@]}"; do
        pid="${ROBOT_PIDS[$rname]}"
        if [ -n "$pid" ] && ! kill -0 "$pid" 2>/dev/null; then
            rc=0
            wait "$pid" || rc=$?
            echo "[run_gazebo_fleet] ROBOT_EXITED robot=${rname} rc=${rc} (isolated: Gazebo and surviving robots keep running)" >&2
            ROBOT_PIDS["$rname"]=""
        fi
    done
    sleep 0.5
done
wait "$SIM_PID"
