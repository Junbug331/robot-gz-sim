# First-class 2-terminal manual workflow helpers (stream health check, env.sh, config save-back, banner).
# Sourced by run_gazebo_robot.sh under set -euo pipefail; not directly executable.

MANUAL_DEV_CONTAINER=""
MANUAL_STREAMS_SUMMARY=""

detect_manual_dev_container() {
    MANUAL_DEV_CONTAINER=""
    if [ "$AGENT_CONTAINER_ARG" = "none" ] || [ "$AGENT_CONTAINER_ARG" = "ephemeral" ]; then
        return 0
    fi
    command -v docker >/dev/null 2>&1 || return 0
    if [ "$AGENT_CONTAINER_ARG" != "auto" ]; then
        MANUAL_DEV_CONTAINER="$AGENT_CONTAINER_ARG"
        return 0
    fi
    local cand running net_mode
    for cand in agent_drive agent_drive_dev; do
        running="$(docker inspect -f '{{.State.Running}}' "$cand" 2>/dev/null || echo false)"
        if [ "$running" = "true" ]; then
            net_mode="$(docker inspect -f '{{.HostConfig.NetworkMode}}' "$cand" 2>/dev/null || echo "")"
            if [ "$net_mode" = "host" ]; then
                MANUAL_DEV_CONTAINER="$cand"
                return 0
            fi
        fi
    done
}

snapshot_staged_config_checksums() {
    local profile_dir="${RUN_DIR}/profile"
    local manifest="${RUN_DIR}/.profile_initial.sha256"
    [ -d "$profile_dir" ] || return 0
    python3 -B - "$profile_dir" "$manifest" <<'PY'
import hashlib, json, os, sys
root, out = sys.argv[1], sys.argv[2]
digests = {}
for dp, _, fns in os.walk(root):
    for fn in sorted(fns):
        p = os.path.join(dp, fn)
        if not os.path.isfile(p) or os.path.islink(p):
            continue
        rel = os.path.relpath(p, root)
        digests[rel] = hashlib.sha256(open(p, "rb").read()).hexdigest()
with open(out, "w", encoding="utf-8") as fh:
    json.dump(digests, fh, indent=2, sort_keys=True)
PY
}

save_back_modified_config() {
    [ "$SAVE_CONFIG_BACK" -eq 1 ] || return 0
    [ -n "${RUN_DIR:-}" ] && [ -d "${RUN_DIR}/profile" ] || return 0
    local manifest="${RUN_DIR}/.profile_initial.sha256"
    [ -f "$manifest" ] || return 0
    local dst_dir="${SAVE_CONFIG_DIR:-$PROFILE_SRC_DIR}"
    mkdir -p "$dst_dir"
    python3 -B - "${RUN_DIR}/profile" "$manifest" "$dst_dir" <<'PY'
import hashlib, json, os, shutil, sys
src_root, manifest_path, dst_root = sys.argv[1], sys.argv[2], sys.argv[3]
initial = json.load(open(manifest_path, encoding="utf-8"))
saved = []
for dp, _, fns in os.walk(src_root):
    for fn in sorted(fns):
        p = os.path.join(dp, fn)
        if not os.path.isfile(p) or os.path.islink(p):
            continue
        rel = os.path.relpath(p, src_root)
        if not rel.endswith((".yaml", ".yml", ".json")):
            continue
        cur = hashlib.sha256(open(p, "rb").read()).hexdigest()
        if initial.get(rel) != cur:
            dst = os.path.join(dst_root, rel)
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            tmp = dst + f".tmp.{os.getpid()}"
            shutil.copy2(p, tmp)
            os.replace(tmp, dst)
            saved.append(rel)
if saved:
    print(f"[run_gazebo_robot] Saved {len(saved)} modified UI config file(s) to {dst_root}: {', '.join(saved)}", file=sys.stderr)
else:
    print(f"[run_gazebo_robot] Config save-back enabled: no staged config files were modified.", file=sys.stderr)
PY
}

wait_for_sim_streams_healthy() {
    parse_gazebo_meta "${RUN_DIR}/gazebo.meta"
    local expect_imu=1
    if [ "$DISABLE_IMU" -eq 1 ]; then expect_imu=0; fi
    local out=""
    out="$(python3 -B - "$SIM_SCRIPTS" "$TIMEOUT_S" "$SIM_PID" "$expect_imu" "$ENABLE_DEPTH" "$ENABLE_CAMERAS" "$ENABLE_ARM" "$ENABLE_GRIPPER" "$CAN_LIFT_DECK" "${META_CONTAINER_ID:-}" "${SIM_SLOT:-0}" <<'PY'
import os, socket, subprocess, sys, time

sim_scripts = sys.argv[1]
timeout_s = float(sys.argv[2])
sim_pid = int(sys.argv[3])
expect_imu = sys.argv[4] == "1"
expect_depth = sys.argv[5] == "1"
expect_cameras = sys.argv[6] == "1"
expect_arm = sys.argv[7] == "1"
expect_gripper = sys.argv[8] == "1"
expect_lift = sys.argv[9] == "1"
sim_cid = sys.argv[10]
slot_offset = int(sys.argv[11]) * 100

sys.path.insert(0, os.path.join(sim_scripts, "checks"))
from zmtp_parity_check import ZmtpClient

sub_streams = [("wheels", 26550 + slot_offset), ("LiDAR", 26560 + slot_offset)]
if expect_imu:
    sub_streams.append(("IMU", 26570 + slot_offset))
if expect_depth:
    sub_streams.append(("depth", 26575 + slot_offset))
if expect_cameras:
    sub_streams.append(("camera", 26586 + slot_offset))
if expect_arm:
    sub_streams.append(("arm", 26582 + slot_offset))
if expect_gripper:
    sub_streams.append(("gripper", 26584 + slot_offset))

deadline = time.monotonic() + max(5.0, timeout_s)
live = {}

def check_sim_alive():
    if not os.path.isdir(f"/proc/{sim_pid}"):
        print("FATAL: simulator exited while waiting for live sensor streams", file=sys.stderr)
        sys.exit(1)

for name, port in sub_streams:
    ok = False
    last_err = ""
    while time.monotonic() < deadline:
        check_sim_alive()
        rem = max(0.5, min(3.0, deadline - time.monotonic()))
        cli = None
        try:
            cli = ZmtpClient("127.0.0.1", port, "SUB", timeout_s=rem)
            payload = cli.recv_message(min(2.5, rem))
            if payload:
                ok = True
                break
        except (OSError, TimeoutError, ConnectionError, RuntimeError) as exc:
            last_err = str(exc)
            time.sleep(0.15)
        finally:
            if cli is not None:
                cli.close()
    if not ok:
        print(f"FATAL: stream '{name}' (127.0.0.1:{port}) did not emit live frames within {timeout_s:.0f}s ({last_err})", file=sys.stderr)
        sys.exit(1)
    live[name] = f"LIVE(:{port})"

# Verify wheel command PUSH endpoint (26551 + slot*100) is reachable too.
with socket.create_connection(("127.0.0.1", 26551 + slot_offset), timeout=2.0):
    pass

if expect_lift and sim_cid:
    p = subprocess.run(
        ["docker", "exec", sim_cid, "ip", "-o", "link", "show", "can2"],
        capture_output=True, text=True, check=False, timeout=5.0,
    )
    if p.returncode != 0 or "UP" not in p.stdout:
        print(f"FATAL: lift can2 interface is not UP in container {sim_cid}: {p.stdout} {p.stderr}", file=sys.stderr)
        sys.exit(1)
    live["lift"] = "LIVE(can2)"

print(", ".join(f"{k}={v}" for k, v in live.items()))
PY
)" || return 1
    MANUAL_STREAMS_SUMMARY="$out"
}

write_manual_env_sh() {
    parse_gazebo_meta "${RUN_DIR}/gazebo.meta"
    local env_file="${RUN_DIR}/env.sh"
    local arm_export=""
    if [ "$ENABLE_ARM" -eq 1 ]; then
        arm_export="export ${ARM_INTERLOCK_KEY}=1"
    fi
    cat > "$env_file" <<EOF
# Source this file in Terminal 2 before running agent_drive_web_live:
#   source ${env_file}
if [ -d "${CONT_RUN_DIR}" ]; then
    export AGENT_DRIVE_SIM_RUN_DIR="${CONT_RUN_DIR}"
    export AGENT_DRIVE_SIM_LOG_DIR="${CONT_LOG_DIR}"
else
    export AGENT_DRIVE_SIM_RUN_DIR="${RUN_DIR}"
    export AGENT_DRIVE_SIM_LOG_DIR="${LOG_DIR}"
fi
export AGENT_DRIVE_SIM_CONFIG="\${AGENT_DRIVE_SIM_RUN_DIR}/profile/main.yaml"
export AGENT_DRIVE_TOOLS_DIR="\${AGENT_DRIVE_SIM_RUN_DIR}/tools"
export AGENT_DRIVE_RUNTIME_ERRORS_DIR="\${AGENT_DRIVE_SIM_LOG_DIR}/runtime_errors"
export AGENT_DRIVE_SIM_MAP="${MAP_FILE}"
export AGENT_DRIVE_SIM_PORT="${WEB_PORT}"
export AGENT_DRIVE_SIM_ROBOT="${ROBOT_STEM}"
export AGENT_DRIVE_SIM_WORLD="${MAP_STEM}"
export AGENT_DRIVE_SIM_SLOT="${SIM_SLOT:-0}"
export AGENT_DRIVE_GAZEBO_CAMERA_ENDPOINT="${GAZEBO_CAMERA_CONTROL_ENDPOINT:-tcp://127.0.0.1:$((26590 + ${SIM_SLOT:-0} * 100))}"
export AGENT_DRIVE_SIM_CONTAINER="${META_CONTAINER_NAME:-$META_CONTAINER_ID}"
export OMP_NUM_THREADS="\${OMP_NUM_THREADS:-4}"
export OMP_WAIT_POLICY="\${OMP_WAIT_POLICY:-passive}"
${arm_export}

run_agent_drive_web_live() {
    local bin="\${1:-./build/app/agent_drive_web_live}"
    if [ \$# -gt 0 ]; then shift; fi
    if [ ! -x "\$bin" ]; then
        echo "[sim env] ERROR: binary not found or not executable: \$bin" >&2
        return 2
    fi
    local _magic=""
    _magic="\$(LC_ALL=C head -c 4 "\$bin" 2>/dev/null | od -An -tx1 | tr -d ' \n')"
    if [ "\$_magic" = "7f454c46" ] && grep -Eq '^[[:space:]]*type:[[:space:]]*gazebo([[:space:]]|$)' "\$AGENT_DRIVE_SIM_CONFIG" 2>/dev/null; then
        local _real_bin _bin_dir _found=0 _cand_dir
        _real_bin="\$(realpath -e -- "\$bin" 2>/dev/null || echo "\$bin")"
        _bin_dir="\$(dirname "\$_real_bin")"
        for _cand_dir in "\${_bin_dir}/device_plugins" "\${_bin_dir}/../device_plugins"; do
            if [ -f "\${_cand_dir}/sim_devices_lidar_plugin.so" ] && [ -f "\${_cand_dir}/sim_devices_lidar_plugin.driver" ] && [ ! -L "\${_cand_dir}/sim_devices_lidar_plugin.driver" ]; then
                _found=1; break
            fi
        done
        if [ "\$_found" -eq 0 ] && grep -qaF '[LiDAR-Gazebo]' "\$_real_bin" 2>/dev/null; then
            _found=1
        fi
        if [ "\$_found" -eq 0 ]; then
            echo "[sim env] ERROR: binary '\$bin' is missing 'device_plugins/sim_devices_lidar_plugin.so' + 'sim_devices_lidar_plugin.driver'." >&2
            echo "[sim env]   Rebuild agent_drive with: cmake -S . -B build -G Ninja -DBUILD_SIM_DEVICES=ON && cmake --build build --target agent_drive_web_live" >&2
            return 2
        fi
    fi
    (cd "\$AGENT_DRIVE_SIM_RUN_DIR" && exec "\$bin" "\$AGENT_DRIVE_SIM_CONFIG" "--port=\${AGENT_DRIVE_SIM_PORT}" --config-selected "\$@")
}
EOF
    chmod 0644 "$env_file"
}

run_manual_mode_session() {
    local stream_desc="wheels, IMU, LiDAR"
    if [ "$ENABLE_DEPTH" -eq 1 ]; then stream_desc="${stream_desc}, depth"; fi
    if [ "$ENABLE_CAMERAS" -eq 1 ]; then stream_desc="${stream_desc}, cameras"; fi
    if [ "$ENABLE_ARM" -eq 1 ]; then stream_desc="${stream_desc}, arm"; fi
    if [ "$CAN_LIFT_DECK" -eq 1 ]; then stream_desc="${stream_desc}, lift"; fi
    echo "[run_gazebo_robot] Waiting for live sensor/actuator streams (${stream_desc})..."
    wait_for_sim_streams_healthy || exit 1
    write_manual_env_sh
    parse_gazebo_meta "${RUN_DIR}/gazebo.meta"

    local hint_bin="${WEB_BIN_ARG:-./build/app/agent_drive_web_live}"
    local -a hint_cmd=(
        python3 -B "${SCRIPT_DIR}/print_manual_hint.py"
        --manual-banner
        --robot "$ROBOT_STEM"
        --profile "$profile_name"
        --world "$MAP_STEM"
        --map-file "$MAP_FILE"
        --port "$WEB_PORT"
        --stage-dir "$RUN_DIR"
        --cont-stage-dir "$CONT_RUN_DIR"
        --log-dir "$LOG_DIR"
        --sim-container "${META_CONTAINER_NAME:-$META_CONTAINER_ID}"
        --sim-dir "$SIM_DIR"
        --binary "$hint_bin"
        --streams "$MANUAL_STREAMS_SUMMARY"
    )
    if [ -n "${MANUAL_DEV_CONTAINER:-}" ]; then hint_cmd+=(--dev-container "$MANUAL_DEV_CONTAINER"); fi
    if [ -n "${AGENT_DRIVE_ROOT:-}" ]; then hint_cmd+=(--agent-drive-root "$AGENT_DRIVE_ROOT"); fi
    if [ "$SAVE_CONFIG_BACK" -eq 1 ]; then hint_cmd+=(--save-config-back --save-config-dir "${SAVE_CONFIG_DIR:-$PROFILE_SRC_DIR}"); fi
    if [ "$ENABLE_DEPTH" -eq 1 ]; then hint_cmd+=(--has-depth); fi
    if [ "$ENABLE_CAMERAS" -eq 1 ]; then hint_cmd+=(--has-cameras); fi
    if [ "$CAN_LIFT_DECK" -eq 1 ]; then hint_cmd+=(--has-lift); fi
    "${hint_cmd[@]}"

    if [ -n "$READY_FILE" ]; then
        printf 'READY mode=manual robot=%s world=%s port=%s map_sha256=%s log_dir=%s run_dir=%s cont_run_dir=%s env_sh=%s sim_container=%s\n' \
            "$ROBOT_STEM" "$MAP_STEM" "$WEB_PORT" "$MAP_SHA256" "$LOG_DIR" "$RUN_DIR" "$CONT_RUN_DIR" "${RUN_DIR}/env.sh" "${META_CONTAINER_NAME:-$META_CONTAINER_ID}" \
            >"${READY_FILE}.tmp.$$"
        mv "${READY_FILE}.tmp.$$" "$READY_FILE"
    fi

    while [ -d "/proc/${SPEED_PID}" ] && [ -d "/proc/${SIM_PID}" ]; do
        sleep 0.2
    done
    exit 0
}
