#!/usr/bin/env bash
# Helper sourced by run_gazebo_sim.sh: moves GUI camera (optional, best-effort settle after
# /gui/move_to/pose acceptance because Gazebo Harmonic CameraTracking exposes no synchronous
# pose-completion readback service) and captures a Gazebo screenshot PNG (fail-closed on service error).

capture_gui_screenshot() {
    local out_path="$1" shot_dir="${UDS_DIR}/shot" svc_ok=0 found="" attempt
    mkdir -p "$shot_dir" && chmod 0700 "$shot_dir"
    for attempt in $(seq 1 25); do
        set +e
        SRV_LIST="$(docker exec "$CONTAINER_ID" /usr/local/bin/gazebo_sim_entrypoint.sh gz service -l 2>/dev/null)"
        set -e
        if grep -qx "/gui/screenshot" <<<"$SRV_LIST"; then svc_ok=1; break; fi
        sleep 0.5
    done
    if [ "$svc_ok" -ne 1 ]; then
        echo "[run_gazebo_sim] FATAL: /gui/screenshot service not ready in container (services: ${SRV_LIST})" >&2
        return 1
    fi
    sleep 3
    if [ -n "${CAMERA_POSE:-}" ]; then
        local cam_req
        cam_req="$(python3 -c '
import math, sys
x, y, z, r, p, yaw = (float(v) for v in sys.argv[1].split())
cr, sr = math.cos(r * 0.5), math.sin(r * 0.5)
cp, sp = math.cos(p * 0.5), math.sin(p * 0.5)
cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
qw = cr * cp * cy + sr * sp * sy
qx = sr * cp * cy - cr * sp * sy
qy = cr * sp * cy + sr * cp * sy
qz = cr * cp * sy - sr * sp * cy
print(f"pose: {{ position: {{ x: {x} y: {y} z: {z} }} orientation: {{ x: {qx} y: {qy} z: {qz} w: {qw} }} }}")
' "$CAMERA_POSE")"
        set +e
        local move_out
        move_out="$(docker exec "$CONTAINER_ID" /usr/local/bin/gazebo_sim_entrypoint.sh gz service -s /gui/move_to/pose \
            --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 5000 \
            --req "$cam_req" 2>&1)"
        local move_rc=$?
        set -e
        if [ "$move_rc" -ne 0 ] || ! grep -q "data: true" <<<"$move_out"; then
            echo "[run_gazebo_sim] FATAL: /gui/move_to/pose failed (rc=${move_rc}): ${move_out}" >&2
            return 1
        fi
        sleep 2
    fi
    set +e
    local shot_out
    shot_out="$(docker exec "$CONTAINER_ID" /usr/local/bin/gazebo_sim_entrypoint.sh gz service -s /gui/screenshot \
        --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 10000 \
        --req 'data: "/run/gazebo_sim_bridge/shot"' 2>&1)"
    local shot_rc=$?
    set -e
    if [ "$shot_rc" -ne 0 ] || ! grep -q "data: true" <<<"$shot_out"; then
        echo "[run_gazebo_sim] FATAL: /gui/screenshot request failed (rc=${shot_rc}): ${shot_out}" >&2
        return 1
    fi
    for attempt in $(seq 1 20); do
        found="$(/usr/bin/find "$shot_dir" -maxdepth 1 -type f -name '*.png' -size +0c 2>/dev/null | sed -n '1,1p')"
        [ -n "$found" ] && break
        sleep 0.25
    done
    if [ -z "$found" ]; then
        echo "[run_gazebo_sim] FATAL: GUI screenshot file was not written under ${shot_dir}" >&2
        return 1
    fi
    mkdir -p "$(dirname "$out_path")" && cp "$found" "$out_path"
    echo "GUI_SCREENSHOT: SAVED path=${out_path} bytes=$(stat -c '%s' "$out_path")"
}
