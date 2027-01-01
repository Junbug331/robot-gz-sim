# Per-run staging (run/log directories, robot profile, maps, nav graph, CP toggle) and SIM_CMD assembly.
# Sourced by run_gazebo_robot.sh under set -euo pipefail; not directly executable.

setup_run_and_log_dirs() {
    WORKSPACE_PARENT="$(dirname "${AGENT_DRIVE_ROOT:-$SIM_DIR}")"
    RUN_BASE="${TMPDIR:-/tmp}"
    if [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_DRIVE_ROOT" ]; then
        RUN_BASE="$WORKSPACE_PARENT"
    elif [ "$MANUAL_MODE" -eq 1 ] && [ -n "${MANUAL_DEV_CONTAINER:-}" ] && [ -d "$WORKSPACE_PARENT" ]; then
        RUN_BASE="$WORKSPACE_PARENT"
    fi
    checked_mktemp -d -p "$RUN_BASE" .gazebo_robot_run.XXXXXX || exit 1
    RUN_DIR="$CHECKED_MKTEMP_PATH"
    chmod 0700 "$RUN_DIR"

    CONT_RUN_DIR="$RUN_DIR"
    if [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
        CONT_RUN_DIR="/run/gazebo_robot"
    elif [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_CONTAINER" ] && [ "$DRY_RUN" -eq 0 ]; then
        if docker exec "$AGENT_CONTAINER" test -d "$RUN_DIR" 2>/dev/null; then
            CONT_RUN_DIR="$RUN_DIR"
        elif docker exec "$AGENT_CONTAINER" test -d "/root/workspace/$(basename "$RUN_DIR")" 2>/dev/null; then
            CONT_RUN_DIR="/root/workspace/$(basename "$RUN_DIR")"
        else
            echo "[run_gazebo_robot] REFUSED: staging directory '${RUN_DIR}' is not visible inside container '${AGENT_CONTAINER}'" >&2
            exit 2
        fi
    elif [ "$MANUAL_MODE" -eq 1 ] && [ -n "${MANUAL_DEV_CONTAINER:-}" ] && [ "$DRY_RUN" -eq 0 ]; then
        if docker exec "$MANUAL_DEV_CONTAINER" test -d "$RUN_DIR" 2>/dev/null; then
            CONT_RUN_DIR="$RUN_DIR"
        elif docker exec "$MANUAL_DEV_CONTAINER" test -d "/root/workspace/$(basename "$RUN_DIR")" 2>/dev/null; then
            CONT_RUN_DIR="/root/workspace/$(basename "$RUN_DIR")"
        fi
    fi

    if [ -n "$LOG_DIR_ARG" ]; then
        LOG_DIR="$(python3 -B -c 'import os, sys; print(os.path.abspath(sys.argv[1]))' "$LOG_DIR_ARG")"
    fi

    if [ "$DRY_RUN" -eq 0 ]; then
        local log_dir_created=0
        if [ -n "$LOG_DIR_ARG" ]; then
            [ -d "$LOG_DIR" ] || log_dir_created=1
            mkdir -p "$LOG_DIR"
            LOG_DIR="$(cd "$LOG_DIR" && pwd)"
            if [ -f "${LOG_DIR}/.gazebo_robot_auto_log" ]; then
                rm -f -- "${LOG_DIR}/.gazebo_robot_auto_log"
            fi
        else
            AUTO_LOG_PARENT="${WORKSPACE_PARENT}/gazebo_robot_logs"
            LOG_DIR="${AUTO_LOG_PARENT}/${ROBOT_STEM}_$(date +%Y%m%d_%H%M%S)_$$"
            mkdir -p "$AUTO_LOG_PARENT"
            mkdir -m 0700 "$LOG_DIR"
            : > "${LOG_DIR}/.gazebo_robot_auto_log"
        fi
        mkdir -p "${LOG_DIR}/agent_drive_logs" "${LOG_DIR}/runtime_errors"
        if [ "$log_dir_created" -eq 1 ]; then
            chmod 0700 "$LOG_DIR"
        fi
        if [ -n "$AUTO_LOG_PARENT" ]; then
            prune_auto_log_dirs "$AUTO_LOG_PARENT" "$LOG_DIR" 10
        fi
        CONT_LOG_DIR="$LOG_DIR"
        if [ "$WEB_LAUNCH_MODE" = "ephemeral" ]; then
            CONT_LOG_DIR="/run/gazebo_logs"
        elif [ "$WEB_LAUNCH_MODE" = "container" ] && [ -n "$AGENT_CONTAINER" ]; then
            if docker exec "$AGENT_CONTAINER" test -d "$LOG_DIR" 2>/dev/null; then
                CONT_LOG_DIR="$LOG_DIR"
            else
                local log_rel
                log_rel="$(python3 -c 'import os, sys; print(os.path.relpath(sys.argv[1], sys.argv[2]))' "$LOG_DIR" "$RUN_BASE")"
                if [[ "$log_rel" != ..* ]] && docker exec "$AGENT_CONTAINER" test -d "/root/workspace/${log_rel}" 2>/dev/null; then
                    CONT_LOG_DIR="/root/workspace/${log_rel}"
                else
                    echo "[run_gazebo_robot] REFUSED: log directory '${LOG_DIR}' is not visible inside container '${AGENT_CONTAINER}' (choose a path under ${RUN_BASE})" >&2
                    exit 2
                fi
            fi
        elif [ "$MANUAL_MODE" -eq 1 ] && [ -n "${MANUAL_DEV_CONTAINER:-}" ]; then
            if docker exec "$MANUAL_DEV_CONTAINER" test -d "$LOG_DIR" 2>/dev/null; then
                CONT_LOG_DIR="$LOG_DIR"
            else
                local log_rel
                log_rel="$(python3 -c 'import os, sys; print(os.path.relpath(sys.argv[1], sys.argv[2]))' "$LOG_DIR" "$RUN_BASE")"
                if [[ "$log_rel" != ..* ]] && docker exec "$MANUAL_DEV_CONTAINER" test -d "/root/workspace/${log_rel}" 2>/dev/null; then
                    CONT_LOG_DIR="/root/workspace/${log_rel}"
                fi
            fi
        fi
        ln -s "${CONT_LOG_DIR}/agent_drive_logs" "${RUN_DIR}/logs"
    fi
}

stage_profile_and_tools() {
    mkdir -p "${RUN_DIR}/profile" "${RUN_DIR}/tools" "${RUN_DIR}/maps"
    local -a stage_cmd=(
        python3 -B "${SCRIPT_DIR}/stage_robot_profile.py"
        --gazebo-dir "$GAZEBO_DIR"
        --sim-dir "$SIM_DIR"
        --profile "$profile_name"
        --robot "$ROBOT_STEM"
        --out-dir "${RUN_DIR}/profile"
    )
    if [ "$ENABLE_CAMERAS" -eq 1 ]; then stage_cmd+=(--enable-cameras); fi
    if [ "$ENABLE_DEPTH" -eq 1 ]; then stage_cmd+=(--enable-depth); fi
    if [ "$ENABLE_ARM" -eq 1 ]; then stage_cmd+=(--enable-arm); fi
    if [ "$ENABLE_GRIPPER" -eq 1 ]; then stage_cmd+=(--enable-gripper); fi
    if [ "$CAN_LIFT_DECK" -eq 1 ]; then stage_cmd+=(--can-lift-deck); fi
    if [ "${WEB_NETWORK:-host}" = "closed" ] && [ "$CAN_LIFT_DECK" -eq 0 ]; then stage_cmd+=(--closed-web-network); fi
    if [ "$ALLOW_LIFT_MOTION" -eq 1 ]; then stage_cmd+=(--allow-lift-motion); fi
    if [ "$ENABLE_IMU" -eq 1 ]; then stage_cmd+=(--enable-imu); fi
    if [ "$DISABLE_IMU" -eq 1 ]; then stage_cmd+=(--disable-imu); fi
    if [ "$ENABLE_WORKER_TRACK" -eq 1 ]; then stage_cmd+=(--enable-worker-track); fi
    if [ -n "$WORKER_TRACK_MODEL" ]; then stage_cmd+=(--worker-track-model "$WORKER_TRACK_MODEL"); fi
    if [ -n "$WORKER_TRACK_CAMERA" ]; then stage_cmd+=(--worker-track-camera "$WORKER_TRACK_CAMERA"); fi
    if [ -n "$CAMERA_CALIB_DIR" ]; then stage_cmd+=(--camera-calib-dir "$CAMERA_CALIB_DIR"); fi
    if [ "$ENABLE_IO_BOARD" -eq 1 ]; then stage_cmd+=(--enable-io-board); fi
    if [ "$ENABLE_BLOB_TRACKER" -eq 1 ]; then stage_cmd+=(--enable-blob-tracker); fi
    if [ "$FUSION_MODE_EXPLICIT" -eq 1 ]; then stage_cmd+=(--fusion-mode "$FUSION_MODE"); fi
    if [ -n "${AGENT_DRIVE_ROOT:-}" ]; then
        stage_cmd+=(--agent-drive-root "$AGENT_DRIVE_ROOT")
    elif [ -n "${WEB_BIN:-}" ]; then
        local _bin_ad_root=""
        _bin_ad_root="$(python3 -B - "$WEB_BIN" <<'PY' 2>/dev/null || true
from pathlib import Path
import sys
p = Path(sys.argv[1]).resolve()
for anc in p.parents:
    if (anc / "CMakeLists.txt").is_file() and (anc / "app").is_dir() and (anc / "config").is_dir():
        print(str(anc))
        break
PY
)"
        if [ -n "$_bin_ad_root" ]; then
            stage_cmd+=(--agent-drive-root "$_bin_ad_root")
        fi
    fi
    if [ "${SIM_SLOT:-0}" -gt 0 ]; then stage_cmd+=(--slot "$SIM_SLOT"); fi
    "${stage_cmd[@]}"
    if [ -d "${RUN_DIR}/profile/tools" ]; then
        cp -R "${RUN_DIR}/profile/tools/." "${RUN_DIR}/tools/"
    fi
    if [ "$CAN_LIFT_DECK" -eq 1 ] || [ "${WEB_NETWORK:-host}" = "closed" ]; then
        GAZEBO_CAMERA_CONTROL_ENDPOINT="tcp://127.0.0.1:26590"
    else
        GAZEBO_CAMERA_CONTROL_ENDPOINT="tcp://127.0.0.1:$((26590 + ${SIM_SLOT:-0} * 100))"
    fi
    STAGED_AGENT_DRIVE_ROOT=""
    STAGED_AGENT_DRIVE_REV=""
    STAGED_AGENT_DRIVE_RESOLUTION=""
    if [ -f "${RUN_DIR}/profile/staged_meta.json" ]; then
        if [ "${DRY_RUN:-0}" -eq 0 ] && [ -n "${LOG_DIR:-}" ] && [ -d "${LOG_DIR:-}" ]; then
            cp -f "${RUN_DIR}/profile/staged_meta.json" "${LOG_DIR}/staged_profile_meta.json"
        fi
        eval "$(python3 -B - "${RUN_DIR}/profile/staged_meta.json" <<'PY' 2>/dev/null || true
import json, shlex, sys
data = json.load(open(sys.argv[1], encoding="utf-8"))
ep = str(data.get("camera_control_endpoint", "")).strip()
if ep:
    print(f"GAZEBO_CAMERA_CONTROL_ENDPOINT={shlex.quote(ep)}")
print(f"STAGED_AGENT_DRIVE_ROOT={shlex.quote(str(data.get('agent_drive_root', '')).strip())}")
print(f"STAGED_AGENT_DRIVE_REV={shlex.quote(str(data.get('agent_drive_git_label', '')).strip())}")
print(f"STAGED_AGENT_DRIVE_RESOLUTION={shlex.quote(str(data.get('agent_drive_resolution', '')).strip())}")
PY
)"
    fi

    if [ "$ENABLE_WORKER_TRACK" -eq 1 ] && [ "$SIM_ONLY" -eq 0 ] && [ "${ALLOW_MISSING_WORKER_TRACK_MODEL:-0}" -eq 0 ]; then
        local staged_wt_model=""
        staged_wt_model="$(python3 -B - "${RUN_DIR}/profile/main.yaml" <<'PY'
import sys, yaml
doc = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
wt = (doc.get("vision") or {}).get("worker_track") or {}
print(str(wt.get("model", "")).strip())
PY
)"
        local wt_model_ok=0
        if [ -n "$staged_wt_model" ]; then
            if [[ "$staged_wt_model" != /* ]] && [ -f "${RUN_DIR}/profile/${staged_wt_model}" ]; then
                wt_model_ok=1
            elif [[ "$staged_wt_model" != /* ]] && [ -n "${AGENT_DRIVE_ROOT:-}" ] && [ -f "${AGENT_DRIVE_ROOT}/${staged_wt_model}" ]; then
                wt_model_ok=1
            elif [[ "$staged_wt_model" == /* ]] && [ "${WEB_LAUNCH_MODE:-}" = "container" ] && [ -n "${AGENT_CONTAINER:-}" ] && [ "$DRY_RUN" -eq 0 ]; then
                if docker exec "$AGENT_CONTAINER" test -f "$staged_wt_model" 2>/dev/null; then
                    wt_model_ok=1
                fi
            fi
        fi
        if [ "$wt_model_ok" -eq 0 ]; then
            local missing_label="${staged_wt_model:-yolov8n.onnx}"
            echo "[run_gazebo_robot] REFUSED: --enable-worker-track requires an existing ONNX model file, but '${missing_label}' was not found at '${RUN_DIR}/profile/${missing_label}'." >&2
            echo "[run_gazebo_robot]   Pass a readable host ONNX file via: --worker-track-model /path/to/yolov8n.onnx" >&2
            echo "[run_gazebo_robot]   (stage_robot_profile.py copies it into the run profile so host, container, and ephemeral Docker modes all resolve it.)" >&2
            exit 2
        fi
    fi
}

check_web_binary_sim_plugins() {
    [ "${DRY_RUN:-0}" -eq 0 ] || return 0
    [ "${SIM_ONLY:-0}" -eq 0 ] || return 0
    local main_yaml="${RUN_DIR}/profile/main.yaml"
    [ -f "$main_yaml" ] || return 0

    local needs_gz_lidar="0"
    needs_gz_lidar="$(python3 -B - "$main_yaml" <<'PY'
import sys, yaml
try:
    doc = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
except Exception:
    print("0"); sys.exit(0)
lidar = doc.get("lidar") or {}
if isinstance(lidar, dict):
    for v in lidar.values():
        if isinstance(v, dict) and str(v.get("type", "")).strip().lower() == "gazebo":
            print("1"); sys.exit(0)
print("0")
PY
)"
    [ "$needs_gz_lidar" = "1" ] || return 0

    local target_bin=""
    local check_container=""
    if [ "${NEED_WEB:-0}" -eq 1 ]; then
        target_bin="${WEB_BIN:-}"
        if [ "${WEB_LAUNCH_MODE:-}" = "container" ] && [ -n "${AGENT_CONTAINER:-}" ]; then
            check_container="$AGENT_CONTAINER"
        fi
    elif [ "${MANUAL_MODE:-0}" -eq 1 ] && [ -n "${WEB_BIN_ARG:-}" ]; then
        target_bin="$WEB_BIN_ARG"
        if [ ! -e "$target_bin" ] && [ -n "${MANUAL_DEV_CONTAINER:-}" ]; then
            check_container="$MANUAL_DEV_CONTAINER"
        fi
    else
        return 0
    fi
    [ -n "$target_bin" ] || return 0

    local probe_script='
        set -euo pipefail
        bin="$1"
        [ -f "$bin" ] && [ -x "$bin" ] || exit 0
        magic="$(LC_ALL=C head -c 4 "$bin" 2>/dev/null | od -An -tx1 | tr -d " \n")"
        [ "$magic" = "7f454c46" ] || exit 0
        real_bin="$(realpath -e -- "$bin" 2>/dev/null || echo "$bin")"
        bin_dir="$(dirname "$real_bin")"
        for cand_dir in "${bin_dir}/device_plugins" "${bin_dir}/../device_plugins"; do
            if [ -f "${cand_dir}/sim_devices_lidar_plugin.so" ] \
                && [ -f "${cand_dir}/sim_devices_lidar_plugin.driver" ] \
                && [ ! -L "${cand_dir}/sim_devices_lidar_plugin.driver" ]; then
                exit 0
            fi
        done
        if grep -qaF "[LiDAR-Gazebo]" "$real_bin" 2>/dev/null; then
            exit 0
        fi
        exit 42
    '
    local rc=0
    if [ -n "$check_container" ]; then
        docker exec "$check_container" bash -c "$probe_script" _ "$target_bin" || rc=$?
    else
        bash -c "$probe_script" _ "$target_bin" || rc=$?
    fi
    if [ "$rc" -eq 42 ]; then
        echo "[run_gazebo_robot] REFUSED: binary '${target_bin}' is missing Gazebo device plugin 'device_plugins/sim_devices_lidar_plugin.so' + 'sim_devices_lidar_plugin.driver' required by profile '${profile_name}'." >&2
        echo "[run_gazebo_robot]   Rebuild agent_drive with Gazebo simulator devices enabled:" >&2
        echo "[run_gazebo_robot]     cmake -S . -B build -G Ninja -DBUILD_SIM_DEVICES=ON && cmake --build build --target agent_drive_web_live" >&2
        exit 2
    fi
}

stage_map_from_image() {
    local stage_image="$IMAGE"
    if [ "$IMAGE_EXPLICIT" -eq 0 ] && [ "$stage_image" = "gazebo_sim:local" ] &&
        ! docker image inspect "$stage_image" >/dev/null 2>&1 &&
        docker image inspect "ghcr.io/junbug331/gazebo_sim:latest" >/dev/null 2>&1; then
        stage_image="ghcr.io/junbug331/gazebo_sim:latest"
    fi
    local baked_pcd="/opt/gazebo_sim/worlds/warehouse/${MAP_STEM}.pcd"
    if [ "$IMAGE_BAKED_WORLD" -eq 1 ] || [ "$MAP_STEM" = "jetty_warehouse_dynamic" ]; then
        if docker run --rm --network=none --pull=never --user "$(id -u):$(id -g)" \
            --security-opt no-new-privileges:true --cap-drop ALL \
            "$stage_image" test -s "$baked_pcd" 2>/dev/null; then
            docker run --rm --network=none --pull=never --user "$(id -u):$(id -g)" \
                --security-opt no-new-privileges:true --cap-drop ALL \
                "$stage_image" cat "$baked_pcd" > "${RUN_DIR}/map.pcd"
            return 0
        fi
    fi
    local gen_cmd='python3 -B /opt/gazebo_sim/scripts/generate_world_map.py "$@"'
    if [ "$IMAGE_BAKED_WORLD" -eq 1 ]; then
        if docker run --rm --network=none --pull=never --user "$(id -u):$(id -g)" \
            --security-opt no-new-privileges:true --cap-drop ALL \
            "$stage_image" bash -c "$gen_cmd" _ \
            --world "/opt/gazebo_sim/worlds/${EFFECTIVE_WORLD}" \
            --resource-path /opt/gazebo_sim/models:/opt/gazebo_sim/models/jetty_demo \
            --ignore-unresolved-includes \
            --write-map - > "${RUN_DIR}/map.pcd" 2>/dev/null; then
            return 0
        fi
    else
        if docker run --rm --network=none --pull=never --user "$(id -u):$(id -g)" \
            --security-opt no-new-privileges:true --cap-drop ALL \
            -v "${EFFECTIVE_WORLD}:/run/world.sdf:ro" \
            "$stage_image" bash -c "$gen_cmd" _ \
            --world /run/world.sdf \
            --resource-path /opt/gazebo_sim/models:/opt/gazebo_sim/models/jetty_demo \
            --write-map - > "${RUN_DIR}/map.pcd" 2>/dev/null; then
            return 0
        fi
    fi
    python3 -B "${SIM_SCRIPTS}/generators/generate_world_map.py" \
        --world "$EFFECTIVE_WORLD" \
        --resource-path "${SIM_DIR}/models:${SIM_DIR}/models/jetty_demo" \
        --ignore-unresolved-includes \
        --write-map "${RUN_DIR}/map.pcd" >/dev/null 2>&1 || true
    if [ ! -s "${RUN_DIR}/map.pcd" ]; then
        echo "[run_gazebo_robot] REFUSED: no 2D map generated for world '${EFFECTIVE_WORLD}' (container and host generators both failed)" >&2
        return 1
    fi
}

resolve_and_stage_world_and_map() {
    RESOLVED_WORLD=""
    IMAGE_BAKED_WORLD=0
    if [ "$WORLD_ARG" = "jetty_demo.sdf" ] || [ "$WORLD_ARG" = "warehouse/jetty_demo.sdf" ]; then
        RESOLVED_WORLD="warehouse/jetty_demo.sdf"
        IMAGE_BAKED_WORLD=1
    elif [ -f "$WORLD_ARG" ]; then
        RESOLVED_WORLD="$(cd "$(dirname "$WORLD_ARG")" && pwd)/$(basename "$WORLD_ARG")"
    elif RESOLVED_WORLD="$("${SIM_SCRIPTS}/run_gazebo_sim.sh" --resolve-world "$WORLD_ARG" 2>/dev/null)" && [ -f "$RESOLVED_WORLD" ]; then
        :
    else
        echo "[run_gazebo_robot] REFUSED: world SDF '${WORLD_ARG}' not found" >&2; exit 2
    fi

    RESOLVED_BASENAME="$(basename "$RESOLVED_WORLD")"
    EFFECTIVE_WORLD="$RESOLVED_WORLD"
    NODES_STAGED=0
    MAP_STEM="${RESOLVED_BASENAME%.sdf}"

    if [ "$RESOLVED_BASENAME" = "rolltainer_pick.sdf" ]; then
        if [ -z "$MAP_FOLDER" ] || [ "$CART_SET" -eq 1 ] || [ "$CASTER_Z_SET" -eq 1 ]; then
            mkdir -p "${RUN_DIR}/tools/rolltainer_pose"
            python3 -B "${SIM_SCRIPTS}/generators/generate_world_map.py" \
                --cart "$SIM_CART" \
                --caster-z-offset "$CASTER_Z_OFFSET" \
                --write-world "${RUN_DIR}/world.sdf" \
                --write-tool-yaml "${RUN_DIR}/tools/rolltainer_pose/config.yaml" >/dev/null
            EFFECTIVE_WORLD="${RUN_DIR}/world.sdf"
        fi
        MAP_STEM="rolltainer_pick"
    elif [ "$CART_SET" -eq 1 ] || [ "$CASTER_Z_SET" -eq 1 ]; then
        echo "[run_gazebo_robot] REFUSED: --cart and --caster-z-offset are only supported with rolltainer_pick.sdf (got --world '${WORLD_ARG}' -> '${RESOLVED_WORLD}')" >&2
        exit 2
    fi

    NODES_DST="${RUN_DIR}/maps/${MAP_STEM}_nodes.json"
    rm -f -- "$NODES_DST"
    local map_out=""
    MAP_FILE="maps/${MAP_STEM}.pcd"
    if [ -n "$MAP_PCD_ARG" ]; then
        local map_base
        map_base="$(basename "$MAP_PCD_ARG")"
        MAP_STEM="${map_base%.pcd}"
        MAP_FILE="maps/${map_base}"
        cp "$MAP_PCD_ARG" "${RUN_DIR}/${MAP_FILE}"
        cp "$MAP_PCD_ARG" "${RUN_DIR}/map.pcd"
    elif [ -n "$MAP_FOLDER" ]; then
        local stage_map_err="${RUN_DIR}/stage_rolltainer_map.err" stage_map_rc=0 staged=""
        set +e
        staged="$(python3 -B "$SCRIPT_DIR/stage_rolltainer_map.py" "$MAP_FOLDER" "$EFFECTIVE_WORLD" "$RUN_DIR/maps" 2>"$stage_map_err")"
        stage_map_rc=$?
        set -e
        if [ "$stage_map_rc" -ne 0 ] || [ -z "$staged" ]; then
            local _err_line
            _err_line="$(tail -n 1 "$stage_map_err" 2>/dev/null || echo "map staging failed")"
            if [ -n "$EXPECTED_MAP_WORLD" ]; then
                echo "[run_gazebo_robot] REFUSED: cannot stage --map-folder '${MAP_FOLDER}' for world '${RESOLVED_BASENAME}': ${_err_line} (expected world SDF: ${EXPECTED_MAP_WORLD})" >&2
            else
                echo "[run_gazebo_robot] REFUSED: cannot stage --map-folder '${MAP_FOLDER}': ${_err_line}" >&2
            fi
            exit 2
        fi
        MAP_FILE="${staged#"$RUN_DIR"/}"
        cp "$staged" "$RUN_DIR/map.pcd"
    elif [ "$IMAGE_BAKED_WORLD" -eq 1 ] || [ "$MAP_STEM" = "jetty_warehouse_dynamic" ]; then
        stage_map_from_image || exit $?
    else
        local map_err_file="${RUN_DIR}/generate_world_map.err" map_rc=0
        set +e
        map_out="$(python3 -B "${SIM_SCRIPTS}/generators/generate_world_map.py" \
            --world "$EFFECTIVE_WORLD" \
            --write-map "${RUN_DIR}/map.pcd" \
            --write-nodes "$NODES_DST" 2>"$map_err_file")"
        map_rc=$?
        set -e
        if [ "$map_rc" -ne 0 ]; then
            if grep -q "unresolved <include>" "$map_err_file" 2>/dev/null && command -v docker >/dev/null 2>&1; then
                stage_map_from_image || exit $?
            else
                cat "$map_err_file" >&2 || true
                exit "$map_rc"
            fi
        fi
    fi
    if [ -z "$MAP_FOLDER" ] && [ -z "$MAP_PCD_ARG" ]; then
        if [ "$BUILD_BLOB_MAP" -eq 1 ]; then
            local map_dir="${RUN_DIR}/maps/${MAP_STEM}"
            mkdir -p "${map_dir}/blobs" "${map_dir}/nav"
            cat > "${map_dir}/map.yaml" <<YAML
format: agent_drive_map_folder
version: 1
name: ${MAP_STEM}
YAML
            cp "${RUN_DIR}/map.pcd" "${map_dir}/${MAP_STEM}_2d.pcd"
            MAP_FILE="maps/${MAP_STEM}/${MAP_STEM}_2d.pcd"
            if [ -f "$NODES_DST" ]; then
                cp "$NODES_DST" "${map_dir}/nav/${MAP_STEM}_2d_nodes.json"
                rm -f -- "$NODES_DST"
                NODES_DST="${map_dir}/nav/${MAP_STEM}_2d_nodes.json"
            fi
            if [ "$IMAGE_BAKED_WORLD" -eq 0 ] && [ -f "$EFFECTIVE_WORLD" ]; then
                local -a blob_gen_args=(--world "$EFFECTIVE_WORLD" --out-3d-pcd "${map_dir}/${MAP_STEM}.pcd")
                if [ "$NO_SEED_MARKERS" -eq 0 ]; then
                    blob_gen_args+=(--out-blobs-txt "${map_dir}/blobs/markers.txt")
                fi
                python3 -B "${SIM_SCRIPTS}/generators/generate_world_map.py" "${blob_gen_args[@]}" >/dev/null
            fi
        else
            cp "${RUN_DIR}/map.pcd" "${RUN_DIR}/$MAP_FILE"
        fi
    fi
    MAP_SHA256="$(sha256sum "${RUN_DIR}/map.pcd" | awk '{print $1}')"
    if [ -f "$NODES_DST" ]; then
        NODES_STAGED=1
        local nodes_src
        nodes_src="$(awk 'sub(/^NODES_STAGED: src=/, "") { sub(/ dst=.*$/, ""); if (!seen++) print }' <<<"$map_out")"
        echo "[run_gazebo_robot] Nav graph staged: maps/${MAP_STEM}_nodes.json (from ${nodes_src:-${EFFECTIVE_WORLD}})"
    fi

    local cp_file="${RUN_DIR}/profile/collision_prevention.json"
    CP_STATE="absent"
    if [ -f "$cp_file" ]; then
        python3 -B - "$cp_file" "$CP_MODE" <<'PY'
import json, sys
path, mode = sys.argv[1], sys.argv[2]
with open(path, encoding="utf-8") as fh:
    data = json.load(fh)
data["enabled"] = (mode == "on")
with open(path, "w", encoding="utf-8") as fh:
    json.dump(data, fh, indent=2)
    fh.write("\n")
PY
        CP_STATE="$CP_MODE"
    fi
    if [ "$CP_MODE" = "off" ] && [ -f "${RUN_DIR}/profile/main.yaml" ]; then
        python3 -B - "${RUN_DIR}/profile/main.yaml" <<'PY'
import sys, yaml
path = sys.argv[1]
with open(path, encoding="utf-8") as fh:
    doc = yaml.safe_load(fh) or {}
if isinstance(doc, dict) and doc.get("collision_enabled_default") is True:
    doc["collision_enabled_default"] = False
    with open(path, "w", encoding="utf-8") as fh:
        yaml.safe_dump(doc, fh, sort_keys=False)
PY
    fi
    mkdir -p "${RUN_DIR}/config/${profile_name}"
    cp -R "${RUN_DIR}/profile/." "${RUN_DIR}/config/${profile_name}/"
}

assemble_sim_cmd() {
    SIM_CMD=(
        "${SIM_SCRIPTS}/run_gazebo_sim.sh"
        "--${MODE}"
        --gpu "$GPU_ARG"
        --robot "$SIM_MODEL"
        --world "$EFFECTIVE_WORLD"
        --parent-pid "$$"
        --timeout-s "$TIMEOUT_S"
        --slot "${SIM_SLOT:-0}"
    )
    if [ "$GPU_RUNTIME_ARG" != "auto" ]; then SIM_CMD+=(--gpu-runtime "$GPU_RUNTIME_ARG"); fi
    if [ -n "$LIDAR_BACKEND_ARG" ]; then SIM_CMD+=(--lidar-backend "$LIDAR_BACKEND_ARG"); fi
    if [ -n "$REALISM_ARG" ]; then SIM_CMD+=(--realism "$REALISM_ARG"); fi
    if [ "$IMAGE_EXPLICIT" -eq 1 ]; then SIM_CMD+=(--image "$IMAGE"); fi
    if [ -n "$CAMERA_POSE" ]; then SIM_CMD+=(--camera-pose "$CAMERA_POSE"); fi
    if [ -n "$SCREENSHOT_OUT" ]; then SIM_CMD+=(--screenshot-out "$SCREENSHOT_OUT"); fi
    if [ -n "$SEED_ARG" ]; then SIM_CMD+=(--seed "$SEED_ARG"); fi
    if [ "$LOCAL_ASSETS" -eq 1 ]; then SIM_CMD+=(--local-assets); fi
    if [ "$ENABLE_ARM" -eq 1 ]; then SIM_CMD+=(--enable-arm); fi
    if [ "$ENABLE_GRIPPER" -eq 1 ]; then SIM_CMD+=(--enable-gripper); fi
    if [ "$ENABLE_CAMERAS" -eq 1 ]; then SIM_CMD+=(--enable-cameras); fi
    if [ "${DISABLE_CAMERA_0:-0}" -eq 1 ]; then SIM_CMD+=(--disable-camera-0); fi
    if [ -n "${CAMERA_4_LENS:-}" ]; then SIM_CMD+=(--camera-4-lens "$CAMERA_4_LENS"); fi
    if [ -n "${CAMERA_4_TILT_DEG:-}" ]; then SIM_CMD+=(--camera-4-tilt-deg "$CAMERA_4_TILT_DEG"); fi
    if [ -n "${CASTER_SWIVEL_PROFILE:-}" ]; then SIM_CMD+=(--caster-swivel-profile "$CASTER_SWIVEL_PROFILE"); fi
    if [ "$ENABLE_GPU_DEPTH" -eq 1 ]; then
        SIM_CMD+=(--enable-gpu-depth)
    elif [ "$ENABLE_DEPTH" -eq 1 ]; then
        SIM_CMD+=(--enable-depth)
        if [ "$DEPTH_MODE_EXPLICIT" -eq 1 ]; then SIM_CMD+=(--depth-mode "$DEPTH_MODE"); fi
    elif [ "$DEPTH_MODE_EXPLICIT" -eq 1 ]; then
        SIM_CMD+=(--depth-mode "$DEPTH_MODE")
    fi
    if [ "$ENABLE_SIM_CLOCK" -eq 1 ]; then SIM_CMD+=(--enable-sim-clock); fi
    if [ -n "${CLOCK_MODE_ARG:-}" ]; then SIM_CMD+=(--clock-mode "$CLOCK_MODE_ARG"); fi
    if [ -n "${SIM_SPEED_ARG:-}" ]; then SIM_CMD+=(--sim-speed "$SIM_SPEED_ARG"); fi
    if [ -n "${MAX_PROVEN_SPEED_ARG:-}" ]; then SIM_CMD+=(--max-proven-speed "$MAX_PROVEN_SPEED_ARG"); fi
    if [ "${WAIT_FOR_UNPAUSE:-0}" -eq 1 ]; then SIM_CMD+=(--wait-for-unpause); fi
    if [ "$CAN_LIFT_DECK" -eq 1 ]; then
        SIM_CMD+=(--can-lift-deck)
        if [ "$NEED_WEB" -eq 1 ] || [ "$MANUAL_MODE" -eq 1 ]; then
            SIM_CMD+=(--web-relay-port "$WEB_PORT" --extra-relay-port 5610 --extra-relay-port 5611)
        fi
    elif [ "${WEB_NETWORK:-host}" = "closed" ] && [ "$NEED_WEB" -eq 1 ]; then
        SIM_CMD+=(--web-relay-port "$WEB_PORT")
    fi
    if [ "$ENABLE_JOYSTICK" -eq 1 ]; then SIM_CMD+=(--joystick --joystick-device "$JOYSTICK_DEVICE"); fi
    if [ "$DRY_RUN" -eq 1 ]; then
        SIM_CMD+=(--dry-run)
    else
        SIM_CMD+=(--container-log "${LOG_DIR}/gazebo_sim_container.log")
        SIM_CMD+=(--ready-file "${RUN_DIR}/gazebo.ready" --run-meta-file "${RUN_DIR}/gazebo.meta")
    fi

    local -a cam_launch_args=()
    if [ -n "$CAMERA_WIDTH" ]; then cam_launch_args+=("camera_width:=${CAMERA_WIDTH}"); fi
    if [ -n "$CAMERA_HEIGHT" ]; then cam_launch_args+=("camera_height:=${CAMERA_HEIGHT}"); fi
    if [ -n "$CAMERA_FPS" ]; then cam_launch_args+=("camera_fps:=${CAMERA_FPS}"); fi
    if [ "$CAN_LIFT_DECK" -eq 1 ] || { [ "${WEB_NETWORK:-host}" = "closed" ] && [ "$NEED_WEB" -eq 1 ]; }; then
        local _has_cam_adv_arg=0 _ea_adv
        for _ea_adv in "${EXTRA_SIM_ARGS[@]}"; do
            case "$_ea_adv" in
                camera_advertise_host_slot_ports:=*) _has_cam_adv_arg=1 ;;
            esac
        done
        if [ "$_has_cam_adv_arg" -eq 0 ]; then
            cam_launch_args+=("camera_advertise_host_slot_ports:=false")
        fi
    fi
    if [ -d "${RUN_DIR}/profile" ]; then
        local _mount_line _mount_key _has_mount_override _ea_m
        while IFS= read -r _mount_line; do
            [ -n "$_mount_line" ] || continue
            _mount_key="${_mount_line%%:=*}"
            _has_mount_override=0
            for _ea_m in "${EXTRA_SIM_ARGS[@]}"; do
                case "$_ea_m" in
                    "${_mount_key}:="*) _has_mount_override=1 ;;
                esac
            done
            if [ "$_has_mount_override" -eq 0 ]; then
                cam_launch_args+=("$_mount_line")
            fi
        done < <(python3 -B - "${SCRIPT_DIR}" "${RUN_DIR}/profile" "$SIM_DIR" "$SIM_MODEL" <<'PY' 2>/dev/null || true
import pathlib, sys
sys.path.insert(0, sys.argv[1])
import stage_robot_profile as stager
for arg in stager.extract_sim_mount_launch_args(pathlib.Path(sys.argv[2]), pathlib.Path(sys.argv[3]), sys.argv[4]):
    print(arg)
PY
        )
    fi
    if [ "${#cam_launch_args[@]}" -gt 0 ]; then
        local _has_sep=0 _ea
        for _ea in "${EXTRA_SIM_ARGS[@]}"; do
            if [ "$_ea" = "--" ]; then _has_sep=1; fi
        done
        if [ "${#EXTRA_SIM_ARGS[@]}" -gt 0 ]; then SIM_CMD+=("${EXTRA_SIM_ARGS[@]}"); fi
        if [ "$_has_sep" -eq 0 ]; then SIM_CMD+=(--); fi
        SIM_CMD+=("${cam_launch_args[@]}")
    elif [ "${#EXTRA_SIM_ARGS[@]}" -gt 0 ]; then
        SIM_CMD+=("${EXTRA_SIM_ARGS[@]}")
    fi
}
