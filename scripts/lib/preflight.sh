# Preflight guards (model/fleet, world resolution, Docker image, primitives, GPU, ports) for run_gazebo_sim.sh.
# Sourced under set -euo pipefail; not directly executable.

validate_model_or_fleet() {
    if [ -n "$FLEET_YAML" ]; then
        local -a fleet_check_args=("$FLEET_YAML" --sim-dir "$SIM_DIR" --json)
        [ -z "$FLEET_BIND_IP" ] || fleet_check_args+=(--bind-host "$FLEET_BIND_IP")
        FLEET_RESOLVED_JSON_TEXT="$(python3 -B "${CHECKS_DIR}/check_fleet_config.py" "${fleet_check_args[@]}")" || exit $?
        FLEET_BIND_HOST="$(python3 -B -c 'import json,sys; print(json.loads(sys.argv[1])["network"]["bind_host"])' "$FLEET_RESOLVED_JSON_TEXT")"
        if [ "$WORLD_ARG_EXPLICIT" -eq 0 ]; then
            WORLD_ARG="$(python3 -B -c 'import json,sys; d=json.loads(sys.argv[1]); print(d["world_host_path"] or d["world_arg"])' "$FLEET_RESOLVED_JSON_TEXT")"
        fi
    else
        local model_yaml="${SIM_DIR}/models/${ROBOT_STEM}/model.yaml"
        if [ ! -f "$model_yaml" ]; then
            emit_sim_fail WORLD_MISSING "model spec '${model_yaml}' not found"
            echo "[run_gazebo_sim] REFUSED: model spec '${model_yaml}' not found" >&2
            exit 2
        fi
        validate_model_spec "$model_yaml" "$CAN_LIFT_DECK" "$ENABLE_DEPTH"
        read_model_launch_caps "$model_yaml"
        local robot_xacro="${SIM_DIR}/models/${ROBOT_STEM}/${ROBOT_STEM}.urdf.xacro"
        if [ ! -f "$robot_xacro" ]; then
            emit_sim_fail WORLD_MISSING "robot xacro '${robot_xacro}' not found"
            echo "[run_gazebo_sim] REFUSED: robot xacro '${robot_xacro}' not found" >&2
            exit 2
        fi
    fi
    if [ -n "$CAMERA_POSE" ]; then
        if ! python3 -B -c 'import math, sys; vals = [float(x) for x in sys.argv[1].split()]; sys.exit(0 if len(vals) == 6 and all(math.isfinite(v) for v in vals) else 1)' "$CAMERA_POSE" 2>/dev/null; then
            echo "[run_gazebo_sim] REFUSED: invalid --camera-pose '${CAMERA_POSE}' (expected 6 finite numbers: x y z roll pitch yaw)" >&2
            exit 2
        fi
    fi
}

resolve_world_paths() {
    WORLD_HOST_PATH=""
    WORLD_CONT_PATH=""
    WORLD_MOUNT_ARG=""
    WORLD_IMAGE_BAKED=0
    WORLD_USES_JETTY_DEMO=0
    if [ "$WORLD_ARG" = "jetty_demo.sdf" ] || [ "$WORLD_ARG" = "warehouse/jetty_demo.sdf" ]; then
        WORLD_CONT_PATH="/opt/gazebo_sim/worlds/warehouse/jetty_demo.sdf"
        WORLD_IMAGE_BAKED=1
    elif WORLD_HOST_PATH="$(resolve_builtin_world "$WORLD_ARG")"; then
        WORLD_CONT_PATH="/opt/gazebo_sim/worlds/${WORLD_HOST_PATH#"${SIM_DIR}/worlds/"}"
        case "$(basename "$WORLD_HOST_PATH")" in
            jetty_warehouse_dynamic.sdf|jetty_demo_warehouse.sdf) WORLD_USES_JETTY_DEMO=1 ;;
        esac
    elif [ -f "$WORLD_ARG" ]; then
        WORLD_HOST_PATH="$(cd "$(dirname "$WORLD_ARG")" && pwd)/$(basename "$WORLD_ARG")"
        if [[ "$WORLD_HOST_PATH" == "${SIM_DIR}/worlds/"* ]]; then
            WORLD_CONT_PATH="/opt/gazebo_sim/worlds/${WORLD_HOST_PATH#"${SIM_DIR}/worlds/"}"
            case "$(basename "$WORLD_HOST_PATH")" in
                jetty_warehouse_dynamic.sdf|jetty_demo_warehouse.sdf) WORLD_USES_JETTY_DEMO=1 ;;
            esac
        else
            WORLD_CONT_PATH="/run/gazebo_sim_world.sdf"
            WORLD_MOUNT_ARG="${WORLD_HOST_PATH}:${WORLD_CONT_PATH}:ro"
            if grep -qE '<uri>[[:space:]]*jetty_demo(_dart)?/' "$WORLD_HOST_PATH" 2>/dev/null; then
                WORLD_USES_JETTY_DEMO=1
            fi
        fi
    else
        emit_sim_fail WORLD_MISSING "world SDF '${WORLD_ARG}' not found"
        echo "[run_gazebo_sim] REFUSED: world SDF '${WORLD_ARG}' not found" >&2
        exit 2
    fi
    if (( LOCAL_ASSETS && WORLD_IMAGE_BAKED )); then
        echo "[run_gazebo_sim] REFUSED: this image-only world requires /opt/gazebo_sim/worlds from the image, omit --local-assets" >&2
        exit 2
    fi
}

check_docker_and_image() {
    [ "$DRY_RUN" -eq 0 ] || return 0
    if ! command -v docker >/dev/null 2>&1; then
        emit_sim_fail DOCKER_UNAVAILABLE "docker CLI not found in PATH"
        echo "[run_gazebo_sim] REFUSED: docker CLI not found in PATH (install Docker Engine to run containerized Gazebo)" >&2
        exit 2
    fi
    local docker_info_err="" docker_info_rc=0
    set +e
    docker_info_err="$(docker info 2>&1 >/dev/null)"
    docker_info_rc=$?
    set -e
    if [ "$docker_info_rc" -ne 0 ]; then
        docker_info_err="$(printf '%s' "$docker_info_err" | tr '\r\n' '  ' | sed 's/  */ /g; s/^ //; s/ $//')"
        emit_sim_fail DOCKER_UNAVAILABLE "docker daemon unreachable: ${docker_info_err:-docker info failed}"
        echo "[run_gazebo_sim] REFUSED: docker daemon is unreachable (${docker_info_err:-docker info failed}); ensure Docker is running and your user has permission to access /var/run/docker.sock" >&2
        exit 2
    fi
    if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
        if [ "$IMAGE_EXPLICIT" -eq 0 ] && [ "$IMAGE" = "gazebo_sim:local" ] && docker image inspect "ghcr.io/junbug331/gazebo_sim:latest" >/dev/null 2>&1; then
            echo "[run_gazebo_sim] INFO: 'gazebo_sim:local' not found locally; using local 'ghcr.io/junbug331/gazebo_sim:latest' (pass --image or set GAZEBO_SIM_IMAGE to override)" >&2
            IMAGE="ghcr.io/junbug331/gazebo_sim:latest"
        fi
    fi
    if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
        emit_sim_fail IMAGE_MISSING "local Docker image '${IMAGE}' not found"
        echo "[run_gazebo_sim] REFUSED: local Docker image '${IMAGE}' not found." >&2
        echo "[run_gazebo_sim] ACTION: pull with 'docker pull ghcr.io/junbug331/gazebo_sim:latest' (and optionally 'docker tag ghcr.io/junbug331/gazebo_sim:latest gazebo_sim:local'), or build locally with 'docker build -f docker/Dockerfile -t gazebo_sim:local .' (or scripts/build_simulator.sh for native ROS 2)." >&2
        exit 2
    fi
    local img_proto
    img_proto="$(docker image inspect --format '{{index .Config.Labels "gazebo_sim.protocol_version"}}' "$IMAGE" 2>/dev/null || true)"
    if [ "$img_proto" != "$EXPECTED_PROTOCOL_VERSION" ]; then
        emit_sim_fail BRIDGE_READY_TIMEOUT "image '${IMAGE}' gazebo_sim.protocol_version='${img_proto}' (required '${EXPECTED_PROTOCOL_VERSION}')"
        echo "[run_gazebo_sim] REFUSED: image '${IMAGE}' gazebo_sim.protocol_version='${img_proto}' (required '${EXPECTED_PROTOCOL_VERSION}'; rebuild image)" >&2
        exit 2
    fi
    check_image_model_extrinsics_guard
}

run_bounded_docker_probe() {
    local phase="$1"
    shift
    local timeout_s="${GAZEBO_SIM_DOCKER_TIMEOUT_S:-45}"
    if ! [[ "$timeout_s" =~ ^[1-9][0-9]*$ ]]; then
        timeout_s=45
    fi
    local probe_id="preflight_${$}_$(date +%s%N)"
    local -a extra_labels=(--label "gazebo_sim_probe_id=${probe_id}")
    if [ -n "${BUILDPOOL_SIM_RUN_ID:-}" ]; then
        extra_labels+=(--label "buildpool_run=${BUILDPOOL_SIM_RUN_ID}")
    fi
    local out="" rc=0
    set +e
    out="$(timeout --kill-after=5s "${timeout_s}s" \
        docker run --rm --pull=never --network=none --user "$(id -u):$(id -g)" \
        --security-opt no-new-privileges:true --cap-drop ALL \
        "${extra_labels[@]}" \
        "$@" 2>&1)"
    rc=$?
    set -e
    if [ "$rc" -eq 124 ] || [ "$rc" -eq 137 ]; then
        local cids cid host_tag
        cids="$(timeout 5 docker ps -aq --filter "label=gazebo_sim_probe_id=${probe_id}" 2>/dev/null || true)"
        for cid in $cids; do
            timeout 5 docker rm -f "$cid" >/dev/null 2>&1 || true
        done
        host_tag="$(hostname 2>/dev/null || echo unknown)"
        emit_sim_fail DOCKER_RUN_TIMEOUT "${phase} timed out after ${timeout_s}s on ${host_tag} (image=${IMAGE}); dockerd/containerd may be stalled"
        echo "[run_gazebo_sim] FATAL: ${phase} timed out after ${timeout_s}s on ${host_tag} (image=${IMAGE}); check 'docker ps -a' for Created containers." >&2
        return 124
    fi
    printf '%s' "$out"
    return "$rc"
}

check_image_model_extrinsics_guard() {
    [ "$DRY_RUN" -eq 0 ] || return 0
    [ "$LOCAL_ASSETS" -eq 0 ] || return 0
    [ "${ALLOW_IMAGE_MISMATCH:-0}" -eq 0 ] || return 0
    [ "${GAZEBO_SIM_SKIP_IMAGE_MODEL_CHECK:-0}" != "1" ] || return 0

    local -a models_to_check=()
    if [ -n "$FLEET_YAML" ] && [ -n "$FLEET_RESOLVED_JSON_TEXT" ]; then
        local _m
        while IFS= read -r _m; do
            [ -n "$_m" ] && models_to_check+=("$_m")
        done < <(python3 -B -c 'import json,sys; print("\n".join(sorted({str(r["model"]) for r in json.loads(sys.argv[1]).get("robots", []) if r.get("model")})))' "$FLEET_RESOLVED_JSON_TEXT")
    else
        models_to_check=("$ROBOT_STEM")
    fi
    [ "${#models_to_check[@]}" -gt 0 ] || return 0

    local -a local_files=()
    local -a cont_files=()
    local _m _f
    for _m in "${models_to_check[@]}"; do
        for _f in "models/${_m}/model.yaml" "models/${_m}/${_m}.urdf.xacro"; do
            if [ -f "${SIM_DIR}/${_f}" ]; then
                local_files+=("${SIM_DIR}/${_f}")
                cont_files+=("/opt/gazebo_sim/${_f}")
            fi
        done
    done
    [ "${#cont_files[@]}" -gt 0 ] || return 0

    local img_hashes="" img_rc=0 img_fp_label=""
    img_fp_label="$(docker image inspect --format '{{index .Config.Labels "gazebo_sim.model_fingerprints"}}' "$IMAGE" 2>/dev/null || true)"
    if [ -n "$img_fp_label" ] && [ "$img_fp_label" != "<no value>" ]; then
        img_hashes="$(printf '%s' "$img_fp_label" | tr ';' '\n' | awk -F= 'NF==2 && length($2)==64 {printf "%s  /opt/gazebo_sim/%s\n", $2, $1}')"
    fi
    if [ -z "$img_hashes" ]; then
        local img_id="" cache_dir="" cache_file="" tmp_cache=""
        img_id="$(docker image inspect --format '{{.Id}}' "$IMAGE" 2>/dev/null | tr -cd '0-9a-fA-F' || true)"
        if [ -n "$img_id" ]; then
            local req_key=""
            req_key="$(printf '%s\n' "${cont_files[@]}" | LC_ALL=C sort | sha256sum | cut -c1-12)"
            cache_dir="/tmp/gazebo_sim_img_fp_cache_$(id -u)"
            cache_file="${cache_dir}/${img_id}_${req_key}.sha256"
            if [ -f "$cache_file" ]; then
                img_hashes="$(cat "$cache_file" 2>/dev/null || true)"
            fi
        fi
        if [ -z "$img_hashes" ]; then
            set +e
            img_hashes="$(run_bounded_docker_probe "image_model_mismatch_sha256" --entrypoint sha256sum "$IMAGE" "${cont_files[@]}")"
            img_rc=$?
            set -e
            if [ "$img_rc" -eq 124 ]; then
                exit 124
            fi
            if [ "$img_rc" -ne 0 ]; then
                local _err_one
                _err_one="$(printf '%s' "$img_hashes" | tr '\r\n' '  ' | sed 's/  */ /g; s/^ //; s/ $//')"
                emit_sim_fail IMAGE_MODEL_MISMATCH "image '${IMAGE}' missing or unreadable model definition (${_err_one})"
                echo "[run_gazebo_sim] REFUSED: image '${IMAGE}' does not match local checkout model definitions (${_err_one})." >&2
                echo "[run_gazebo_sim] ACTION: pass --local-assets to mount local models/ read-only, use the matching --image tag, or pass --allow-image-mismatch to bypass." >&2
                exit 2
            fi
            if [ -n "$cache_file" ]; then
                mkdir -p "$cache_dir" 2>/dev/null || true
                tmp_cache="${cache_file}.tmp.$$"
                if printf '%s\n' "$img_hashes" > "$tmp_cache" 2>/dev/null; then
                    mv -f "$tmp_cache" "$cache_file" 2>/dev/null || rm -f "$tmp_cache" 2>/dev/null || true
                fi
            fi
        fi
    fi

    local mismatch_report="" cmp_rc=0
    set +e
    mismatch_report="$(python3 -B - "$SIM_DIR" "$img_hashes" "${cont_files[@]}" <<'PY'
import hashlib, pathlib, re, sys

sim_dir = pathlib.Path(sys.argv[1])
img_output = sys.argv[2]
cont_files = sys.argv[3:]

img_map: dict[str, str] = {}
for line in img_output.splitlines():
    m = re.match(r"^\s*([0-9a-fA-F]{64})\s+\*?(\S+)\s*$", line)
    if m:
        img_map[m.group(2)] = m.group(1).lower()

mismatches: list[str] = []
for cpath in cont_files:
    rel = cpath.removeprefix("/opt/gazebo_sim/")
    local_sha = hashlib.sha256((sim_dir / rel).read_bytes()).hexdigest()
    img_sha = img_map.get(cpath)
    if img_sha is None:
        mismatches.append(f"{rel} (missing in image sha256 output)")
    elif img_sha != local_sha:
        mismatches.append(f"{rel} (checkout={local_sha[:12]} vs image={img_sha[:12]})")

if mismatches:
    print("; ".join(mismatches))
    sys.exit(1)
PY
)"
    cmp_rc=$?
    set -e
    if [ "$cmp_rc" -ne 0 ]; then
        emit_sim_fail IMAGE_MODEL_MISMATCH "image '${IMAGE}' model extrinsics/URDF differ from local checkout: ${mismatch_report}"
        echo "[run_gazebo_sim] REFUSED: image '${IMAGE}' model extrinsics/URDF differ from local checkout: ${mismatch_report}" >&2
        echo "[run_gazebo_sim] ACTION: pass --local-assets to mount local models/ read-only, use the matching --image tag, or pass --allow-image-mismatch to bypass." >&2
        exit 2
    fi
}

check_world_primitives_guard() {
    if [ "$WORLD_IMAGE_BAKED" -eq 0 ] && [ "$WORLD_USES_JETTY_DEMO" -eq 0 ]; then
        python3 -B "${CHECKS_DIR}/check_world_primitives.py" "$WORLD_HOST_PATH"
    elif [ "$WORLD_USES_JETTY_DEMO" -eq 1 ] && [ -d "/opt/gazebo_sim/models/jetty_demo" ]; then
        GZ_SIM_RESOURCE_PATH="/opt/gazebo_sim/models/jetty_demo${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}" \
            python3 -B "${CHECKS_DIR}/check_world_primitives.py" "$WORLD_HOST_PATH"
    elif [ "$WORLD_USES_JETTY_DEMO" -eq 1 ] && [ "$DRY_RUN" -eq 0 ]; then
        local -a probe_args=()
        local probe_path="$WORLD_CONT_PATH"
        if [ -n "$WORLD_HOST_PATH" ] && [ -f "$WORLD_HOST_PATH" ]; then
            probe_args+=(-v "${WORLD_HOST_PATH}:/run/gazebo_sim_check_world.sdf:ro")
            probe_path="/run/gazebo_sim_check_world.sdf"
        fi
        if [ -f "${SIM_DIR}/scripts/generators/simplify_jetty_collisions.py" ]; then
            probe_args+=(-v "${SIM_DIR}/scripts/generators/simplify_jetty_collisions.py:/run/simplify_jetty_collisions.py:ro")
        fi
        local wp_out="" wp_rc=0
        set +e
        wp_out="$(run_bounded_docker_probe "world_primitives_probe" \
            "${probe_args[@]}" \
            "$IMAGE" bash -lc '
                set -e
                EXTRA_PATH=""
                if [ -d /opt/gazebo_sim/models/jetty_demo/Generator ] && [ ! -d /opt/gazebo_sim/models/jetty_demo_dart/Generator ] && [ -f /run/simplify_jetty_collisions.py ]; then
                    python3 -B /run/simplify_jetty_collisions.py --src /opt/gazebo_sim/models/jetty_demo --dst /tmp/jdart_chk/jetty_demo_dart >/dev/null
                    EXTRA_PATH="/tmp/jdart_chk:"
                fi
                GZ_SIM_RESOURCE_PATH="${EXTRA_PATH}${GZ_SIM_RESOURCE_PATH}" python3 -B /opt/gazebo_sim/scripts/check_world_primitives.py "$1"
            ' _ "$probe_path")"
        wp_rc=$?
        set -e
        if [ -n "$wp_out" ]; then printf '%s\n' "$wp_out"; fi
        [ "$wp_rc" -eq 0 ] || exit "$wp_rc"
    fi
}

check_actor_spawn_clearance_guard() {
    [ "${ALLOW_CLOSE_ACTOR_SPAWN:-0}" -eq 1 ] && return 0
    [ -n "${FLEET_YAML:-}" ] && return 0
    [ -n "${WORLD_HOST_PATH:-}" ] && [ -f "$WORLD_HOST_PATH" ] || return 0
    local model_yaml="${SIM_DIR}/models/${ROBOT_STEM}/model.yaml"
    [ -f "$model_yaml" ] || return 0
    [ -f "${RUNTIME_DIR}/check_actor_spawn_clearance.py" ] || return 0

    local -a spawn_args=()
    local _arg _val
    if [ "${#EXTRA_LAUNCH_ARGS[@]}" -gt 0 ]; then
        for _arg in "${EXTRA_LAUNCH_ARGS[@]}"; do
            case "$_arg" in
                spawn_x:=*)
                    _val="${_arg#spawn_x:=}"
                    [ "$_val" != "auto" ] && [ -n "$_val" ] && spawn_args+=(--spawn-x "$_val")
                    ;;
                spawn_y:=*)
                    _val="${_arg#spawn_y:=}"
                    [ "$_val" != "auto" ] && [ -n "$_val" ] && spawn_args+=(--spawn-y "$_val")
                    ;;
                spawn_yaw:=*)
                    _val="${_arg#spawn_yaw:=}"
                    [ "$_val" != "auto" ] && [ -n "$_val" ] && spawn_args+=(--spawn-yaw "$_val")
                    ;;
            esac
        done
    fi
    python3 -B "${RUNTIME_DIR}/check_actor_spawn_clearance.py" \
        --world-sdf "$WORLD_HOST_PATH" \
        --robot-model-yaml "$model_yaml" \
        --margin "${ACTOR_SPAWN_MARGIN:-0.20}" \
        "${spawn_args[@]}"
}

run_gpu_preflight_guard() {
    local -a preflight_args=(--gpu "$GPU_ARG" --gpu-runtime "$GPU_RUNTIME_ARG" --print-env)
    if [ "$DRY_RUN" -eq 0 ] && [ "$MODE" != "gui-virtual" ]; then
        preflight_args+=(--image "$IMAGE" --check-container-egl)
    fi
    local preflight_out
    preflight_out="$("${RUNTIME_DIR}/sim_gpu_preflight.sh" "${preflight_args[@]}")"
    RESOLVED_GPU="$(grep '^RESOLVED_GPU=' <<<"$preflight_out" | sed 's/^RESOLVED_GPU=//' || true)"
    GPU_RENDERER="$(grep '^GPU_RENDERER=' <<<"$preflight_out" | sed 's/^GPU_RENDERER=//' || true)"
    GPU_REASON="$(grep '^GPU_REASON=' <<<"$preflight_out" | sed 's/^GPU_REASON=//' || true)"
    GPU_DOCKER_MODE="$(grep '^GPU_DOCKER_MODE=' <<<"$preflight_out" | sed 's/^GPU_DOCKER_MODE=//' || true)"
    [ -n "$GPU_DOCKER_MODE" ] || GPU_DOCKER_MODE="runtime"
    if [ -z "$RESOLVED_GPU" ]; then
        emit_sim_fail GPU_GATE "failed to parse sim_gpu_preflight.sh output"
        echo "[run_gazebo_sim] FATAL: failed to parse sim_gpu_preflight.sh output" >&2
        exit 1
    fi
    if [ "$GPU_ARG" = "auto" ] && [ "$RESOLVED_GPU" = "cpu" ] && [ "$MODE" != "gui-virtual" ]; then
        echo "[run_gazebo_sim] GPU auto fallback -> CPU (llvmpipe): ${GPU_REASON:-unknown} (use --gpu nvidia to refuse instead)" >&2
    fi
}

resolve_gpu_sensor_modes() {
    local camera_sensors="" cam_check_rc=0
    if [ "$WORLD_IMAGE_BAKED" -eq 0 ] && [ "$WORLD_USES_JETTY_DEMO" -eq 0 ]; then
        set +e
        camera_sensors="$(python3 -B "${CHECKS_DIR}/check_camera_sensors.py" --world "$WORLD_HOST_PATH" --models-dir "${SIM_DIR}/models")"
        cam_check_rc=$?
        set -e
    elif [ "$WORLD_USES_JETTY_DEMO" -eq 1 ] && [ "$DRY_RUN" -eq 0 ]; then
        local -a probe_args=()
        local probe_path="$WORLD_CONT_PATH"
        if [ -n "$WORLD_HOST_PATH" ] && [ -f "$WORLD_HOST_PATH" ]; then
            probe_args+=(-v "${WORLD_HOST_PATH}:/run/gazebo_sim_check_world.sdf:ro")
            probe_path="/run/gazebo_sim_check_world.sdf"
        fi
        if [ -f "${SIM_DIR}/scripts/generators/simplify_jetty_collisions.py" ]; then
            probe_args+=(-v "${SIM_DIR}/scripts/generators/simplify_jetty_collisions.py:/run/simplify_jetty_collisions.py:ro")
        fi
        set +e
        camera_sensors="$(run_bounded_docker_probe "camera_sensors_probe" \
            "${probe_args[@]}" \
            "$IMAGE" bash -lc '
                set -e
                EXTRA_PATH=""
                if [ -d /opt/gazebo_sim/models/jetty_demo/Generator ] && [ ! -d /opt/gazebo_sim/models/jetty_demo_dart/Generator ] && [ -f /run/simplify_jetty_collisions.py ]; then
                    python3 -B /run/simplify_jetty_collisions.py --src /opt/gazebo_sim/models/jetty_demo --dst /tmp/jdart_chk/jetty_demo_dart >/dev/null
                    EXTRA_PATH="/tmp/jdart_chk:"
                fi
                GZ_SIM_RESOURCE_PATH="${EXTRA_PATH}${GZ_SIM_RESOURCE_PATH}" python3 -B /opt/gazebo_sim/scripts/check_camera_sensors.py \
                    --world "$1" --models-dir /opt/gazebo_sim/models
            ' _ "$probe_path")"
        cam_check_rc=$?
        set -e
        if [ "$cam_check_rc" -eq 124 ]; then
            exit 124
        fi
    fi
    if [ "$cam_check_rc" -ne 0 ]; then
        emit_sim_fail GPU_GATE "camera-sensor guard failed closed on '${WORLD_HOST_PATH:-$WORLD_CONT_PATH}'"
        echo "[run_gazebo_sim] REFUSED: camera-sensor guard failed closed on '${WORLD_HOST_PATH:-$WORLD_CONT_PATH}'" >&2
        exit 1
    fi
    local _arg
    if [ "${#EXTRA_LAUNCH_ARGS[@]}" -gt 0 ]; then
        for _arg in "${EXTRA_LAUNCH_ARGS[@]}"; do
            if [[ "${_arg,,}" == "enable_cameras:=true" ]]; then
                ENABLE_CAMERAS=1
            elif [[ "${_arg,,}" == "lidar_backend:=gpu_lidar" ]]; then
                LIDAR_BACKEND="gpu_lidar"
            elif [[ "${_arg,,}" == "lidar_backend:=swept" ]]; then
                LIDAR_BACKEND="swept"
            fi
        done
    fi
    if [ "$LIDAR_BACKEND" = "auto" ]; then
        if [ "$RESOLVED_GPU" = "nvidia" ] && [ "$MODE" != "gui-virtual" ]; then
            LIDAR_BACKEND="gpu_lidar"
        else
            LIDAR_BACKEND="swept"
        fi
    fi
    RESOLVED_DEPTH_MODE="off"
    if [ "$ENABLE_DEPTH" -eq 1 ]; then
        if [ "$DEPTH_MODE" = "gpu" ] || [ "$EXPLICIT_DEPTH_SOURCE" = "rgbd" ] || [ "$EXPLICIT_DEPTH_SOURCE" = "stereo_depth" ] || [ "$EXPLICIT_DEPTH_SOURCE" = "d455" ] || [ "$EXPLICIT_DEPTH_SOURCE" = "realsense" ]; then
            RESOLVED_DEPTH_MODE="gpu"
        elif [ "$DEPTH_MODE" = "cpu" ] || [ "$EXPLICIT_DEPTH_SOURCE" = "analytic" ]; then
            RESOLVED_DEPTH_MODE="cpu"
        elif [ "$MODE" = "gui" ] && [ "$RESOLVED_GPU" = "nvidia" ]; then
            RESOLVED_DEPTH_MODE="gpu"
        else
            RESOLVED_DEPTH_MODE="cpu"
            if [ "$MODE" = "gui" ] && [ "$RESOLVED_GPU" = "cpu" ]; then
                echo "[run_gazebo_sim] Depth auto fallback -> CPU (64x48 analytic): GPU unavailable (${GPU_REASON:-unknown}; pass --enable-gpu-depth to require GPU)" >&2
            fi
        fi
    fi
    if [ -n "$FLEET_YAML" ] && [ -n "$FLEET_RESOLVED_JSON_TEXT" ]; then
        if python3 -B -c 'import json,sys; sys.exit(0 if any(r.get("enable_cameras") for r in json.loads(sys.argv[1]).get("robots", [])) else 1)' "$FLEET_RESOLVED_JSON_TEXT"; then
            camera_sensors="${camera_sensors:+${camera_sensors},}fleet:enable_cameras"
        fi
    fi
    if [ "$ENABLE_CAMERAS" -eq 1 ]; then
        camera_sensors="${camera_sensors:+${camera_sensors},}enable_cameras:=true"
    fi
    if [ "$LIDAR_BACKEND" = "gpu_lidar" ]; then
        camera_sensors="${camera_sensors:+${camera_sensors},}lidar_backend:=gpu_lidar"
    fi
    if [ "$RESOLVED_DEPTH_MODE" = "gpu" ]; then
        camera_sensors="${camera_sensors:+${camera_sensors},}depth_mode:=gpu"
    fi
    if [ -n "$camera_sensors" ] && { [ "$RESOLVED_GPU" = "cpu" ] || [ "$MODE" = "gui-virtual" ]; }; then
        local cam_cpu_reason="${GPU_REASON:-unknown}"
        [ "$MODE" = "gui-virtual" ] && cam_cpu_reason="gui-virtual forces CPU software rendering"
        if [ "$GPU_ARG" = "auto" ]; then
            emit_sim_fail GPU_GATE "world/robot requires GPU for [${camera_sensors}] but GPU resolved to CPU (${cam_cpu_reason})"
            echo "[run_gazebo_sim] REFUSED: world/robot has GPU-rendering sensor(s) [${camera_sensors}] but GPU resolved to CPU (${cam_cpu_reason}); CPU camera runs are VOID (RTF 0.49-0.59, LiDAR ~6 Hz) — fix GPU or pass --gpu cpu explicitly" >&2
            exit 1
        fi
        echo "[run_gazebo_sim] VOID: world/robot has GPU-rendering sensor(s) [${camera_sensors}] on CPU (llvmpipe); run is invalid for timing claims (measured RTF 0.49-0.59, LiDAR ~6 Hz)" >&2
    fi
}

host_relay_port_for() {
    local cport="$1"
    if [ "${SIM_SLOT:-0}" -eq 0 ] || [ -n "$FLEET_YAML" ] || [ -n "$WEB_RELAY_PORT" -a "$cport" = "$WEB_RELAY_PORT" ]; then
        printf '%s' "$cport"
    else
        printf '%s' "$((cport + SIM_SLOT * 100))"
    fi
}

refresh_host_target_ports() {
    HOST_TARGET_PORTS=()
    local _cp
    for _cp in "${TARGET_PORTS[@]}"; do
        HOST_TARGET_PORTS+=("$(host_relay_port_for "$_cp")")
    done
    PORTS_CSV="$(IFS=,; printf '%s' "${TARGET_PORTS[*]}")"
    HOST_PORTS_CSV="$(IFS=,; printf '%s' "${HOST_TARGET_PORTS[*]}")"
}

check_target_ports() {
    TARGET_PORTS=()
    if [ -n "$FLEET_YAML" ]; then
        local _fp
        while IFS= read -r _fp; do
            [ -n "$_fp" ] && TARGET_PORTS+=("$_fp")
        done < <(python3 -B -c 'import json,sys; [print(p) for p in json.loads(sys.argv[1])["all_active_ports"]]' "$FLEET_RESOLVED_JSON_TEXT")
    else
        TARGET_PORTS=(26550 26551 26560 26561 26570)
        if (( ENABLE_DEPTH )); then TARGET_PORTS+=(26575 26576); fi
        if (( ENABLE_SIM_CLOCK )); then TARGET_PORTS+=(26549 26594); fi
        if [ "$ENABLE_ARM" -eq 1 ]; then TARGET_PORTS+=(26582 26583); fi
        if [ "$ENABLE_GRIPPER" -eq 1 ]; then TARGET_PORTS+=(26584 26585); fi
        if [ "$ENABLE_CAMERAS" -eq 1 ]; then TARGET_PORTS+=(26586 26587 26590); fi
        if [ "$EXPOSE_GT" -eq 1 ]; then TARGET_PORTS+=(26595); fi
        if [ -n "$WEB_RELAY_PORT" ]; then TARGET_PORTS+=("$WEB_RELAY_PORT"); fi
        if [ "${#EXTRA_RELAY_PORTS[@]}" -gt 0 ]; then TARGET_PORTS+=("${EXTRA_RELAY_PORTS[@]}"); fi
    fi
    refresh_host_target_ports
    if [ "$TRANSPORT_MODE" != "ros2" ]; then
        python3 -B "${CHECKS_DIR}/check_loopback_ports.py" --host "$FLEET_BIND_HOST" --ports "$HOST_PORTS_CSV"
    fi
}
