# Display/X11 wiring, Docker run argument assembly (GPU + least-privilege), and relay commands for run_gazebo_sim.sh.
# Sourced under set -euo pipefail; not directly executable.

create_single_entry_xauth() {
    local display_val="$1"
    checked_mktemp -d -p "$TMP_BASE" gazebo_sim_xauth.XXXXXX || exit 1
    XAUTH_DIR="$CHECKED_MKTEMP_PATH"
    chmod 0700 "$XAUTH_DIR"
    checked_mktemp -p "$XAUTH_DIR" xauth.XXXXXX || exit 1
    XAUTH_FILE="$CHECKED_MKTEMP_PATH"
    chmod 0600 "$XAUTH_FILE"
    [ "$DRY_RUN" -eq 1 ] && return 0
    if ! command -v xauth >/dev/null 2>&1; then
        echo "[run_gazebo_sim] REFUSED: xauth not found on host (install is a user step; zero xhost fallback)" >&2
        exit 1
    fi
    local xauth_rc=0
    set +e
    xauth nlist "$display_val" 2>/dev/null | sed -e 's/^..../ffff/' | xauth -f "$XAUTH_FILE" nmerge - >/dev/null 2>&1
    xauth_rc=$?
    set -e
    if [ "$xauth_rc" -ne 0 ] || [ ! -s "$XAUTH_FILE" ]; then
        echo "[run_gazebo_sim] REFUSED: failed to extract single-display Xauthority entry for DISPLAY='${display_val}'" >&2
        exit 1
    fi
}

prepare_gui_display_args() {
    GUI_DOCKER_ARGS=()
    X11_RELAY_TARGET_PORT=""
    X11_KIND="none"
    if [ "$MODE" = "gui" ]; then
        local display_val="${DISPLAY:-}"
        if [ -z "$display_val" ]; then
            echo "[run_gazebo_sim] REFUSED: --gui requires DISPLAY to be set (:N for local desktop or localhost:N.M for ssh -X) (or pass --headless to run without a display)" >&2
            exit 1
        fi
        if [[ "$display_val" =~ ^:([0-9]+)(\.[0-9]+)?$ ]]; then
            X11_KIND="local_unix"
            local x_num="${BASH_REMATCH[1]}"
            local x_sock="/tmp/.X11-unix/X${x_num}"
            if [ "$DRY_RUN" -eq 0 ] && [ ! -S "$x_sock" ]; then
                echo "[run_gazebo_sim] REFUSED: local X11 socket '${x_sock}' does not exist for DISPLAY='${display_val}'" >&2
                exit 1
            fi
            create_single_entry_xauth "$display_val"
            GUI_DOCKER_ARGS+=(
                -v "${x_sock}:${x_sock}:ro"
                -v "${XAUTH_FILE}:/run/gazebo_sim_xauth:ro"
                -e "DISPLAY=${display_val}"
                -e "XAUTHORITY=/run/gazebo_sim_xauth"
            )
        elif [[ "$display_val" =~ ^(localhost|127\.0\.0\.1):([0-9]+)(\.([0-9]+))?$ ]]; then
            X11_KIND="ssh_x11_uds_relay"
            local x_num="${BASH_REMATCH[2]}"
            local x_screen="${BASH_REMATCH[4]:-0}"
            X11_RELAY_TARGET_PORT="$((6000 + x_num))"
            create_single_entry_xauth "$display_val"
            GUI_DOCKER_ARGS+=(
                -v "${XAUTH_FILE}:/run/gazebo_sim_xauth:ro"
                -e "GAZEBO_SIM_X11_RELAY_PORT=${X11_RELAY_TARGET_PORT}"
                -e "DISPLAY=127.0.0.1:${x_num}.${x_screen}"
                -e "XAUTHORITY=/run/gazebo_sim_xauth"
            )
        else
            echo "[run_gazebo_sim] REFUSED: unsupported DISPLAY='${display_val}' (allowed: :N or localhost:N.M)" >&2
            exit 1
        fi
    elif [ "$MODE" = "headless" ]; then
        GUI_DOCKER_ARGS+=(-e "DISPLAY=")
    fi
}

_has_extra_launch_arg() {
    local prefix="$1" a
    for a in "${EXTRA_LAUNCH_ARGS[@]}"; do
        case "$a" in
            "${prefix}":=*) return 0 ;;
        esac
    done
    return 1
}

assemble_docker_run_args() {
    local -a auto_remove=(--rm)
    [ -z "$CONTAINER_LOG" ] || auto_remove=()
    DOCKER_NET_ARG="--network=none"
    if [ "$TRANSPORT_MODE" = "ros2" ] || [ "$TRANSPORT_MODE" = "both" ]; then
        DOCKER_NET_ARG="--network=host"
    fi

    DOCKER_ARGS=(
        docker run "${auto_remove[@]}" -d --pull=never
        "$DOCKER_NET_ARG"
        --name "$CONTAINER_NAME"
        --label "gazebo_sim_run_id=${RUN_ID}"
        --label "gazebo_sim_slot=${SIM_SLOT}"
        --user "$(id -u):$(id -g)"
        --security-opt no-new-privileges:true
        --cap-drop ALL
        -v "${UDS_DIR}:/run/gazebo_sim_bridge"
        -e "GAZEBO_SIM_MODE=${MODE}"
        -e "GAZEBO_SIM_TRANSPORT=${TRANSPORT_MODE}"
        -e "GAZEBO_SIM_REALISM=${REALISM_PRESET}"
        -e "GAZEBO_SIM_WORLD=${WORLD_CONT_PATH}"
        -e "GAZEBO_SIM_ROBOT=${ROBOT_STEM}"
        -e "GAZEBO_SIM_EXPOSE_GT=${EXPOSE_GT}"
        -e "GAZEBO_SIM_ENABLE_DEPTH=${ENABLE_DEPTH}"
        -e "GAZEBO_SIM_DEPTH_MODE=${RESOLVED_DEPTH_MODE}"
        -e "GAZEBO_SIM_ENABLE_SIM_CLOCK=${ENABLE_SIM_CLOCK}"
        -e "GAZEBO_SIM_ENABLE_ARM=${ENABLE_ARM}"
        -e "GAZEBO_SIM_ENABLE_GRIPPER=${ENABLE_GRIPPER}"
        -e "GAZEBO_SIM_ENABLE_CAMERAS=${ENABLE_CAMERAS}"
        -e "GAZEBO_SIM_LIDAR_BACKEND=${LIDAR_BACKEND}"
        -e "GAZEBO_SIM_ENABLE_BUMPER_CONTACT=${ENABLE_BUMPER_CONTACT}"
        -e "GAZEBO_SIM_RMW=${RMW_ARG}"
        -e "GAZEBO_SIM_SEED=${SIM_SEED}"
        -e "GAZEBO_SIM_BRIDGE_DIR=/run/gazebo_sim_bridge"
        -e "GZ_SIM_RESOURCE_PATH=/opt/gazebo_sim/models:/opt/gazebo_sim/models/jetty_demo:/opt/gazebo_sim/worlds:/opt/gazebo_sim/worlds/basic:/opt/gazebo_sim/worlds/warehouse:/opt/gazebo_sim/worlds/human_interaction:/opt/gazebo_sim/worlds/rolltainer:/opt/gazebo_sim/worlds/cp_on_cells:/opt/gazebo_sim/worlds/narrow_passage:/opt/gazebo_sim/worlds/vision_lidar"
    )
    if [ "$TRANSPORT_MODE" = "ros2" ] || [ "$TRANSPORT_MODE" = "both" ]; then
        DOCKER_ARGS+=(
            -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID_ARG}"
            -e "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
        )
    fi
    if [ "$CAN_LIFT_DECK" = 1 ]; then
        DOCKER_ARGS+=(--cap-add NET_ADMIN -e GAZEBO_SIM_ORGO_DECK=true -e "GAZEBO_SIM_WEB_PORT=$WEB_RELAY_PORT")
    fi
    local _has_buildpool_run_label=0 _dl
    if [ "${#DOCKER_LABELS[@]}" -gt 0 ]; then
        for _dl in "${DOCKER_LABELS[@]}"; do
            DOCKER_ARGS+=(--label "$_dl")
            if [[ "$_dl" == buildpool_run=* ]]; then
                _has_buildpool_run_label=1
            fi
        done
    fi
    if [ -n "${BUILDPOOL_SIM_RUN_ID:-}" ] && [ "$_has_buildpool_run_label" -eq 0 ]; then
        DOCKER_ARGS+=(--label "buildpool_run=${BUILDPOOL_SIM_RUN_ID}")
    fi
    if [ -n "$CPUSET_CPUS" ]; then
        DOCKER_ARGS+=(--cpuset-cpus "$CPUSET_CPUS")
    fi
    if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
        append_joystick_docker_args DOCKER_ARGS "$JOYSTICK_DEVICE"
    fi
    if (( LOCAL_ASSETS )); then
        if [ "$WORLD_USES_JETTY_DEMO" -eq 1 ]; then
            local _local_model_dir _local_model_name
            for _local_model_dir in "${SIM_DIR}/models"/*; do
                [ -d "$_local_model_dir" ] || continue
                _local_model_name="$(basename "$_local_model_dir")"
                case "$_local_model_name" in
                    jetty_demo|jetty_demo_dart|__pycache__) continue ;;
                esac
                DOCKER_ARGS+=(-v "${_local_model_dir}:/opt/gazebo_sim/models/${_local_model_name}:ro")
            done
            if [ -f "${SIM_DIR}/scripts/generators/simplify_jetty_collisions.py" ]; then
                DOCKER_ARGS+=(-v "${SIM_DIR}/scripts/generators/simplify_jetty_collisions.py:/opt/gazebo_sim/local_scripts/simplify_jetty_collisions.py:ro")
            fi
        else
            DOCKER_ARGS+=(-v "${SIM_DIR}/models:/opt/gazebo_sim/models:ro")
        fi
        DOCKER_ARGS+=(
            -v "${SIM_DIR}/worlds:/opt/gazebo_sim/worlds:ro"
            -v "${SIM_DIR}/ros2_ws/src/gazebo_sim_bridge/launch:/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/launch:ro"
            -v "${SIM_DIR}/ros2_ws/src/gazebo_sim_bridge/scripts:/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/scripts:ro"
            -v "${SIM_DIR}/docker/container_launch.sh:/usr/local/bin/gazebo_sim_container_launch.sh:ro"
        )
    fi
    if [ -n "$WORLD_MOUNT_ARG" ]; then
        DOCKER_ARGS+=(-v "$WORLD_MOUNT_ARG")
    fi
    if [ -n "$FLEET_YAML" ]; then
        printf '%s\n' "$FLEET_RESOLVED_JSON_TEXT" > "${UDS_DIR}/fleet_resolved.json"
        chmod 0644 "${UDS_DIR}/fleet_resolved.json"
        DOCKER_ARGS+=(
            -v "${UDS_DIR}/fleet_resolved.json:/run/gazebo_sim_fleet.json:ro"
            -e "GAZEBO_SIM_FLEET_JSON=/run/gazebo_sim_fleet.json"
        )
    fi
    if [ "$RESOLVED_GPU" = "nvidia" ] && [ "$MODE" != "gui-virtual" ]; then
        if [ "${GPU_DOCKER_MODE:-runtime}" = "gpus" ]; then
            DOCKER_ARGS+=(--gpus all)
        else
            DOCKER_ARGS+=(--runtime=nvidia)
        fi
        DOCKER_ARGS+=(
            -e "NVIDIA_VISIBLE_DEVICES=all"
            -e "NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute"
            -e "__NV_PRIME_RENDER_OFFLOAD=1"
            -e "__GLX_VENDOR_LIBRARY_NAME=nvidia"
            -e "__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json"
            -e "OGRE_RTT_MODE=Copy"
        )
    else
        DOCKER_ARGS+=(-e "LIBGL_ALWAYS_SOFTWARE=1")
    fi
    if [ "${#GUI_DOCKER_ARGS[@]}" -gt 0 ]; then
        DOCKER_ARGS+=("${GUI_DOCKER_ARGS[@]}")
    fi

    local -a realism_launch_args=()
    if [ -z "$FLEET_YAML" ]; then
        if [ "$REALISM_PRESET" = "standard" ] || [ "$REALISM_PRESET" = "field" ]; then
            _has_extra_launch_arg realism || realism_launch_args+=("realism:=${REALISM_PRESET}")
            _has_extra_launch_arg wheel_state_rate_hz || realism_launch_args+=("wheel_state_rate_hz:=50.0")
            _has_extra_launch_arg enable_battery_discharge || realism_launch_args+=("enable_battery_discharge:=true")
            _has_extra_launch_arg hold_at_dock_torque_nm || realism_launch_args+=("hold_at_dock_torque_nm:=6.0")
            _has_extra_launch_arg lidar_beam_angle_jitter_rad || realism_launch_args+=("lidar_beam_angle_jitter_rad:=0.00087")
            _has_extra_launch_arg lidar_physical_intensity_scaling || realism_launch_args+=("lidar_physical_intensity_scaling:=true")
        fi
        if [ "$REALISM_PRESET" = "standard" ]; then
            _has_extra_launch_arg d455_edge_dropout_prob || realism_launch_args+=("d455_edge_dropout_prob:=0.15")
            _has_extra_launch_arg d455_edge_flying_pixel_prob || realism_launch_args+=("d455_edge_flying_pixel_prob:=0.03")
            _has_extra_launch_arg d455_edge_noise_std_m || realism_launch_args+=("d455_edge_noise_std_m:=0.015")
            _has_extra_launch_arg d455_glare_dropout_prob || realism_launch_args+=("d455_glare_dropout_prob:=0.015")
            _has_extra_launch_arg d455_far_dropout_prob || realism_launch_args+=("d455_far_dropout_prob:=0.05")
            _has_extra_launch_arg lidar_grazing_noise_scale_m || realism_launch_args+=("lidar_grazing_noise_scale_m:=0.002")
            _has_extra_launch_arg lidar_grazing_dropout_prob || realism_launch_args+=("lidar_grazing_dropout_prob:=0.05")
            _has_extra_launch_arg lidar_edge_veiling_prob || realism_launch_args+=("lidar_edge_veiling_prob:=0.10")
        elif [ "$REALISM_PRESET" = "field" ]; then
            _has_extra_launch_arg d455_subpixel_rms_px || realism_launch_args+=("d455_subpixel_rms_px:=0.14")
            _has_extra_launch_arg d455_edge_dropout_prob || realism_launch_args+=("d455_edge_dropout_prob:=0.35")
            _has_extra_launch_arg d455_edge_flying_pixel_prob || realism_launch_args+=("d455_edge_flying_pixel_prob:=0.08")
            _has_extra_launch_arg d455_edge_jump_m || realism_launch_args+=("d455_edge_jump_m:=0.10")
            _has_extra_launch_arg d455_edge_noise_std_m || realism_launch_args+=("d455_edge_noise_std_m:=0.035")
            _has_extra_launch_arg d455_glare_dropout_prob || realism_launch_args+=("d455_glare_dropout_prob:=0.05")
            _has_extra_launch_arg d455_far_dropout_prob || realism_launch_args+=("d455_far_dropout_prob:=0.12")
            _has_extra_launch_arg lidar_grazing_noise_scale_m || realism_launch_args+=("lidar_grazing_noise_scale_m:=0.003")
            _has_extra_launch_arg lidar_grazing_dropout_prob || realism_launch_args+=("lidar_grazing_dropout_prob:=0.08")
            _has_extra_launch_arg lidar_edge_veiling_prob || realism_launch_args+=("lidar_edge_veiling_prob:=0.15")
            _has_extra_launch_arg lidar_low_remission_max_range_m || realism_launch_args+=("lidar_low_remission_max_range_m:=4.0")
            _has_extra_launch_arg lidar_heavy_tail_prob || realism_launch_args+=("lidar_heavy_tail_prob:=0.008")
            _has_extra_launch_arg lidar_burst_dropout_prob || realism_launch_args+=("lidar_burst_dropout_prob:=0.004")
            if [ "$ROBOT_STEM" = "trolley_cart" ]; then
                _has_extra_launch_arg lidar_scan_rate_hz || realism_launch_args+=("lidar_scan_rate_hz:=9.90")
            fi
        fi
    fi

    if [ "$TRANSPORT_MODE" = "ros2" ]; then
        local headless_bool="true"
        [ "$MODE" = "gui" ] && headless_bool="false"
        DOCKER_ARGS+=(
            -e "HOME=/tmp"
            -e "ROS_HOME=/tmp/ros_home"
            "$IMAGE"
            /usr/local/bin/gazebo_sim_entrypoint.sh
            ros2 launch gazebo_sim_bridge ros2_standard_sim.launch.py
            "robot:=${ROBOT_STEM}"
            "world:=${WORLD_CONT_PATH}"
            "headless:=${headless_bool}"
            "sim_seed:=${SIM_SEED}"
            "lidar_backend:=${LIDAR_BACKEND}"
        )
        if [ "$ENABLE_BUMPER_CONTACT" -eq 1 ]; then DOCKER_ARGS+=("enable_bumper_contact:=true"); fi
        if [ "$ENABLE_ARM" -eq 1 ]; then DOCKER_ARGS+=("enable_arm:=true"); fi
        if [ "$ENABLE_GRIPPER" -eq 1 ]; then DOCKER_ARGS+=("enable_gripper:=true"); fi
        if [ "$ENABLE_CAMERAS" -eq 1 ] && ! _has_extra_launch_arg enable_cameras; then
            DOCKER_ARGS+=("enable_cameras:=true")
        fi
        if [ "$ENABLE_DEPTH" -eq 1 ]; then
            if ! _has_extra_launch_arg enable_depth; then
                DOCKER_ARGS+=("enable_depth:=true")
            fi
            if [ -z "$EXPLICIT_DEPTH_SOURCE" ]; then
                if [ "$ROBOT_STEM" = "tb3_pi_omx" ] || [ "$ROBOT_STEM" = "tb3_pi_so101" ] || [ "$ROBOT_STEM" = "tb3_burger_omx" ]; then
                    if [ "$DEPTH_MODE_EXPLICIT" -eq 1 ] && [ "$DEPTH_MODE" = "cpu" ]; then
                        echo "[run_gazebo_sim] REFUSED: robot '${ROBOT_STEM}' uses RealSense D435 GPU depth only (no analytic CPU depth)" >&2
                        exit 2
                    fi
                    DOCKER_ARGS+=("depth_source:=realsense")
                elif [ "$RESOLVED_DEPTH_MODE" = "gpu" ]; then
                    DOCKER_ARGS+=("depth_source:=d455")
                else
                    DOCKER_ARGS+=("depth_source:=analytic")
                fi
            fi
        fi
        if [ "${#realism_launch_args[@]}" -gt 0 ]; then DOCKER_ARGS+=("${realism_launch_args[@]}"); fi
        if [ "${#EXTRA_LAUNCH_ARGS[@]}" -gt 0 ]; then DOCKER_ARGS+=("${EXTRA_LAUNCH_ARGS[@]}"); fi
    else
        DOCKER_ARGS+=("$IMAGE" /usr/local/bin/gazebo_sim_container_launch.sh)
        if [ -z "$FLEET_YAML" ] && [ "$ENABLE_DEPTH" -eq 1 ] && [ -z "$EXPLICIT_DEPTH_SOURCE" ]; then
            if [ "$ROBOT_STEM" = "tb3_pi_omx" ] || [ "$ROBOT_STEM" = "tb3_pi_so101" ] || [ "$ROBOT_STEM" = "tb3_burger_omx" ]; then
                if [ "$DEPTH_MODE_EXPLICIT" -eq 1 ] && [ "$DEPTH_MODE" = "cpu" ]; then
                    echo "[run_gazebo_sim] REFUSED: robot '${ROBOT_STEM}' uses RealSense D435 GPU depth only (no analytic CPU depth)" >&2
                    exit 2
                fi
                DOCKER_ARGS+=("depth_source:=realsense")
            elif [ "$RESOLVED_DEPTH_MODE" = "gpu" ]; then
                DOCKER_ARGS+=("depth_source:=d455")
            fi
        fi
        if [ "${#realism_launch_args[@]}" -gt 0 ]; then DOCKER_ARGS+=("${realism_launch_args[@]}"); fi
        if [ "${#EXTRA_LAUNCH_ARGS[@]}" -gt 0 ]; then DOCKER_ARGS+=("${EXTRA_LAUNCH_ARGS[@]}"); fi
    fi
}

build_host_relay_cmds() {
    HOST_RELAY_CMD=(
        python3 -B "${RUNTIME_DIR}/tcp_uds_relay.py"
        --mode tcp-to-uds
        --parent-pid "$$"
        --ready-file "${UDS_DIR}/host_relay.ready"
    )
    if [ -n "$FLEET_YAML" ] && [ "$FLEET_BIND_HOST" != "127.0.0.1" ] && [ "$FLEET_BIND_HOST" != "::1" ]; then
        HOST_RELAY_CMD+=(--allow-lan-bind)
    fi
    local port hport
    for port in "${TARGET_PORTS[@]}"; do
        hport="$(host_relay_port_for "$port")"
        HOST_RELAY_CMD+=(--map "${FLEET_BIND_HOST}:${hport}=${UDS_DIR}/${port}.sock")
    done

    X11_HOST_RELAY_CMD=()
    if [ -n "$X11_RELAY_TARGET_PORT" ]; then
        X11_HOST_RELAY_CMD=(
            python3 -B "${RUNTIME_DIR}/tcp_uds_relay.py"
            --mode uds-to-tcp
            --parent-pid "$$"
            --ready-file "${UDS_DIR}/x11_host_relay.ready"
            --map "${UDS_DIR}/x11.sock=127.0.0.1:${X11_RELAY_TARGET_PORT}"
        )
    fi
}

print_dry_run_summary() {
    local joystick_summary="joystick=off"
    if [ "$ENABLE_JOYSTICK" -eq 1 ]; then
        joystick_summary="joystick=on joystick_device=${JOYSTICK_DEVICE}"
    fi
    echo "DRY_RUN: PASS version=${MODULE_VERSION} protocol_version=${EXPECTED_PROTOCOL_VERSION} mode=${MODE} transport=${TRANSPORT_MODE} realism=${REALISM_PRESET} ros_domain_id=${ROS_DOMAIN_ID_ARG} gpu=${RESOLVED_GPU} docker_gpu_mode=${GPU_DOCKER_MODE:-none} renderer=\"${GPU_RENDERER}\" world=${WORLD_HOST_PATH:-$WORLD_CONT_PATH} robot=${ROBOT_STEM} lidar_backend=${LIDAR_BACKEND} x11_kind=${X11_KIND} expose_gt=${EXPOSE_GT} depth_mode=${RESOLVED_DEPTH_MODE} rmw=${RMW_ARG} seed=${SIM_SEED} slot=${SIM_SLOT} cpuset=${CPUSET_CPUS:-none} ${joystick_summary}"
    if [ -n "$XAUTH_FILE" ]; then
        echo "DRY_RUN_XAUTH: per-run mode=0600 single-entry file=${XAUTH_FILE} mount=/run/gazebo_sim_xauth:ro (content never logged; zero xhost calls)"
    fi
    if [ "$TRANSPORT_MODE" != "ros2" ]; then
        printf 'DRY_RUN_HOST_RELAY:'
        printf ' %q' "${HOST_RELAY_CMD[@]}"
        printf '\n'
    fi
    if [ "${#X11_HOST_RELAY_CMD[@]}" -gt 0 ]; then
        printf 'DRY_RUN_X11_RELAY:'
        printf ' %q' "${X11_HOST_RELAY_CMD[@]}"
        printf '\n'
    fi
    printf 'DRY_RUN_DOCKER_CMD:'
    printf ' %q' "${DOCKER_ARGS[@]}"
    printf '\n'
}
