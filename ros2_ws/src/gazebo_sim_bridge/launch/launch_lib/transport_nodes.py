"""GZS1 ZeroMQ link bridge, standard ROS 2 adapter, seed env, and launch argument declarations."""

import os


def build_seed_env_actions(derived_seeds: dict[str, int], *, SetEnvironmentVariable) -> list:
    return [
        SetEnvironmentVariable("GAZEBO_SIM_SEED_WHEEL", str(derived_seeds["wheel"])),
        SetEnvironmentVariable("GAZEBO_SIM_SEED_LIDAR_0", str(derived_seeds["lidar_0"])),
        SetEnvironmentVariable("GAZEBO_SIM_SEED_LIDAR_1", str(derived_seeds["lidar_1"])),
        SetEnvironmentVariable("GAZEBO_SIM_SEED_ARM", str(derived_seeds["arm"])),
        SetEnvironmentVariable("GAZEBO_SIM_SEED_CAMERA_0", str(derived_seeds["camera_0"])),
        SetEnvironmentVariable("GAZEBO_SIM_SEED_CAMERA_1", str(derived_seeds["camera_1"])),
    ]


def build_ros2_adapter_params(
    kinematics: dict,
    *,
    watchdog_ms: int,
    publish_tf: bool,
    enable_arm: bool,
    enable_gripper: bool,
    initial_lift_height_m: float = 0.0,
    use_sim_time_clock: bool = False,
    topic_prefix: str = "",
    frame_prefix: str = "",
    odom_frame: str = "odom",
    base_frame: str = "base_link",
    entity_name: str = "",
) -> dict:
    """Build Ros2StandardAdapterNode parameter dictionary derived from model.yaml."""
    lift_joint = str(kinematics.get("lift_joint", "") or "")
    gz_lift_topic = str(kinematics.get("gz_lift_state_topic", "") or "")
    if lift_joint and entity_name:
        gz_lift_topic = f"/model/{entity_name}/lift_joint_state"
    arm_joints = list(kinematics.get("arm_joint_names", ["arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6"]))
    gripper_joints = list(kinematics.get("gripper_joint_names", []))
    params = {
        "use_sim_time": True,
        "wheel_radius_m": kinematics["wheel_radius_m"],
        "wheel_separation_m": kinematics["wheel_separation_m"],
        "max_wheel_speed_rad_s": kinematics["max_wheel_speed_rad_s"],
        "default_watchdog_ms": int(watchdog_ms),
        "publish_tf": bool(publish_tf),
        "enable_arm": bool(enable_arm),
        "arm_max_joint_vel_rad_s": float(kinematics.get("arm_max_joint_vel_rad_s", 1.5)),
        "check_arm_clearance": bool(kinematics.get("check_arm_clearance", True)),
        "enable_gripper": bool(enable_gripper),
        "gripper_joint_closed": float(kinematics.get("gripper_joint_closed", -0.010)),
        "gripper_joint_open": float(kinematics.get("gripper_joint_open", 0.019)),
        "lift_joint": lift_joint,
        "gz_lift_state_topic": gz_lift_topic,
        "initial_lift_height_m": float(initial_lift_height_m),
        "use_sim_time_clock": bool(use_sim_time_clock),
        "has_depth": bool(kinematics["has_depth"]),
        "depth0_frame": str(kinematics.get("depth0_frame", "front_d455_depth_optical_frame")),
        "depth1_frame": str(kinematics.get("depth1_frame", "back_d455_depth_optical_frame")),
    }
    # Omit empty sequence params: launch_ros rejects untyped empty lists/tuples;
    # Ros2StandardAdapterNode declares empty std::vector<std::string>{} defaults.
    if arm_joints:
        params["arm_joint_names"] = arm_joints
    if gripper_joints:
        params["gripper_joint_names"] = gripper_joints
    if topic_prefix:
        params["topic_prefix"] = topic_prefix
    if frame_prefix:
        params["frame_prefix"] = frame_prefix
    if odom_frame != "odom" or frame_prefix:
        params["odom_frame"] = odom_frame
    if base_frame != "base_link" or frame_prefix:
        params["base_frame"] = base_frame
    return params


def build_gzs1_link_bridge_node(
    robot: str,
    kinematics: dict,
    sensor_opts: dict,
    *,
    Node,
    embedded_imu_params: dict | None = None,
):
    """Build GazeboSimLinkBridge ZeroMQ transport node for GZS1 wire protocol."""
    any_cam = sensor_opts["any_robot_camera_stream"]
    if any_cam and len(kinematics["cameras"]) > 2:
        raise RuntimeError(
            f"GZS1 link bridge supports at most 2 camera streams; robot '{robot}' defines "
            f"{len(kinematics['cameras'])}"
        )
    front_depth_cfg = kinematics["front_depth"]
    back_depth_cfg = kinematics["back_depth"]
    use_sim_time_clock = bool(sensor_opts.get("use_sim_time_clock", False))
    lockstep_enabled = bool(sensor_opts.get("lockstep_enabled", False))
    wait_for_unpause = bool(sensor_opts.get("wait_for_unpause", False))
    target_rtf_val = sensor_opts.get("target_real_time_factor")
    target_rtf_bridge = float(target_rtf_val) if target_rtf_val is not None else (0.0 if use_sim_time_clock else 1.0)
    lidar_rate_hz = float(
        kinematics.get("lidar_scan_rate_hz")
        or (kinematics.get("lidar_0") or {}).get("rate_hz")
        or (15.0 if robot == "lifter_amr" else (9.895 if robot == "trolley_cart" else 5.0))
    )
    lidar_nom_period_s = 1.0 / max(1.0, lidar_rate_hz)
    default_sim_clock_hz = 500.0 if (use_sim_time_clock and not lockstep_enabled) else 100.0
    sim_clock_rate_hz = float(sensor_opts.get("sim_clock_rate_hz") or default_sim_clock_hz)
    en_c0_opt = sensor_opts.get("enable_camera_0", True)
    en_c4_opt = sensor_opts.get("enable_camera_4", True)
    cam0_enabled = False
    cam1_enabled = False
    if any_cam and len(kinematics["cameras"]) >= 1:
        c0 = kinematics["cameras"][0]
        cam0_enabled = (c0.device_id != 0 or en_c0_opt) and (c0.device_id != 4 or en_c4_opt)
    if any_cam and len(kinematics["cameras"]) >= 2:
        c1 = kinematics["cameras"][1]
        cam1_enabled = (c1.device_id != 0 or en_c0_opt) and (c1.device_id != 4 or en_c4_opt)
    link_bridge_params = {
        "bind_host": sensor_opts["bind_host"],
        "enable_lidar_0": not sensor_opts["use_gpu_lidar"],
        "enable_lidar_1": (not sensor_opts["use_gpu_lidar"]) and (sensor_opts["enable_lidar_1"].lower() == "true"),
        "lidar0_ipc_endpoint": str(sensor_opts.get("lidar0_ipc_endpoint", "") or ""),
        "lidar1_ipc_endpoint": str(sensor_opts.get("lidar1_ipc_endpoint", "") or ""),
        "imu_uses_sim_time_stamp": bool(sensor_opts.get("use_ros2", False)) or use_sim_time_clock,
        "imu_rate_scaled_upstream": not (bool(sensor_opts.get("use_ros2", False)) or use_sim_time_clock),
        "use_sim_time_clock": use_sim_time_clock,
        "lockstep_enabled": lockstep_enabled,
        "wait_for_unpause": wait_for_unpause,
        "target_real_time_factor": target_rtf_bridge,
        "max_allowed_rtf": float(sensor_opts.get("max_allowed_rtf", 0.0) or 0.0),
        "lidar_nominal_period_s": lidar_nom_period_s,
        "world_name": str(sensor_opts.get("world_name", "default") or "default"),
        "step_dt_ns": int(sensor_opts.get("step_dt_ns", 1000000)),
        "enable_arm": sensor_opts["enable_arm"].lower() == "true",
        "enable_gripper": sensor_opts["enable_gripper"].lower() == "true",
        "enable_sim_clock": sensor_opts["enable_sim_clock"] or use_sim_time_clock or wait_for_unpause,
        "sim_clock_rate_hz": sim_clock_rate_hz,
        "enable_depth": sensor_opts["enable_depth"],
        "enable_depth_0": front_depth_cfg["present"],
        "enable_depth_1": back_depth_cfg["present"],
        "depth_source": sensor_opts["depth_source"],
        "depth_width": sensor_opts["d455_depth_w_int"],
        "depth_height": sensor_opts["d455_depth_h_int"],
        "require_depth_stamp": kinematics["has_depth"] and sensor_opts["depth_source"] == "analytic",
        "enable_cameras": any_cam,
        "enable_camera_0": cam0_enabled,
        "enable_camera_1": cam1_enabled,
        "camera_width_px": int(sensor_opts["camera_width"]),
        "camera_height_px": int(sensor_opts["camera_height"]),
        "camera_rate_hz": float(sensor_opts["camera_fps"]),
        "default_watchdog_ms": int(sensor_opts["watchdog_ms"]),
        "sim_slot": int(sensor_opts.get("sim_slot", 0)),
        "camera_advertise_host_slot_ports": bool(sensor_opts.get("camera_advertise_host_slot_ports", True)),
        "wheel_cmd_trace_path": str(sensor_opts.get("wheel_cmd_trace_path", "") or ""),
    }
    if front_depth_cfg["present"]:
        link_bridge_params["depth0_ros_ns"] = front_depth_cfg["ros_ns"]
        link_bridge_params["depth0_gz_topic"] = front_depth_cfg["topic"]
    if back_depth_cfg["present"]:
        link_bridge_params["depth1_ros_ns"] = back_depth_cfg["ros_ns"]
        link_bridge_params["depth1_gz_topic"] = back_depth_cfg["topic"]
    if any_cam:
        nom_map = kinematics.get("camera_nominal_exposure_absolute") or {}
        lat_map = kinematics.get("camera_delivery_latency_s") or {}
        cam0 = kinematics["cameras"][0]
        link_bridge_params["camera0_device_id"] = cam0.device_id
        link_bridge_params["camera0_topic"] = cam0.topic
        link_bridge_params["camera0_nominal_exposure_absolute"] = int(nom_map.get(cam0.sensor_id, 157))
        link_bridge_params["camera0_delivery_latency_s"] = float(lat_map.get(cam0.sensor_id, 0.0))
        link_bridge_params["camera0_rate_min_hz"] = float(sensor_opts.get("camera0_rate_min_hz", 0.0) or 0.0)
        link_bridge_params["camera0_rate_max_hz"] = float(sensor_opts.get("camera0_rate_max_hz", 0.0) or 0.0)
        link_bridge_params["camera0_extra_latency_min_s"] = float(sensor_opts.get("camera0_extra_latency_min_s", 0.0) or 0.0)
        link_bridge_params["camera0_extra_latency_max_s"] = float(sensor_opts.get("camera0_extra_latency_max_s", 0.0) or 0.0)
        link_bridge_params["camera_delivery_seed"] = int(sensor_opts.get("camera_delivery_seed", 0) or 0)
        if len(kinematics["cameras"]) > 1:
            cam1 = kinematics["cameras"][1]
            link_bridge_params["camera1_device_id"] = cam1.device_id
            link_bridge_params["camera1_topic"] = cam1.topic
            link_bridge_params["camera1_nominal_exposure_absolute"] = int(nom_map.get(cam1.sensor_id, 157))
            link_bridge_params["camera1_delivery_latency_s"] = float(lat_map.get(cam1.sensor_id, 0.0))
            link_bridge_params["camera1_rate_min_hz"] = float(sensor_opts.get("camera1_rate_min_hz", 0.0) or 0.0)
            link_bridge_params["camera1_rate_max_hz"] = float(sensor_opts.get("camera1_rate_max_hz", 0.0) or 0.0)
            link_bridge_params["camera1_extra_latency_min_s"] = float(sensor_opts.get("camera1_extra_latency_min_s", 0.0) or 0.0)
            link_bridge_params["camera1_extra_latency_max_s"] = float(sensor_opts.get("camera1_extra_latency_max_s", 0.0) or 0.0)
    if embedded_imu_params is not None:
        link_bridge_params["embed_imu"] = True
        link_bridge_params.update(embedded_imu_params)
    return Node(
        package="gazebo_sim_bridge",
        executable="gazebo_sim_link_bridge_node",
        parameters=[link_bridge_params],
        output="screen",
    )


def declare_extra_launch_arguments(worlds_root: str, *, DeclareLaunchArgument) -> list:
    """Declare standard, sensor, and realism launch arguments."""
    return [
        DeclareLaunchArgument(
            "world",
            default_value=os.path.join(worlds_root, "basic", "calibration_room.sdf"),
            description="Path to Gazebo Jetty SDF world file.",
        ),
        DeclareLaunchArgument(
            "robot",
            default_value="generic_diff_drive",
            description="Robot model stem under /opt/gazebo_sim/models/<robot>/.",
        ),
        DeclareLaunchArgument(
            "body_visual_xacro",
            default_value="",
            description="Generated body visual xacro fragment path (when requires_body_visual_xacro is true).",
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="true",
            description="Run gz sim server headless (--headless-rendering); false attaches GUI viewer.",
        ),
        DeclareLaunchArgument(
            "slices_per_rev",
            default_value="20",
            description="Angular sub-sectors per LiDAR revolution (1 = snapshot control, 15..30 = swept).",
        ),
        DeclareLaunchArgument(
            "lidar_backend",
            default_value="swept",
            description="2D LiDAR backend: swept (CPU rolling-sweep) or gpu_lidar (OGRE2 GPU LiDAR + rolling-shutter composer).",
        ),
        DeclareLaunchArgument(
            "gpu_lidar_sub_sweeps",
            default_value="10",
            description="GPU sub-sweeps per revolution for lidar_backend:=gpu_lidar motion distortion.",
        ),
        DeclareLaunchArgument(
            "enable_bumper_contact",
            default_value="false",
            description="Enable opt-in front bumper contact sensor (<sensor type='contact'> + gz-sim-contact-system).",
        ),
        DeclareLaunchArgument("zero_slip", default_value="false"),
        DeclareLaunchArgument("use_slip_map", default_value="false"),
        DeclareLaunchArgument("slip_map_uri", default_value=""),
        DeclareLaunchArgument("watchdog_ms", default_value="auto"),
        DeclareLaunchArgument("unsafe_disable_watchdog_for_red_test", default_value="false"),
        DeclareLaunchArgument("imu_latency_s", default_value="auto"),
        DeclareLaunchArgument("lidar_noise_std_m", default_value="auto"),
        DeclareLaunchArgument("enable_lidar_1", default_value="auto"),
        DeclareLaunchArgument("enable_arm", default_value="auto"),
        DeclareLaunchArgument("enable_gripper", default_value="auto"),
        DeclareLaunchArgument("bind_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("lidar0_ipc_endpoint", default_value=""),
        DeclareLaunchArgument("lidar1_ipc_endpoint", default_value=""),
        DeclareLaunchArgument("sim_slot", default_value="0"),
        DeclareLaunchArgument("camera_advertise_host_slot_ports", default_value="true"),
        DeclareLaunchArgument("wheel_cmd_trace_path", default_value=""),
        DeclareLaunchArgument("spawn_x", default_value="auto"),
        DeclareLaunchArgument("spawn_y", default_value="auto"),
        DeclareLaunchArgument("spawn_z", default_value="auto"),
        DeclareLaunchArgument("spawn_yaw", default_value="auto"),
        DeclareLaunchArgument("initial_lift_height_m", default_value="auto"),
        DeclareLaunchArgument("rig93_calibrated_lidar_mounts", default_value="false"),
        DeclareLaunchArgument("lidar_scan_z_m", default_value="auto"),
        DeclareLaunchArgument("sim_backend", default_value="cli"),
        DeclareLaunchArgument("sim_seed", default_value="0"),
        DeclareLaunchArgument("enable_sim_clock", default_value="false"),
        DeclareLaunchArgument(
            "wait_for_unpause",
            default_value="false",
            description="Keep Gazebo paused at t=0 (streaming 20 Hz paused=1 heartbeats) until client sends GZST_OP_UNPAUSE.",
        ),
        DeclareLaunchArgument(
            "clock_mode",
            default_value="wall",
            description="Clock pacing mode: wall (default 1x wall-stamped), fast_forward (pure sim-time, optional sim_speed), or lockstep (pure sim-time + GZST step RPC).",
        ),
        DeclareLaunchArgument(
            "sim_speed",
            default_value="",
            description="Target real_time_factor for clock_mode:=fast_forward (0 = unthrottled max CPU speed; empty = 0 in fast_forward/lockstep).",
        ),
        DeclareLaunchArgument(
            "max_allowed_rtf",
            default_value="0.0",
            description="Optional proven max speed ceiling for SIM_RUN_HEALTH (0 = unset; > 0 voids runs asking or achieving above proven).",
        ),
        DeclareLaunchArgument(
            "step_dt_ns",
            default_value="1000000",
            description="Simulated physics step size in nanoseconds reported by lockstep GZST step control (default 1 ms).",
        ),
        DeclareLaunchArgument("depth_source", default_value="analytic"),
        DeclareLaunchArgument("enable_depth", default_value="false"),
        DeclareLaunchArgument("enable_gpu_depth", default_value="false"),
        DeclareLaunchArgument("depth_mode", default_value="auto"),
        DeclareLaunchArgument("enable_cameras", default_value="false"),
        DeclareLaunchArgument("enable_camera_0", default_value="true"),
        DeclareLaunchArgument("enable_camera_4", default_value="true"),
        DeclareLaunchArgument("camera_width", default_value="auto"),
        DeclareLaunchArgument("camera_height", default_value="auto"),
        DeclareLaunchArgument("camera_fps", default_value="30"),
        DeclareLaunchArgument("publish_odom_tf", default_value="true"),
        DeclareLaunchArgument("enable_rgbd_full_streams", default_value=""),
        DeclareLaunchArgument("enable_front_rgbd_color", default_value=""),
        DeclareLaunchArgument("enable_front_rgbd_depth", default_value=""),
        DeclareLaunchArgument("enable_front_rgbd_aligned_depth", default_value=""),
        DeclareLaunchArgument("enable_front_rgbd_pointcloud", default_value=""),
        DeclareLaunchArgument("enable_front_rgbd_infra", default_value=""),
        DeclareLaunchArgument("enable_front_rgbd_imu", default_value=""),
        DeclareLaunchArgument("enable_back_rgbd_color", default_value=""),
        DeclareLaunchArgument("enable_back_rgbd_depth", default_value=""),
        DeclareLaunchArgument("enable_back_rgbd_aligned_depth", default_value=""),
        DeclareLaunchArgument("enable_back_rgbd_pointcloud", default_value=""),
        DeclareLaunchArgument("enable_back_rgbd_infra", default_value=""),
        DeclareLaunchArgument("enable_back_rgbd_imu", default_value=""),
        DeclareLaunchArgument("rgbd_depth_width", default_value=""),
        DeclareLaunchArgument("rgbd_depth_height", default_value=""),
        DeclareLaunchArgument("rgbd_depth_fps", default_value=""),
        DeclareLaunchArgument("rgbd_color_width", default_value=""),
        DeclareLaunchArgument("rgbd_color_height", default_value=""),
        DeclareLaunchArgument("rgbd_color_fps", default_value=""),
        DeclareLaunchArgument("rgbd_subpixel_rms_px", default_value=""),
        DeclareLaunchArgument("rgbd_edge_dropout_prob", default_value=""),
        DeclareLaunchArgument("rgbd_edge_flying_pixel_prob", default_value=""),
        DeclareLaunchArgument("rgbd_edge_jump_m", default_value=""),
        DeclareLaunchArgument("rgbd_edge_noise_std_m", default_value=""),
        DeclareLaunchArgument("rgbd_glare_dropout_prob", default_value=""),
        DeclareLaunchArgument("rgbd_far_dropout_prob", default_value=""),
        DeclareLaunchArgument("enable_d455_full_streams", default_value="false"),
        DeclareLaunchArgument("enable_front_d455_color", default_value="false"),
        DeclareLaunchArgument("enable_front_d455_depth", default_value="false"),
        DeclareLaunchArgument("enable_front_d455_aligned_depth", default_value="false"),
        DeclareLaunchArgument("enable_front_d455_pointcloud", default_value="false"),
        DeclareLaunchArgument("enable_front_d455_infra", default_value="false"),
        DeclareLaunchArgument("enable_front_d455_imu", default_value="false"),
        DeclareLaunchArgument("enable_back_d455_color", default_value="false"),
        DeclareLaunchArgument("enable_back_d455_depth", default_value="false"),
        DeclareLaunchArgument("enable_back_d455_aligned_depth", default_value="false"),
        DeclareLaunchArgument("enable_back_d455_pointcloud", default_value="false"),
        DeclareLaunchArgument("enable_back_d455_infra", default_value="false"),
        DeclareLaunchArgument("enable_back_d455_imu", default_value="false"),
        DeclareLaunchArgument("enable_wt901_imu", default_value="true"),
        DeclareLaunchArgument("d455_depth_width", default_value="848"),
        DeclareLaunchArgument("d455_depth_height", default_value="480"),
        DeclareLaunchArgument("d455_depth_fps", default_value="30"),
        DeclareLaunchArgument("d455_color_width", default_value="848"),
        DeclareLaunchArgument("d455_color_height", default_value="480"),
        DeclareLaunchArgument("d455_color_fps", default_value="30"),
        DeclareLaunchArgument("d455_subpixel_rms_px", default_value=""),
        DeclareLaunchArgument("d455_edge_dropout_prob", default_value=""),
        DeclareLaunchArgument("d455_edge_flying_pixel_prob", default_value=""),
        DeclareLaunchArgument("d455_edge_jump_m", default_value=""),
        DeclareLaunchArgument("d455_edge_noise_std_m", default_value=""),
        DeclareLaunchArgument("d455_glare_dropout_prob", default_value=""),
        DeclareLaunchArgument("d455_far_dropout_prob", default_value=""),
        DeclareLaunchArgument("wheel_state_rate_hz", default_value=""),
        DeclareLaunchArgument("wheel_vel_filter_tau_s", default_value=""),
        DeclareLaunchArgument("realism", default_value=""),
        DeclareLaunchArgument("imu_vib_accel_per_mps", default_value=""),
        DeclareLaunchArgument("imu_vib_gyro_per_mps", default_value=""),
        DeclareLaunchArgument("imu_vib_accel_axis_scale", default_value=""),
        DeclareLaunchArgument("imu_vib_gyro_axis_scale", default_value=""),
        DeclareLaunchArgument("imu_vib_accel_ar1_rho", default_value=""),
        DeclareLaunchArgument("imu_vib_gyro_ar1_rho", default_value=""),
        DeclareLaunchArgument("imu_vib_lift_accel_mps2", default_value=""),
        DeclareLaunchArgument("imu_vib_lift_accel_axis_scale", default_value=""),
        DeclareLaunchArgument("imu_vib_lift_accel_ar1_rho", default_value=""),
        DeclareLaunchArgument("imu_gyro_bias_zupt_tau_s", default_value=""),
        DeclareLaunchArgument("imu_accel_quant_mps2", default_value=""),
        DeclareLaunchArgument("imu_gyro_quant_rad_s", default_value=""),
        DeclareLaunchArgument("imu_accel_bias_rw_std", default_value=""),
        DeclareLaunchArgument("imu_gyro_bias_rw_std", default_value=""),
        DeclareLaunchArgument("imu_accel_bias_rw_bound_mps2", default_value=""),
        DeclareLaunchArgument("imu_gyro_bias_rw_bound_rad_s", default_value=""),
        DeclareLaunchArgument("imu_accel_bias_init_std_mps2", default_value=""),
        DeclareLaunchArgument("imu_gyro_bias_init_std_rad_s", default_value=""),
        DeclareLaunchArgument("imu_delivery_jitter_std_s", default_value=""),
        DeclareLaunchArgument("use_torque_control", default_value=""),
        DeclareLaunchArgument("wheel_kp", default_value=""),
        DeclareLaunchArgument("wheel_ki", default_value=""),
        DeclareLaunchArgument("max_brake_torque_nm", default_value=""),
        DeclareLaunchArgument("decel_limit_rad_s2", default_value=""),
        DeclareLaunchArgument("enable_battery_discharge", default_value=""),
        DeclareLaunchArgument("hold_at_dock_enabled", default_value=""),
        DeclareLaunchArgument("hold_at_dock_torque_nm", default_value=""),
        DeclareLaunchArgument("caster_stray_speckles", default_value=""),
        DeclareLaunchArgument("depth_realism_preset", default_value=""),
        DeclareLaunchArgument("depth_quad_noise_coeff", default_value=""),
        DeclareLaunchArgument("depth_edge_dropout_prob", default_value=""),
        DeclareLaunchArgument("depth_edge_jump_m", default_value=""),
        DeclareLaunchArgument("depth_edge_noise_std_m", default_value=""),
        DeclareLaunchArgument("depth_glare_dropout_prob", default_value=""),
        DeclareLaunchArgument("lidar_noise_per_m", default_value=""),
        DeclareLaunchArgument("lidar_scan_rate_hz", default_value=""),
        DeclareLaunchArgument("lidar_sweep_direction", default_value=""),
        DeclareLaunchArgument("lidar_occlude_own_link_patterns", default_value=""),
        DeclareLaunchArgument("lidar_dropout_prob", default_value=""),
        DeclareLaunchArgument("lidar_baseline_dropout_prob", default_value=""),
        DeclareLaunchArgument("lidar_low_remission_dropout_prob", default_value=""),
        DeclareLaunchArgument("lidar_signal_dropout_s0", default_value=""),
        DeclareLaunchArgument("lidar_signal_dropout_r_sat_m", default_value=""),
        DeclareLaunchArgument("lidar_signal_dropout_slope", default_value=""),
        DeclareLaunchArgument("lidar_signal_dropout_spatial_corr", default_value=""),
        DeclareLaunchArgument("lidar_signal_dropout_rest_corr", default_value=""),
        DeclareLaunchArgument("lidar_low_remission_max_range_m", default_value=""),
        DeclareLaunchArgument("lidar_heavy_tail_prob", default_value=""),
        DeclareLaunchArgument("lidar_burst_dropout_prob", default_value=""),
        DeclareLaunchArgument("lidar_edge_veiling_prob", default_value=""),
        DeclareLaunchArgument("lidar_edge_jump_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_stray_prob", default_value=""),
        DeclareLaunchArgument("lidar_edge_stray_jump_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_stray_offset_min_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_stray_offset_max_m", default_value=""),
        DeclareLaunchArgument("lidar_stray_min_range_m", default_value=""),
        DeclareLaunchArgument("lidar_wall_texture_std_m", default_value=""),
        DeclareLaunchArgument("lidar_wall_texture_corr_len_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_enabled", default_value=""),
        DeclareLaunchArgument("lidar_0_edge_spot_enabled", default_value=""),
        DeclareLaunchArgument("lidar_1_edge_spot_enabled", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_half_div_rad", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_half_aperture_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_jump_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_u_cutoff", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_peak_prob", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_sigma_u", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_temporal_corr", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_val_temporal_corr", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_short_prob_near", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_short_walk_min_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_short_walk_max_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_refl_log_mean", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_refl_log_std", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_beam_corr", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_val_beam_corr", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_beam_corr_ratio_mid", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_beam_corr_ratio_width", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_range_power", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_short_step_peak_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_short_step_sigma_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_short_motion_v_mps", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_short_motion_w_radps", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_stationary_prob_scale", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_phasor_period_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_phasor_phase_offset_rad", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_phasor_mark_rssi_mean", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_phasor_mark_rssi_std", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_phasor_coarse_overlap_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_phasor_coarse_width_m", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_phasor_fg_near_lock", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_phasor_fg_far_lock", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_phasor_cancel_drop_amp", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_phasor_iq_sigma", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_phasor_coarse_centroid_fallback", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_motion_linear_s", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_beam_spatial_corr", default_value=""),
        DeclareLaunchArgument("lidar_edge_spot_val_beam_spatial_corr", default_value=""),
        DeclareLaunchArgument("lidar_range_scatter_hump_enabled", default_value=""),
        DeclareLaunchArgument("lidar_range_scatter_hump_peak_std_m", default_value=""),
        DeclareLaunchArgument("lidar_range_scatter_hump_peak_range_m", default_value=""),
        DeclareLaunchArgument("lidar_range_scatter_hump_log_width", default_value=""),
        DeclareLaunchArgument("lidar_range_scatter_hump_floor_std_m", default_value=""),
        DeclareLaunchArgument("lidar_range_scatter_hump_r2_coeff", default_value=""),
        DeclareLaunchArgument("lidar_range_scatter_hump_patch_log_std", default_value=""),
        DeclareLaunchArgument("lidar_range_scatter_hump_spatial_corr", default_value=""),
        DeclareLaunchArgument("lidar_multipath_behind_prob", default_value=""),
        DeclareLaunchArgument("lidar_multipath_behind_range_table", default_value=""),
        DeclareLaunchArgument("lidar_multipath_behind_min_m", default_value=""),
        DeclareLaunchArgument("lidar_multipath_behind_max_m", default_value=""),
        DeclareLaunchArgument("lidar_multipath_intensity_scale", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_offset_m", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_offset_std_m", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_unit_offset_std_m", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_min_range_m", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_diffuse_prob", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_specular_prob", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_specular_half_deg", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_specular_slope_deg", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_specular_min_range_m", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_specular_max_range_m", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_spatial_corr", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_temporal_corr", default_value=""),
        DeclareLaunchArgument("lidar_short_echo_intensity_scale", default_value=""),
        DeclareLaunchArgument("lidar_period_jitter_std_s", default_value=""),
        DeclareLaunchArgument("lidar_bounded_period_jitter", default_value=""),
        DeclareLaunchArgument("lidar_beam_angle_jitter_rad", default_value=""),
        DeclareLaunchArgument("lidar_bearing_scale_error", default_value=""),
        DeclareLaunchArgument("lidar_beam_bearing_bias_deg", default_value=""),
        DeclareLaunchArgument("lidar_grazing_noise_scale_m", default_value=""),
        DeclareLaunchArgument("lidar_grazing_dropout_prob", default_value=""),
        DeclareLaunchArgument("lidar_stray_clutter_prob", default_value=""),
        DeclareLaunchArgument("lidar_stray_clutter_min_range_m", default_value=""),
        DeclareLaunchArgument("lidar_stray_clutter_max_range_m", default_value=""),
        DeclareLaunchArgument("lidar_physical_intensity_scaling", default_value=""),
        DeclareLaunchArgument("lidar_normal_intensity", default_value=""),
        DeclareLaunchArgument("lidar_intensity_cos_floor", default_value=""),
        DeclareLaunchArgument("lidar_intensity_range_atten_k", default_value=""),
        DeclareLaunchArgument("lidar_1_extra_phase_offset_ns", default_value=""),
        DeclareLaunchArgument("wheel_yaw_rate_slip_quad", default_value=""),
        DeclareLaunchArgument("drive_axle_offset_x_m", default_value=""),
        DeclareLaunchArgument("drive_axle_offset_y_m", default_value=""),
        DeclareLaunchArgument("turn_slip_drift_m_per_rev", default_value=""),
        DeclareLaunchArgument("wheel_async_dual_clock_hz", default_value=""),
        DeclareLaunchArgument("wheel_async_right_phase_s", default_value=""),
        DeclareLaunchArgument("wheel_async_clock_drift_ppm", default_value=""),
        DeclareLaunchArgument("imu_accel_noise_std_mps2", default_value=""),
        DeclareLaunchArgument("imu_gyro_noise_std_rad_s", default_value=""),
        DeclareLaunchArgument("lidar_low_remission_intensity", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_rate_per_scan", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_min_range_m", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_max_range_m", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_min_bearing_deg", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_max_bearing_deg", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_min_sweeps", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_max_sweeps", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_open_clearance_m", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_intensity", default_value=""),
        DeclareLaunchArgument("lidar_lone_ghost_world_anchored", default_value=""),
        DeclareLaunchArgument("lidar_ghost_log_path", default_value=""),
        DeclareLaunchArgument("lidar_model", default_value=""),
        DeclareLaunchArgument("stock_unballasted", default_value=""),
        DeclareLaunchArgument("enable_front_anti_tip_caster", default_value=""),
        DeclareLaunchArgument("rear_ballast_mass_kg", default_value=""),
        DeclareLaunchArgument("wrist_camera_model", default_value=""),
        DeclareLaunchArgument("wrist_camera_mount", default_value=""),
        DeclareLaunchArgument("wrist_color_hfov_deg", default_value=""),
        DeclareLaunchArgument("wrist_d435_pitch_rad", default_value=""),
        DeclareLaunchArgument("wrist_cam_offset_xyz", default_value=""),
        DeclareLaunchArgument("wrist_cam_rpy", default_value=""),
        DeclareLaunchArgument("camera_cable", default_value=""),
        DeclareLaunchArgument("color_distortion_k1", default_value=""),
        DeclareLaunchArgument("color_distortion_k2", default_value=""),
        DeclareLaunchArgument("color_distortion_k3", default_value=""),
        DeclareLaunchArgument("color_distortion_p1", default_value=""),
        DeclareLaunchArgument("color_distortion_p2", default_value=""),
        DeclareLaunchArgument("color_distortion_center", default_value=""),
        DeclareLaunchArgument("ir_distortion_k1", default_value=""),
        DeclareLaunchArgument("ir_distortion_k2", default_value=""),
        DeclareLaunchArgument("ir_distortion_k3", default_value=""),
        DeclareLaunchArgument("ir_distortion_p1", default_value=""),
        DeclareLaunchArgument("ir_distortion_p2", default_value=""),
        DeclareLaunchArgument("ir_distortion_center", default_value=""),
        DeclareLaunchArgument("pedestal_height_m", default_value=""),
        DeclareLaunchArgument("arm_mount_preset", default_value=""),
        DeclareLaunchArgument("arm_mount_xyz", default_value=""),
        DeclareLaunchArgument("arm_mount_rpy", default_value=""),
        DeclareLaunchArgument("lidar_mount_xyz", default_value=""),
        DeclareLaunchArgument("lidar_mount_yaw_rad", default_value=""),
        DeclareLaunchArgument("gripper_joint_closed_rad", default_value=""),
        DeclareLaunchArgument("gripper_joint_open_rad", default_value=""),
        DeclareLaunchArgument("gripper_finger_length_m", default_value=""),
        DeclareLaunchArgument("arm_init_pose", default_value=""),
        DeclareLaunchArgument("arm_joint_1_zero_offset_deg", default_value=""),
        DeclareLaunchArgument("arm_joint_zero_offset_deg", default_value=""),
        DeclareLaunchArgument("arm_limits_in_reported_frame", default_value=""),
        DeclareLaunchArgument("arm_realism_preset", default_value=""),
        DeclareLaunchArgument("arm_use_torque_control", default_value=""),
        DeclareLaunchArgument("arm_freewheel_when_disabled", default_value=""),
        DeclareLaunchArgument("arm_joint_backlash_half_rad", default_value=""),
        DeclareLaunchArgument("arm_joint_pos_noise_std_rad", default_value=""),
        DeclareLaunchArgument("arm_joint_stationary_vel_eps_rad_s", default_value=""),
        DeclareLaunchArgument("gripper_max_effort_phys", default_value=""),
        DeclareLaunchArgument("so101_jaw_mu", default_value=""),
        DeclareLaunchArgument("enable_self_collision_guard", default_value=""),
        DeclareLaunchArgument("camera_env_texture_size", default_value=""),
        DeclareLaunchArgument("camera_0_ir_background_gain", default_value=""),
        DeclareLaunchArgument("camera_0_ir_chromatic_key", default_value=""),
        DeclareLaunchArgument("camera_0_ir_coaxial_led_falloff_power", default_value=""),
        DeclareLaunchArgument("camera_0_ir_glare_bloom_strength", default_value=""),
        DeclareLaunchArgument("camera_0_ir_glare_bloom_radius_px", default_value=""),
        DeclareLaunchArgument("camera_0_ir_glare_bloom_threshold", default_value=""),
        DeclareLaunchArgument("camera_0_clip_near_m", default_value=""),
        DeclareLaunchArgument("camera_4_ae_awb_config", default_value=""),
        DeclareLaunchArgument("camera_4_fps", default_value=""),
        DeclareLaunchArgument("camera_4_lens", default_value=""),
        DeclareLaunchArgument("camera_4_tilt_deg", default_value=""),
        DeclareLaunchArgument("camera_4_image_circle_radius_px", default_value=""),
        DeclareLaunchArgument("camera_4_barrel_rim_outer_px", default_value=""),
        DeclareLaunchArgument("camera_4_barrel_rim_gain", default_value=""),
        DeclareLaunchArgument("camera_4_natural_vignette_strength", default_value=""),
        DeclareLaunchArgument("camera_4_motion_blur_shutter_s", default_value=""),
        DeclareLaunchArgument("lidar_1_mount_offset_x_m", default_value=""),
        DeclareLaunchArgument("lidar_1_mount_offset_y_m", default_value=""),
        DeclareLaunchArgument("lidar_1_mount_offset_yaw_rad", default_value=""),
        DeclareLaunchArgument("imu_dropout_rate_hz", default_value=""),
        DeclareLaunchArgument("imu_dropout_min_s", default_value=""),
        DeclareLaunchArgument("imu_dropout_max_s", default_value=""),
        DeclareLaunchArgument("wheel_dropout_rate_hz", default_value=""),
        DeclareLaunchArgument("wheel_dropout_min_s", default_value=""),
        DeclareLaunchArgument("wheel_dropout_max_s", default_value=""),
        DeclareLaunchArgument("payload_mass_kg", default_value=""),
        DeclareLaunchArgument("payload_x_m", default_value=""),
        DeclareLaunchArgument("payload_y_m", default_value=""),
        DeclareLaunchArgument("payload_z_m", default_value=""),
        DeclareLaunchArgument("payload_length_m", default_value=""),
        DeclareLaunchArgument("payload_width_m", default_value=""),
        DeclareLaunchArgument("payload_height_m", default_value=""),
        DeclareLaunchArgument("effective_wheelbase_scale", default_value=""),
        DeclareLaunchArgument("drive_wheel_mu1", default_value=""),
        DeclareLaunchArgument("drive_wheel_mu2", default_value=""),
        DeclareLaunchArgument("cmd_delay_s", default_value=""),
        DeclareLaunchArgument("vel_filter_tau_s", default_value=""),
        DeclareLaunchArgument("wheel_base_m", default_value=""),
        DeclareLaunchArgument("gear_ratio", default_value=""),
        DeclareLaunchArgument("lidar_0_mount_xyz", default_value=""),
        DeclareLaunchArgument("lidar_0_mount_yaw_rad", default_value=""),
        DeclareLaunchArgument("lidar_0_turn_seam_deg", default_value=""),
        DeclareLaunchArgument("lidar_turn_seam", default_value=""),
        DeclareLaunchArgument("lidar_cut_left_deg", default_value=""),
        DeclareLaunchArgument("lidar_cut_right_deg", default_value=""),
        DeclareLaunchArgument("camera_0_mount_xyz", default_value=""),
        DeclareLaunchArgument("camera_0_mount_rpy", default_value=""),
        DeclareLaunchArgument("camera_0_fx", default_value=""),
        DeclareLaunchArgument("camera_0_fy", default_value=""),
        DeclareLaunchArgument("camera_0_cx", default_value=""),
        DeclareLaunchArgument("camera_0_cy", default_value=""),
        DeclareLaunchArgument("camera_0_k1", default_value=""),
        DeclareLaunchArgument("camera_0_k2", default_value=""),
        DeclareLaunchArgument("camera_0_tilt_error_deg", default_value=""),
        DeclareLaunchArgument("imu_mount_rpy", default_value=""),
        DeclareLaunchArgument("lidar_floor_tilt_rad", default_value=""),
        DeclareLaunchArgument("lidar_floor_tilt_az_deg", default_value=""),
        DeclareLaunchArgument("lidar_floor_height_m", default_value=""),
        DeclareLaunchArgument("lidar_floor_max_range_m", default_value=""),
        DeclareLaunchArgument("lidar_floor_hit_prob", default_value=""),
        DeclareLaunchArgument("lidar_floor_intensity", default_value=""),
        DeclareLaunchArgument("lidar_floor_range_noise_m", default_value=""),
        DeclareLaunchArgument("lidar_floor_min_bearing_deg", default_value=""),
        DeclareLaunchArgument("lidar_floor_max_bearing_deg", default_value=""),
        DeclareLaunchArgument("lidar_glass_specular_r0_m", default_value=""),
        DeclareLaunchArgument("lidar_glass_specular_sigma_deg", default_value=""),
        DeclareLaunchArgument("lidar_glass_specular_threshold_std", default_value=""),
        DeclareLaunchArgument("lidar_glass_specular_thru_dropout", default_value=""),
        DeclareLaunchArgument("lidar_glass_specular_peak_intensity", default_value=""),
        DeclareLaunchArgument("camera0_rate_min_hz", default_value=""),
        DeclareLaunchArgument("camera0_rate_max_hz", default_value=""),
        DeclareLaunchArgument("camera0_extra_latency_min_s", default_value=""),
        DeclareLaunchArgument("camera0_extra_latency_max_s", default_value=""),
        DeclareLaunchArgument("camera1_rate_min_hz", default_value=""),
        DeclareLaunchArgument("camera1_rate_max_hz", default_value=""),
        DeclareLaunchArgument("camera1_extra_latency_min_s", default_value=""),
        DeclareLaunchArgument("camera1_extra_latency_max_s", default_value=""),
    ]
