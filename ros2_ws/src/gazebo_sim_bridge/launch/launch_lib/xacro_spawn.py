"""Robot xacro expansion, robot_state_publisher, and ros_gz_sim entity spawn actions."""

import math
import os
import shlex
import subprocess
import sys
import tempfile

from launch_lib.model_loader import xacro_arg_default, xacro_declares_arg

OPTIONAL_XACRO_ARGS = (
    "wheel_state_rate_hz",
    "wheel_vel_filter_tau_s",
    "wheel_async_dual_clock_hz",
    "wheel_async_right_phase_s",
    "wheel_async_clock_drift_ppm",
    "use_torque_control",
    "wheel_kp",
    "wheel_ki",
    "max_brake_torque_nm",
    "decel_limit_rad_s2",
    "enable_battery_discharge",
    "hold_at_dock_enabled",
    "hold_at_dock_torque_nm",
    "caster_stray_speckles",
    "depth_realism_preset",
    "depth_quad_noise_coeff",
    "depth_edge_dropout_prob",
    "depth_edge_jump_m",
    "depth_edge_noise_std_m",
    "depth_glare_dropout_prob",
    "lidar_noise_per_m",
    "lidar_wall_texture_std_m",
    "lidar_wall_texture_corr_len_m",
    "lidar_scan_rate_hz",
    "lidar_sweep_direction",
    "lidar_occlude_own_link_patterns",
    "lidar_dropout_prob",
    "lidar_baseline_dropout_prob",
    "lidar_low_remission_dropout_prob",
    "lidar_signal_dropout_s0",
    "lidar_signal_dropout_r_sat_m",
    "lidar_signal_dropout_slope",
    "lidar_signal_dropout_spatial_corr",
    "lidar_signal_dropout_rest_corr",
    "lidar_low_remission_max_range_m",
    "lidar_heavy_tail_prob",
    "lidar_burst_dropout_prob",
    "lidar_edge_veiling_prob",
    "lidar_edge_jump_m",
    "lidar_edge_stray_prob",
    "lidar_edge_stray_jump_m",
    "lidar_edge_stray_offset_min_m",
    "lidar_edge_stray_offset_max_m",
    "lidar_stray_min_range_m",
    "lidar_edge_spot_enabled",
    "lidar_0_edge_spot_enabled",
    "lidar_1_edge_spot_enabled",
    "lidar_edge_spot_half_div_rad",
    "lidar_edge_spot_half_aperture_m",
    "lidar_edge_spot_jump_m",
    "lidar_edge_spot_u_cutoff",
    "lidar_edge_spot_peak_prob",
    "lidar_edge_spot_sigma_u",
    "lidar_edge_spot_temporal_corr",
    "lidar_edge_spot_val_temporal_corr",
    "lidar_edge_spot_short_prob_near",
    "lidar_edge_spot_short_walk_min_m",
    "lidar_edge_spot_short_walk_max_m",
    "lidar_edge_spot_refl_log_mean",
    "lidar_edge_spot_refl_log_std",
    "lidar_edge_spot_beam_corr",
    "lidar_edge_spot_val_beam_corr",
    "lidar_edge_spot_beam_corr_ratio_mid",
    "lidar_edge_spot_beam_corr_ratio_width",
    "lidar_edge_spot_range_power",
    "lidar_edge_spot_short_step_peak_m",
    "lidar_edge_spot_short_step_sigma_m",
    "lidar_edge_spot_short_motion_v_mps",
    "lidar_edge_spot_short_motion_w_radps",
    "lidar_edge_spot_stationary_prob_scale",
    "lidar_edge_spot_phasor_period_m",
    "lidar_edge_spot_phasor_phase_offset_rad",
    "lidar_edge_spot_phasor_mark_rssi_mean",
    "lidar_edge_spot_phasor_mark_rssi_std",
    "lidar_edge_spot_phasor_coarse_overlap_m",
    "lidar_edge_spot_phasor_coarse_width_m",
    "lidar_edge_spot_phasor_fg_near_lock",
    "lidar_edge_spot_phasor_fg_far_lock",
    "lidar_edge_spot_phasor_cancel_drop_amp",
    "lidar_edge_spot_phasor_iq_sigma",
    "lidar_edge_spot_phasor_coarse_centroid_fallback",
    "lidar_edge_spot_motion_linear_s",
    "lidar_edge_spot_beam_spatial_corr",
    "lidar_edge_spot_val_beam_spatial_corr",
    "lidar_range_scatter_hump_enabled",
    "lidar_range_scatter_hump_peak_std_m",
    "lidar_range_scatter_hump_peak_range_m",
    "lidar_range_scatter_hump_log_width",
    "lidar_range_scatter_hump_floor_std_m",
    "lidar_range_scatter_hump_r2_coeff",
    "lidar_range_scatter_hump_patch_log_std",
    "lidar_range_scatter_hump_spatial_corr",
    "lidar_multipath_behind_prob",
    "lidar_multipath_behind_range_table",
    "lidar_multipath_behind_min_m",
    "lidar_multipath_behind_max_m",
    "lidar_multipath_intensity_scale",
    "lidar_short_echo_offset_m",
    "lidar_short_echo_offset_std_m",
    "lidar_short_echo_unit_offset_std_m",
    "lidar_short_echo_min_range_m",
    "lidar_short_echo_diffuse_prob",
    "lidar_short_echo_specular_prob",
    "lidar_short_echo_specular_half_deg",
    "lidar_short_echo_specular_slope_deg",
    "lidar_short_echo_specular_min_range_m",
    "lidar_short_echo_specular_max_range_m",
    "lidar_short_echo_spatial_corr",
    "lidar_short_echo_temporal_corr",
    "lidar_short_echo_intensity_scale",
    "lidar_period_jitter_std_s",
    "lidar_bounded_period_jitter",
    "lidar_beam_angle_jitter_rad",
    "lidar_bearing_scale_error",
    "lidar_beam_bearing_bias_deg",
    "lidar_grazing_noise_scale_m",
    "lidar_grazing_dropout_prob",
    "lidar_stray_clutter_prob",
    "lidar_stray_clutter_min_range_m",
    "lidar_stray_clutter_max_range_m",
    "lidar_physical_intensity_scaling",
    "lidar_intensity_cos_floor",
    "lidar_normal_intensity",
    "lidar_intensity_range_atten_k",
    "lidar_1_extra_phase_offset_ns",
    "wheel_yaw_rate_slip_quad",
    "drive_axle_offset_x_m",
    "drive_axle_offset_y_m",
    "turn_slip_drift_m_per_rev",
    "lidar_low_remission_intensity",
    "lidar_lone_ghost_rate_per_scan",
    "lidar_lone_ghost_min_range_m",
    "lidar_lone_ghost_max_range_m",
    "lidar_lone_ghost_min_bearing_deg",
    "lidar_lone_ghost_max_bearing_deg",
    "lidar_lone_ghost_min_sweeps",
    "lidar_lone_ghost_max_sweeps",
    "lidar_lone_ghost_open_clearance_m",
    "lidar_lone_ghost_intensity",
    "lidar_lone_ghost_world_anchored",
    "lidar_ghost_log_path",
    "lidar_floor_tilt_rad",
    "lidar_floor_tilt_az_deg",
    "lidar_floor_height_m",
    "lidar_floor_max_range_m",
    "lidar_floor_hit_prob",
    "lidar_floor_intensity",
    "lidar_floor_range_noise_m",
    "lidar_floor_min_bearing_deg",
    "lidar_floor_max_bearing_deg",
    "lidar_glass_specular_r0_m",
    "lidar_glass_specular_sigma_deg",
    "lidar_glass_specular_threshold_std",
    "lidar_glass_specular_thru_dropout",
    "lidar_glass_specular_peak_intensity",
    "imu_mount_rpy",
    "lidar_model",
    "stock_unballasted",
    "enable_front_anti_tip_caster",
    "rear_ballast_mass_kg",
    "wrist_camera_model",
    "wrist_camera_mount",
    "wrist_color_hfov_deg",
    "wrist_d435_pitch_rad",
    "wrist_cam_offset_xyz",
    "wrist_cam_rpy",
    "camera_cable",
    "color_distortion_k1",
    "color_distortion_k2",
    "color_distortion_k3",
    "color_distortion_p1",
    "color_distortion_p2",
    "color_distortion_center",
    "ir_distortion_k1",
    "ir_distortion_k2",
    "ir_distortion_k3",
    "ir_distortion_p1",
    "ir_distortion_p2",
    "ir_distortion_center",
    "pedestal_height_m",
    "arm_mount_preset",
    "arm_mount_xyz",
    "arm_mount_rpy",
    "lidar_mount_xyz",
    "lidar_mount_yaw_rad",
    "gripper_joint_closed_rad",
    "gripper_joint_open_rad",
    "gripper_finger_length_m",
    "arm_init_pose",
    "arm_joint_1_zero_offset_deg",
    "arm_joint_zero_offset_deg",
    "arm_limits_in_reported_frame",
    "arm_realism_preset",
    "arm_use_torque_control",
    "arm_freewheel_when_disabled",
    "arm_joint_backlash_half_rad",
    "arm_joint_pos_noise_std_rad",
    "arm_joint_stationary_vel_eps_rad_s",
    "gripper_max_effort_phys",
    "so101_jaw_mu",
    "enable_self_collision_guard",
    "camera_env_texture_size",
    "camera_0_ir_background_gain",
    "camera_0_ir_chromatic_key",
    "camera_0_ir_coaxial_led_falloff_power",
    "camera_0_ir_glare_bloom_strength",
    "camera_0_ir_glare_bloom_radius_px",
    "camera_0_ir_glare_bloom_threshold",
    "camera_0_clip_near_m",
    "camera_4_ae_awb_config",
    "camera_4_fps",
    "camera_4_lens",
    "camera_4_tilt_deg",
    "camera_4_image_circle_radius_px",
    "camera_4_barrel_rim_outer_px",
    "camera_4_barrel_rim_gain",
    "camera_4_natural_vignette_strength",
    "camera_4_motion_blur_shutter_s",
    "lidar_1_mount_offset_x_m",
    "lidar_1_mount_offset_y_m",
    "lidar_1_mount_offset_yaw_rad",
    "wheel_dropout_rate_hz",
    "wheel_dropout_min_s",
    "wheel_dropout_max_s",
    "payload_mass_kg",
    "payload_x_m",
    "payload_y_m",
    "payload_z_m",
    "payload_length_m",
    "payload_width_m",
    "payload_height_m",
    "effective_wheelbase_scale",
    "drive_wheel_mu1",
    "drive_wheel_mu2",
    "cmd_delay_s",
    "vel_filter_tau_s",
    "wheel_base_m",
    "gear_ratio",
    "lidar_0_mount_xyz",
    "lidar_0_mount_yaw_rad",
    "lidar_0_turn_seam_deg",
    "camera_0_mount_xyz",
    "camera_0_mount_rpy",
    "camera_0_fx",
    "camera_0_fy",
    "camera_0_cx",
    "camera_0_cy",
    "camera_0_k1",
    "camera_0_k2",
)


def resolve_lidar_turn_seam_deg(
    mode_or_deg: str,
    *,
    preset_seam_deg: str = "",
    cut_left_deg: float = 24.0,
    cut_right_deg: float = 0.0,
    upside_down: bool = True,
    num_beams: int = 2160,
) -> tuple[str, str]:
    """Resolve opt-in STL-27L scan-turn seam into (scan_start_device_deg_str, human_label).

    Matches the blind-arc view-end seam rule for clockwise full-circle scanners:
      seam = (180 - (cut_left if upside_down else cut_right) + min(20*360/N, 0.5*(cut_left+cut_right))) % 360.
    For view_end with a non-zero cut, rounds up to 0.01 deg + 0.01 deg wire margin (e.g. 159.333 -> 159.35 deg)
    so hundredth-degree serial wire rounding never places the trailing placeholder below the sweep seam.
    """
    raw = str(mode_or_deg or "").strip()
    if not raw:
        p = str(preset_seam_deg or "").strip()
        if not p:
            return "", "default(180.00deg)"
        try:
            pv = float(p)
        except ValueError as exc:
            raise RuntimeError(f"lidar_0_turn_seam_deg preset must be a finite float in [0, 360), got '{p}'") from exc
        if not math.isfinite(pv) or pv < 0.0 or pv >= 360.0:
            raise RuntimeError(f"lidar_0_turn_seam_deg preset must be a finite float in [0, 360), got '{p}'")
        if abs(pv) < 1e-6:
            return "0.0", "device_zero(0.00deg,source=preset)"
        return p, f"preset({pv:.2f}deg)"

    low = raw.lower()
    if low == "default":
        return "", "default(180.00deg,source=explicit)"
    if low == "device_zero":
        return "0.0", "device_zero(0.00deg,source=explicit)"
    if low == "view_end":
        if not (math.isfinite(cut_left_deg) and math.isfinite(cut_right_deg)) or cut_left_deg < 0.0 or cut_right_deg < 0.0:
            raise RuntimeError(
                f"lidar_cut_left_deg/lidar_cut_right_deg must be finite >= 0, got {cut_left_deg}/{cut_right_deg}"
            )
        if num_beams < 2:
            raise RuntimeError(f"num_beams must be >= 2, got {num_beams}")
        min_cut_deg = math.degrees(0.001)
        cut_sum = cut_left_deg + cut_right_deg
        if max(cut_left_deg, cut_right_deg) <= min_cut_deg or cut_sum >= 360.0:
            return "0.0", f"view_end(0.00deg,no_cut,cut_left={cut_left_deg:.1f},cut_right={cut_right_deg:.1f},source=explicit)"
        blind_from = 180.0 - (cut_left_deg if upside_down else cut_right_deg)
        off_line_deg = 20.0 * 360.0 / float(num_beams)
        raw_seam = (blind_from + min(off_line_deg, 0.5 * cut_sum)) % 360.0
        wire_seam = raw_seam
        if 0.5 * cut_sum > 0.02:
            wire_seam = (math.ceil(raw_seam * 100.0 - 1e-9) / 100.0 + 0.01) % 360.0
        return (
            f"{wire_seam:.2f}",
            f"view_end({wire_seam:.2f}deg,raw={raw_seam:.3f}deg,cut_left={cut_left_deg:.1f},cut_right={cut_right_deg:.1f},source=explicit)",
        )

    try:
        v = float(raw)
    except ValueError as exc:
        raise RuntimeError(
            f"lidar_turn_seam must be default|device_zero|view_end or a finite float in [0, 360), got '{raw}'"
        ) from exc
    if not math.isfinite(v) or v < 0.0 or v >= 360.0:
        raise RuntimeError(
            f"lidar_turn_seam must be default|device_zero|view_end or a finite float in [0, 360), got '{raw}'"
        )
    if abs(v) < 1e-9:
        return "0.0", "custom(0.00deg,source=explicit)"
    val_str = f"{v:.4f}".rstrip("0").rstrip(".")
    return val_str, f"custom({v:.2f}deg,source=explicit)"


def _ensure_body_visual_xacro(models_root: str, robot: str, defaults: dict, explicit_path: str) -> str:
    if explicit_path:
        if not os.path.isfile(explicit_path):
            raise RuntimeError(
                f"robot '{robot}' requires generated body_visual_xacro file (got '{explicit_path}')"
            )
        return explicit_path
    gen = str(defaults.get("body_visual_generator", "")).strip()
    out_name = str(defaults.get("body_visual_output", "")).strip()
    if (
        not gen
        or not out_name
        or "/" in gen
        or "\\" in gen
        or "/" in out_name
        or "\\" in out_name
        or gen in (".", "..")
        or out_name in (".", "..")
    ):
        raise RuntimeError(
            f"robot '{robot}' requires generated body_visual_xacro file (invalid generator/output '{gen}'/'{out_name}')"
        )
    gen_script = os.path.join(models_root, robot, gen)
    if not os.path.isfile(gen_script):
        raise RuntimeError(f"robot '{robot}' body_visual_generator not found: '{gen_script}'")
    out_dir = tempfile.mkdtemp(prefix=f"gazebo_body_vis_{robot}_", dir="/tmp")
    os.chmod(out_dir, 0o700)
    subprocess.run([sys.executable, "-B", gen_script, "--out-dir", out_dir], check=True)
    generated = os.path.join(out_dir, out_name)
    if not os.path.isfile(generated):
        raise RuntimeError(f"robot '{robot}' generator '{gen_script}' did not create '{generated}'")
    return generated


def build_xacro_and_spawn_actions(
    context,
    robot: str,
    models_root: str,
    defaults: dict,
    kinematics: dict,
    derived_seeds: dict[str, int],
    sensor_opts: dict,
    spawn_pose: dict[str, str],
    *,
    LaunchConfiguration,
    Command,
    ParameterValue,
    Node,
    use_sim_time: bool = True,
) -> tuple[str, object, object]:
    """Build robot_state_publisher (xacro) and ros_gz_sim create spawn nodes."""
    xacro_path = os.path.join(models_root, robot, f"{robot}.urdf.xacro")
    if not os.path.isfile(xacro_path):
        raise RuntimeError(f"robot xacro not found: '{xacro_path}'")

    xacro_args = [
        f"slices_per_rev:={sensor_opts['slices_per_rev']}",
        f"zero_slip:={sensor_opts['zero_slip']}",
        f"watchdog_ms:={sensor_opts['watchdog_ms']}",
        f"unsafe_disable_watchdog_for_red_test:={sensor_opts['unsafe_wd']}",
        f"lidar_noise_std_m:={sensor_opts['lidar_noise_std_m']}",
        f"enable_lidar_1:={sensor_opts['enable_lidar_1']}",
        f"wheel_noise_seed:={derived_seeds['wheel']}",
        f"lidar_0_noise_seed:={derived_seeds['lidar_0']}",
        f"lidar_1_noise_seed:={derived_seeds['lidar_1']}",
        f"depth_0_noise_seed:={derived_seeds['depth_0']}",
        f"depth_1_noise_seed:={derived_seeds['depth_1']}",
        f"arm_noise_seed:={derived_seeds['arm']}",
        f"camera_0_noise_seed:={derived_seeds['camera_0']}",
        f"camera_1_noise_seed:={derived_seeds['camera_1']}",
    ]
    calibrated = LaunchConfiguration("rig93_calibrated_lidar_mounts").perform(context).strip().lower()
    if calibrated not in ("true", "false"):
        raise RuntimeError("rig93_calibrated_lidar_mounts must be true or false")
    if calibrated == "true":
        if not (
            kinematics["supports_calibrated_lidar_mounts"]
            and xacro_declares_arg(xacro_path, "rig93_calibrated_lidar_mounts")
        ):
            raise RuntimeError(f"rig93_calibrated_lidar_mounts is not supported by robot '{robot}'")
        xacro_args.append("rig93_calibrated_lidar_mounts:=true")
    lidar_scan_z_m = sensor_opts["lidar_scan_z_m"]
    if lidar_scan_z_m and lidar_scan_z_m != "auto":
        xacro_args.append(f"lidar_scan_z_m:={lidar_scan_z_m}")
    if sensor_opts["use_gpu_lidar"]:
        xacro_args.extend([
            "lidar_backend:=gpu_lidar",
            f"gpu_lidar_sub_sweeps:={sensor_opts['gpu_lidar_sub_sweeps']}",
        ])
    if sensor_opts["enable_bumper_contact"]:
        xacro_args.append("enable_bumper_contact:=true")
    if sensor_opts["enable_arm"].lower() == "true":
        xacro_args.append("enable_arm:=true")
    if sensor_opts["enable_gripper"].lower() == "true" and xacro_declares_arg(xacro_path, "enable_gripper"):
        xacro_args.append("enable_gripper:=true")
    if sensor_opts["use_slip_map"].lower() == "true":
        xacro_args.append("use_slip_map:=true")
        if sensor_opts["slip_map_uri"]:
            xacro_args.append(f"slip_map_uri:={sensor_opts['slip_map_uri']}")
    if sensor_opts["initial_lift_h"] > 1e-6:
        xacro_args.append(f"initial_lift_height_m:={sensor_opts['initial_lift_h']:.4f}")
    if kinematics["has_depth"]:
        xacro_args.extend([
            f"enable_front_d455_color:={'true' if sensor_opts['f_color'] else 'false'}",
            f"enable_front_d455_depth:={'true' if sensor_opts['f_depth'] else 'false'}",
            f"enable_front_d455_infra:={'true' if sensor_opts['f_infra'] else 'false'}",
            f"enable_front_d455_imu:={'true' if sensor_opts['f_imu'] else 'false'}",
            f"enable_back_d455_color:={'true' if sensor_opts['b_color'] else 'false'}",
            f"enable_back_d455_depth:={'true' if sensor_opts['b_depth'] else 'false'}",
            f"enable_back_d455_infra:={'true' if sensor_opts['b_infra'] else 'false'}",
            f"enable_back_d455_imu:={'true' if sensor_opts['b_imu'] else 'false'}",
            f"d455_depth_width:={sensor_opts['d455_depth_w']}",
            f"d455_depth_height:={sensor_opts['d455_depth_h']}",
            f"d455_depth_fps:={sensor_opts['d455_depth_fps']}",
            f"d455_color_width:={sensor_opts['d455_color_w']}",
            f"d455_color_height:={sensor_opts['d455_color_h']}",
            f"d455_color_fps:={sensor_opts['d455_color_fps']}",
            f"enable_wt901_imu:={'true' if sensor_opts['enable_wt901_imu'] else 'false'}",
        ])
    if sensor_opts["any_robot_camera_stream"]:
        xacro_args.extend([
            "enable_cameras:=true",
            f"camera_width:={sensor_opts['camera_width']}",
            f"camera_height:={sensor_opts['camera_height']}",
            f"camera_fps:={sensor_opts['camera_fps']}",
        ])
        if not sensor_opts.get("enable_camera_0", True) and xacro_declares_arg(xacro_path, "enable_camera_0"):
            xacro_args.append("enable_camera_0:=false")
        if not sensor_opts.get("enable_camera_4", True) and xacro_declares_arg(xacro_path, "enable_camera_4"):
            xacro_args.append("enable_camera_4:=false")
    body_visual_xacro = sensor_opts["body_visual_xacro"]
    if defaults["requires_body_visual_xacro"]:
        body_visual_xacro = _ensure_body_visual_xacro(models_root, robot, defaults, body_visual_xacro)
        xacro_args.append(f"body_visual_xacro:={body_visual_xacro}")

    realism_ov = sensor_opts.get("realism_overrides") or {}
    cam0_tilt_err_raw = LaunchConfiguration("camera_0_tilt_error_deg").perform(context).strip()
    if not cam0_tilt_err_raw:
        cam0_tilt_err_raw = str(realism_ov.get("camera_0_tilt_error_deg", "")).strip()
    cam0_tilt_err_rad = 0.0
    if cam0_tilt_err_raw:
        cam0_tilt_err_deg = float(cam0_tilt_err_raw)
        if not math.isfinite(cam0_tilt_err_deg) or abs(cam0_tilt_err_deg) > 20.0:
            raise RuntimeError(f"camera_0_tilt_error_deg must be finite in [-20, 20], got '{cam0_tilt_err_raw}'")
        cam0_tilt_err_rad = math.radians(cam0_tilt_err_deg)

    if xacro_declares_arg(xacro_path, "lidar_0_turn_seam_deg"):
        seam_mode = LaunchConfiguration("lidar_turn_seam").perform(context).strip()
        cut_l_raw = LaunchConfiguration("lidar_cut_left_deg").perform(context).strip()
        cut_r_raw = LaunchConfiguration("lidar_cut_right_deg").perform(context).strip()
        is_cart = robot == "trolley_cart"
        l0_spec = kinematics.get("lidar_0") or {}
        cut_l = float(cut_l_raw) if cut_l_raw else (24.0 if is_cart else 0.0)
        cut_r = float(cut_r_raw) if cut_r_raw else 0.0
        explicit_seam_deg = LaunchConfiguration("lidar_0_turn_seam_deg").perform(context).strip()
        effective_mode = seam_mode or explicit_seam_deg
        preset_seam = str(realism_ov.get("lidar_0_turn_seam_deg", "")).strip()
        resolved_seam_deg, resolved_seam_label = resolve_lidar_turn_seam_deg(
            effective_mode,
            preset_seam_deg=preset_seam,
            cut_left_deg=cut_l,
            cut_right_deg=cut_r,
            upside_down=bool(l0_spec.get("upside_down", is_cart)),
            num_beams=int(l0_spec.get("beams", 2160 if is_cart else 360)),
        )
        if not is_cart and not resolved_seam_deg:
            resolved_seam_label = "default"
        print(f"[gazebo_sim_launch] lidar_0_turn_seam={resolved_seam_label}", flush=True)
    else:
        resolved_seam_deg = ""

    for opt_arg in OPTIONAL_XACRO_ARGS:
        if opt_arg == "wrist_camera_model":
            opt_val = str(sensor_opts.get("wrist_camera_model", "")).strip()
        elif opt_arg == "lidar_0_turn_seam_deg":
            opt_val = resolved_seam_deg
        else:
            opt_val = LaunchConfiguration(opt_arg).perform(context).strip()
        if not opt_val and opt_arg != "lidar_0_turn_seam_deg":
            opt_val = str(realism_ov.get(opt_arg, "")).strip()
        if opt_arg == "lidar_sweep_direction" and opt_val:
            if opt_val not in ("1", "-1"):
                raise RuntimeError(f"lidar_sweep_direction must be 1 or -1, got '{opt_val}'")
        if opt_arg == "camera_4_lens" and opt_val:
            opt_val = opt_val.lower()
            if opt_val not in ("default", "measured_1230", "measured_1231"):
                raise RuntimeError(
                    f"unsupported camera_4_lens '{opt_val}' (expected default|measured_1230|measured_1231)"
                )
        if opt_arg == "camera_4_tilt_deg" and opt_val:
            try:
                tilt_deg = float(opt_val)
            except ValueError as exc:
                raise RuntimeError(f"camera_4_tilt_deg must be a finite float in [-10, 85], got '{opt_val}'") from exc
            if not math.isfinite(tilt_deg) or tilt_deg < -10.0 or tilt_deg > 85.0:
                raise RuntimeError(f"camera_4_tilt_deg must be a finite float in [-10, 85], got '{opt_val}'")
        if opt_arg == "arm_joint_1_zero_offset_deg" and opt_val:
            try:
                j1_off = float(opt_val)
            except ValueError as exc:
                raise RuntimeError(
                    f"arm_joint_1_zero_offset_deg must be a finite float in [-180, 180], got '{opt_val}'"
                ) from exc
            if not math.isfinite(j1_off) or abs(j1_off) > 180.0:
                raise RuntimeError(
                    f"arm_joint_1_zero_offset_deg must be a finite float in [-180, 180], got '{opt_val}'"
                )
        if opt_arg == "arm_joint_zero_offset_deg" and opt_val:
            try:
                off_vals = [float(p) for p in opt_val.split()]
            except ValueError as exc:
                raise RuntimeError(
                    f"arm_joint_zero_offset_deg must be space-separated finite floats in [-180, 180], got '{opt_val}'"
                ) from exc
            if not off_vals or not all(math.isfinite(v) and abs(v) <= 180.0 for v in off_vals):
                raise RuntimeError(
                    f"arm_joint_zero_offset_deg must be space-separated finite floats in [-180, 180], got '{opt_val}'"
                )
        if opt_arg == "payload_mass_kg" and opt_val:
            try:
                payload_kg = float(opt_val)
            except ValueError as exc:
                raise RuntimeError(f"payload_mass_kg must be a finite float in [0, 500], got '{opt_val}'") from exc
            if not math.isfinite(payload_kg) or payload_kg < 0.0 or payload_kg > 500.0:
                raise RuntimeError(f"payload_mass_kg must be a finite float in [0, 500], got '{opt_val}'")
        if opt_arg in ("payload_length_m", "payload_width_m", "payload_height_m") and opt_val:
            try:
                dim_m = float(opt_val)
            except ValueError as exc:
                raise RuntimeError(f"{opt_arg} must be a finite float in (0.05, 5.0], got '{opt_val}'") from exc
            if not math.isfinite(dim_m) or dim_m <= 0.05 or dim_m > 5.0:
                raise RuntimeError(f"{opt_arg} must be a finite float in (0.05, 5.0], got '{opt_val}'")
        if opt_arg == "camera_0_mount_rpy" and abs(cam0_tilt_err_rad) > 1e-9 and xacro_declares_arg(xacro_path, opt_arg):
            base_rpy_str = opt_val or xacro_arg_default(xacro_path, "camera_0_mount_rpy") or "0.0 0.0 0.0"
            rpy_parts = [float(p) for p in base_rpy_str.split()]
            if len(rpy_parts) != 3 or not all(math.isfinite(v) for v in rpy_parts):
                raise RuntimeError(f"invalid camera_0_mount_rpy '{base_rpy_str}'")
            opt_val = f"{rpy_parts[0]:.6f} {rpy_parts[1] + cam0_tilt_err_rad:.6f} {rpy_parts[2]:.6f}"
        if opt_val and xacro_declares_arg(xacro_path, opt_arg):
            xacro_args.append(f"{opt_arg}:={opt_val}")

    xacro_cmd = ["xacro", " ", xacro_path]
    for item in xacro_args:
        xacro_cmd.extend([" ", shlex.quote(item) if any(c.isspace() for c in item) else item])
    robot_description = ParameterValue(Command(xacro_cmd), value_type=str)

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": bool(use_sim_time)}],
        output="screen",
    )
    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-name", robot,
            "-x", spawn_pose["x"],
            "-y", spawn_pose["y"],
            "-z", spawn_pose["z"],
            "-Y", spawn_pose["yaw"],
        ],
        output="screen",
    )
    return xacro_path, rsp_node, spawn_entity


def build_rsp_shutdown_handler(spawn_entity, rsp_node, *, RegisterEventHandler, OnProcessExit, EmitEvent) -> list:
    """Stop robot_state_publisher cleanly once ros_gz_sim entity spawn finishes (GZS1 headless mode)."""
    try:
        from launch.events import matches_action
        from launch.events.process import ShutdownProcess
    except (ImportError, TypeError, AttributeError):
        return []
    return [
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_entity,
                on_exit=[EmitEvent(event=ShutdownProcess(process_matcher=matches_action(rsp_node)))],
            )
        )
    ]
