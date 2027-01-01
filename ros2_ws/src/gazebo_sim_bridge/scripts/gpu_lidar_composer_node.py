#!/usr/bin/env python3
"""ROS 2 node wrapper for RollingShutterLidarComposer (GPU LiDAR rolling-shutter bridge).

Separated from gpu_lidar_swept_composer.py so pure composition logic and ROS 2/ZMQ
transport wiring each stay concise, modular, and independently testable.
"""

from __future__ import annotations

import argparse
import json
from typing import Optional, Sequence

from gpu_lidar_composer_util import (
    ComposerConfig,
    SimRateEstimator,
    build_ros_laserscan_fields,
    scale_beam_offsets_us_for_host_clock,
    scale_scan_duration_ns_for_host_clock,
)
from gzs1_wire import (
    GZS1_HEADER_FLAG_ACQ_TIME_VALID,
    GZS1_HEADER_FLAG_SIM_TIME,
    encode_lidar_scan,
    mono_ns,
)


def _parse_bool(val: object) -> bool:
    if isinstance(val, bool):
        return val
    return str(val).strip().lower() in ("1", "true", "yes", "on")


def build_composer_config_from_args(args: argparse.Namespace) -> ComposerConfig:
    sim_view = None
    if args.sim_view_deg:
        toks = args.sim_view_deg.split()
        if len(toks) == 2:
            sim_view = (float(toks[0]), float(toks[1]))
    return ComposerConfig(
        sensor_id=args.sensor_id,
        frame_id=args.frame_id,
        num_beams=args.num_beams,
        fov_min_deg=args.fov_min_deg,
        fov_max_deg=args.fov_max_deg,
        scan_start_device_deg=args.scan_start_device_deg,
        scan_rate_hz=args.scan_rate_hz,
        sweep_direction=args.sweep_direction,
        upside_down=args.upside_down,
        min_range_m=args.min_range_m,
        max_range_m=args.max_range_m,
        sub_sweeps_per_rev=args.sub_sweeps_per_rev,
        sim_view_deg=sim_view,
        mount_x_m=args.mount_x,
        mount_y_m=args.mount_y,
        mount_yaw_rad=args.mount_yaw_rad,
        range_noise_std_m=args.range_noise_std_m,
        range_bias_m=args.range_bias_m,
        range_sweep_jitter_std_m=args.range_sweep_jitter_std_m,
        range_bias_rw_std=args.range_bias_rw_std,
        range_bias_corr_time_s=args.range_bias_corr_time_s,
        range_noise_per_m=args.range_noise_per_m,
        wall_texture_std_m=args.wall_texture_std_m,
        wall_texture_corr_len_m=args.wall_texture_corr_len_m,
        range_scatter_hump_enabled=_parse_bool(args.range_scatter_hump_enabled),
        range_scatter_hump_peak_std_m=args.range_scatter_hump_peak_std_m,
        range_scatter_hump_peak_range_m=args.range_scatter_hump_peak_range_m,
        range_scatter_hump_log_width=args.range_scatter_hump_log_width,
        range_scatter_hump_floor_std_m=args.range_scatter_hump_floor_std_m,
        range_scatter_hump_r2_coeff=args.range_scatter_hump_r2_coeff,
        range_scatter_hump_patch_log_std=args.range_scatter_hump_patch_log_std,
        range_scatter_hump_spatial_corr=args.range_scatter_hump_spatial_corr,
        heavy_tail_prob=args.heavy_tail_prob,
        heavy_tail_std_m=args.heavy_tail_std_m,
        edge_veiling_prob=args.edge_veiling_prob,
        edge_jump_m=args.edge_jump_m,
        edge_stray_prob=args.edge_stray_prob,
        edge_stray_jump_m=args.edge_stray_jump_m,
        edge_stray_offset_min_m=args.edge_stray_offset_min_m,
        edge_stray_offset_max_m=args.edge_stray_offset_max_m,
        stray_min_range_m=args.stray_min_range_m,
        edge_spot_enabled=bool(args.edge_spot_enabled),
        edge_spot_half_div_rad=args.edge_spot_half_div_rad,
        edge_spot_half_aperture_m=args.edge_spot_half_aperture_m,
        edge_spot_jump_m=args.edge_spot_jump_m,
        edge_spot_u_cutoff=args.edge_spot_u_cutoff,
        edge_spot_peak_prob=args.edge_spot_peak_prob,
        edge_spot_sigma_u=args.edge_spot_sigma_u,
        edge_spot_temporal_corr=args.edge_spot_temporal_corr,
        edge_spot_val_temporal_corr=args.edge_spot_val_temporal_corr,
        edge_spot_spatial_val_corr=args.edge_spot_spatial_val_corr,
        edge_spot_short_prob_near=args.edge_spot_short_prob_near,
        edge_spot_short_decay_r_m=args.edge_spot_short_decay_r_m,
        edge_spot_short_walk_min_m=args.edge_spot_short_walk_min_m,
        edge_spot_short_walk_max_m=args.edge_spot_short_walk_max_m,
        edge_spot_refl_log_mean=args.edge_spot_refl_log_mean,
        edge_spot_refl_log_std=args.edge_spot_refl_log_std,
        edge_spot_short_motion_v_mps=args.edge_spot_short_motion_v_mps,
        edge_spot_short_motion_w_radps=args.edge_spot_short_motion_w_radps,
        edge_spot_stationary_prob_scale=args.edge_spot_stationary_prob_scale,
        edge_spot_beam_corr=args.edge_spot_beam_corr,
        edge_spot_val_beam_corr=args.edge_spot_val_beam_corr,
        edge_spot_beam_corr_ratio_mid=args.edge_spot_beam_corr_ratio_mid,
        edge_spot_beam_corr_ratio_width=args.edge_spot_beam_corr_ratio_width,
        edge_spot_range_power=args.edge_spot_range_power,
        edge_spot_short_step_peak_m=args.edge_spot_short_step_peak_m,
        edge_spot_short_step_sigma_m=args.edge_spot_short_step_sigma_m,
        burst_dropout_prob=args.burst_dropout_prob,
        burst_dropout_max_len=args.burst_dropout_max_len,
        dropout_prob=args.dropout_prob,
        baseline_dropout_prob=args.baseline_dropout_prob,
        grazing_noise_scale_m=args.grazing_noise_scale_m,
        grazing_grad_threshold=args.grazing_grad_threshold,
        grazing_dropout_prob=args.grazing_dropout_prob,
        stray_clutter_prob=args.stray_clutter_prob,
        stray_clutter_min_range_m=args.stray_clutter_min_range_m,
        stray_clutter_max_range_m=args.stray_clutter_max_range_m,
        multipath_behind_prob=args.multipath_behind_prob,
        multipath_behind_min_m=args.multipath_behind_min_m,
        multipath_behind_max_m=args.multipath_behind_max_m,
        multipath_intensity_scale=args.multipath_intensity_scale,
        beam_angle_jitter_rad=args.beam_angle_jitter_rad,
        bearing_scale_error=args.bearing_scale_error,
        beam_bearing_bias_deg=args.beam_bearing_bias_deg,
        period_jitter_std_s=args.period_jitter_std_s,
        bounded_period_jitter=args.bounded_period_jitter,
        normal_intensity=args.normal_intensity,
        intensity_cos_floor=args.intensity_cos_floor,
        intensity_range_atten_k=args.intensity_range_atten_k,
        low_remission_dropout_prob=args.low_remission_dropout_prob,
        low_remission_max_range_m=args.low_remission_max_range_m,
        low_remission_intensity=args.low_remission_intensity,
        scan_phase_offset_ns=args.scan_phase_offset_ns,
        physical_intensity_scaling=args.physical_intensity_scaling,
        lone_ghost_rate_per_scan=args.lone_ghost_rate_per_scan,
        lone_ghost_min_range_m=args.lone_ghost_min_range_m,
        lone_ghost_max_range_m=args.lone_ghost_max_range_m,
        lone_ghost_min_bearing_deg=args.lone_ghost_min_bearing_deg,
        lone_ghost_max_bearing_deg=args.lone_ghost_max_bearing_deg,
        lone_ghost_min_sweeps=args.lone_ghost_min_sweeps,
        lone_ghost_max_sweeps=args.lone_ghost_max_sweeps,
        lone_ghost_open_clearance_m=args.lone_ghost_open_clearance_m,
        lone_ghost_intensity=args.lone_ghost_intensity,
        lone_ghost_world_anchored=not args.no_lone_ghost_world_anchored,
        ghost_log_path=args.ghost_log_path,
        seed=args.seed,
    )


def run_ros2_node(args: argparse.Namespace, composer_cls: type) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
        qos_profile_sensor_data,
    )
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Empty, String
    import zmq

    cfg = build_composer_config_from_args(args)
    composer = composer_cls(cfg)
    rate_estimator = SimRateEstimator()

    zmq_pub = None
    if args.gzs1_port > 0:
        zmq_ctx = zmq.Context.instance()
        zmq_pub = zmq_ctx.socket(zmq.PUB)
        zmq_pub.setsockopt(zmq.LINGER, 0)
        zmq_pub.setsockopt(zmq.SNDHWM, 64)
        zmq_pub.bind(f"tcp://{args.bind_host}:{args.gzs1_port}")

    rclpy.init()

    class GpuLidarComposerNode(Node):
        def __init__(self) -> None:
            super().__init__(f"gpu_lidar_swept_composer_{args.sensor_id}")
            self._seq = 0
            pub_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )
            self._scan_pubs = [self.create_publisher(LaserScan, args.out_topic, pub_qos)]
            if args.ros2_alias_topic and args.ros2_alias_topic != args.out_topic:
                self._scan_pubs.append(self.create_publisher(LaserScan, args.ros2_alias_topic, pub_qos))
            self._raw_sub = self.create_subscription(
                LaserScan, args.raw_topic, self._on_raw_scan, qos_profile_sensor_data
            )
            self._fault_sub = self.create_subscription(String, args.fault_topic, self._on_fault, 10)
            self._ghost_sub = self.create_subscription(String, args.ghost_topic, self._on_ghost, 10)
            self._reset_sub = self.create_subscription(Empty, args.reset_topic, self._on_reset, 10)
            self._gt_sub = self.create_subscription(
                String, args.ground_truth_topic, self._on_ground_truth, qos_profile_sensor_data
            )
            self._last_sim_ns = 0
            self.get_logger().info(
                f"[GpuLidarComposer] id={cfg.sensor_id} raw={args.raw_topic} out={args.out_topic} "
                f"alias={args.ros2_alias_topic or '-'} gzs1_port={args.gzs1_port} "
                f"beams={cfg.num_beams} rate={cfg.scan_rate_hz}Hz sub_sweeps={cfg.sub_sweeps_per_rev} "
                f"active_captures={composer.active_captures} sweep={cfg.sweep_direction} "
                f"upside_down={cfg.upside_down} bias_rw={cfg.range_bias_rw_std}m/sqrt(s) "
                f"beam_jitter={cfg.beam_angle_jitter_rad:.5f}rad edge_stray={cfg.edge_stray_prob:.4f} "
                f"edge_spot={cfg.edge_spot_enabled} "
                f"phys_int={cfg.physical_intensity_scaling} period_jitter={cfg.period_jitter_std_s:.5f}s "
                f"ghost_rate={cfg.lone_ghost_rate_per_scan:.4f}"
            )

        def _on_fault(self, msg: String) -> None:
            composer.apply_fault_command(msg.data, self._last_sim_ns)

        def _on_ghost(self, msg: String) -> None:
            composer.enqueue_ghost_command(msg.data)

        def _on_reset(self, _msg: Empty) -> None:
            composer.reset()
            rate_estimator.reset()
            self._last_sim_ns = 0

        def _on_ground_truth(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except ValueError:
                return
            sim_ns = int(data.get("sim_time_ns", -1))
            if sim_ns < 0:
                return
            composer.ingest_pose(
                sim_ns,
                float(data.get("x", 0.0)),
                float(data.get("y", 0.0)),
                float(data.get("yaw", 0.0)),
                float(data.get("vx", 0.0)),
                float(data.get("vy", 0.0)),
                float(data.get("wz", 0.0)),
            )

        def _on_raw_scan(self, msg: LaserScan) -> None:
            sim_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            recv_mono_ns = mono_ns()
            if self._last_sim_ns > 0 and sim_ns < self._last_sim_ns:
                rate_estimator.reset()
            sim_rate = rate_estimator.update(sim_ns, recv_mono_ns)
            self._last_sim_ns = sim_ns
            composed = composer.ingest_subscan(sim_ns, msg.ranges, msg.angle_min, msg.angle_increment)
            if composed is None:
                return
            self._seq += 1

            dur_ns = max(0, composed.sim_end_ns - composed.sim_start_ns)
            fields = build_ros_laserscan_fields(composed, cfg.upside_down)

            out_msg = LaserScan()
            out_msg.header.stamp.sec = int(composed.sim_start_ns // 1_000_000_000)
            out_msg.header.stamp.nanosec = int(composed.sim_start_ns % 1_000_000_000)
            out_msg.header.frame_id = composed.frame_id
            out_msg.angle_min = fields["angle_min"]
            out_msg.angle_increment = fields["angle_increment"]
            out_msg.angle_max = fields["angle_max"]
            out_msg.time_increment = fields["time_increment"]
            out_msg.scan_time = fields["scan_time"]
            out_msg.range_min = fields["range_min"]
            out_msg.range_max = fields["range_max"]
            out_msg.ranges = fields["ranges"]
            out_msg.intensities = fields["intensities"]
            for pub in self._scan_pubs:
                pub.publish(out_msg)

            if zmq_pub is not None:
                if getattr(args, "use_sim_time_clock", False):
                    hdr_flags = GZS1_HEADER_FLAG_ACQ_TIME_VALID | GZS1_HEADER_FLAG_SIM_TIME
                    frame = encode_lidar_scan(
                        composed.sensor_id,
                        self._seq,
                        composed.sim_end_ns,
                        composed.sim_start_ns,
                        composed.sim_end_ns,
                        composed.angle_min_rad,
                        composed.angle_increment_rad,
                        composed.range_min_m,
                        composed.range_max_m,
                        composed.sweep_direction,
                        composed.ranges_m,
                        composed.intensities,
                        composed.offsets_us,
                        flags=hdr_flags,
                    )
                else:
                    end_mono_ns = mono_ns()
                    host_dur_ns = scale_scan_duration_ns_for_host_clock(dur_ns, sim_rate)
                    host_offsets_us = scale_beam_offsets_us_for_host_clock(composed.offsets_us, sim_rate)
                    start_mono_ns = end_mono_ns - host_dur_ns
                    frame = encode_lidar_scan(
                        composed.sensor_id,
                        self._seq,
                        end_mono_ns,
                        start_mono_ns,
                        end_mono_ns,
                        composed.angle_min_rad,
                        composed.angle_increment_rad,
                        composed.range_min_m,
                        composed.range_max_m,
                        composed.sweep_direction,
                        composed.ranges_m,
                        composed.intensities,
                        host_offsets_us,
                    )
                try:
                    zmq_pub.send(frame, zmq.NOBLOCK)
                except zmq.Again:
                    pass

    node = GpuLidarComposerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        composer.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if zmq_pub is not None:
            zmq_pub.close()
    return 0
