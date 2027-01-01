#!/usr/bin/env python3
"""GPU LiDAR rolling-shutter motion distortion, thermal drift, and noise composer.

Subscribes to high-rate Gazebo GPU LiDAR sub-sweeps (bridged from <sensor type="gpu_lidar"> on OGRE2)
and stitches consecutive angular sectors across each revolution period as the robot moves, producing:
  - True ego-motion rolling-shutter distortion (rotation + translation + moving objects on GPU).
  - Realistic bounded Ornstein-Uhlenbeck thermal range-bias drift, distance-dependent extra noise,
    heavy-tail range outliers, edge-veiling ghosts, and contiguous burst dropouts.
  - Exact per-beam timestamps (ROS 2 sensor_msgs/LaserScan time_increment + scan_time, and GZS1
    GZ_LIDAR_SCAN beam_time_offset_us + synchronized CLOCK_MONOTONIC scan_start_ns / scan_end_ns)
    so downstream motion deskewing flattens walls back to sub-centimeter residual.
  - Reusable 3D multi-ring PointCloud2 azimuth sector stitcher for 3D spinning GPU LiDARs.
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
import os
import struct
import sys
import time
from typing import Iterable, Optional, Sequence

import numpy as np

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from gpu_lidar_realism import (
    AsyncJsonlWriter,
    FiniteSpotEdgeState,
    GpuLidarGhostTracker,
    LidarGhostCommand,
    Pose2D,
    PoseHistory2D,
    RangeScatterHumpState,
    apply_edge_stray_pass,
    apply_finite_spot_edge_pass,
    apply_multipath_behind_pass,
    apply_range_scatter_hump_pass,
    evaluate_world_surface_texture_m,
    compute_bounded_crystal_phase_offset_ns,
    compute_jittered_period_ns,
    compute_physical_intensities,
    derive_sub_seed,
    evaluate_beam_bearing_bias_rad,
    parse_beam_bearing_bias_knots,
    parse_lidar_ghost_command,
    reproject_sector_beams_se2,
    sample_raw_with_jitter,
    wrap_pi,
)
from gzs1_wire import encode_lidar_scan, mono_ns

from gpu_lidar_composer_util import (
    ComposedScan,
    ComposerConfig,
    SimRateEstimator,
    _beam_in_view,
    _despike_gpu_seam_glitches,
    _despike_gpu_seam_glitches_sector,
    build_composer_arg_parser,
    build_ros_laserscan_fields,
    compute_midpoint_sectors,
    sanitize_sim_rate,
    scale_beam_offsets_us_for_host_clock,
    scale_scan_duration_ns_for_host_clock,
    step_ou_bias,
    stitch_3d_pointcloud_sectors,
)

_K_ROTOR_SEED_SALT = 0x524F544F


class RollingShutterLidarComposer:
    """Stateful rolling-shutter sector stitcher + thermal drift & artifact model."""

    def __init__(self, cfg: ComposerConfig) -> None:
        self.cfg = cfg
        self.rng = np.random.default_rng(int(cfg.seed) & 0xFFFFFFFF)
        self._rotor_rng = np.random.default_rng(derive_sub_seed(int(cfg.seed), _K_ROTOR_SEED_SALT))
        fov_span_deg = cfg.fov_max_deg - cfg.fov_min_deg
        fov_span_rad = math.radians(fov_span_deg)
        self.full_circle = abs(fov_span_deg) >= 359.5
        self.sweep_dir = -1 if cfg.sweep_direction < 0 else 1
        if (
            cfg.scan_start_device_deg is not None
            and math.isfinite(float(cfg.scan_start_device_deg))
            and 0.0 <= float(cfg.scan_start_device_deg) < 360.0
            and self.full_circle
            and self.sweep_dir < 0
        ):
            dev_deg = -(float(cfg.scan_start_device_deg) % 360.0)
            if dev_deg <= -180.0:
                dev_deg += 360.0
            if dev_deg > 180.0:
                dev_deg -= 360.0
            if abs(dev_deg) < 1e-12:
                dev_deg = 0.0
            self.angle_min_rad = math.radians(dev_deg)
        else:
            self.angle_min_rad = math.radians(cfg.fov_min_deg if self.sweep_dir > 0 else cfg.fov_max_deg)
        denom = cfg.num_beams if self.full_circle else max(1, cfg.num_beams - 1)
        self.angle_inc_rad = abs(fov_span_rad) / float(denom)
        self.scan_period_s = 1.0 / max(0.5, float(cfg.scan_rate_hz))
        self._nominal_period_ns = int(round(self.scan_period_s * 1e9))
        self._active_frac = 1.0 if self.full_circle else max(0.05, min(1.0, abs(fov_span_deg) / 360.0))
        self._current_period_ns = self._nominal_period_ns
        self._current_span_ns = self._compute_span_ns(self._current_period_ns)

        sub_per_rev = max(1, int(cfg.sub_sweeps_per_rev))
        if sub_per_rev == 1:
            self.active_captures = 1
            self.dead_skips = 0
            self.overlap_boundary = False
        elif self.full_circle:
            # Overlap the revolution boundary sample so span covers the full revolution period.
            self.active_captures = sub_per_rev + 1
            self.dead_skips = 0
            self.overlap_boundary = True
        else:
            active_intervals = max(1, int(round(sub_per_rev * self._active_frac)))
            self.active_captures = active_intervals + 1
            self.dead_skips = max(0, sub_per_rev - self.active_captures)
            self.overlap_boundary = False

        self.sectors = compute_midpoint_sectors(cfg.num_beams, self.active_captures)

        # Precompute device bearings (plus optional opt-in bearing non-uniformity distortion) and sim_view mask.
        self._bearing_bias_knots = parse_beam_bearing_bias_knots(cfg.beam_bearing_bias_deg)
        idx = np.arange(cfg.num_beams, dtype=np.float64)
        dev_bearings = self.angle_min_rad + idx * float(self.sweep_dir) * self.angle_inc_rad
        if cfg.bearing_scale_error != 0.0 or self._bearing_bias_knots[0].size > 0:
            distorted_dev = dev_bearings + evaluate_beam_bearing_bias_rad(
                dev_bearings, self.angle_min_rad, cfg.bearing_scale_error, self._bearing_bias_knots
            )
            self.phys_bearings = -distorted_dev if cfg.upside_down else distorted_dev
        else:
            self.phys_bearings = -dev_bearings if cfg.upside_down else dev_bearings
        self.in_view_mask = np.array(
            [_beam_in_view(float(b), cfg.sim_view_deg) for b in self.phys_bearings],
            dtype=bool,
        )

        # Cached mapping from raw GPU LaserScan geometry -> device beam index.
        self._cached_raw_key: Optional[tuple[int, float, float]] = None
        self._phys_lookup: Optional[np.ndarray] = None

        # Causal pose history (world_T_lidar = world_T_base * base_T_lidar) & ghost tracker.
        self.pose_history = PoseHistory2D(cfg.mount_x_m, cfg.mount_y_m, cfg.mount_yaw_rad)
        self.ghost_tracker = GpuLidarGhostTracker(
            num_beams=cfg.num_beams,
            angle_min_rad=self.angle_min_rad,
            angle_inc_rad=self.angle_inc_rad,
            sweep_dir=self.sweep_dir,
            upside_down=cfg.upside_down,
            min_range_m=cfg.min_range_m,
            max_range_m=cfg.max_range_m,
            in_view_mask=self.in_view_mask,
            seed=cfg.seed,
        )
        self._pending_ghost_cmds: list[LidarGhostCommand] = []
        self._ghost_writer: Optional[AsyncJsonlWriter] = (
            AsyncJsonlWriter(cfg.ghost_log_path) if cfg.ghost_log_path else None
        )
        self._scan_seq = 0
        self._range_hump_state = RangeScatterHumpState()
        self._edge_spot_state = FiniteSpotEdgeState()
        self._last_scan_pose: Optional[Pose2D] = None
        self._last_scan_pose_ns: int = -1

        # Active accumulation state.
        self._ranges = np.zeros(cfg.num_beams, dtype=np.float32)
        self._intensities = np.zeros(cfg.num_beams, dtype=np.float32)
        self._offsets_us = np.zeros(cfg.num_beams, dtype=np.int32)
        self._capture_idx = 0
        phase_ns = max(0, int(cfg.scan_phase_offset_ns))
        if phase_ns > 0 and sub_per_rev > 1:
            sub_period_ns = float(self._nominal_period_ns) / float(sub_per_rev)
            self._skip_rem = int(round(float(phase_ns) / max(1.0, sub_period_ns))) % sub_per_rev
        else:
            self._skip_rem = 0
        self._scan_start_ns = 0
        self._last_sim_ns = -1
        self._last_published_end_ns = -1
        self._used_continuous_reproj = False

        # Thermal range bias state & fault overrides.
        self.active_range_bias_m = 0.0
        self.fault_dropout_override = -1.0
        self.fault_silence = False
        self.fault_expire_sim_ns = 0
        self._pending_fault_dur_ns = 0

        self._current_phase_jitter_ns = 0
        self._next_phase_jitter_ns = 0

    def _compute_span_ns(self, rev_period_ns: int) -> int:
        n = self.cfg.num_beams
        if n <= 1 or rev_period_ns <= 0:
            return 0
        if self.full_circle:
            return int(round(float(n - 1) * float(rev_period_ns) / float(n)))
        return max(1000, int(round(float(rev_period_ns) * self._active_frac)))

    def _arm_next_revolution_timing(self) -> None:
        if self.cfg.period_jitter_std_s > 0.0:
            z = float(self._rotor_rng.standard_normal())
            if self.cfg.bounded_period_jitter:
                self._current_phase_jitter_ns = self._next_phase_jitter_ns
                self._next_phase_jitter_ns = compute_bounded_crystal_phase_offset_ns(
                    self._nominal_period_ns, self.cfg.period_jitter_std_s, z
                )
                self._current_period_ns = max(
                    1_000_000,
                    self._nominal_period_ns + self._next_phase_jitter_ns - self._current_phase_jitter_ns,
                )
            else:
                self._current_period_ns = compute_jittered_period_ns(
                    self._nominal_period_ns, self.cfg.period_jitter_std_s, z
                )
        else:
            self._current_phase_jitter_ns = 0
            self._next_phase_jitter_ns = 0
            self._current_period_ns = self._nominal_period_ns
        self._current_span_ns = self._compute_span_ns(self._current_period_ns)

    def close(self) -> None:
        if self._ghost_writer is not None:
            self._ghost_writer.close()
            self._ghost_writer = None

    def reset(self) -> None:
        self._capture_idx = 0
        self._skip_rem = 0
        self._scan_start_ns = 0
        self._last_sim_ns = -1
        self._last_published_end_ns = -1
        self._used_continuous_reproj = False
        self.active_range_bias_m = 0.0
        self.fault_dropout_override = -1.0
        self.fault_silence = False
        self.fault_expire_sim_ns = 0
        self._pending_fault_dur_ns = 0
        self._current_phase_jitter_ns = 0
        self._next_phase_jitter_ns = 0
        self._current_period_ns = self._nominal_period_ns
        self._current_span_ns = self._compute_span_ns(self._current_period_ns)
        self.pose_history.reset()
        self.ghost_tracker.reset()
        self._range_hump_state.reset()
        self._edge_spot_state.reset()
        self._last_scan_pose = None
        self._last_scan_pose_ns = -1
        self._pending_ghost_cmds.clear()
        self._ranges.fill(0.0)
        self._intensities.fill(0.0)
        self._offsets_us.fill(0)

    def ingest_pose(
        self,
        sim_ns: int,
        world_t_base_x_m: float,
        world_t_base_y_m: float,
        world_yaw_base_rad: float,
        base_vx_mps: float = 0.0,
        base_vy_mps: float = 0.0,
        base_wz_rad_s: float = 0.0,
    ) -> None:
        self.pose_history.ingest_base_pose(
            sim_ns,
            world_t_base_x_m,
            world_t_base_y_m,
            world_yaw_base_rad,
            base_vx_mps,
            base_vy_mps,
            base_wz_rad_s,
        )

    def enqueue_ghost_command(self, payload: str) -> bool:
        cmd, _ = parse_lidar_ghost_command(payload)
        if cmd is None:
            return False
        if cmd.target_sensor_id >= 0 and cmd.target_sensor_id != self.cfg.sensor_id:
            return True
        self._pending_ghost_cmds.append(cmd)
        return True

    def apply_fault_command(self, payload: str, sim_ns: int = 0) -> bool:
        parts = payload.strip().split()
        if len(parts) < 4:
            return False
        try:
            target_id = int(parts[0])
            dropout = float(parts[1])
            silence = int(parts[2]) != 0
            dur_s = float(parts[3])
        except ValueError:
            return False
        if not (math.isfinite(dropout) and math.isfinite(dur_s) and dur_s >= 0.0):
            return False
        if target_id >= 0 and target_id != self.cfg.sensor_id:
            return True
        self.fault_dropout_override = dropout
        self.fault_silence = silence
        if dur_s > 0.0:
            dur_ns = int(round(dur_s * 1e9))
            if sim_ns > 0:
                self.fault_expire_sim_ns = sim_ns + dur_ns
                self._pending_fault_dur_ns = 0
            else:
                self.fault_expire_sim_ns = 0
                self._pending_fault_dur_ns = dur_ns
        else:
            self.fault_expire_sim_ns = 0
            self._pending_fault_dur_ns = 0
        return True

    def _ensure_lookup(self, raw_len: int, raw_angle_min: float, raw_angle_inc: float) -> np.ndarray:
        key = (raw_len, round(raw_angle_min, 7), round(raw_angle_inc, 9))
        if self._cached_raw_key == key and self._phys_lookup is not None:
            return self._phys_lookup
        if raw_len <= 1 or abs(raw_angle_inc) < 1e-12:
            lookup = np.zeros(self.cfg.num_beams, dtype=np.int32)
        else:
            rel = self.phys_bearings - raw_angle_min
            if self.full_circle:
                rel = np.mod(rel, 2.0 * math.pi)
            j = np.rint(rel / raw_angle_inc).astype(np.int32)
            if self.full_circle:
                j = np.mod(j, raw_len)
            else:
                j = np.clip(j, 0, raw_len - 1)
            lookup = j
        self._cached_raw_key = key
        self._phys_lookup = lookup
        return lookup

    def _post_process_scan(
        self,
        ranges: np.ndarray,
        active_dropout: float,
        record_edge_veiling: bool = False,
        linear_speed_mps: float = 0.0,
        angular_speed_radps: float = 0.0,
        world_T_lidar: Optional[Pose2D] = None,
    ) -> tuple[np.ndarray, np.ndarray, list[tuple[int, float, float]]]:
        cfg = self.cfg
        out = ranges.astype(np.float64, copy=True)
        edge_veiling_hits: list[tuple[int, float, float]] = []

        # Advance slow thermal range-bias drift once per revolution.
        if cfg.range_bias_rw_std > 0.0:
            self.active_range_bias_m = step_ou_bias(
                self.active_range_bias_m,
                cfg.range_bias_rw_std,
                cfg.range_bias_corr_time_s,
                self.scan_period_s,
                float(self.rng.standard_normal()),
            )

        valid = np.isfinite(out) & (out >= cfg.min_range_m) & (out <= cfg.max_range_m) & self.in_view_mask
        out[~valid] = 0.0

        # Apply world-anchored C^1 spatial surface texture before per-scan white noise.
        if cfg.wall_texture_std_m > 0.0 and valid.any():
            pose_ref = world_T_lidar if world_T_lidar is not None else Pose2D(0.0, 0.0, 0.0)
            w_ang = pose_ref.yaw_rad + self.phys_bearings[valid]
            wx = pose_ref.x_m + out[valid] * np.cos(w_ang)
            wy = pose_ref.y_m + out[valid] * np.sin(w_ang)
            out[valid] += evaluate_world_surface_texture_m(
                wx, wy, cfg.wall_texture_std_m, cfg.wall_texture_corr_len_m, int(cfg.seed)
            )
            bad_tex = valid & ((out < cfg.min_range_m) | (out > cfg.max_range_m) | (~np.isfinite(out)))
            out[bad_tex] = 0.0
            valid &= ~bad_tex

        # Apply static + dynamic thermal range bias + shared per-sweep jitter and distance-proportional extra noise.
        sweep_jitter = (
            float(self.rng.standard_normal()) * cfg.range_sweep_jitter_std_m
            if cfg.range_sweep_jitter_std_m > 0.0
            else 0.0
        )
        total_bias = cfg.range_bias_m + self.active_range_bias_m + sweep_jitter
        if valid.any():
            if total_bias != 0.0:
                out[valid] += total_bias
            if not cfg.range_scatter_hump_enabled and cfg.range_noise_per_m > 0.0:
                sigma_extra = cfg.range_noise_per_m * out[valid]
                out[valid] += self.rng.standard_normal(int(valid.sum())) * sigma_extra
            bad = valid & ((out < cfg.min_range_m) | (out > cfg.max_range_m) | (~np.isfinite(out)))
            out[bad] = 0.0
            valid &= ~bad

        if cfg.range_scatter_hump_enabled and valid.any():
            apply_range_scatter_hump_pass(
                out,
                self._range_hump_state,
                self.rng,
                cfg.min_range_m,
                cfg.max_range_m,
                enabled=True,
                peak_std_m=cfg.range_scatter_hump_peak_std_m,
                peak_range_m=cfg.range_scatter_hump_peak_range_m,
                log_width=cfg.range_scatter_hump_log_width,
                floor_std_m=cfg.range_scatter_hump_floor_std_m,
                r2_coeff=cfg.range_scatter_hump_r2_coeff,
                patch_log_std=cfg.range_scatter_hump_patch_log_std,
                spatial_corr=cfg.range_scatter_hump_spatial_corr,
                linear_speed_mps=linear_speed_mps,
                angular_speed_radps=angular_speed_radps,
                dt_s=self.scan_period_s,
            )
            valid = out > 0.0

        # Uniform beam dropout (nominal or fault-injected) + realism baseline dropout pass.
        if active_dropout > 0.0 and valid.any():
            drop = valid & (self.rng.random(out.size) < active_dropout)
            out[drop] = 0.0
            valid &= ~drop
        if cfg.baseline_dropout_prob > 0.0 and valid.any():
            bdrop = valid & (self.rng.random(out.size) < cfg.baseline_dropout_prob)
            out[bdrop] = 0.0
            valid &= ~bdrop

        # Edge-veiling mixed pixels at sharp depth jumps (suppressed when finite-spot edge pass is active).
        if not cfg.edge_spot_enabled and cfg.edge_veiling_prob > 0.0 and out.size >= 2:
            orig = out.copy()
            n_b = orig.size
            valid_e = orig > 0.0
            far_l = np.zeros(n_b, dtype=np.float64)
            far_r = np.zeros(n_b, dtype=np.float64)
            cond_l = valid_e[1:] & valid_e[:-1] & ((orig[:-1] - orig[1:]) >= cfg.edge_jump_m)
            far_l[1:] = np.where(cond_l, orig[:-1], 0.0)
            cond_r = valid_e[:-1] & valid_e[1:] & ((orig[1:] - orig[:-1]) >= cfg.edge_jump_m)
            far_r[:-1] = np.where(cond_r, orig[1:], 0.0)
            best_far = np.maximum(far_l, far_r)
            cand_idx = np.nonzero(best_far > 0.0)[0]
            if cand_idx.size > 0:
                hit_idx = cand_idx[self.rng.random(cand_idx.size) < cfg.edge_veiling_prob]
                if hit_idx.size > 0:
                    fracs = 0.15 + 0.55 * self.rng.random(hit_idx.size)
                    r_hit = orig[hit_idx]
                    mixed = r_hit + fracs * (best_far[hit_idx] - r_hit)
                    ok = (mixed >= cfg.min_range_m) & (mixed <= cfg.max_range_m)
                    if cfg.stray_min_range_m > 0.0:
                        ok &= mixed >= cfg.stray_min_range_m
                    ok_idx = hit_idx[ok]
                    ok_mixed = mixed[ok]
                    out[ok_idx] = ok_mixed
                    if record_edge_veiling and ok_idx.size > 0:
                        ok_orig = r_hit[ok]
                        for bi, ro, rm in zip(ok_idx.tolist(), ok_orig.tolist(), ok_mixed.tolist()):
                            edge_veiling_hits.append((bi, float(ro), float(rm)))

        # Near-edge stray perturbations (suppressed when finite-spot edge pass is active).
        if not cfg.edge_spot_enabled and cfg.edge_stray_prob > 0.0 and out.size >= 2:
            apply_edge_stray_pass(
                out,
                cfg.min_range_m,
                cfg.max_range_m,
                cfg.edge_stray_prob,
                cfg.edge_stray_jump_m,
                cfg.edge_stray_offset_min_m,
                cfg.edge_stray_offset_max_m,
                self.rng,
                stray_min_range_m=cfg.stray_min_range_m,
            )

        # Finite-spot edge artifacts (matching SweptLidarNoiseModel::applyFiniteSpotEdgePass).
        if cfg.edge_spot_enabled and out.size >= 2:
            apply_finite_spot_edge_pass(
                out,
                self.angle_inc_rad,
                self._edge_spot_state,
                self.rng,
                cfg.min_range_m,
                cfg.max_range_m,
                edge_spot_enabled=True,
                edge_spot_half_div_rad=cfg.edge_spot_half_div_rad,
                edge_spot_half_aperture_m=cfg.edge_spot_half_aperture_m,
                edge_spot_jump_m=cfg.edge_spot_jump_m,
                edge_spot_u_cutoff=cfg.edge_spot_u_cutoff,
                edge_spot_peak_prob=cfg.edge_spot_peak_prob,
                edge_spot_sigma_u=cfg.edge_spot_sigma_u,
                edge_spot_temporal_corr=cfg.edge_spot_temporal_corr,
                edge_spot_val_temporal_corr=cfg.edge_spot_val_temporal_corr,
                edge_spot_spatial_val_corr=cfg.edge_spot_spatial_val_corr,
                edge_spot_short_prob_near=cfg.edge_spot_short_prob_near,
                edge_spot_short_decay_r_m=cfg.edge_spot_short_decay_r_m,
                edge_spot_short_walk_min_m=cfg.edge_spot_short_walk_min_m,
                edge_spot_short_walk_max_m=cfg.edge_spot_short_walk_max_m,
                edge_spot_refl_log_mean=cfg.edge_spot_refl_log_mean,
                edge_spot_refl_log_std=cfg.edge_spot_refl_log_std,
                edge_spot_short_motion_v_mps=cfg.edge_spot_short_motion_v_mps,
                edge_spot_short_motion_w_radps=cfg.edge_spot_short_motion_w_radps,
                edge_spot_stationary_prob_scale=cfg.edge_spot_stationary_prob_scale,
                edge_spot_beam_corr=cfg.edge_spot_beam_corr,
                edge_spot_val_beam_corr=cfg.edge_spot_val_beam_corr,
                edge_spot_beam_corr_ratio_mid=cfg.edge_spot_beam_corr_ratio_mid,
                edge_spot_beam_corr_ratio_width=cfg.edge_spot_beam_corr_ratio_width,
                edge_spot_range_power=cfg.edge_spot_range_power,
                edge_spot_short_step_peak_m=cfg.edge_spot_short_step_peak_m,
                edge_spot_short_step_sigma_m=cfg.edge_spot_short_step_sigma_m,
                linear_speed_mps=linear_speed_mps,
                angular_speed_radps=angular_speed_radps,
            )

        # Grazing-angle incidence scatter & dropout (matching SweptLidarNoiseModel::applyGrazingAndClutterPass).
        if (cfg.grazing_noise_scale_m > 0.0 or cfg.grazing_dropout_prob > 0.0) and out.size >= 2:
            dtheta = max(abs(self.angle_inc_rad), 1e-9)
            orig = out.copy()
            valid_g = orig > 0.0
            dr_left = np.full(out.size, np.inf, dtype=np.float64)
            dr_right = np.full(out.size, np.inf, dtype=np.float64)
            dl = np.abs(orig[1:] - orig[:-1])
            ok_pair = valid_g[1:] & valid_g[:-1] & (dl < cfg.edge_jump_m)
            dr_left[1:] = np.where(ok_pair, dl, np.inf)
            dr_right[:-1] = np.where(ok_pair, dl, np.inf)
            best_dr = np.minimum(dr_left, dr_right)
            has_nb = valid_g & np.isfinite(best_dr)
            tan_inc = np.zeros(out.size, dtype=np.float64)
            tan_inc[has_nb] = best_dr[has_nb] / np.maximum(orig[has_nb] * dtheta, 1e-4)
            excess = np.clip(tan_inc - cfg.grazing_grad_threshold, 0.0, 10.0)
            trig = has_nb & (excess > 0.0)
            if np.any(trig):
                if cfg.grazing_dropout_prob > 0.0:
                    drop_p = np.clip(cfg.grazing_dropout_prob * np.minimum(1.0, excess * 0.5), 0.0, 1.0)
                    g_drop = trig & (self.rng.random(out.size) < drop_p)
                    out[g_drop] = 0.0
                    trig &= ~g_drop
                if cfg.grazing_noise_scale_m > 0.0 and np.any(trig):
                    idx_t = np.nonzero(trig)[0]
                    noisy = out[idx_t] + cfg.grazing_noise_scale_m * excess[idx_t] * self.rng.standard_normal(idx_t.size)
                    keep = np.isfinite(noisy) & (noisy >= cfg.min_range_m) & (noisy <= cfg.max_range_m)
                    out[idx_t] = np.where(keep, noisy, 0.0)

        # Optional stray near-field clutter / dust / multipath hits.
        if cfg.stray_clutter_prob > 0.0:
            c_lo = max(cfg.min_range_m, cfg.stray_clutter_min_range_m)
            c_hi = min(cfg.max_range_m, cfg.stray_clutter_max_range_m)
            if c_hi > c_lo:
                c_mask = self.rng.random(out.size) < cfg.stray_clutter_prob
                if np.any(c_mask):
                    c_idx = np.nonzero(c_mask)[0]
                    c_r = self.rng.uniform(c_lo, c_hi, size=c_idx.size)
                    take = (out[c_idx] <= 0.0) | (c_r < out[c_idx])
                    out[c_idx] = np.where(take, c_r, out[c_idx])

        # Heavy-tail range outliers and contiguous burst dropouts (SICK TiM571 class).
        if cfg.burst_dropout_prob > 0.0 or (cfg.heavy_tail_prob > 0.0 and cfg.heavy_tail_std_m > 0.0):
            valid_bh = out > 0.0
            if cfg.burst_dropout_prob > 0.0 and valid_bh.any():
                max_len = max(1, int(cfg.burst_dropout_max_len))
                burst_starts = np.nonzero(valid_bh & (self.rng.random(out.size) < cfg.burst_dropout_prob))[0]
                if burst_starts.size > 0:
                    blens = self.rng.integers(1, max_len + 1, size=burst_starts.size)
                    cur_end = -1
                    for start, blen in zip(burst_starts.tolist(), blens.tolist()):
                        if start < cur_end:
                            continue
                        end = min(out.size, start + blen)
                        out[start:end] = 0.0
                        valid_bh[start:end] = False
                        cur_end = end
            if cfg.heavy_tail_prob > 0.0 and cfg.heavy_tail_std_m > 0.0 and valid_bh.any():
                ht_idx = np.nonzero(valid_bh & (self.rng.random(out.size) < cfg.heavy_tail_prob))[0]
                if ht_idx.size > 0:
                    r_ht = out[ht_idx]
                    s0 = cfg.range_noise_std_m
                    s1 = cfg.range_noise_per_m * r_ht
                    base_var = s0 * s0 + s1 * s1
                    ht_var = cfg.heavy_tail_std_m * cfg.heavy_tail_std_m
                    extra_var = ht_var - base_var
                    extra_std = np.where(extra_var > 0.0, np.sqrt(np.maximum(extra_var, 0.0)), cfg.heavy_tail_std_m)
                    pert = r_ht + extra_std * self.rng.standard_normal(ht_idx.size)
                    keep = (pert >= cfg.min_range_m) & (pert <= cfg.max_range_m)
                    out[ht_idx] = np.where(keep, pert, 0.0)

        out_f32 = out.astype(np.float32)
        intens = compute_physical_intensities(
            out_f32,
            self.angle_inc_rad,
            cfg.edge_jump_m,
            cfg.normal_intensity,
            cfg.physical_intensity_scaling,
            cfg.intensity_cos_floor,
            cfg.intensity_range_atten_k,
        )
        if cfg.multipath_behind_prob > 0.0:
            apply_multipath_behind_pass(
                out_f32,
                intens,
                cfg.min_range_m,
                cfg.max_range_m,
                cfg.multipath_behind_prob,
                cfg.multipath_behind_min_m,
                cfg.multipath_behind_max_m,
                cfg.multipath_intensity_scale,
                cfg.normal_intensity,
                self.rng,
                stray_min_range_m=cfg.stray_min_range_m,
            )
        return out_f32, intens, edge_veiling_hits

    def _fill_sector(
        self,
        sector_idx: int,
        sim_ns: int,
        raw_arr: np.ndarray,
        raw_angle_min: float,
        raw_angle_inc: float,
        lookup: np.ndarray,
    ) -> None:
        i0, i1 = self.sectors[sector_idx]
        if i1 <= i0:
            return
        n = self.cfg.num_beams
        used_cont = False
        if self.active_captures > 1 and len(self.pose_history) > 0 and self._current_span_ns > 0 and n > 1:
            denom = float(max(1, n - 1))
            beam_idx = np.arange(i0, i1, dtype=np.float64)
            beam_off_ns = np.rint(beam_idx * float(self._current_span_ns) / denom).astype(np.int64)
            beam_t_ns = self._scan_start_ns + beam_off_ns
            world_T_lidar_tm = self.pose_history.sample_world_T_lidar(sim_ns)
            batch_ti = self.pose_history.sample_batch_world_T_lidar(beam_t_ns) if world_T_lidar_tm is not None else None
            if world_T_lidar_tm is not None and batch_ti is not None:
                wx_ti, wy_ti, wyaw_ti = batch_ti
                self._ranges[i0:i1] = reproject_sector_beams_se2(
                    raw_arr,
                    raw_angle_min,
                    raw_angle_inc,
                    self.full_circle,
                    self.phys_bearings[i0:i1],
                    world_T_lidar_tm,
                    wx_ti,
                    wy_ti,
                    wyaw_ti,
                    self.cfg.min_range_m,
                    self.cfg.max_range_m,
                    self.cfg.edge_jump_m,
                    self.cfg.beam_angle_jitter_rad,
                    self.rng,
                )
                self._offsets_us[i0:i1] = np.maximum(0, beam_off_ns // 1000).astype(np.int32)
                self._used_continuous_reproj = True
                used_cont = True
        if not used_cont:
            offset_us = 0 if self.active_captures == 1 else int((sim_ns - self._scan_start_ns) // 1000)
            if self.cfg.beam_angle_jitter_rad > 0.0:
                self._ranges[i0:i1] = sample_raw_with_jitter(
                    raw_arr,
                    raw_angle_min,
                    raw_angle_inc,
                    self.full_circle,
                    self.phys_bearings[i0:i1],
                    self.cfg.beam_angle_jitter_rad,
                    self.rng,
                )
            else:
                self._ranges[i0:i1] = raw_arr[lookup[i0:i1]]
            self._offsets_us[i0:i1] = offset_us

    def ingest_subscan(
        self,
        sim_ns: int,
        raw_ranges: Sequence[float] | np.ndarray,
        raw_angle_min: float,
        raw_angle_inc: float,
    ) -> Optional[ComposedScan]:
        """Ingest one GPU LiDAR sub-scan; returns a ComposedScan once a full sweep completes."""
        if sim_ns < 0:
            return None
        if self._last_sim_ns >= 0 and sim_ns < self._last_sim_ns:
            self.reset()
        self._last_sim_ns = sim_ns

        if self._pending_fault_dur_ns > 0:
            self.fault_expire_sim_ns = sim_ns + self._pending_fault_dur_ns
            self._pending_fault_dur_ns = 0

        if self.fault_expire_sim_ns > 0 and sim_ns >= self.fault_expire_sim_ns:
            self.fault_dropout_override = -1.0
            self.fault_silence = False
            self.fault_expire_sim_ns = 0

        if self._skip_rem > 0:
            self._skip_rem -= 1
            return None

        raw_in = np.asarray(raw_ranges, dtype=np.float32)
        lookup = self._ensure_lookup(raw_in.size, raw_angle_min, raw_angle_inc)
        s0, s1 = self.sectors[self._capture_idx]
        raw_arr = _despike_gpu_seam_glitches_sector(raw_in, lookup[s0:s1], self.full_circle)

        if self._capture_idx == 0:
            self._scan_start_ns = sim_ns
            self._used_continuous_reproj = False
            self._arm_next_revolution_timing()

        self._fill_sector(self._capture_idx, sim_ns, raw_arr, raw_angle_min, raw_angle_inc, lookup)

        self._capture_idx += 1
        if self._capture_idx < self.active_captures:
            return None

        # Revolution complete.
        scan_start_ns = self._scan_start_ns + (self._current_phase_jitter_ns if self.cfg.bounded_period_jitter else 0)
        if self._used_continuous_reproj and self._current_span_ns > 0:
            scan_end_ns = scan_start_ns + self._current_span_ns
            rev_period_s = float(self._current_period_ns) * 1e-9
        else:
            raw_dur_ns = max(0, sim_ns - self._scan_start_ns)
            if self.cfg.period_jitter_std_s > 0.0 and self._nominal_period_ns > 0:
                if self.cfg.bounded_period_jitter:
                    scan_end_ns = max(scan_start_ns + 1000, sim_ns + self._next_phase_jitter_ns)
                else:
                    delta_ns = self._current_period_ns - self._nominal_period_ns
                    scan_end_ns = max(scan_start_ns + 1000, sim_ns + delta_ns)
                rev_period_s = float(self._current_period_ns) * 1e-9
            else:
                scan_end_ns = sim_ns
                rev_period_s = self.scan_period_s
        if self._last_published_end_ns > 0 and scan_end_ns <= self._last_published_end_ns:
            scan_end_ns = self._last_published_end_ns + 1000
        self._last_published_end_ns = scan_end_ns
        raw_completed = self._ranges.copy()
        offsets_completed = self._offsets_us.copy()

        if self.overlap_boundary:
            # Reuse this capture as sector 0 of the next revolution (zero-gap 360-deg stitching).
            self._scan_start_ns = sim_ns
            self._used_continuous_reproj = False
            self._arm_next_revolution_timing()
            s0_next, s1_next = self.sectors[0]
            raw_next = _despike_gpu_seam_glitches_sector(raw_in, lookup[s0_next:s1_next], self.full_circle)
            self._fill_sector(0, sim_ns, raw_next, raw_angle_min, raw_angle_inc, lookup)
            self._capture_idx = 1
        else:
            self._capture_idx = 0
            self._skip_rem = self.dead_skips

        if self.fault_silence:
            return None

        active_dropout = self.fault_dropout_override if self.fault_dropout_override >= 0.0 else self.cfg.dropout_prob
        record_events = self._ghost_writer is not None
        world_T_end = self.pose_history.sample_world_T_lidar(scan_end_ns) or self.pose_history.latest_world_T_lidar()
        scan_linear_speed_mps = 0.0
        scan_angular_speed_radps = 0.0
        if world_T_end is not None:
            if self._last_scan_pose is not None and scan_end_ns > self._last_scan_pose_ns:
                dt_s = float(scan_end_ns - self._last_scan_pose_ns) * 1e-9
                if 1e-4 < dt_s < 5.0:
                    dx = world_T_end.x_m - self._last_scan_pose.x_m
                    dy = world_T_end.y_m - self._last_scan_pose.y_m
                    dyaw = wrap_pi(world_T_end.yaw_rad - self._last_scan_pose.yaw_rad)
                    scan_linear_speed_mps = math.hypot(dx, dy) / dt_s
                    scan_angular_speed_radps = abs(dyaw) / dt_s
            self._last_scan_pose = world_T_end
            self._last_scan_pose_ns = scan_end_ns

        ranges_out, intensities_out, edge_veiling_hits = self._post_process_scan(
            raw_completed,
            active_dropout,
            record_edge_veiling=record_events,
            linear_speed_mps=scan_linear_speed_mps,
            angular_speed_radps=scan_angular_speed_radps,
            world_T_lidar=world_T_end,
        )

        self._scan_seq += 1
        cmds_now = self._pending_ghost_cmds
        self._pending_ghost_cmds = []
        event_lines: list[str] = []
        if record_events and edge_veiling_hits:
            pose_ref = world_T_end if world_T_end is not None else Pose2D(0.0, 0.0, 0.0)
            for beam_idx, orig_r, mixed_r in edge_veiling_hits:
                dev_ang = self.angle_min_rad + float(beam_idx) * float(self.sweep_dir) * self.angle_inc_rad
                phys_ang = -dev_ang if self.cfg.upside_down else dev_ang
                w_ang = pose_ref.yaw_rad + phys_ang
                wx = pose_ref.x_m + mixed_r * math.cos(w_ang)
                wy = pose_ref.y_m + mixed_r * math.sin(w_ang)
                event_lines.append(
                    json.dumps(
                        {
                            "sim_ns": int(scan_end_ns),
                            "scan_seq": int(self._scan_seq),
                            "sensor_id": int(self.cfg.sensor_id),
                            "link_name": self.cfg.frame_id,
                            "kind": "edge_veiling",
                            "tag": "edge_veiling",
                            "ghost_id": 0,
                            "sweep_k": 1,
                            "lifetime_sweeps": 1,
                            "beam_idx": int(beam_idx),
                            "bearing_sensor_rad": round(dev_ang, 6),
                            "range_m": round(mixed_r, 4),
                            "true_range_m": round(orig_r, 4),
                            "intensity": round(float(intensities_out[beam_idx]), 1),
                            "world_x_m": round(wx, 4),
                            "world_y_m": round(wy, 4),
                            "lidar_world_x_m": round(pose_ref.x_m, 4),
                            "lidar_world_y_m": round(pose_ref.y_m, 4),
                            "lidar_world_yaw_rad": round(pose_ref.yaw_rad, 6),
                        },
                        separators=(",", ":"),
                    )
                    + "\n"
                )
        ghost_lines = self.ghost_tracker.step_scan(
            rate_per_scan=self.cfg.lone_ghost_rate_per_scan,
            min_range_m=self.cfg.lone_ghost_min_range_m,
            max_range_m=self.cfg.lone_ghost_max_range_m,
            min_bearing_deg=self.cfg.lone_ghost_min_bearing_deg,
            max_bearing_deg=self.cfg.lone_ghost_max_bearing_deg,
            min_sweeps=self.cfg.lone_ghost_min_sweeps,
            max_sweeps=self.cfg.lone_ghost_max_sweeps,
            open_clearance_m=self.cfg.lone_ghost_open_clearance_m,
            default_intensity=self.cfg.lone_ghost_intensity,
            default_world_anchored=self.cfg.lone_ghost_world_anchored,
            world_T_lidar=world_T_end,
            sim_ns=scan_end_ns,
            scan_seq=self._scan_seq,
            sensor_id=self.cfg.sensor_id,
            link_name=self.cfg.frame_id,
            pending_cmds=cmds_now,
            ranges_f32=ranges_out,
            intensities_f32=intensities_out,
            record_events=record_events,
        )
        if ghost_lines:
            event_lines.extend(ghost_lines)
        if self._ghost_writer is not None and event_lines:
            self._ghost_writer.write_lines(event_lines)

        # Enforce strict range > 0 <=> intensity > 0 invariant.
        intensities_out = np.where(ranges_out > 0.0, np.maximum(intensities_out, 1.0), 0.0).astype(np.float32)

        return ComposedScan(
            sensor_id=self.cfg.sensor_id,
            frame_id=self.cfg.frame_id,
            sim_start_ns=scan_start_ns,
            sim_end_ns=scan_end_ns,
            angle_min_rad=self.angle_min_rad,
            angle_increment_rad=self.angle_inc_rad,
            sweep_direction=self.sweep_dir,
            range_min_m=self.cfg.min_range_m,
            range_max_m=self.cfg.max_range_m,
            scan_period_s=rev_period_s,
            ranges_m=ranges_out,
            intensities=intensities_out,
            offsets_us=offsets_completed,
            active_range_bias_m=self.active_range_bias_m,
        )




from gpu_lidar_composer_node import run_ros2_node


def _run_ros2_node(args: argparse.Namespace) -> int:
    return run_ros2_node(args, RollingShutterLidarComposer)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_composer_arg_parser(__doc__).parse_args(argv)
    return _run_ros2_node(args)


if __name__ == "__main__":
    sys.exit(main())
