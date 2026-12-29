#!/usr/bin/env python3
"""Parity contract comparing SLAM and start-up localization settings in simulator
profiles against each real robot's profile in agent_drive/config/<Robot>/main.yaml.

Fails by exact key name on any missing, mismatched, or undocumented extra SLAM or
start-up localization setting. Settings that must intentionally differ in Gazebo
live in one short SIMULATOR_EXCEPTIONS table, each with its concrete reason.
"""
from __future__ import annotations

import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest
from typing import Any

import yaml

SIM_ROOT = Path(__file__).resolve().parents[3]
ADAPTER_DIR = SIM_ROOT / "adapters" / "agent_drive"
ADAPTER_CONFIG_DIR = ADAPTER_DIR / "config"
STAGE_SCRIPT = ADAPTER_DIR / "scripts" / "stage_robot_profile.py"

# Enforced direct simulator-profile -> real agent_drive profile pairs.
ENFORCED_PROFILES: dict[str, str] = {
    "smart_cart": "config/Smart-Cart",
    "smart_cart2": "config/Smart-Cart",
    "smart_cart3": "config/Smart-Cart",
    "ulamr_a600_vesc": "config/ULAMR-A600-VESC",
    "tb3_pi_omx": "config/TurtleBot3-OMX",
    "tb3_pi_omx_surge": "config/TurtleBot3-OMX",
    "tb3_pi_so101": "config/TurtleBot3-SO101",
    "tb3_burger_omx": "config/TurtleBot3-Burger-OMX",
    "leadshine1": "config/leadshine1",
    "slam_only_leadshine1": "config/leadshine1",
    "slam_only_leadshine2": "config/leadshine2",
    "slam_only_leadshine3": "config/leadshine3",
    "moons": "config/moons",
}

# Enforced base_profile-staged simulator robots -> real agent_drive profile pairs.
ENFORCED_STAGED_PROFILES: dict[str, str] = {
    "leadshine2": "config/leadshine2",
    "leadshine3": "config/leadshine3",
}

# Settings that intentionally differ in the simulator, each with its reason.
# Keyed by (sim_profile, setting_name) -> reason string.
SIMULATOR_EXCEPTIONS: dict[tuple[str, str], str] = {
    (
        "ulamr_a600_vesc",
        "deskew_imu_time_offset_s",
    ): "Gazebo WT901 IMU stamps with stamp_latency_s=0.011 s (models/common/wt901_imu.urdf.xacro); real ULAMR-A600-VESC/main.yaml omits it.",
    (
        "tb3_pi_omx",
        "deskew_imu_time_offset_s",
    ): "Gazebo OpenCR ICM-20648 IMU stamps with stamp_latency_s=0.010 s (models/common/opencr_imu.urdf.xacro); real TurtleBot3-OMX/main.yaml omits it.",
    (
        "tb3_pi_omx_surge",
        "deskew_imu_time_offset_s",
    ): "Gazebo OpenCR ICM-20648 IMU stamps with stamp_latency_s=0.010 s (models/common/opencr_imu.urdf.xacro); real TurtleBot3-OMX/main.yaml omits it.",
    (
        "tb3_pi_so101",
        "deskew_imu_time_offset_s",
    ): "Gazebo OpenCR ICM-20648 IMU stamps with stamp_latency_s=0.010 s (models/common/opencr_imu.urdf.xacro); real TurtleBot3-SO101/main.yaml omits it.",
    (
        "tb3_burger_omx",
        "deskew_imu_time_offset_s",
    ): "Gazebo OpenCR ICM-20648 IMU stamps with stamp_latency_s=0.010 s (models/common/opencr_imu.urdf.xacro); real TurtleBot3-Burger-OMX/main.yaml omits it.",
    (
        "leadshine1",
        "deskew_imu_time_offset_s",
    ): "Gazebo Yost IMU stamps with stamp_latency_s=0.011 s (adapters/agent_drive/robots/leadshine1.robot.yaml); real config/leadshine1/main.yaml omits it.",
    (
        "leadshine2",
        "deskew_imu_time_offset_s",
    ): "Gazebo Yost IMU stamps with stamp_latency_s=0.011 s (adapters/agent_drive/robots/leadshine2.robot.yaml); real config/leadshine2/main.yaml omits it.",
    (
        "leadshine3",
        "deskew_imu_time_offset_s",
    ): "Gazebo Yost IMU stamps with stamp_latency_s=0.011 s (adapters/agent_drive/robots/leadshine3.robot.yaml); real config/leadshine3/main.yaml omits it.",
    (
        "slam_only_leadshine1",
        "deskew_imu_time_offset_s",
    ): "Gazebo Yost IMU stamps with stamp_latency_s=0.011 s (adapters/agent_drive/robots/leadshine1.robot.yaml); real config/leadshine1/main.yaml omits it.",
    (
        "slam_only_leadshine2",
        "deskew_imu_time_offset_s",
    ): "Gazebo Yost IMU stamps with stamp_latency_s=0.011 s (adapters/agent_drive/robots/leadshine2.robot.yaml); real config/leadshine2/main.yaml omits it.",
    (
        "slam_only_leadshine3",
        "deskew_imu_time_offset_s",
    ): "Gazebo Yost IMU stamps with stamp_latency_s=0.011 s (adapters/agent_drive/robots/leadshine3.robot.yaml); real config/leadshine3/main.yaml omits it.",
}

# Authoritative SLAM and start-up localization keys (supplemented dynamically from
# agent_drive's C++ registry headers/whitelist when present).
BASE_SLAM_AND_STARTUP_KEYS: frozenset[str] = frozenset(
    {
        # Voxel pyramid, feature extraction, and range gates
        "min_range_m",
        "max_range_m",
        "resolutions",
        "data_std_multipliers",
        "minimum_number_of_points",
        "min_pts_near_dist",
        "min_pts_far_dist",
        "planarity_threshold",
        "p2p_threshold_ratio",
        "knn_max_radius",
        "knn_max_radius_mm",
        "alpha",
        # Correspondence, match gates, and IRLS
        "min_scan_feature_count",
        "min_bm1_feature_count",
        "min_reciprocal_match_count",
        "min_bm1_reciprocal_count",
        "min_post_filter_match_count",
        "min_post_filter_bm1_count",
        "use_cauchy_on_tight_passes",
        "cauchy_start_pass_idx",
        "num_icp_loop",
        "irls_robust_reweight",
        "irls_robust_min_keep_frac",
        # Residual weights, motion prior, solver
        "weight_prev_p2p",
        "weight_odom_theta",
        "weight_odom_translation",
        "weight_prior_boost",
        "adaptive_prior_boost_enabled",
        "adaptive_match_ref",
        "max_effective_prior_boost",
        "motion_prior_enabled",
        "motion_prior_sigma_lon_a",
        "motion_prior_sigma_lon_b",
        "motion_prior_sigma_lat_a",
        "motion_prior_sigma_lat_b",
        "motion_prior_sigma_theta_a",
        "motion_prior_sigma_theta_b",
        "motion_prior_huber_sigma",
        "motion_prior_weight",
        "ceres_num_threads",
        # Pose filter and ESKF
        "apply_filter",
        "filter_window_size",
        "filter_mode",
        "fir_coeffs",
        "iir_alpha",
        "eskf_q_trans_std",
        "eskf_q_rot_std",
        "eskf_r_trans_std",
        "eskf_r_rot_std",
        "eskf_identity_q_inflate",
        "eskf_q_trans_still_std",
        "eskf_still_speed_thresh_m_s",
        "eskf_still_anchor_slip_m_per_rad",
        "eskf_still_anchor_r0_std",
        "eskf_icp_covariance",
        "eskf_icp_cov_floor_trans_std",
        "eskf_icp_cov_floor_rot_std",
        "eskf_gate_mode",
        "eskf_gate_window_frames",
        "eskf_gate_net_thresh_m",
        "eskf_gate_window2_frames",
        "eskf_gate_net2_thresh_m",
        "eskf_q_mode",
        "eskf_q_trans_alpha",
        "eskf_q_trans_beta",
        "eskf_q_rot_alpha",
        "eskf_q_rot_beta",
        "eskf_icp_reject_reseed_frames",
        # Odometry, IMU yaw, FUSE guard, deskew, dual-lidar merge
        "odom_mode",
        "odom_invert",
        "imu_yaw_source",
        "imu_yaw_gyro_axis",
        "imu_yaw_gyro_invert",
        "fuse_guard_mode",
        "fuse_imu_wheel_max_disagree_deg",
        "fuse_reset_imu_on_disagree",
        "fuse_dead_imu_ratio",
        "fuse_dead_imu_min_wheel_deg",
        "fuse_dead_imu_runaway_ratio",
        "fuse_imu_max_yaw_step_deg",
        "fuse_onchip_gyro_max_disagree_deg_s",
        "fuse_dead_imu_wheel_skew_deg_per_mps",
        "deskew_mode",
        "deskew_guard_ratio_tol",
        "deskew_guard_min_yaw_deg",
        "deskew_guard_abs_max_sweep_deg",
        "deskew_max_gap_s",
        "deskew_bunched_gap_ratio",
        "deskew_imu_time_offset_s",
        "deskew_translation",
        "slam_use_secondaries",
        "slam_secondary_consume_once",
        "secondary_scan_stale_threshold_ms",
        "slam_primary_range_source",
        "slam_secondary_pairing",
        "beam_bearing_correction_enabled",
        # Catastrophic-frame guard, kinematic guard, drift & tracking loss
        "catastrophic_frame_guard_enabled",
        "catastrophic_max_v_m_s",
        "catastrophic_max_w_rad_s",
        "catastrophic_nominal_frame_dt_s",
        "catastrophic_release_fit_inlier_m",
        "kinematic_guard_enabled",
        "kinematic_guard_lateral_m_s",
        "kinematic_guard_lateral_m_per_rad",
        "kinematic_guard_lateral_slip",
        "kinematic_guard_forward_m_s",
        "kinematic_guard_forward_slip",
        "kinematic_guard_yaw_rad_s",
        "kinematic_guard_yaw_slip",
        "kinematic_guard_track_radius_m",
        "kinematic_guard_track_per_m",
        "kinematic_guard_settle_frames",
        "kinematic_guard_release_frames",
        "kinematic_guard_release_min_matches",
        "kinematic_guard_release_min_fit",
        "kinematic_guard_release_min_gain",
        "kinematic_guard_release_max_angle_deg",
        "kinematic_guard_standing",
        "kinematic_guard_standing_scan_m",
        "drift_detect_enabled",
        "drift_reloc_enabled",
        "drift_fitness_thresh_m",
        "drift_fitness_frames",
        "drift_fitness_subsample",
        "drift_shift_gain",
        "drift_statistic",
        "tracking_loss",
        "tracking_loss_fit_inlier_m",
        "tracking_loss_lost_fit",
        "tracking_loss_good_fit",
        "tracking_loss_expected_range_m",
        "tracking_loss_expected_min",
        "tracking_loss_lost_seen",
        "tracking_loss_good_seen",
        "tracking_loss_lost_frames",
        "tracking_loss_turn_rate_rad_s",
        "tracking_loss_grace_s",
        "tracking_loss_grace_m",
        "tracking_loss_dead_reckon_m",
        "tracking_loss_dead_reckon_turn_deg",
        "tracking_loss_poor_limit_s",
        "tracking_loss_poor_limit_seen",
        "tracking_loss_fair_limit_s",
        "tracking_loss_clear_frames",
        "tracking_loss_camera_check",
        "tracking_loss_camera_min_predicted",
        "tracking_local_reanchor",
        "tracking_local_reanchor_window_m",
        "tracking_local_reanchor_window_deg",
        "tracking_local_reanchor_min_fit",
        "tracking_local_reanchor_min_gain",
        # Start-up localization & recovery explore
        "auto_start_slam",
        "mapping_mode",
        "start_from_last_pose",
        "place_recog",
        "startup_search_at_rest_seen",
        "startup_search_min_score",
        "startup_search_min_inliers",
        "startup_search_hint_rule",
        "startup_search_blob_reflection_ratio",
        "recovery_explore",
        "recovery_explore_max_moves",
        "recovery_explore_speed_m_s",
        "recovery_explore_clearance_m",
        "recovery_explore_blind_turn",
        "recovery_explore_sweep",
        "recovery_explore_max_time_s",
        "recovery_explore_abort_s",
        "recovery_explore_strong_turn_seen",
        "recovery_explore_strong_rest_seen",
        "recovery_explore_strong_rest_fit",
        "recovery_explore_retry_s",
        "recovery_explore_sweep_peaks",
        "recovery_explore_sweep_early_deg",
    }
)


def resolve_agent_drive_root() -> Path:
    env_root = os.environ.get("AGENT_DRIVE_ROOT", "").strip()
    candidates = []
    if env_root:
        candidates.append(Path(env_root))
    candidates.append(SIM_ROOT.parent / "agent_drive")
    candidates.extend(p / "agent_drive" for p in SIM_ROOT.parents[:4])
    candidates.append(Path("/root/workspace/agent_drive"))
    for cand in candidates:
        if (cand / "config" / "Smart-Cart" / "main.yaml").is_file():
            return cand
    raise RuntimeError(
        "agent_drive checkout not found; set AGENT_DRIVE_ROOT to a checkout containing config/Smart-Cart/main.yaml"
    )


def discover_slam_and_startup_keys(agent_drive_root: Path) -> set[str]:
    """Union of BASE_SLAM_AND_STARTUP_KEYS and keys declared in agent_drive's SLAM registries."""
    keys = set(BASE_SLAM_AND_STARTUP_KEYS)

    wl = agent_drive_root / "app" / "slam" / "dataset_recorder" / "slam_dataset_config_whitelist.cpp"
    if wl.is_file():
        for m in re.finditer(r'"([a-z0-9_]+)"', wl.read_text(encoding="utf-8")):
            name = m.group(1)
            if name != "simulation":
                keys.add(name)

    for rel in (
        "web/include/slam_params_fields.inc",
        "web/include/slam_explore_fields.inc",
        "web/include/slam_startup_fields.inc",
    ):
        inc = agent_drive_root / rel
        if inc.is_file():
            for m in re.finditer(r"SLAM_SCALAR\(\s*[A-Za-z0-9_]+\s*,\s*([a-z0-9_]+)\s*,", inc.read_text(encoding="utf-8")):
                keys.add(m.group(1))
    return keys


def _values_equal(real_val: Any, sim_val: Any) -> bool:
    if isinstance(real_val, bool) or isinstance(sim_val, bool):
        return isinstance(real_val, bool) and isinstance(sim_val, bool) and (real_val is sim_val)
    if isinstance(real_val, (int, float)) and isinstance(sim_val, (int, float)):
        return abs(float(real_val) - float(sim_val)) <= 1e-9
    if isinstance(real_val, list) and isinstance(sim_val, list):
        return len(real_val) == len(sim_val) and all(_values_equal(a, b) for a, b in zip(real_val, sim_val))
    return real_val == sim_val


def compare_profile_slam_startup(
    sim_profile: str,
    sim_main_yaml: Path,
    real_main_yaml: Path,
    slam_keys: set[str],
    exceptions: dict[tuple[str, str], str] = SIMULATOR_EXCEPTIONS,
) -> list[str]:
    """Compare one simulator profile against its real robot profile.

    Returns human-readable failure strings naming every missing, mismatched, or
    undocumented extra SLAM/start-up setting.
    """
    sim_doc = yaml.safe_load(sim_main_yaml.read_text(encoding="utf-8")) or {}
    real_doc = yaml.safe_load(real_main_yaml.read_text(encoding="utf-8")) or {}

    failures: list[str] = []
    relevant_real = sorted(k for k in real_doc if k in slam_keys)
    relevant_sim = sorted(k for k in sim_doc if k in slam_keys)

    for key in relevant_real:
        if (sim_profile, key) in exceptions:
            continue
        if key not in sim_doc:
            failures.append(
                f"{sim_profile}: MISSING setting '{key}' (real {real_main_yaml.parent.name}/main.yaml has {real_doc[key]!r})"
            )
        elif not _values_equal(real_doc[key], sim_doc[key]):
            failures.append(
                f"{sim_profile}: DIFFERENT setting '{key}' (sim={sim_doc[key]!r}, real={real_doc[key]!r})"
            )

    for key in relevant_sim:
        if key in real_doc:
            continue
        if (sim_profile, key) in exceptions:
            continue
        failures.append(
            f"{sim_profile}: EXTRA setting '{key}'={sim_doc[key]!r} not in real {real_main_yaml.parent.name}/main.yaml and not in SIMULATOR_EXCEPTIONS"
        )

    return failures


class TestSlamStartupProfileParity(unittest.TestCase):
    def test_enforced_profiles_match_real_robot_slam_and_startup_settings(self) -> None:
        ad_root = resolve_agent_drive_root()
        slam_keys = discover_slam_and_startup_keys(ad_root)

        all_known_profiles = set(ENFORCED_PROFILES) | set(ENFORCED_STAGED_PROFILES)
        # Every declared simulator exception must carry a non-empty reason.
        for (prof, key), reason in SIMULATOR_EXCEPTIONS.items():
            self.assertIn(prof, all_known_profiles, f"exception references unknown profile '{prof}'")
            self.assertIn(key, slam_keys, f"exception references non-SLAM key '{key}'")
            self.assertTrue(reason.strip(), f"exception ({prof}, {key}) must state a reason")

        all_failures: list[str] = []
        for sim_profile, real_rel in ENFORCED_PROFILES.items():
            sim_yaml = ADAPTER_CONFIG_DIR / sim_profile / "main.yaml"
            real_yaml = ad_root / real_rel / "main.yaml"
            self.assertTrue(sim_yaml.is_file(), f"missing simulator profile: {sim_yaml}")
            self.assertTrue(real_yaml.is_file(), f"missing real robot profile: {real_yaml}")
            all_failures.extend(
                compare_profile_slam_startup(sim_profile, sim_yaml, real_yaml, slam_keys)
            )

        with tempfile.TemporaryDirectory(prefix="slam_parity_stage_") as td:
            for sim_profile, real_rel in ENFORCED_STAGED_PROFILES.items():
                out_dir = Path(td) / sim_profile
                subprocess.run(
                    [
                        sys.executable,
                        str(STAGE_SCRIPT),
                        "--gazebo-dir",
                        str(ADAPTER_DIR),
                        "--sim-dir",
                        str(SIM_ROOT),
                        "--profile",
                        sim_profile,
                        "--robot",
                        sim_profile,
                        "--out-dir",
                        str(out_dir),
                    ],
                    check=True,
                    capture_output=True,
                    text=True,
                )
                staged_yaml = out_dir / "main.yaml"
                real_yaml = ad_root / real_rel / "main.yaml"
                self.assertTrue(staged_yaml.is_file(), f"missing staged profile: {staged_yaml}")
                self.assertTrue(real_yaml.is_file(), f"missing real robot profile: {real_yaml}")
                all_failures.extend(
                    compare_profile_slam_startup(sim_profile, staged_yaml, real_yaml, slam_keys)
                )

        self.assertEqual(
            all_failures,
            [],
            "SLAM/start-up profile parity failures:\n  " + "\n  ".join(all_failures),
        )

    def test_client_dev_mock_profiles_remain_slam_free(self) -> None:
        for mock_name in ("client_dev_mock_leadshine1", "client_dev_mock_leadshine2", "client_dev_mock_leadshine3"):
            mock_yaml = ADAPTER_CONFIG_DIR / mock_name / "main.yaml"
            self.assertTrue(mock_yaml.is_file(), f"missing mock profile: {mock_yaml}")
            doc = yaml.safe_load(mock_yaml.read_text(encoding="utf-8")) or {}
            self.assertNotIn("resolutions", doc, f"mock profile {mock_name} should remain without SLAM settings")

    def test_removing_min_pts_far_dist_fails_by_name(self) -> None:
        ad_root = resolve_agent_drive_root()
        slam_keys = discover_slam_and_startup_keys(ad_root)
        real_yaml = ad_root / "config" / "Smart-Cart" / "main.yaml"
        sim_src = ADAPTER_CONFIG_DIR / "smart_cart" / "main.yaml"

        with tempfile.TemporaryDirectory(prefix="slam_parity_mut_") as td:
            mutated = Path(td) / "main.yaml"
            doc = yaml.safe_load(sim_src.read_text(encoding="utf-8"))
            self.assertIn("min_pts_far_dist", doc)
            doc.pop("min_pts_far_dist")
            mutated.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")

            failures = compare_profile_slam_startup("smart_cart", mutated, real_yaml, slam_keys)
            self.assertTrue(
                any("min_pts_far_dist" in f and "MISSING" in f for f in failures),
                f"expected failure naming min_pts_far_dist; got {failures}",
            )


if __name__ == "__main__":
    unittest.main()
