#!/usr/bin/env python3
"""Unit tests for hardware-grounded sensor realism presets and launch wiring."""

from __future__ import annotations

import contextlib
import importlib.util
import pathlib
import sys
import tempfile
import types
import unittest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
SCRIPTS_DIR = REPO_ROOT / "scripts" / "lib"
LAUNCH_PY = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch" / "generic_diff_drive_sim.launch.py"
MODELS_DIR = REPO_ROOT / "models"

if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import realism_presets as rp  # noqa: E402


class _FakeNode:
    def __init__(self, **kwargs):
        self.kwargs = kwargs
        self.executable = kwargs.get("executable")
        self.parameters = kwargs.get("parameters", [])


class _FakeAction:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs


class _FakeLaunchConfiguration:
    def __init__(self, name: str):
        self.name = name

    def perform(self, context: dict[str, str]) -> str:
        return str(context.get(self.name, ""))


@contextlib.contextmanager
def _load_launch_module():
    stub_names = (
        "ament_index_python",
        "ament_index_python.packages",
        "launch",
        "launch.actions",
        "launch.event_handlers",
        "launch.events",
        "launch.launch_description_sources",
        "launch.substitutions",
        "launch_ros",
        "launch_ros.actions",
        "launch_ros.parameter_descriptions",
    )
    saved = {name: sys.modules.get(name) for name in stub_names}
    try:
        for name in stub_names:
            mod = types.ModuleType(name)
            if name == "launch_ros.actions":
                mod.Node = _FakeNode  # type: ignore[attr-defined]
            elif name == "launch.substitutions":
                mod.LaunchConfiguration = _FakeLaunchConfiguration  # type: ignore[attr-defined]
                mod.Command = _FakeAction  # type: ignore[attr-defined]
            else:
                mod.__getattr__ = lambda _attr: _FakeAction  # type: ignore[method-assign]
            sys.modules[name] = mod

        spec = importlib.util.spec_from_file_location("launch_realism_test_mod", LAUNCH_PY)
        assert spec and spec.loader
        launch_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(launch_mod)
        launch_mod.MODELS_ROOT = str(MODELS_DIR)
        yield launch_mod
    finally:
        for name, orig in saved.items():
            if orig is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = orig


def _base_ctx(robot: str, world: pathlib.Path, **overrides: str) -> dict[str, str]:
    ctx = {
        "world": str(world),
        "headless": "true",
        "robot": robot,
        "sim_seed": "42",
        "transport_mode": "gzs1",
        "sim_backend": "cli",
        "enable_sim_clock": "false",
        "enable_depth": "false",
        "enable_cameras": "false",
        "camera_width": "640",
        "camera_height": "360",
        "camera_fps": "30",
        "publish_odom_tf": "true",
        "enable_wt901_imu": "true",
        "d455_depth_width": "848",
        "d455_depth_height": "480",
        "d455_depth_fps": "30",
        "d455_color_width": "848",
        "d455_color_height": "480",
        "d455_color_fps": "30",
        "d455_subpixel_rms_px": "0.08",
        "depth_source": "analytic",
        "enable_lidar_1": "auto",
        "enable_arm": "auto",
        "enable_gripper": "auto",
        "imu_latency_s": "auto",
        "watchdog_ms": "auto",
        "lidar_noise_std_m": "auto",
        "lidar_scan_z_m": "auto",
        "slices_per_rev": "20",
        "zero_slip": "false",
        "use_slip_map": "false",
        "slip_map_uri": "",
        "unsafe_disable_watchdog_for_red_test": "false",
        "bind_host": "127.0.0.1",
        "spawn_x": "auto",
        "spawn_y": "auto",
        "spawn_z": "auto",
        "spawn_yaw": "auto",
        "initial_lift_height_m": "auto",
        "body_visual_xacro": "",
        "rig93_calibrated_lidar_mounts": "false",
    }
    ctx.update(overrides)
    return ctx


class RealismPresetsTests(unittest.TestCase):
    def test_ideal_and_nominal_produce_zero_overrides(self) -> None:
        self.assertEqual(rp.resolve_realism_overrides(""), {})
        self.assertEqual(rp.resolve_realism_overrides("ideal", "lifter_amr"), {})
        self.assertEqual(rp.resolve_realism_overrides("nominal", "trolley_cart"), {})

    def test_standard_and_high_aliases_and_robot_overrides(self) -> None:
        std_lifter = rp.resolve_realism_overrides("standard", "lifter_amr")
        real_lifter = rp.resolve_realism_overrides("realistic", "lifter_amr")
        self.assertEqual(std_lifter, real_lifter)
        self.assertAlmostEqual(float(std_lifter["imu_accel_quant_mps2"]), 0.004789, places=6)
        self.assertAlmostEqual(float(std_lifter["imu_gyro_quant_rad_s"]), 0.0010653, places=7)
        self.assertAlmostEqual(float(std_lifter["lidar_period_jitter_std_s"]), 0.00191, places=6)
        self.assertEqual(std_lifter["lidar_bounded_period_jitter"], "true")
        self.assertAlmostEqual(float(std_lifter["lidar_normal_intensity"]), 10755.0, places=1)
        self.assertEqual(int(std_lifter["lidar_1_extra_phase_offset_ns"]), 9220000)
        self.assertAlmostEqual(float(std_lifter["wheel_yaw_rate_slip_quad"]), 0.58, places=3)
        self.assertEqual(std_lifter["wheel_state_rate_hz"], "50.0")
        self.assertAlmostEqual(float(std_lifter["wheel_vel_filter_tau_s"]), 0.062, places=4)
        self.assertAlmostEqual(float(std_lifter["lidar_edge_stray_offset_min_m"]), 0.13, places=3)
        self.assertAlmostEqual(float(std_lifter["lidar_edge_stray_offset_max_m"]), 0.45, places=3)

        std_cart = rp.resolve_realism_overrides("standard", "trolley_cart")
        self.assertAlmostEqual(float(std_cart["lidar_period_jitter_std_s"]), 0.00040, places=6)
        self.assertAlmostEqual(float(std_cart["lidar_dropout_prob"]), 0.0, places=6)
        self.assertAlmostEqual(float(std_cart["lidar_burst_dropout_prob"]), 0.0, places=6)
        self.assertAlmostEqual(float(std_cart["lidar_baseline_dropout_prob"]), 0.0, places=6)
        self.assertAlmostEqual(float(std_cart["lidar_low_remission_dropout_prob"]), 0.0, places=6)
        self.assertAlmostEqual(float(std_cart["lidar_grazing_dropout_prob"]), 0.0, places=6)
        self.assertAlmostEqual(float(std_cart["lidar_signal_dropout_s0"]), 0.0020, places=6)
        self.assertAlmostEqual(float(std_cart["lidar_signal_dropout_r_sat_m"]), 10.0, places=3)
        self.assertAlmostEqual(float(std_cart["lidar_signal_dropout_slope"]), 1.15, places=3)
        self.assertAlmostEqual(float(std_cart["lidar_stray_min_range_m"]), 5.0, places=3)
        self.assertAlmostEqual(float(std_cart["lidar_multipath_behind_prob"]), 0.0, places=6)
        self.assertEqual(
            std_cart["lidar_multipath_behind_range_table"],
            "3.8:0.0,4.2:0.00008,7.8:0.00010,8.5:0.00045,15.0:0.00045",
        )
        self.assertAlmostEqual(float(std_cart["imu_gyro_bias_rw_std"]), 0.000020, places=7)
        self.assertAlmostEqual(float(std_cart["imu_gyro_bias_rw_bound_rad_s"]), 0.00020, places=6)
        self.assertAlmostEqual(float(std_cart["imu_accel_bias_rw_std"]), 0.00010, places=6)
        self.assertAlmostEqual(float(std_cart["imu_accel_bias_rw_bound_mps2"]), 0.005, places=4)

        high_lifter = rp.resolve_realism_overrides("high", "lifter_amr")
        field_lifter = rp.resolve_realism_overrides("field", "lifter_amr")
        harsh_lifter = rp.resolve_realism_overrides("harsh", "lifter_amr")
        self.assertEqual(high_lifter, field_lifter)
        self.assertEqual(high_lifter, harsh_lifter)
        self.assertGreater(float(high_lifter["lidar_edge_stray_prob"]), float(std_lifter["lidar_edge_stray_prob"]))
        self.assertGreater(float(high_lifter["imu_delivery_jitter_std_s"]), float(std_lifter["imu_delivery_jitter_std_s"]))
        self.assertEqual(std_lifter["depth_realism_preset"], "d435i_typical")
        self.assertEqual(high_lifter["depth_realism_preset"], "d435i_harsh")
        self.assertEqual(high_lifter["wheel_state_rate_hz"], "50.0")
        self.assertEqual(high_lifter["hold_at_dock_enabled"], "true")
        self.assertEqual(high_lifter["caster_stray_speckles"], "true")

        high_cart = rp.resolve_realism_overrides("high", "trolley_cart")
        self.assertNotIn("lidar_bearing_scale_error", std_cart)
        self.assertAlmostEqual(float(high_cart["lidar_bearing_scale_error"]), 0.0077, places=5)

        with self.assertRaises(RuntimeError):
            rp.resolve_realism_overrides("invalid_level")

    def test_launch_wiring_ideal_is_identical_and_standard_high_wire_imu_params(self) -> None:
        with tempfile.TemporaryDirectory(prefix="realism_launch_") as tmp:
            world = pathlib.Path(tmp) / "world.sdf"
            world.write_text('<sdf version="1.9"><world name="default"/></sdf>\n', encoding="utf-8")
            with _load_launch_module() as mod:
                def _imu_params(actions: list) -> dict:
                    standalone = [a for a in actions if isinstance(a, _FakeNode) and a.executable == "imu_noise_delay_node"]
                    if standalone:
                        return standalone[0].parameters[0]
                    bridge = [a for a in actions if isinstance(a, _FakeNode) and a.executable == "gazebo_sim_link_bridge_node"][0]
                    self.assertTrue(bridge.parameters[0].get("embed_imu"))
                    return bridge.parameters[0]

                act_empty = mod._build_robot_nodes(_base_ctx("lifter_amr", world))
                act_ideal = mod._build_robot_nodes(_base_ctx("lifter_amr", world, realism="ideal"))
                # Headless gzs1 embeds IMU inside gazebo_sim_link_bridge_node, skips parameter_bridge,
                # and avoids use_sim_time on robot_state_publisher.
                self.assertEqual([a for a in act_ideal if isinstance(a, _FakeNode) and a.executable == "imu_noise_delay_node"], [])
                self.assertEqual([a for a in act_ideal if isinstance(a, _FakeNode) and a.executable == "parameter_bridge"], [])
                rsp_ideal = [a for a in act_ideal if isinstance(a, _FakeNode) and a.executable == "robot_state_publisher"][0]
                self.assertFalse(rsp_ideal.parameters[0]["use_sim_time"])
                imu_empty_p = _imu_params(act_empty)
                imu_ideal_p = _imu_params(act_ideal)
                self.assertEqual(imu_empty_p, imu_ideal_p)
                self.assertEqual(imu_ideal_p["raw_gz_topic"], "/imu/raw")
                self.assertEqual(imu_ideal_p["accel_quant_mps2"], 0.0)
                self.assertEqual(imu_ideal_p["gyro_quant_rad_s"], 0.0)
                self.assertEqual(imu_ideal_p["delivery_jitter_std_s"], 0.0)
                self.assertEqual(imu_ideal_p["accel_bias_rw_bound_mps2"], 0.0)

                act_std = mod._build_robot_nodes(_base_ctx("lifter_amr", world, realism="standard"))
                p_std = _imu_params(act_std)
                self.assertAlmostEqual(p_std["accel_quant_mps2"], 0.004789, places=6)
                self.assertAlmostEqual(p_std["gyro_quant_rad_s"], 0.0010653, places=7)
                self.assertAlmostEqual(p_std["accel_bias_rw_bound_mps2"], 0.049, places=5)
                self.assertAlmostEqual(p_std["gyro_bias_rw_bound_rad_s"], 0.00020, places=6)
                self.assertAlmostEqual(p_std["gyro_bias_rw_std"], 0.000012, places=7)
                self.assertAlmostEqual(p_std["delivery_jitter_std_s"], 0.00045, places=6)
                self.assertAlmostEqual(p_std["accel_noise_std_mps2"], 0.0048, places=5)
                self.assertAlmostEqual(p_std["gyro_noise_std_rad_s"], 0.00045, places=6)
                self.assertAlmostEqual(p_std["vib_accel_per_mps"], 0.38, places=3)
                self.assertAlmostEqual(p_std["vib_gyro_per_mps"], 0.015, places=4)

                # Explicit launch override beats preset.
                act_ov = mod._build_robot_nodes(
                    _base_ctx("lifter_amr", world, realism="standard", imu_delivery_jitter_std_s="0.0009")
                )
                self.assertAlmostEqual(_imu_params(act_ov)["delivery_jitter_std_s"], 0.0009, places=6)

                # Verify xacro command receives zero realism LiDAR overrides in ideal/nominal,
                # and forwards edge_stray / baseline_dropout / low_remission_dropout / period_jitter
                # under standard/realistic and high/harsh for both lifter_amr and trolley_cart.
                def _xacro_tokens(actions: list) -> list[str]:
                    rsp = [a for a in actions if isinstance(a, _FakeNode) and a.executable == "robot_state_publisher"][0]
                    param_val = rsp.parameters[0]["robot_description"]
                    cmd_action = param_val.args[0]
                    return [str(tok) for tok in cmd_action.args[0] if str(tok).strip()]

                ideal_toks = _xacro_tokens(act_ideal)
                for key in (
                    "lidar_edge_stray_prob",
                    "lidar_baseline_dropout_prob",
                    "lidar_low_remission_dropout_prob",
                    "lidar_period_jitter_std_s",
                ):
                    self.assertFalse(any(t.startswith(f"{key}:=") for t in ideal_toks), f"ideal leaked {key}: {ideal_toks}")

                std_toks = _xacro_tokens(act_std)
                for expected in (
                    "lidar_baseline_dropout_prob:=0.0",
                    "lidar_low_remission_dropout_prob:=0.0",
                    "lidar_heavy_tail_prob:=0.022",
                    "lidar_burst_dropout_prob:=0.0",
                    "lidar_grazing_dropout_prob:=0.0",
                    "lidar_signal_dropout_s0:=0.0115",
                    "lidar_signal_dropout_r_sat_m:=3.0",
                    "lidar_signal_dropout_slope:=1.85",
                    "lidar_signal_dropout_spatial_corr:=0.65",
                    "lidar_signal_dropout_rest_corr:=0.99",
                    "lidar_edge_stray_prob:=0.015",
                    "lidar_edge_stray_jump_m:=0.25",
                    "lidar_edge_stray_offset_min_m:=0.13",
                    "lidar_edge_stray_offset_max_m:=0.45",
                    "lidar_period_jitter_std_s:=0.00191",
                    "lidar_bounded_period_jitter:=true",
                    "lidar_normal_intensity:=10755.0",
                    "lidar_low_remission_intensity:=2400.0",
                    "lidar_intensity_range_atten_k:=0.008",
                    "lidar_1_extra_phase_offset_ns:=9220000",
                    "wheel_yaw_rate_slip_quad:=0.58",
                    "wheel_state_rate_hz:=50.0",
                    "wheel_vel_filter_tau_s:=0.062",
                ):
                    self.assertIn(expected, std_toks)

                act_high = mod._build_robot_nodes(_base_ctx("lifter_amr", world, realism="harsh"))
                high_toks = _xacro_tokens(act_high)
                self.assertIn("lidar_edge_stray_prob:=0.04", high_toks)
                self.assertIn("lidar_period_jitter_std_s:=0.0020", high_toks)
                self.assertIn("depth_realism_preset:=d435i_harsh", high_toks)
                self.assertIn("wheel_state_rate_hz:=50.0", high_toks)
                self.assertIn("hold_at_dock_enabled:=true", high_toks)
                self.assertIn("caster_stray_speckles:=true", high_toks)

                body_vis = pathlib.Path(tmp) / "trolley_body_visual.xacro"
                body_vis.write_text('<robot xmlns:xacro="http://www.ros.org/wiki/xacro"/>\n', encoding="utf-8")
                act_cart = mod._build_robot_nodes(
                    _base_ctx("trolley_cart", world, realism="realistic", body_visual_xacro=str(body_vis))
                )
                cart_toks = _xacro_tokens(act_cart)
                self.assertIn("lidar_noise_std_m:=0.0030", cart_toks)
                self.assertIn("lidar_noise_per_m:=0.0008", cart_toks)
                self.assertIn("lidar_edge_stray_prob:=0.02", cart_toks)
                self.assertIn("lidar_dropout_prob:=0.0", cart_toks)
                self.assertIn("lidar_burst_dropout_prob:=0.0", cart_toks)
                self.assertIn("lidar_baseline_dropout_prob:=0.0", cart_toks)
                self.assertIn("lidar_low_remission_dropout_prob:=0.0", cart_toks)
                self.assertIn("lidar_grazing_dropout_prob:=0.0", cart_toks)
                self.assertIn("lidar_signal_dropout_s0:=0.0020", cart_toks)
                self.assertIn("lidar_signal_dropout_r_sat_m:=10.0", cart_toks)
                self.assertIn("lidar_signal_dropout_slope:=1.15", cart_toks)
                self.assertIn("lidar_signal_dropout_spatial_corr:=0.85", cart_toks)
                self.assertIn("lidar_signal_dropout_rest_corr:=0.97", cart_toks)
                self.assertIn("lidar_multipath_behind_prob:=0.0", cart_toks)
                self.assertIn(
                    "lidar_multipath_behind_range_table:=3.8:0.0,4.2:0.00008,7.8:0.00010,8.5:0.00045,15.0:0.00045",
                    cart_toks,
                )
                self.assertIn("lidar_period_jitter_std_s:=0.00040", cart_toks)
                self.assertFalse(any(t.startswith("lidar_bearing_scale_error:=") for t in cart_toks))
                # Nominal trolley_cart stays byte-identical (0 realism overrides; URDF default lidar_dropout_prob=0.0040).
                act_cart_nom = mod._build_robot_nodes(
                    _base_ctx("trolley_cart", world, realism="nominal", body_visual_xacro=str(body_vis))
                )
                cart_nom_toks = _xacro_tokens(act_cart_nom)
                for key in (
                    "lidar_dropout_prob",
                    "lidar_signal_dropout_s0",
                    "lidar_multipath_behind_range_table",
                ):
                    self.assertFalse(any(t.startswith(f"{key}:=") for t in cart_nom_toks), f"nominal leaked {key}")
                act_cart_high = mod._build_robot_nodes(
                    _base_ctx("trolley_cart", world, realism="high", body_visual_xacro=str(body_vis))
                )
                self.assertIn("lidar_bearing_scale_error:=0.0077", _xacro_tokens(act_cart_high))
                cart_imu_p = _imu_params(act_cart)
                self.assertAlmostEqual(cart_imu_p["accel_bias_init_std_mps2"], 0.20, places=5)
                self.assertAlmostEqual(cart_imu_p["vib_accel_per_mps"], 0.44, places=5)
                self.assertTrue(cart_imu_p["host_clock_rate_scale"])
                cart_bridge = [a for a in act_cart if isinstance(a, _FakeNode) and a.executable == "gazebo_sim_link_bridge_node"][0]
                self.assertTrue(cart_bridge.parameters[0]["imu_rate_scaled_upstream"])

                # In transport_mode=both, ImuNoiseDelayNode stays standalone with parameter_bridge for ROS2.
                act_both = mod._build_robot_nodes(
                    _base_ctx("trolley_cart", world, transport_mode="both", body_visual_xacro=str(body_vis))
                )
                both_imu = [a for a in act_both if isinstance(a, _FakeNode) and a.executable == "imu_noise_delay_node"][0]
                both_bridge = [a for a in act_both if isinstance(a, _FakeNode) and a.executable == "gazebo_sim_link_bridge_node"][0]
                self.assertGreaterEqual(
                    len([a for a in act_both if isinstance(a, _FakeNode) and a.executable == "parameter_bridge"]), 1
                )
                self.assertFalse(both_imu.parameters[0]["host_clock_rate_scale"])
                self.assertFalse(both_bridge.parameters[0]["imu_rate_scaled_upstream"])
                self.assertFalse(both_bridge.parameters[0].get("embed_imu", False))

                # wheel_kp / wheel_ki launch args forward to xacro when non-empty and stay omitted by default.
                self.assertFalse(any(t.startswith("wheel_kp:=") or t.startswith("wheel_ki:=") for t in cart_toks))
                act_pi = mod._build_robot_nodes(
                    _base_ctx("trolley_cart", world, wheel_kp="12.5", wheel_ki="30.0", body_visual_xacro=str(body_vis))
                )
                pi_toks = _xacro_tokens(act_pi)
                self.assertIn("wheel_kp:=12.5", pi_toks)
                self.assertIn("wheel_ki:=30.0", pi_toks)

                # TB3 OpenCR standstill IMU defaults (48.3 Hz, pitch gyro bias, accel scale/std) reach ImuNoiseDelayNode.
                act_tb3 = mod._build_robot_nodes(_base_ctx("tb3_pi_omx", world))
                tb3_imu_p = _imu_params(act_tb3)
                self.assertAlmostEqual(tb3_imu_p["accel_noise_std_mps2"], 0.0495, places=5)
                self.assertAlmostEqual(tb3_imu_p["accel_scale"], 1.0202, places=4)
                self.assertAlmostEqual(tb3_imu_p["gyro_bias_rad_s"][1], -0.00612, places=5)
                # Nominal TB3 omits arm_use_torque_control; realistic enables it; explicit false overrides preset.
                tb3_nom_toks = _xacro_tokens(act_tb3)
                self.assertFalse(any(t.startswith("arm_use_torque_control:=") for t in tb3_nom_toks))
                act_tb3_real = mod._build_robot_nodes(_base_ctx("tb3_pi_omx", world, realism="realistic"))
                tb3_real_toks = _xacro_tokens(act_tb3_real)
                self.assertIn("arm_use_torque_control:=true", tb3_real_toks)
                # TB3 standard remains unchanged (no signal_dropout or range_scatter_hump enabled by default).
                self.assertFalse(any(t.startswith("lidar_signal_dropout_s0:=") for t in tb3_real_toks))
                self.assertFalse(any(t.startswith("lidar_range_scatter_hump_enabled:=") for t in tb3_real_toks))
                # Opt-in TB3 loss preset enables unified signal-margin dropout + multipath range table while keeping hump OFF.
                act_tb3_opt = mod._build_robot_nodes(_base_ctx("tb3_pi_omx", world, realism="tb3_lds01_loss_1225"))
                tb3_opt_toks = _xacro_tokens(act_tb3_opt)
                self.assertIn("lidar_baseline_dropout_prob:=0.0", tb3_opt_toks)
                self.assertIn("lidar_low_remission_dropout_prob:=0.0", tb3_opt_toks)
                self.assertIn("lidar_grazing_dropout_prob:=0.0", tb3_opt_toks)
                self.assertIn("lidar_signal_dropout_s0:=0.022", tb3_opt_toks)
                self.assertIn("lidar_signal_dropout_r_sat_m:=2.2", tb3_opt_toks)
                self.assertIn("lidar_signal_dropout_slope:=1.0", tb3_opt_toks)
                self.assertIn("lidar_multipath_behind_prob:=0.0", tb3_opt_toks)
                self.assertIn(
                    "lidar_multipath_behind_range_table:=0.65:0.00005,0.75:0.0004,1.95:0.0004,2.15:0.0001,3.0:0.0",
                    tb3_opt_toks,
                )
                self.assertFalse(any(t.startswith("lidar_range_scatter_hump_enabled:=") for t in tb3_opt_toks))
                act_tb3_off = mod._build_robot_nodes(
                    _base_ctx("tb3_pi_omx", world, realism="realistic", arm_use_torque_control="false")
                )
                self.assertIn("arm_use_torque_control:=false", _xacro_tokens(act_tb3_off))
                act_arm_real = mod._build_robot_nodes(_base_ctx("arm_amr", world, realism="realistic"))
                self.assertIn("arm_use_torque_control:=true", _xacro_tokens(act_arm_real))

    def test_all_robot_xacros_wire_opt_in_lidar_edge_stray_and_realism_tags_with_disabled_defaults(self) -> None:
        robots = (
            "lifter_amr",
            "trolley_cart",
            "arm_amr",
            "dual_lidar_amr",
            "compact_amr_wb461",
            "compact_amr_wb474",
            "generic_diff_drive",
            "tb3_burger_omx",
            "tb3_pi_omx",
            "tb3_pi_so101",
            "tb3_pi_tim571_so101",
        )
        expected_args = {
            "lidar_baseline_dropout_prob": "0.0",
            "lidar_low_remission_dropout_prob": "0.0",
            "lidar_edge_stray_prob": "0.0",
            "lidar_edge_stray_jump_m": "0.25",
            "lidar_edge_stray_offset_min_m": "0.13",
            "lidar_edge_stray_offset_max_m": "0.45",
            "lidar_period_jitter_std_s": "0.0",
        }
        expected_sdf_tags = (
            "baseline_dropout_prob",
            "low_remission_dropout_prob",
            "edge_stray_prob",
            "edge_stray_jump_m",
            "edge_stray_offset_min_m",
            "edge_stray_offset_max_m",
            "period_jitter_std_s",
        )
        import xml.etree.ElementTree as ET
        xacro_ns = "{http://www.ros.org/wiki/xacro}"
        for robot in robots:
            xacro_path = MODELS_DIR / robot / f"{robot}.urdf.xacro"
            root = ET.fromstring(xacro_path.read_text(encoding="utf-8"))
            for arg_name, arg_default in expected_args.items():
                el = root.find(f"./{xacro_ns}arg[@name='{arg_name}']")
                self.assertIsNotNone(el, f"{robot}: missing xacro:arg {arg_name}")
                assert el is not None
                self.assertEqual(el.attrib.get("default"), arg_default, f"{robot}: {arg_name} default mismatch")
            plugins = [p for p in root.findall(".//plugin") if p.attrib.get("filename") == "libSweptLidarPlugin.so"]
            if plugins:
                for p in plugins:
                    for tag in expected_sdf_tags:
                        val = p.findtext(tag)
                        self.assertIn(
                            val,
                            (f"$(arg lidar_{tag})", f"${{eff_{tag}}}"),
                            f"{robot}: SweptLidarPlugin missing <{tag}>$(arg lidar_{tag}) or ${{eff_{tag}}}",
                        )
        tb3_macro = ET.fromstring((MODELS_DIR / "common" / "tb3_lidar_2d.urdf.xacro").read_text(encoding="utf-8"))
        tb3_plug = [p for p in tb3_macro.findall(".//plugin") if p.attrib.get("filename") == "libSweptLidarPlugin.so"][0]
        for tag in expected_sdf_tags:
            self.assertEqual(tb3_plug.findtext(tag), f"${{lidar_{tag}}}")

        arm_root = ET.fromstring((MODELS_DIR / "arm_amr" / "arm_amr.urdf.xacro").read_text(encoding="utf-8"))
        guard_arg = arm_root.find(f"./{xacro_ns}arg[@name='enable_self_collision_guard']")
        self.assertIsNotNone(guard_arg)
        assert guard_arg is not None
        self.assertEqual(guard_arg.attrib.get("default"), "false")
        arm_plug = [p for p in arm_root.findall(".//plugin") if p.attrib.get("filename") == "libGzs1ArmPlugin.so"][0]
        self.assertEqual(arm_plug.findtext("enable_self_collision_guard"), "$(arg enable_self_collision_guard)")

    def test_lifter_standard_matches_edge_1225_and_logs_resolved_preset(self) -> None:
        import contextlib
        import io
        import tempfile

        std = rp.resolve_realism_overrides("standard", "lifter_amr")
        real = rp.resolve_realism_overrides("realistic", "lifter_amr")
        edge = rp.resolve_realism_overrides("lifter_tim571_edge_1225", "lifter_amr")
        self.assertEqual(std, real)
        self.assertEqual(std, edge)
        self.assertEqual(std["lidar_signal_dropout_s0"], "0.0115")
        self.assertEqual(std["lidar_burst_dropout_prob"], "0.0")
        self.assertEqual(std["lidar_multipath_behind_prob"], "0.0")
        self.assertTrue(std["lidar_multipath_behind_range_table"].startswith("1.2:0.0,1.5:0.00012"))

        with tempfile.TemporaryDirectory() as td:
            world = pathlib.Path(td) / "w.sdf"
            world.write_text('<sdf version="1.9"><world name="default"/></sdf>\n', encoding="utf-8")
            with _load_launch_module() as mod:
                buf_def = io.StringIO()
                with contextlib.redirect_stdout(buf_def):
                    mod._build_robot_nodes(_base_ctx("lifter_amr", world, realism=""))
                self.assertIn(
                    "[gazebo_sim_launch] robot=lifter_amr realism=default(canonical=ideal,overrides=0)",
                    buf_def.getvalue(),
                )
                self.assertIn(
                    "realism NOT GIVEN, running nominal (ideal sensors)",
                    buf_def.getvalue(),
                )
                buf_nom = io.StringIO()
                with contextlib.redirect_stdout(buf_nom):
                    mod._build_robot_nodes(_base_ctx("lifter_amr", world, realism="nominal"))
                self.assertNotIn(
                    "realism NOT GIVEN, running nominal (ideal sensors)",
                    buf_nom.getvalue(),
                )
                buf_std = io.StringIO()
                with contextlib.redirect_stdout(buf_std):
                    mod._build_robot_nodes(_base_ctx("lifter_amr", world, realism="standard"))
                self.assertIn(
                    f"[gazebo_sim_launch] robot=lifter_amr realism=standard(canonical=standard,overrides={len(std)})",
                    buf_std.getvalue(),
                )
                self.assertNotIn(
                    "realism NOT GIVEN, running nominal (ideal sensors)",
                    buf_std.getvalue(),
                )

        cpp_src = (REPO_ROOT / "plugins" / "swept_lidar" / "SweptLidarPlugin.cpp").read_text(encoding="utf-8")
        for token in ("sig_drop_s0=", "burst_drop=", "mp_prob=", "mp_tbl=", "edge_spot="):
            self.assertIn(token, cpp_src)

    def test_cart_wall_texture_1228_opt_in_leaves_standard_untouched(self) -> None:
        std_cart = rp.resolve_realism_overrides("standard", "trolley_cart")
        tex_cart = rp.resolve_realism_overrides("cart_wall_texture_1228", "trolley_cart")
        # Standard stays untouched until Lead GO.
        self.assertEqual(std_cart["lidar_noise_std_m"], "0.0030")
        self.assertNotIn("lidar_wall_texture_std_m", std_cart)
        # Opt-in preset lowers white noise to standstill 1.2 mm and enables world-anchored 2.4 mm texture.
        self.assertEqual(tex_cart["lidar_noise_std_m"], "0.0012")
        self.assertEqual(tex_cart["lidar_noise_per_m"], "0.0004")
        self.assertEqual(tex_cart["lidar_wall_texture_std_m"], "0.0024")
        self.assertEqual(tex_cart["lidar_wall_texture_corr_len_m"], "0.20")
        self.assertEqual(tex_cart["lidar_stray_min_range_m"], "5.0")
        # Other robots under cart_wall_texture_1228 do not get wall texture turned on.
        tex_lifter = rp.resolve_realism_overrides("cart_wall_texture_1228", "lifter_amr")
        self.assertNotIn("lidar_wall_texture_std_m", tex_lifter)

    def test_trolley_cart_corridor_1228_opt_in_leaves_standard_untouched(self) -> None:
        import tempfile

        std_cart = rp.resolve_realism_overrides("standard", "trolley_cart")
        cor_cart = rp.resolve_realism_overrides("trolley_cart_corridor_1228", "trolley_cart")
        # Standard stays untouched until Lead GO.
        self.assertEqual(std_cart["imu_vib_accel_per_mps"], "0.44")
        self.assertNotIn("imu_vib_accel_axis_scale", std_cart)
        self.assertEqual(std_cart["lidar_period_jitter_std_s"], "0.00040")
        # Opt-in 3-day calibrated preset sets anisotropic IMU vibration, active jitter, and intensity decay.
        self.assertEqual(cor_cart["imu_vib_accel_per_mps"], "1.05")
        self.assertEqual(cor_cart["imu_vib_accel_axis_scale"], "0.95,0.62,1.98")
        self.assertEqual(cor_cart["imu_vib_gyro_per_mps"], "0.0115")
        self.assertEqual(cor_cart["imu_vib_gyro_axis_scale"], "1.85,3.10,1.00")
        self.assertEqual(cor_cart["imu_delivery_jitter_std_s"], "0.00075")
        self.assertEqual(cor_cart["lidar_period_jitter_std_s"], "0.00078")
        self.assertEqual(cor_cart["lidar_normal_intensity"], "255.0")
        self.assertEqual(cor_cart["lidar_intensity_range_atten_k"], "0.095")
        self.assertEqual(cor_cart["lidar_stray_min_range_m"], "5.0")
        # Other robots do not receive trolley_cart overrides.
        cor_lifter = rp.resolve_realism_overrides("trolley_cart_corridor_1228", "lifter_amr")
        self.assertNotIn("imu_vib_accel_axis_scale", cor_lifter)
        # Launch wiring emits exact float3 vectors & AR(1) rho on embedded IMU inside bridge,
        # and sets sim_clock_rate_hz=500 in fast_forward vs 100 in wall mode.
        with tempfile.TemporaryDirectory() as td:
            world = pathlib.Path(td) / "w.sdf"
            world.write_text('<sdf version="1.9"><world name="default"/></sdf>\n', encoding="utf-8")
            with _load_launch_module() as mod:
                def _bridge_p(actions: list) -> dict:
                    bridge = [a for a in actions if getattr(a, "executable", None) == "gazebo_sim_link_bridge_node"][0]
                    return bridge.parameters[0]

                act_std = mod._build_robot_nodes(_base_ctx("trolley_cart", world, realism="standard"))
                act_cor = mod._build_robot_nodes(_base_ctx("trolley_cart", world, realism="trolley_cart_corridor_1228"))
                act_ff = mod._build_robot_nodes(
                    _base_ctx("trolley_cart", world, realism="standard", clock_mode="fast_forward")
                )
                imu_std = _bridge_p(act_std)
                imu_cor = _bridge_p(act_cor)
                self.assertEqual(imu_std["vib_accel_axis_scale"], [1.0, 1.0, 1.0])
                self.assertEqual(imu_std["vib_gyro_axis_scale"], [1.0, 1.0, 1.0])
                self.assertEqual(imu_cor["vib_accel_axis_scale"], [0.95, 0.62, 1.98])
                self.assertEqual(imu_cor["vib_gyro_axis_scale"], [1.85, 3.10, 1.00])
                self.assertAlmostEqual(imu_cor["vib_accel_per_mps"], 1.05)
                self.assertAlmostEqual(imu_cor["vib_gyro_per_mps"], 0.0115)
                self.assertAlmostEqual(imu_cor["vib_accel_ar1_rho"], -0.68)
                self.assertAlmostEqual(imu_std["vib_accel_ar1_rho"], 0.0)
                self.assertAlmostEqual(_bridge_p(act_std)["sim_clock_rate_hz"], 100.0)
                self.assertAlmostEqual(_bridge_p(act_ff)["sim_clock_rate_hz"], 500.0)


if __name__ == "__main__":
    unittest.main()
