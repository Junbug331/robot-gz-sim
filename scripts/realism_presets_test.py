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

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "scripts"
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
        self.assertAlmostEqual(float(std_lifter["lidar_period_jitter_std_s"]), 0.00015, places=6)
        self.assertAlmostEqual(float(std_lifter["lidar_edge_stray_offset_min_m"]), 0.13, places=3)
        self.assertAlmostEqual(float(std_lifter["lidar_edge_stray_offset_max_m"]), 0.45, places=3)

        std_cart = rp.resolve_realism_overrides("standard", "trolley_cart")
        self.assertAlmostEqual(float(std_cart["lidar_period_jitter_std_s"]), 0.00040, places=6)
        self.assertAlmostEqual(float(std_cart["lidar_baseline_dropout_prob"]), 0.005, places=5)

        high_lifter = rp.resolve_realism_overrides("high", "lifter_amr")
        field_lifter = rp.resolve_realism_overrides("field", "lifter_amr")
        harsh_lifter = rp.resolve_realism_overrides("harsh", "lifter_amr")
        self.assertEqual(high_lifter, field_lifter)
        self.assertEqual(high_lifter, harsh_lifter)
        self.assertGreater(float(high_lifter["lidar_edge_stray_prob"]), float(std_lifter["lidar_edge_stray_prob"]))
        self.assertGreater(float(high_lifter["imu_delivery_jitter_std_s"]), float(std_lifter["imu_delivery_jitter_std_s"]))

        with self.assertRaises(RuntimeError):
            rp.resolve_realism_overrides("invalid_level")

    def test_launch_wiring_ideal_is_identical_and_standard_high_wire_imu_params(self) -> None:
        with tempfile.TemporaryDirectory(prefix="realism_launch_") as tmp:
            world = pathlib.Path(tmp) / "world.sdf"
            world.write_text('<sdf version="1.9"><world name="default"/></sdf>\n', encoding="utf-8")
            with _load_launch_module() as mod:
                act_empty = mod._build_robot_nodes(_base_ctx("lifter_amr", world))
                act_ideal = mod._build_robot_nodes(_base_ctx("lifter_amr", world, realism="ideal"))
                imu_empty = [a for a in act_empty if isinstance(a, _FakeNode) and a.executable == "imu_noise_delay_node"][0]
                imu_ideal = [a for a in act_ideal if isinstance(a, _FakeNode) and a.executable == "imu_noise_delay_node"][0]
                self.assertEqual(imu_empty.parameters[0], imu_ideal.parameters[0])
                self.assertEqual(imu_ideal.parameters[0]["accel_quant_mps2"], 0.0)
                self.assertEqual(imu_ideal.parameters[0]["gyro_quant_rad_s"], 0.0)
                self.assertEqual(imu_ideal.parameters[0]["delivery_jitter_std_s"], 0.0)
                self.assertEqual(imu_ideal.parameters[0]["accel_bias_rw_bound_mps2"], 0.0)

                act_std = mod._build_robot_nodes(_base_ctx("lifter_amr", world, realism="standard"))
                imu_std = [a for a in act_std if isinstance(a, _FakeNode) and a.executable == "imu_noise_delay_node"][0]
                p_std = imu_std.parameters[0]
                self.assertAlmostEqual(p_std["accel_quant_mps2"], 0.004789, places=6)
                self.assertAlmostEqual(p_std["gyro_quant_rad_s"], 0.0010653, places=7)
                self.assertAlmostEqual(p_std["accel_bias_rw_bound_mps2"], 0.049, places=5)
                self.assertAlmostEqual(p_std["gyro_bias_rw_bound_rad_s"], 0.00087, places=6)
                self.assertAlmostEqual(p_std["delivery_jitter_std_s"], 0.00025, places=6)

                # Explicit launch override beats preset.
                act_ov = mod._build_robot_nodes(
                    _base_ctx("lifter_amr", world, realism="standard", imu_delivery_jitter_std_s="0.0009")
                )
                imu_ov = [a for a in act_ov if isinstance(a, _FakeNode) and a.executable == "imu_noise_delay_node"][0]
                self.assertAlmostEqual(imu_ov.parameters[0]["delivery_jitter_std_s"], 0.0009, places=6)


if __name__ == "__main__":
    unittest.main()
