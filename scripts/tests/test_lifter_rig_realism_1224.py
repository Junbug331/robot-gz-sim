#!/usr/bin/env python3
"""Contract tests for opt-in lifter_rig_1224 realism preset and rolltainer_real_rack_rig1224 world."""

from __future__ import annotations

import contextlib
import importlib.util
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import types
import unittest
import xml.etree.ElementTree as ET

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS_LIB = REPO_ROOT / "scripts" / "lib"
SCRIPTS_CHECKS = REPO_ROOT / "scripts" / "checks"
SCRIPTS_GEN = REPO_ROOT / "scripts" / "generators"
LAUNCH_PY = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch" / "generic_diff_drive_sim.launch.py"
REALISM_YAML = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "config" / "realism_presets.yaml"
RUN_SIM_SH = REPO_ROOT / "scripts" / "run_gazebo_sim.sh"
SIM_SH = REPO_ROOT / "sim.sh"
MODELS_DIR = REPO_ROOT / "models"
WORLDS_DIR = REPO_ROOT / "worlds" / "rolltainer"

for _p in (str(SCRIPTS_LIB), str(SCRIPTS_CHECKS), str(SCRIPTS_GEN)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import analyze_lifter_rig_1224 as analyzer  # noqa: E402
import check_world_primitives  # noqa: E402
import realism_presets as rp  # noqa: E402
import rolltainer_real_rack_sdf as rr  # noqa: E402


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
        spec = importlib.util.spec_from_file_location("launch_lifter_rig_1224_test", LAUNCH_PY)
        assert spec and spec.loader
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        mod.MODELS_ROOT = str(MODELS_DIR)
        yield mod
    finally:
        for name, orig in saved.items():
            if orig is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = orig


def _base_ctx(world: Path, **overrides: str) -> dict[str, str]:
    ctx = {
        "world": str(world),
        "headless": "true",
        "robot": "lifter_amr",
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


class LifterRigRealism1224Tests(unittest.TestCase):
    def test_existing_presets_unchanged_and_opt_in_preset_values(self) -> None:
        doc = yaml.safe_load(REALISM_YAML.read_text(encoding="utf-8"))
        self.assertIn("lifter_rig_1224", doc["presets"])
        # Standard preset for lifter_amr includes approved bounded jitter + 9.22 ms phase + 10755 intensity.
        std = rp.resolve_realism_overrides("standard", "lifter_amr")
        self.assertEqual(std["lidar_bounded_period_jitter"], "true")
        self.assertNotIn("lidar_lone_ghost_rate_per_scan", std)
        self.assertAlmostEqual(float(std["imu_accel_noise_std_mps2"]), 0.0048, places=5)
        self.assertAlmostEqual(float(std["imu_gyro_noise_std_rad_s"]), 0.00045, places=6)
        self.assertAlmostEqual(float(std["lidar_normal_intensity"]), 10755.0, places=1)
        self.assertAlmostEqual(float(std["lidar_period_jitter_std_s"]), 0.00191, places=6)
        self.assertEqual(int(std["lidar_1_extra_phase_offset_ns"]), 9220000)

        rig = rp.resolve_realism_overrides("lifter_rig_1224", "lifter_amr")
        self.assertEqual(rig["wheel_state_rate_hz"], "50.0")
        self.assertAlmostEqual(float(rig["wheel_vel_filter_tau_s"]), 0.062, places=4)
        self.assertAlmostEqual(float(rig["lidar_period_jitter_std_s"]), 0.00191, places=6)
        self.assertEqual(rig["lidar_bounded_period_jitter"], "true")
        self.assertEqual(int(rig["lidar_1_extra_phase_offset_ns"]), 9220000)
        self.assertAlmostEqual(float(rig["lidar_normal_intensity"]), 10755.0, places=1)
        self.assertAlmostEqual(float(rig["lidar_lone_ghost_rate_per_scan"]), 0.0, places=4)
        self.assertAlmostEqual(float(rig["imu_accel_noise_std_mps2"]), 0.0048, places=5)
        self.assertAlmostEqual(float(rig["imu_gyro_noise_std_rad_s"]), 0.00045, places=6)

        # Other robots under lifter_rig_1224 match standard identically.
        for other in ("trolley_cart", "tb3_pi_omx", "tb3_burger_omx", "tb3_pi_so101", "arm_amr"):
            self.assertEqual(
                rp.resolve_realism_overrides("lifter_rig_1224", other),
                rp.resolve_realism_overrides("standard", other),
                msg=f"lifter_rig_1224 altered overrides for {other}",
            )

    def test_launch_and_cli_wire_lifter_rig_1224_cleanly(self) -> None:
        with tempfile.TemporaryDirectory(prefix="rig1224_launch_") as tmp:
            world = Path(tmp) / "world.sdf"
            world.write_text('<sdf version="1.9"><world name="default"/></sdf>\n', encoding="utf-8")
            with _load_launch_module() as mod:
                act_std = mod._build_robot_nodes(_base_ctx(world, realism="standard"))
                act_rig = mod._build_robot_nodes(_base_ctx(world, realism="lifter_rig_1224"))

                def _xacro_tokens(actions: list) -> list[str]:
                    rsp = [a for a in actions if isinstance(a, _FakeNode) and a.executable == "robot_state_publisher"][0]
                    return [str(tok) for tok in rsp.parameters[0]["robot_description"].args[0].args[0] if str(tok).strip()]

                def _imu_params(actions: list) -> dict:
                    bridge = [a for a in actions if isinstance(a, _FakeNode) and a.executable == "gazebo_sim_link_bridge_node"][0]
                    return bridge.parameters[0]

                toks_std = _xacro_tokens(act_std)
                toks_rig = _xacro_tokens(act_rig)
                self.assertIn("lidar_bounded_period_jitter:=true", toks_std)
                self.assertIn("lidar_1_extra_phase_offset_ns:=9220000", toks_std)
                self.assertIn("lidar_normal_intensity:=10755.0", toks_std)
                self.assertIn("wheel_vel_filter_tau_s:=0.062", toks_rig)
                self.assertIn("wheel_state_rate_hz:=50.0", toks_rig)
                self.assertIn("lidar_period_jitter_std_s:=0.00191", toks_rig)
                self.assertIn("lidar_bounded_period_jitter:=true", toks_rig)
                self.assertIn("lidar_1_extra_phase_offset_ns:=9220000", toks_rig)
                self.assertIn("lidar_normal_intensity:=10755.0", toks_rig)
                self.assertIn("lidar_lone_ghost_rate_per_scan:=0.0", toks_rig)

                imu_rig = _imu_params(act_rig)
                self.assertAlmostEqual(imu_rig["accel_noise_std_mps2"], 0.0048, places=5)
                self.assertAlmostEqual(imu_rig["gyro_noise_std_rad_s"], 0.00045, places=6)

        p_run = subprocess.run(
            [
                "bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu",
                "--robot", "lifter_amr", "--world", "rolltainer/rolltainer_real_rack_rig1224.sdf",
                "--realism", "lifter_rig_1224", "--dry-run",
            ],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(p_run.returncode, 0, msg=p_run.stdout + p_run.stderr)
        self.assertIn("realism=lifter_rig_1224", p_run.stdout)
        self.assertIn("realism:=lifter_rig_1224", p_run.stdout)

        p_sim = subprocess.run(
            [
                str(SIM_SH), "up", "--robot", "lifter", "--world", "rolltainer_real_rack_rig1224",
                "--realism", "lifter_rig_1224", "--gpu", "cpu", "--dry-run",
            ],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(p_sim.returncode, 0, msg=p_sim.stdout + p_sim.stderr)
        self.assertIn("realism=lifter_rig_1224", p_sim.stdout)
        self.assertIn("realism:=lifter_rig_1224", p_sim.stdout)

    def test_xacro_zero_slip_zeroes_vel_filter_tau(self) -> None:
        xacro_src = (MODELS_DIR / "lifter_amr" / "lifter_amr.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn('<xacro:arg name="wheel_vel_filter_tau_s" default="0.0"/>', xacro_src)
        self.assertIn("<vel_filter_tau_s>${0.0 if zs else float('$(arg wheel_vel_filter_tau_s)')}</vel_filter_tau_s>", xacro_src)

    def test_opt_in_rack_world_is_valid_and_legacy_rack_unchanged(self) -> None:
        legacy_path = WORLDS_DIR / "rolltainer_real_rack.sdf"
        rig_path = WORLDS_DIR / "rolltainer_real_rack_rig1224.sdf"
        self.assertTrue(legacy_path.is_file())
        self.assertTrue(rig_path.is_file(), f"missing {rig_path}")

        self.assertEqual(
            legacy_path.read_text(encoding="utf-8"),
            rr.build_rolltainer_validation_worlds()["rolltainer_real_rack"],
        )
        expected_rig = rr.build_lifter_rig_1224_world()
        self.assertEqual(rig_path.read_text(encoding="utf-8"), expected_rig)

        count, violations = check_world_primitives.inspect_sdf_collisions(str(rig_path))
        self.assertGreaterEqual(count, 40)
        self.assertEqual(violations, [])

        root = ET.parse(rig_path).getroot()
        cart = root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(cart)
        # Underside z=0.180 m and 4 dynamic swivel casters preserved; wider wheel diam 0.145 m & brake lugs present.
        for idx in range(4):
            sw = cart.find(f"./link[@name='caster_{idx}_swivel']")
            wh = cart.find(f"./link[@name='caster_{idx}_wheel']")
            self.assertIsNotNone(sw)
            self.assertIsNotNone(wh)
            sw_pose = [float(v) for v in sw.findtext("./pose").split()]
            wh_pose = [float(v) for v in wh.findtext("./pose").split()]
            self.assertAlmostEqual(sw_pose[2], 0.180, places=4)
            self.assertAlmostEqual(wh_pose[2], 0.0725, places=4)
            self.assertIsNotNone(sw.find(f"./collision[@name='caster_{idx}_brake_lug_col']"))
            leg = sw.find(f"./collision[@name='caster_{idx}_fork_leg_l_col']")
            self.assertIsNotNone(leg)
            leg_size = [float(v) for v in leg.findtext("./geometry/box/size").split()]
            self.assertAlmostEqual(leg_size[0], 0.110, places=4)
            sh = wh.find(f"./collision[@name='caster_{idx}_tire_shoulder_col']")
            self.assertIsNotNone(sh)
            self.assertAlmostEqual(float(sh.findtext("./geometry/cylinder/length")), 0.050, places=4)

    def test_analyzer_first_order_lpf_recovers_known_tau(self) -> None:
        # Synthetic validation of scripts/checks/analyze_lifter_rig_1224.py LPF & cross-corr math.
        import numpy as np

        dt = 0.005
        t = np.arange(0.0, 10.0, dt)
        x = np.sin(2.0 * math.pi * 0.25 * t) * np.exp(-0.5 * ((t - 5.0) / 1.8) ** 2)
        true_tau = 0.062
        y = analyzer.apply_first_order_lpf(t, x, true_tau)
        fit = analyzer.fit_lpf_tau(t, x, t, y, dt=0.005)
        self.assertIsNotNone(fit)
        self.assertAlmostEqual(fit["tau_s"], true_tau, delta=0.002)
        self.assertLess(fit["fit_rmse_radps"], 1e-4)
        lag_ms, corr_r = analyzer.xcorr_ms(t, x, t, y)
        self.assertIsNotNone(lag_ms)
        self.assertGreater(lag_ms, 40.0)
        self.assertGreater(corr_r, 0.99)


if __name__ == "__main__":
    unittest.main()
