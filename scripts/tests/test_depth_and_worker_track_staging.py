#!/usr/bin/env python3
"""Unit tests for GPU stereo depth mode selection, flag forwarding, and clock consistency guards."""
from __future__ import annotations

import contextlib
import importlib.util
import os
import pathlib
import stat
import subprocess
import sys
import tempfile
import types
import unittest

SIM_ROOT = pathlib.Path(__file__).resolve().parents[2]
BRIDGE_DIR = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge"
LAUNCH_PY = BRIDGE_DIR / "launch" / "generic_diff_drive_sim.launch.py"
RUN_SIM_SH = SIM_ROOT / "scripts" / "run_gazebo_sim.sh"
MODELS_DIR = SIM_ROOT / "models"


class _FakeNode:
    def __init__(self, **kwargs):
        self.kwargs = kwargs
        self.package = kwargs.get("package")
        self.executable = kwargs.get("executable")
        self.name = kwargs.get("name")
        self.parameters = kwargs.get("parameters", [])
        self.arguments = kwargs.get("arguments", [])
        self.remappings = kwargs.get("remappings", [])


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
def _load_launch_module(models_root: pathlib.Path):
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

        spec = importlib.util.spec_from_file_location("generic_diff_drive_sim_depth_mode_test", LAUNCH_PY)
        assert spec and spec.loader
        launch_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(launch_mod)
        launch_mod.MODELS_ROOT = str(models_root)
        yield launch_mod
    finally:
        for name, orig in saved.items():
            if orig is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = orig


def _base_launch_context(robot: str, world_path: pathlib.Path, **overrides: str) -> dict[str, str]:
    ctx = {
        "world": str(world_path),
        "headless": "true",
        "robot": robot,
        "sim_seed": "42",
        "transport_mode": "gzs1",
        "sim_backend": "cli",
        "enable_sim_clock": "false",
        "enable_depth": "false",
        "enable_gpu_depth": "false",
        "depth_mode": "auto",
        "enable_cameras": "false",
        "camera_width": "640",
        "camera_height": "360",
        "camera_fps": "30",
        "publish_odom_tf": "true",
        "enable_d455_full_streams": "false",
        "enable_front_d455_color": "false",
        "enable_front_d455_depth": "false",
        "enable_front_d455_aligned_depth": "false",
        "enable_front_d455_pointcloud": "false",
        "enable_front_d455_infra": "false",
        "enable_front_d455_imu": "false",
        "enable_back_d455_color": "false",
        "enable_back_d455_depth": "false",
        "enable_back_d455_aligned_depth": "false",
        "enable_back_d455_pointcloud": "false",
        "enable_back_d455_infra": "false",
        "enable_back_d455_imu": "false",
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


def _nodes_by_exec(actions: list, executable: str) -> list[_FakeNode]:
    return [a for a in actions if isinstance(a, _FakeNode) and a.executable == executable]


def _make_stubbed_sim_tree(scratch: pathlib.Path, resolved_gpu: str) -> pathlib.Path:
    """Create a lightweight symlinked copy of robot-gz-sim with a deterministic sim_gpu_preflight.sh stub."""
    fake_root = scratch / "sim_root"
    fake_scripts = fake_root / "scripts"
    fake_runtime = fake_scripts / "runtime"
    fake_runtime.mkdir(parents=True, exist_ok=True)
    for entry in SIM_ROOT.iterdir():
        if entry.name == "scripts":
            continue
        os.symlink(entry, fake_root / entry.name)
    for entry in (SIM_ROOT / "scripts").iterdir():
        if entry.name == "runtime":
            continue
        os.symlink(entry, fake_scripts / entry.name)
    for entry in (SIM_ROOT / "scripts" / "runtime").iterdir():
        if entry.name == "sim_gpu_preflight.sh":
            continue
        os.symlink(entry, fake_runtime / entry.name)
    stub = fake_runtime / "sim_gpu_preflight.sh"
    renderer = "NVIDIA RTX Mock" if resolved_gpu == "nvidia" else "llvmpipe (LLVM mock)"
    reason = "mock nvidia ready" if resolved_gpu == "nvidia" else "no NVIDIA device"
    stub.write_text(
        "#!/usr/bin/env bash\n"
        "set -euo pipefail\n"
        'gpu_arg="auto"\n'
        'while [ $# -gt 0 ]; do\n'
        '  case "$1" in\n'
        '    --gpu) gpu_arg="$2"; shift 2 ;;\n'
        '    *) shift ;;\n'
        '  esac\n'
        'done\n'
        'if [ "$gpu_arg" = "cpu" ]; then\n'
        '  echo "RESOLVED_GPU=cpu"\n'
        '  echo "GPU_RENDERER=llvmpipe (forced cpu)"\n'
        '  echo "GPU_REASON=forced cpu"\n'
        '  exit 0\n'
        'fi\n'
        f'if [ "$gpu_arg" = "nvidia" ] && [ "{resolved_gpu}" != "nvidia" ]; then\n'
        '  echo "[sim_gpu_preflight] REFUSED: no NVIDIA GPU" >&2\n'
        '  exit 1\n'
        'fi\n'
        f'echo "RESOLVED_GPU={resolved_gpu}"\n'
        f'echo "GPU_RENDERER={renderer}"\n'
        f'echo "GPU_REASON={reason}"\n',
        encoding="utf-8",
    )
    stub.chmod(stub.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    return fake_scripts / "run_gazebo_sim.sh"


class LaunchDepthModeTests(unittest.TestCase):
    def test_launch_enable_gpu_depth_and_depth_mode_selection(self) -> None:
        with tempfile.TemporaryDirectory(prefix="launch_depth_mode_") as tmp:
            world = pathlib.Path(tmp) / "world.sdf"
            world.write_text('<sdf version="1.9"><world name="default"/></sdf>\n', encoding="utf-8")
            with _load_launch_module(MODELS_DIR) as mod:
                # 1. enable_gpu_depth:=true promotes enable_depth + depth_source:=d455 at 848x480.
                gpu_actions = mod._build_robot_nodes(
                    _base_launch_context("lifter_amr", world, enable_gpu_depth="true")
                )
                bp = _nodes_by_exec(gpu_actions, "gazebo_sim_link_bridge_node")[0].parameters[0]
                self.assertTrue(bp["enable_depth"])
                self.assertEqual(bp["depth_source"], "d455")
                self.assertEqual(bp["depth_width"], 848)
                self.assertEqual(bp["depth_height"], 480)
                self.assertFalse(bp["require_depth_stamp"])
                procs = _nodes_by_exec(gpu_actions, "d455_depth_processor_node")
                self.assertEqual(len(procs), 2)
                self.assertTrue(all(p.parameters[0]["require_depth_info"] for p in procs))

                # 2. enable_depth:=true + depth_mode:=gpu produces identical full GPU stereo depth wiring.
                mode_gpu_actions = mod._build_robot_nodes(
                    _base_launch_context("lifter_amr", world, enable_depth="true", depth_mode="gpu")
                )
                bp_mg = _nodes_by_exec(mode_gpu_actions, "gazebo_sim_link_bridge_node")[0].parameters[0]
                self.assertEqual(bp_mg["depth_source"], "d455")
                self.assertEqual(len(_nodes_by_exec(mode_gpu_actions, "d455_depth_processor_node")), 2)

                # 3. enable_depth:=true + depth_mode:=cpu stays on fast analytic 64x48 hook (zero D455 processors).
                cpu_actions = mod._build_robot_nodes(
                    _base_launch_context("lifter_amr", world, enable_depth="true", depth_mode="cpu")
                )
                bp_cpu = _nodes_by_exec(cpu_actions, "gazebo_sim_link_bridge_node")[0].parameters[0]
                self.assertTrue(bp_cpu["enable_depth"])
                self.assertEqual(bp_cpu["depth_source"], "analytic")
                self.assertTrue(bp_cpu["require_depth_stamp"])
                self.assertEqual(len(_nodes_by_exec(cpu_actions, "d455_depth_processor_node")), 0)

                # 4. enable_depth:=true + depth_mode:=auto defaults to analytic on direct launch.
                auto_actions = mod._build_robot_nodes(
                    _base_launch_context("lifter_amr", world, enable_depth="true", depth_mode="auto")
                )
                bp_auto = _nodes_by_exec(auto_actions, "gazebo_sim_link_bridge_node")[0].parameters[0]
                self.assertEqual(bp_auto["depth_source"], "analytic")
                self.assertEqual(len(_nodes_by_exec(auto_actions, "d455_depth_processor_node")), 0)

                # 5. Fail-closed validation for conflicts and unsupported models.
                for bad_overrides in (
                    {"enable_gpu_depth": "true", "depth_mode": "cpu"},
                    {"enable_depth": "true", "depth_mode": "cpu", "depth_source": "d455"},
                    {"enable_depth": "true", "depth_mode": "invalid"},
                    {"enable_gpu_depth": "maybe"},
                ):
                    with self.subTest(bad=bad_overrides):
                        with self.assertRaises(RuntimeError):
                            mod._build_robot_nodes(_base_launch_context("lifter_amr", world, **bad_overrides))

                with self.assertRaises(RuntimeError):
                    mod._build_robot_nodes(
                        _base_launch_context("generic_diff_drive", world, enable_gpu_depth="true")
                    )


class RunGazeboSimDepthModeCliTests(unittest.TestCase):
    def _run(self, script: pathlib.Path, args: list[str], extra_env: dict[str, str] | None = None) -> subprocess.CompletedProcess[str]:
        env = dict(os.environ)
        if extra_env:
            env.update(extra_env)
        return subprocess.run(
            ["bash", str(script), *args],
            env=env,
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
        )

    def test_gpu_host_auto_depth_mode_gui_vs_headless_and_explicit_overrides(self) -> None:
        with tempfile.TemporaryDirectory(prefix="sim_depth_gpu_host_") as tmp:
            sim_sh = _make_stubbed_sim_tree(pathlib.Path(tmp), resolved_gpu="nvidia")

            # 1. Headless + --enable-depth (default --depth-mode auto) keeps fast CPU 64x48 hook for rolltainer gates.
            r_hl = self._run(
                sim_sh,
                ["--headless", "--robot", "lifter_amr", "--world", "calibration_room.sdf", "--enable-depth", "--dry-run"],
            )
            self.assertEqual(r_hl.returncode, 0, r_hl.stderr)
            self.assertIn("depth_mode=cpu", r_hl.stdout)
            self.assertIn("GAZEBO_SIM_DEPTH_MODE=cpu", r_hl.stdout)
            self.assertNotIn("depth_source:=d455", r_hl.stdout)

            # 2. Interactive --gui + --enable-depth on GPU host auto-selects full GPU stereo depth (depth_source:=d455).
            r_gui = self._run(
                sim_sh,
                ["--gui", "--robot", "lifter_amr", "--world", "calibration_room.sdf", "--enable-depth", "--dry-run"],
                extra_env={"DISPLAY": ":0"},
            )
            self.assertEqual(r_gui.returncode, 0, r_gui.stderr)
            self.assertIn("depth_mode=gpu", r_gui.stdout)
            self.assertIn("GAZEBO_SIM_DEPTH_MODE=gpu", r_gui.stdout)
            self.assertIn("depth_source:=d455", r_gui.stdout)

            # 3. --gui + --enable-depth + --depth-mode cpu keeps fast CPU hook even on GPU host.
            r_gui_cpu = self._run(
                sim_sh,
                [
                    "--gui", "--robot", "lifter_amr", "--world", "calibration_room.sdf",
                    "--enable-depth", "--depth-mode", "cpu", "--dry-run",
                ],
                extra_env={"DISPLAY": ":0"},
            )
            self.assertEqual(r_gui_cpu.returncode, 0, r_gui_cpu.stderr)
            self.assertIn("depth_mode=cpu", r_gui_cpu.stdout)
            self.assertNotIn("depth_source:=d455", r_gui_cpu.stdout)

            # 4. --headless + --enable-gpu-depth enables full GPU stereo depth cleanly.
            r_gpu = self._run(
                sim_sh,
                ["--headless", "--robot", "lifter_amr", "--world", "calibration_room.sdf", "--enable-gpu-depth", "--dry-run"],
            )
            self.assertEqual(r_gpu.returncode, 0, r_gpu.stderr)
            self.assertIn("depth_mode=gpu", r_gpu.stdout)
            self.assertIn("GAZEBO_SIM_ENABLE_DEPTH=1", r_gpu.stdout)
            self.assertIn("depth_source:=d455", r_gpu.stdout)
            self.assertIn("26575.sock", r_gpu.stdout)
            self.assertIn("26576.sock", r_gpu.stdout)

            # 5. --headless + --enable-depth --depth-mode gpu matches --enable-gpu-depth.
            r_mg = self._run(
                sim_sh,
                [
                    "--headless", "--robot", "lifter_amr", "--world", "calibration_room.sdf",
                    "--enable-depth", "--depth-mode", "gpu", "--dry-run",
                ],
            )
            self.assertEqual(r_mg.returncode, 0, r_mg.stderr)
            self.assertIn("depth_mode=gpu", r_mg.stdout)
            self.assertIn("depth_source:=d455", r_mg.stdout)

    def test_cpu_host_fallback_and_fail_closed_gpu_depth_guard(self) -> None:
        with tempfile.TemporaryDirectory(prefix="sim_depth_cpu_host_") as tmp:
            sim_sh = _make_stubbed_sim_tree(pathlib.Path(tmp), resolved_gpu="cpu")

            # 1. --gui + --enable-depth (--depth-mode auto) on CPU-only host falls back to CPU analytic depth.
            r_fb = self._run(
                sim_sh,
                ["--gui", "--robot", "lifter_amr", "--world", "calibration_room.sdf", "--enable-depth", "--dry-run"],
                extra_env={"DISPLAY": ":0"},
            )
            self.assertEqual(r_fb.returncode, 0, r_fb.stderr)
            self.assertIn("depth_mode=cpu", r_fb.stdout)
            self.assertIn("Depth auto fallback -> CPU", r_fb.stderr)
            self.assertNotIn("depth_source:=d455", r_fb.stdout)

            # 2. --enable-gpu-depth under --gpu auto on CPU-only host fails closed with SIM_FAIL[GPU_GATE].
            r_refuse = self._run(
                sim_sh,
                ["--headless", "--robot", "lifter_amr", "--world", "calibration_room.sdf", "--enable-gpu-depth", "--dry-run"],
            )
            self.assertEqual(r_refuse.returncode, 1, r_refuse.stdout)
            self.assertIn("SIM_FAIL[GPU_GATE]", r_refuse.stderr)
            self.assertIn("depth_mode:=gpu", r_refuse.stderr)

            # 3. --enable-gpu-depth with explicit --gpu cpu prints VOID warning and forwards depth_source:=d455.
            r_void = self._run(
                sim_sh,
                [
                    "--headless", "--gpu", "cpu", "--robot", "lifter_amr",
                    "--world", "calibration_room.sdf", "--enable-gpu-depth", "--dry-run",
                ],
            )
            self.assertEqual(r_void.returncode, 0, r_void.stderr)
            self.assertIn("VOID:", r_void.stderr)
            self.assertIn("depth_mode=gpu", r_void.stdout)
            self.assertIn("depth_source:=d455", r_void.stdout)

    def test_invalid_and_conflicting_depth_cli_options_fail_closed(self) -> None:
        cases = [
            (["--headless", "--gpu", "cpu", "--robot", "lifter_amr", "--depth-mode", "bogus", "--dry-run"], "unsupported --depth-mode"),
            (["--headless", "--gpu", "cpu", "--robot", "lifter_amr", "--enable-gpu-depth", "--depth-mode", "cpu", "--dry-run"], "conflicts with --depth-mode cpu"),
            (["--headless", "--gpu", "cpu", "--robot", "lifter_amr", "--enable-gpu-depth", "--dry-run", "--", "depth_source:=analytic"], "conflicts with GPU depth mode"),
            (["--headless", "--gpu", "cpu", "--robot", "lifter_amr", "--enable-gpu-depth", "--dry-run", "--", "enable_depth:=false"], "conflicts with enable_depth:=false"),
            (["--headless", "--gpu", "cpu", "--robot", "lifter_amr", "--enable-depth", "--depth-mode", "cpu", "--dry-run", "--", "depth_source:=d455"], "conflicts with --depth-mode cpu"),
            (["--headless", "--gpu", "cpu", "--robot", "generic_diff_drive", "--enable-gpu-depth", "--dry-run"], "requires front_depth or back_depth"),
        ]
        for argv, needle in cases:
            with self.subTest(argv=argv):
                res = self._run(RUN_SIM_SH, argv)
                self.assertEqual(res.returncode, 2, f"expected exit 2 for {argv}, got {res.returncode}: {res.stdout}")
                self.assertIn(needle, res.stderr)

    def test_tb3_d435_enable_depth_auto_promotes_to_realsense(self) -> None:
        r_ok = self._run(
            RUN_SIM_SH,
            ["--headless", "--gpu", "cpu", "--robot", "tb3_pi_omx", "--world", "calibration_room.sdf", "--enable-depth", "--dry-run"],
        )
        self.assertEqual(r_ok.returncode, 0, r_ok.stderr)
        self.assertIn("depth_source:=realsense", r_ok.stdout)

        r_cpu = self._run(
            RUN_SIM_SH,
            ["--headless", "--gpu", "cpu", "--robot", "tb3_pi_omx", "--world", "calibration_room.sdf", "--enable-depth", "--depth-mode", "cpu", "--dry-run"],
        )
        self.assertEqual(r_cpu.returncode, 2, r_cpu.stdout)
        self.assertIn("RealSense D435 GPU depth only", r_cpu.stderr)

        with tempfile.TemporaryDirectory(prefix="gz_tb3_depth_mode_") as tmp, _load_launch_module(MODELS_DIR) as mod:
            world = pathlib.Path(tmp) / "w.sdf"
            world.write_text('<sdf version="1.9"><world name="w"></world></sdf>', encoding="utf-8")
            actions = mod._build_robot_nodes(
                _base_launch_context("tb3_pi_omx", world, enable_depth="true")
            )
            bp = _nodes_by_exec(actions, "gazebo_sim_link_bridge_node")[0].parameters[0]
            self.assertEqual(bp["depth_source"], "realsense")
            self.assertTrue(bp["enable_depth_0"])
            self.assertFalse(bp["enable_depth_1"])
            with self.assertRaisesRegex(RuntimeError, "RealSense D435 GPU depth only"):
                mod._build_robot_nodes(
                    _base_launch_context("tb3_pi_omx", world, enable_depth="true", depth_mode="cpu")
                )


class BridgeClockConsistencySourceGuards(unittest.TestCase):
    def test_bridge_sources_implement_sim_clock_consistency_fixes(self) -> None:
        imu_src = (BRIDGE_DIR / "src" / "ImuNoiseDelayNode.cpp").read_text(encoding="utf-8")
        self.assertIn("raw_sim_ns", imu_src)
        self.assertIn("sample_time_ns", imu_src)

        bridge_src = "\n".join(
            p.read_text(encoding="utf-8") for p in sorted((BRIDGE_DIR / "src").glob("*.cpp"))
        )
        self.assertIn('gz_node_->Subscribe("/clock", &GazeboSimLinkBridge::onGzClock, this);', bridge_src)
        self.assertNotIn("enable_sim_clock || enable_depth || enable_cameras", bridge_src)
        self.assertIn("recv_mono_ns = steadyNowNs()", bridge_src)

        depth_src = (BRIDGE_DIR / "src" / "DepthRelay.cpp").read_text(encoding="utf-8")
        self.assertIn("last_capture_ns", depth_src)
        self.assertIn("sim_advanced", depth_src)


if __name__ == "__main__":
    unittest.main()
