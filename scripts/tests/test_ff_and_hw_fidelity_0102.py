#!/usr/bin/env python3
"""Unit & contract tests for 2027-01-02 fast-forward clock coverage and hardware-fidelity upgrades."""
from __future__ import annotations

import asyncio
import contextlib
import importlib.util
import math
import os
import pathlib
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest
import xml.etree.ElementTree as ET

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
SCRIPTS_DIR = REPO_ROOT / "scripts"
RUNTIME_DIR = SCRIPTS_DIR / "runtime"
LIB_DIR = SCRIPTS_DIR / "lib"
LAUNCH_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch"
MODELS_DIR = REPO_ROOT / "models"

for _p in (str(LIB_DIR), str(RUNTIME_DIR), str(LAUNCH_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import gzs1_edge_relay  # noqa: E402
import realism_presets as rp  # noqa: E402
import sim_clock_client  # noqa: E402


def _make_sim_clock_frame(sim_ns: int, paused: bool = False, rtf: float = 2.0, seq: int = 1) -> bytes:
    del rtf
    header = struct.pack("<IHHHHIqII", 0x31535A47, 1, 9, 0, 0, seq, sim_ns, 16, 0)
    payload = struct.pack("<qII", sim_ns, 1 if paused else 0, 0)
    return header + payload


class _FakeZmtpClockPub:
    """Minimal ZMTP 3.0 NULL PUB server pushing synthetic SIM_CLOCK frames at accelerated sim speed."""

    def __init__(self, speed: float = 5.0, tick_wall_s: float = 0.005) -> None:
        self._speed = speed
        self._tick_wall_s = tick_wall_s
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("127.0.0.1", 0))
        self.port = self._sock.getsockname()[1]
        self._sock.listen(4)
        self._sock.setblocking(False)
        self._stop = threading.Event()
        self._paused = threading.Event()
        self._sim_ns = 100_000_000
        self._thread = threading.Thread(target=self._run, daemon=True)

    @property
    def endpoint(self) -> str:
        return f"tcp://127.0.0.1:{self.port}"

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)
        try:
            self._sock.close()
        except OSError:
            pass

    def _run(self) -> None:
        clients: list[socket.socket] = []
        seq = 0
        try:
            while not self._stop.is_set():
                try:
                    conn, _ = self._sock.accept()
                    conn.settimeout(1.0)
                    # Complete ZMTP 3.0 NULL PUB handshake.
                    conn.sendall(gzs1_edge_relay.ZMTP_GREETING)
                    sim_clock_client._recv_exact(conn, 64)
                    conn.sendall(gzs1_edge_relay._make_ready_frame("PUB"))
                    fl = sim_clock_client._recv_exact(conn, 1)[0]
                    sz = (
                        struct.unpack(">Q", sim_clock_client._recv_exact(conn, 8))[0]
                        if (fl & 0x02)
                        else sim_clock_client._recv_exact(conn, 1)[0]
                    )
                    sim_clock_client._recv_exact(conn, sz)
                    # Drain client's 1-byte SUB topic frame (0x00 0x01 0x01).
                    fl2 = sim_clock_client._recv_exact(conn, 1)[0]
                    sz2 = (
                        struct.unpack(">Q", sim_clock_client._recv_exact(conn, 8))[0]
                        if (fl2 & 0x02)
                        else sim_clock_client._recv_exact(conn, 1)[0]
                    )
                    sim_clock_client._recv_exact(conn, sz2)
                    conn.settimeout(0.5)
                    clients.append(conn)
                except (BlockingIOError, socket.timeout):
                    pass
                except OSError:
                    break
                if not self._paused.is_set():
                    self._sim_ns += int(self._tick_wall_s * self._speed * 1e9)
                seq += 1
                frame = gzs1_edge_relay._encode_zmtp_frame(
                    0x00, _make_sim_clock_frame(self._sim_ns, self._paused.is_set(), self._speed, seq)
                )
                alive: list[socket.socket] = []
                for c in clients:
                    try:
                        c.sendall(frame)
                        alive.append(c)
                    except OSError:
                        try:
                            c.close()
                        except OSError:
                            pass
                clients = alive
                time.sleep(self._tick_wall_s)
        finally:
            for c in clients:
                try:
                    c.close()
                except OSError:
                    pass


class SimClockClientTests(unittest.TestCase):
    def test_sync_and_async_sim_clock_sleep_track_accelerated_clock(self) -> None:
        pub = _FakeZmtpClockPub(speed=5.0, tick_wall_s=0.004)
        pub.start()
        try:
            with sim_clock_client.SimClockClient(pub.endpoint) as client:
                self.assertTrue(client.wait_ready(timeout_s=2.0))
                t0_wall = time.monotonic()
                t0_sim = client.now_s()
                client.sleep_s(0.40, max_wall_s=2.0)
                dt_sim = client.now_s() - t0_sim
                dt_wall = time.monotonic() - t0_wall
                self.assertGreaterEqual(dt_sim, 0.38)
                self.assertLess(dt_wall, 0.35, f"expected ~0.08s wall at 5x, took {dt_wall:.3f}s")

            async def _check_async() -> tuple[float, float]:
                stop = asyncio.Event()
                ac = sim_clock_client.AsyncSimClockClient(pub.endpoint)
                tasks = ac.start(stop)
                try:
                    ok = await ac.wait_ready(timeout_s=2.0)
                    self.assertTrue(ok)
                    tw0 = time.monotonic()
                    ts0 = ac.now_s()
                    await ac.sleep_s(0.35, stop=stop)
                    return (ac.now_s() - ts0, time.monotonic() - tw0)
                finally:
                    stop.set()
                    for t in tasks:
                        t.cancel()
                    await asyncio.gather(*tasks, return_exceptions=True)

            dt_sim_a, dt_wall_a = asyncio.run(_check_async())
            self.assertGreaterEqual(dt_sim_a, 0.33)
            self.assertLess(dt_wall_a, 0.35)
        finally:
            pub.stop()


class FastForwardCliAndFleetWiringTests(unittest.TestCase):
    def test_run_gazebo_sim_accepts_clock_mode_and_0102_presets_in_dry_run(self) -> None:
        for preset in ("lifter_rig_0102", "smart_cart_0102"):
            with self.subTest(preset=preset):
                p = subprocess.run(
                    [
                        "bash", str(REPO_ROOT / "scripts" / "run_gazebo_sim.sh"),
                        "--dry-run", "--headless", "--gpu", "cpu",
                        "--robot", "lifter_amr" if preset.startswith("lifter") else "trolley_cart",
                        "--world", "basic/calibration_room.sdf",
                        "--realism", preset,
                        "--clock-mode", "fast_forward",
                        "--sim-speed", "2",
                        "--max-proven-speed", "2",
                        "--image", "gazebo_sim:local",
                    ],
                    capture_output=True, text=True, timeout=15, check=False,
                )
                self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
                self.assertIn(f"realism:={preset}", p.stdout)
                self.assertIn("clock_mode=fast_forward", p.stdout)
                self.assertIn("max_allowed_rtf:=2", p.stdout)

    def test_runtime_helpers_expose_sim_clock_flags(self) -> None:
        for rel, flag in (
            ("scripts/runtime/d2d_link_impair.py", "--sim-clock-endpoint"),
            ("scripts/runtime/sensor_switch.py", "--sim-clock-endpoint"),
            ("scripts/runtime/drive_fault_switch.py", "--sim-clock-endpoint"),
            ("scripts/runtime/record_contacts.py", "--sim-time-duration"),
        ):
            p = subprocess.run(
                [sys.executable, str(REPO_ROOT / rel), "--help"],
                capture_output=True, text=True, timeout=10, check=False,
            )
            self.assertEqual(p.returncode, 0, f"{rel} --help failed: {p.stderr}")
            self.assertIn(flag, p.stdout, f"{rel} missing {flag}")

    def test_fleet_launch_wires_fast_forward_env_sim_clock_and_realism(self) -> None:
        class _FakeNode:
            def __init__(self, **kwargs):
                self.kwargs = kwargs
                self.executable = kwargs.get("executable")
                self.parameters = kwargs.get("parameters", [])

        class _FakeAction:
            def __init__(self, *args, **kwargs):
                self.args = args
                self.kwargs = kwargs

        class _FakeGroup:
            def __init__(self, actions):
                self.actions = actions

        class _FakeLaunchConfiguration:
            def __init__(self, name: str):
                self.name = name

            def perform(self, context: dict[str, str]) -> str:
                return str(context.get(self.name, ""))

        checks_dir = str(SCRIPTS_DIR / "checks")
        if checks_dir not in sys.path:
            sys.path.insert(0, checks_dir)
        from check_fleet_config import validate_and_resolve_fleet  # noqa: E402

        stub_names = (
            "ament_index_python", "ament_index_python.packages",
            "launch", "launch.actions", "launch.event_handlers", "launch.events",
            "launch.launch_description_sources", "launch.substitutions",
            "launch_ros", "launch_ros.actions", "launch_ros.parameter_descriptions",
        )
        saved = {n: sys.modules.get(n) for n in stub_names}
        try:
            for name in stub_names:
                mod = types.ModuleType(name)
                if name == "launch_ros.actions":
                    mod.Node = _FakeNode  # type: ignore[attr-defined]
                    mod.PushRosNamespace = _FakeAction  # type: ignore[attr-defined]
                elif name == "launch.actions":
                    mod.GroupAction = _FakeGroup  # type: ignore[attr-defined]
                    mod.__getattr__ = lambda _a: _FakeAction  # type: ignore[method-assign]
                elif name == "launch.substitutions":
                    mod.LaunchConfiguration = _FakeLaunchConfiguration  # type: ignore[attr-defined]
                    mod.Command = _FakeAction  # type: ignore[attr-defined]
                else:
                    mod.__getattr__ = lambda _a: _FakeAction  # type: ignore[method-assign]
                sys.modules[name] = mod

            fleet_py = LAUNCH_DIR / "fleet_sim.launch.py"
            spec = importlib.util.spec_from_file_location("fleet_launch_ff_test", fleet_py)
            assert spec and spec.loader
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            mod.MODELS_ROOT = str(MODELS_DIR)
            mod.WORLDS_ROOT = str(REPO_ROOT / "worlds")

            with tempfile.TemporaryDirectory(prefix="fleet_ff_") as td:
                world = pathlib.Path(td) / "world.sdf"
                world.write_text(
                    '<sdf version="1.9"><world name="default">'
                    '<physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size>'
                    '<real_time_factor>1.0</real_time_factor></physics></world></sdf>\n',
                    encoding="utf-8",
                )
                import json as _json
                raw_fleet = {
                    "fleet_schema_version": 1,
                    "world": "basic/calibration_room.sdf",
                    "fleet_seed": 42,
                    "transport_mode": "gzs1",
                    "robots": [
                        {"name": "r1", "model": "trolley_cart", "spawn": {"x": 0.0, "y": 0.0, "z": 0.02, "yaw": 0.0}},
                        {"name": "r2", "model": "trolley_cart", "spawn": {"x": -1.8, "y": 0.0, "z": 0.02, "yaw": 0.0}},
                    ],
                }
                resolved = validate_and_resolve_fleet(raw_fleet, sim_dir=str(REPO_ROOT))
                fleet_json = pathlib.Path(td) / "fleet.json"
                fleet_json.write_text(_json.dumps(resolved), encoding="utf-8")
                ctx = {
                    "fleet_json": str(fleet_json),
                    "world": str(world),
                    "headless": "true",
                    "sim_seed": "42",
                    "transport_mode": "gzs1",
                    "bind_host": "127.0.0.1",
                    "realism": "smart_cart_0102",
                    "clock_mode": "fast_forward",
                    "sim_speed": "2.0",
                    "max_allowed_rtf": "2.0",
                    "wait_for_unpause": "true",
                }
                actions = mod._build_fleet_actions(ctx)
                # Verify GAZEBO_SIM_USE_SIM_TIME_CLOCK=1 is set for plugins inside gz sim.
                set_envs = [a.args for a in actions if isinstance(a, _FakeAction) and len(a.args) == 2]
                self.assertIn(("GAZEBO_SIM_USE_SIM_TIME_CLOCK", "1"), set_envs)
                groups = [a for a in actions if isinstance(a, _FakeGroup)]
                self.assertEqual(len(groups), 2)
                for g in groups:
                    bridges = [n for n in g.actions if isinstance(n, _FakeNode) and n.executable == "gazebo_sim_link_bridge_node"]
                    self.assertEqual(len(bridges), 1)
                    p = bridges[0].parameters[0]
                    self.assertTrue(p["use_sim_time_clock"])
                    self.assertTrue(p["embed_imu"])
                    self.assertAlmostEqual(p["sim_clock_rate_hz"], 500.0)
                    self.assertEqual(p["step_dt_ns"], 1_000_000)
                    rsps = [n for n in g.actions if isinstance(n, _FakeNode) and n.executable == "robot_state_publisher"]
                    self.assertEqual(len(rsps), 1)
                    toks = [str(t) for t in rsps[0].parameters[0]["robot_description"].args[0].args[0] if str(t).strip()]
                    self.assertIn("drive_wheel_mu1:=0.56", toks)
                    self.assertIn("drive_wheel_mu2:=0.60", toks)
        finally:
            for n, orig in saved.items():
                if orig is None:
                    sys.modules.pop(n, None)
                else:
                    sys.modules[n] = orig


class HardwareFidelityPresetsAndXacroTests(unittest.TestCase):
    def test_opt_in_0102_presets_and_untouched_baseline_parity(self) -> None:
        l1231 = rp.resolve_realism_overrides("lifter_rig_1231", "lifter_amr")
        l0102 = rp.resolve_realism_overrides("lifter_rig_0102", "lifter_amr")
        self.assertNotIn("max_brake_torque_nm", l1231)
        self.assertNotIn("decel_limit_rad_s2", l1231)
        self.assertNotIn("payload_length_m", l1231)
        self.assertNotIn("payload_width_m", l1231)
        self.assertNotIn("payload_height_m", l1231)
        self.assertEqual(l0102["max_brake_torque_nm"], "1.75")
        self.assertEqual(l0102["decel_limit_rad_s2"], "20.0")
        self.assertEqual(l0102["payload_length_m"], "0.600")
        self.assertEqual(l0102["payload_width_m"], "1.400")
        self.assertEqual(l0102["payload_height_m"], "0.900")
        self.assertEqual(l1231["lidar_1_mount_offset_x_m"], "0.0067")
        self.assertEqual(l1231["lidar_1_mount_offset_y_m"], "-0.0067")
        self.assertEqual(l1231["lidar_1_mount_offset_yaw_rad"], "0.0")
        self.assertEqual(l0102["lidar_1_mount_offset_x_m"], "0.0135")
        self.assertEqual(l0102["lidar_1_mount_offset_y_m"], "0.0041")
        self.assertEqual(l0102["lidar_1_mount_offset_yaw_rad"], "0.0")
        for k, v in l1231.items():
            if k in ("lidar_1_mount_offset_x_m", "lidar_1_mount_offset_y_m"):
                continue
            self.assertEqual(l0102[k], v, f"lifter_rig_0102 drifted from lifter_rig_1231 on {k}")

        c1231 = rp.resolve_realism_overrides("smart_cart_1231", "trolley_cart")
        c0102 = rp.resolve_realism_overrides("smart_cart_0102", "trolley_cart")
        self.assertEqual(c1231["drive_wheel_mu1"], "0.42")
        self.assertEqual(c1231["drive_wheel_mu2"], "0.45")
        self.assertNotIn("max_brake_torque_nm", c1231)
        self.assertNotIn("lidar_0_turn_seam_deg", c1231)
        self.assertEqual(c0102["drive_wheel_mu1"], "0.56")
        self.assertEqual(c0102["drive_wheel_mu2"], "0.60")
        self.assertEqual(c0102["max_brake_torque_nm"], "24.0")
        self.assertEqual(c0102["camera_4_fps"], "20")
        self.assertEqual(c0102["lidar_0_turn_seam_deg"], "0.0")
        self.assertEqual(c0102["imu_dropout_rate_hz"], "0.0")
        self.assertEqual(c0102["imu_dropout_min_s"], "0.0")
        self.assertEqual(c0102["imu_dropout_max_s"], "0.0")
        self.assertEqual(c0102["wheel_dropout_rate_hz"], "0.0")
        self.assertEqual(c0102["wheel_dropout_min_s"], "0.0")
        self.assertEqual(c0102["wheel_dropout_max_s"], "0.0")
        self.assertEqual(c1231["imu_dropout_rate_hz"], "0.025")
        self.assertEqual(c1231["wheel_dropout_rate_hz"], "0.015")
        self.assertEqual(c1231["wheel_dropout_min_s"], "0.17")
        self.assertEqual(c1231["wheel_dropout_max_s"], "0.40")
        c1230 = rp.resolve_realism_overrides("smart_cart_1230", "trolley_cart")
        self.assertEqual(c1230["imu_dropout_rate_hz"], "0.025")
        self.assertEqual(c1230["wheel_dropout_rate_hz"], "0.015")
        presets_txt = (REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "config" / "realism_presets.yaml").read_text(
            encoding="utf-8"
        )
        warn_line = "artificial IMU and wheel holes, seen on no real cart: not for a judgement on SLAM or a planner"
        self.assertGreaterEqual(presets_txt.count(warn_line), 2)
        for k, v in c1231.items():
            if k in (
                "drive_wheel_mu1",
                "drive_wheel_mu2",
                "imu_dropout_rate_hz",
                "imu_dropout_min_s",
                "imu_dropout_max_s",
                "wheel_dropout_rate_hz",
                "wheel_dropout_min_s",
                "wheel_dropout_max_s",
            ):
                continue
            self.assertEqual(c0102[k], v, f"smart_cart_0102 drifted from smart_cart_1231 on {k}")

    def test_xacro_lifter_brake_and_tb3_reported_limits_and_stationary_encoder(self) -> None:
        xacro_bin = shutil.which("xacro")
        if not xacro_bin:
            self.skipTest("xacro not installed on PATH")

        # 1. Lifter default omits <max_brake_torque_nm> and keeps decel_limit_rad_s2=10.0.
        lifter_xacro = MODELS_DIR / "lifter_amr" / "lifter_amr.urdf.xacro"
        p_def = subprocess.run([xacro_bin, str(lifter_xacro)], capture_output=True, text=True, check=False)
        self.assertEqual(p_def.returncode, 0, p_def.stderr)
        self.assertNotIn("<max_brake_torque_nm>", p_def.stdout)
        self.assertIn("<decel_limit_rad_s2>10.0</decel_limit_rad_s2>", p_def.stdout)

        p_brk = subprocess.run(
            [
                xacro_bin, str(lifter_xacro),
                "max_brake_torque_nm:=1.75", "decel_limit_rad_s2:=20.0",
                "payload_mass_kg:=80.0",
                "payload_length_m:=0.600", "payload_width_m:=1.400", "payload_height_m:=0.900",
            ],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(p_brk.returncode, 0, p_brk.stderr)
        self.assertIn("<max_brake_torque_nm>1.75</max_brake_torque_nm>", p_brk.stdout)
        self.assertIn("<decel_limit_rad_s2>20.0</decel_limit_rad_s2>", p_brk.stdout)
        r_brk = ET.fromstring(p_brk.stdout)
        pl_in = r_brk.find("./link[@name='payload_link']/inertial/inertia")
        self.assertIsNotNone(pl_in)
        assert pl_in is not None
        self.assertAlmostEqual(float(pl_in.attrib["izz"]), 80.0 * (0.600**2 + 1.400**2) / 12.0, places=4)
        self.assertAlmostEqual(float(pl_in.attrib["ixx"]), 80.0 * (1.400**2 + 0.900**2) / 12.0, places=4)
        self.assertAlmostEqual(float(pl_in.attrib["iyy"]), 80.0 * (0.600**2 + 0.900**2) / 12.0, places=4)

        # 2. TB3 TiM571 SO-ARM101 shifts URDF DART hard stops + emits reported-frame & stationary encoder tags.
        tb3_xacro = MODELS_DIR / "tb3_pi_tim571_so101" / "tb3_pi_tim571_so101.urdf.xacro"
        p_tb3 = subprocess.run(
            [
                xacro_bin, str(tb3_xacro),
                "enable_arm:=true", "arm_realism_preset:=calibrated",
                "arm_joint_1_zero_offset_deg:=24.2",
            ],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(p_tb3.returncode, 0, p_tb3.stderr)
        root = ET.fromstring(p_tb3.stdout)
        sp_lim = root.find("./joint[@name='shoulder_pan']/limit")
        self.assertIsNotNone(sp_lim)
        assert sp_lim is not None
        self.assertAlmostEqual(float(sp_lim.attrib["lower"]), -2.02458 - math.radians(24.2), places=4)
        self.assertAlmostEqual(float(sp_lim.attrib["upper"]), 2.02458 - math.radians(24.2), places=4)
        arm_p = root.find(".//plugin[@filename='libGzs1ArmPlugin.so']")
        self.assertIsNotNone(arm_p)
        assert arm_p is not None
        self.assertEqual(arm_p.findtext("joint_limits_in_reported_frame"), "true")
        self.assertAlmostEqual(float(arm_p.findtext("joint_stationary_vel_eps_rad_s") or "0"), 0.005, places=6)

        # 3. arm_mount_rpy override works cleanly.
        p_rpy = subprocess.run(
            [xacro_bin, str(tb3_xacro), "arm_mount_rpy:=0 0 0.42237"],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(p_rpy.returncode, 0, p_rpy.stderr)
        r_rpy = ET.fromstring(p_rpy.stdout)
        base_j = r_rpy.find("./joint[@name='so101_base_joint']/origin")
        self.assertIsNotNone(base_j)
        assert base_j is not None
        self.assertEqual(base_j.attrib["rpy"], "0 0 0.42237")

        # 4. tb3_pi_so101 remains untouched (no reported-frame or stationary encoder tags).
        p_so = subprocess.run(
            [xacro_bin, str(MODELS_DIR / "tb3_pi_so101" / "tb3_pi_so101.urdf.xacro"), "enable_arm:=true"],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(p_so.returncode, 0, p_so.stderr)
        self.assertNotIn("<joint_limits_in_reported_frame>", p_so.stdout)
        self.assertNotIn("<joint_stationary_vel_eps_rad_s>", p_so.stdout)

        # 5. trolley_cart camera_4_fps defaults to camera_fps and overrides only camera_4 update_rate.
        cart_xacro = MODELS_DIR / "trolley_cart" / "trolley_cart.urdf.xacro"
        p_cdef = subprocess.run(
            [xacro_bin, str(cart_xacro), "enable_cameras:=true", "camera_fps:=30"],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(p_cdef.returncode, 0, p_cdef.stderr)
        p_c20 = subprocess.run(
            [xacro_bin, str(cart_xacro), "enable_cameras:=true", "camera_fps:=30", "camera_4_fps:=20"],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(p_c20.returncode, 0, p_c20.stderr)
        r_cdef = ET.fromstring(p_cdef.stdout)
        r_c20 = ET.fromstring(p_c20.stdout)
        s0_def = r_cdef.find(".//sensor[@name='camera_0_sensor']/update_rate")
        s4_def = r_cdef.find(".//sensor[@name='camera_4_sensor']/update_rate")
        s0_20 = r_c20.find(".//sensor[@name='camera_0_sensor']/update_rate")
        s4_20 = r_c20.find(".//sensor[@name='camera_4_sensor']/update_rate")
        self.assertEqual(s0_def.text.strip(), "30")
        self.assertEqual(s4_def.text.strip(), "30")
        self.assertEqual(s0_20.text.strip(), "30")
        self.assertEqual(s4_20.text.strip(), "20")


if __name__ == "__main__":
    unittest.main()
