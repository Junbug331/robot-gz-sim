#!/usr/bin/env python3
"""Targeted unit and loopback tests for buildpool --kind sim readiness."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest

REPO_ROOT = Path(__file__).resolve().parents[2]
RUN_SIM_SH = REPO_ROOT / "scripts" / "run_gazebo_sim.sh"
RUNTIME_DIR = REPO_ROOT / "scripts" / "runtime"
HEARTBEAT_PY = RUNTIME_DIR / "pool_sim_rtf_heartbeat.py"
CELL_WRAPPER_SH = RUNTIME_DIR / "run_pool_sim_cell.sh"

if str(RUNTIME_DIR) not in sys.path:
    sys.path.insert(0, str(RUNTIME_DIR))

import pool_sim_rtf_heartbeat as hb  # noqa: E402


def _clean_sim_env(extra: dict[str, str] | None = None) -> dict[str, str]:
    env = dict(os.environ)
    for key in (
        "GAZEBO_SIM_SLOT",
        "GAZEBO_SIM_CPUSET_CPUS",
        "GAZEBO_SIM_IMAGE",
        "BUILDPOOL_SIM_SLOT",
        "BUILDPOOL_SIM_CPUSET",
        "BUILDPOOL_SIM_RUN_ID",
        "BUILDPOOL_SIM_RTF_FILE",
        "BUILDPOOL_SIM_CELL",
        "BUILDPOOL_IMAGE",
        "GZ_SIM_CPUSET",
        "GZ_WEB_CPUSET",
        "GZ_WEB_DOCKER_LABELS",
    ):
        env.pop(key, None)
    if extra:
        env.update(extra)
    return env


def _dry_run(extra_args: list[str], env_extra: dict[str, str] | None = None) -> subprocess.CompletedProcess[str]:
    cmd = [
        "bash",
        str(RUN_SIM_SH),
        "--dry-run",
        "--headless",
        "--gpu",
        "cpu",
        "--robot",
        "lifter_amr",
        "--world",
        "basic/calibration_room.sdf",
        *extra_args,
    ]
    return subprocess.run(cmd, capture_output=True, text=True, env=_clean_sim_env(env_extra), timeout=20, check=False)


def _encode_sim_clock_gzs1(sim_time_ns: int, seq: int = 1, paused: bool = False) -> bytes:
    hdr = struct.pack(
        "<IHHHHIqII",
        hb.GZS1_MAGIC,
        hb.GZS1_VERSION,
        hb.GZS1_TYPE_SIM_CLOCK,
        0,
        0,
        seq,
        time.monotonic_ns(),
        hb.GZS1_SIM_CLOCK_PAYLOAD_BYTES,
        0,
    )
    payload = struct.pack("<qII", int(sim_time_ns), 1 if paused else 0, 0)
    return hdr + payload


class _MockZmtpPubServer:
    """Minimal stdlib ZMTP 3.0 NULL PUB server for loopback heartbeat tests."""

    def __init__(self, frame_factory) -> None:
        self._frame_factory = frame_factory
        self._stop = threading.Event()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("127.0.0.1", 0))
        self.port = int(self._sock.getsockname()[1])
        self._sock.listen(2)
        self._sock.settimeout(0.1)
        self._thread = threading.Thread(target=self._serve, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=3.0)
        try:
            self._sock.close()
        except OSError:
            pass

    def _serve(self) -> None:
        while not self._stop.is_set():
            try:
                conn, _ = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            try:
                conn.settimeout(1.0)
                conn.sendall(hb.ZMTP_GREETING)
                _ = hb._recv_exact(conn, 64, time.monotonic() + 1.0)
                conn.sendall(hb._make_ready_frame("PUB"))
                _ = hb.ZmtpSubStream._read_frame(time.monotonic() + 1.0, conn)  # READY
                _ = hb.ZmtpSubStream._read_frame(time.monotonic() + 1.0, conn)  # SUB prefix
                seq = 0
                start_mono = time.monotonic()
                while not self._stop.is_set():
                    elapsed = time.monotonic() - start_mono
                    payload = self._frame_factory(seq, elapsed)
                    conn.sendall(hb._encode_zmtp_frame(0x00, payload))
                    seq += 1
                    time.sleep(0.05)
            except OSError:
                pass
            finally:
                try:
                    conn.close()
                except OSError:
                    pass


class RunGazeboSimBuildpoolEnvTests(unittest.TestCase):
    def test_unset_buildpool_env_preserves_default_behavior(self) -> None:
        p = _dry_run(["--enable-sim-clock", "--expose-ground-truth"])
        self.assertEqual(p.returncode, 0, msg=p.stderr)
        out = p.stdout
        self.assertIn("DRY_RUN: PASS", out)
        self.assertIn("slot=0", out)
        self.assertIn("cpuset=none", out)
        docker_line = next(ln for ln in out.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
        self.assertNotIn("--cpuset-cpus", docker_line)
        self.assertNotIn("buildpool_run=", docker_line)
        self.assertIn("gazebo_sim:local", docker_line)
        self.assertIn("127.0.0.1:26550=", out)
        self.assertIn("127.0.0.1:26549=", out)
        self.assertIn("127.0.0.1:26595=", out)

    def test_buildpool_env_defaults_apply_slot_cpuset_image_and_label(self) -> None:
        p = _dry_run(
            ["--enable-sim-clock", "--expose-ground-truth"],
            env_extra={
                "BUILDPOOL_SIM_SLOT": "2",
                "BUILDPOOL_SIM_CPUSET": "8-15",
                "BUILDPOOL_SIM_RUN_ID": "sim_lease_2026_abc",
                "BUILDPOOL_SIM_CELL": "gpu-depth",
                "BUILDPOOL_IMAGE": "ghcr.io/junbug331/gazebo_sim:21896fe",
            },
        )
        self.assertEqual(p.returncode, 0, msg=p.stderr)
        out = p.stdout
        self.assertIn("DRY_RUN: PASS", out)
        self.assertIn("slot=2", out)
        self.assertIn("cpuset=8-15", out)
        docker_line = next(ln for ln in out.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
        self.assertIn("--cpuset-cpus 8-15", docker_line)
        self.assertIn("--label buildpool_run=sim_lease_2026_abc", docker_line)
        self.assertIn("--label gazebo_sim_slot=2", docker_line)
        self.assertIn("ghcr.io/junbug331/gazebo_sim:21896fe", docker_line)
        self.assertRegex(out, r"127\.0\.0\.1:26750=[^ ]+/26550\.sock")
        self.assertRegex(out, r"127\.0\.0\.1:26749=[^ ]+/26549\.sock")
        self.assertRegex(out, r"127\.0\.0\.1:26795=[^ ]+/26595\.sock")

    def test_gz_sim_cpuset_takes_precedence_over_buildpool_sim_cpuset(self) -> None:
        # GZ_SIM_CPUSET (disjoint half exported by run_pool_sim_cell.sh) wins over BUILDPOOL_SIM_CPUSET.
        p_split = _dry_run(
            [],
            env_extra={
                "BUILDPOOL_SIM_CPUSET": "0-7",
                "GZ_SIM_CPUSET": "0-3",
                "GZ_WEB_CPUSET": "4-7",
            },
        )
        self.assertEqual(p_split.returncode, 0, msg=p_split.stderr)
        self.assertIn("cpuset=0-3", p_split.stdout)
        docker_split = next(ln for ln in p_split.stdout.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
        self.assertIn("--cpuset-cpus 0-3", docker_split)
        self.assertNotIn("--cpuset-cpus 0-7", docker_split)

        # Explicit GAZEBO_SIM_CPUSET_CPUS still takes precedence over GZ_SIM_CPUSET.
        p_explicit_env = _dry_run(
            [],
            env_extra={
                "GAZEBO_SIM_CPUSET_CPUS": "2-3",
                "GZ_SIM_CPUSET": "0-3",
                "BUILDPOOL_SIM_CPUSET": "0-7",
            },
        )
        self.assertEqual(p_explicit_env.returncode, 0, msg=p_explicit_env.stderr)
        self.assertIn("cpuset=2-3", p_explicit_env.stdout)

        # End-to-end through run_pool_sim_cell.sh: Gazebo gets the disjoint GZ_SIM_CPUSET half, not full BUILDPOOL_SIM_CPUSET.
        env_cell = _clean_sim_env({"BUILDPOOL_SIM_CPUSET": "0-7"})
        proc_cell = subprocess.run(
            [
                "bash",
                str(CELL_WRAPPER_SH),
                "--",
                "bash",
                "-c",
                'echo "WRAPPER_GZ_SIM_CPUSET=${GZ_SIM_CPUSET:-}"; '
                'echo "WRAPPER_GZ_WEB_CPUSET=${GZ_WEB_CPUSET:-}"; '
                f'exec bash "{RUN_SIM_SH}" --dry-run --headless --gpu cpu --robot lifter_amr --world basic/calibration_room.sdf',
            ],
            env=env_cell,
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
        )
        self.assertEqual(proc_cell.returncode, 0, msg=proc_cell.stdout + proc_cell.stderr)
        kv = dict(ln.split("=", 1) for ln in proc_cell.stdout.splitlines() if ln.startswith("WRAPPER_GZ_"))
        self.assertTrue(kv.get("WRAPPER_GZ_SIM_CPUSET"))
        self.assertIn(f"cpuset={kv['WRAPPER_GZ_SIM_CPUSET']}", proc_cell.stdout)
        docker_cell = next(ln for ln in proc_cell.stdout.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
        self.assertIn(f"--cpuset-cpus {kv['WRAPPER_GZ_SIM_CPUSET']}", docker_cell)

    def test_explicit_cli_flags_override_buildpool_env_and_repeatable_labels(self) -> None:
        # Conflicting --slot 3 against leased BUILDPOOL_SIM_SLOT=1 must be refused (GZ-SLOT-ISOLATION).
        p_bad = _dry_run(
            ["--slot", "3"],
            env_extra={"BUILDPOOL_SIM_SLOT": "1"},
        )
        self.assertEqual(p_bad.returncode, 2, msg=p_bad.stdout + p_bad.stderr)
        self.assertIn("conflicts with leased BUILDPOOL_SIM_SLOT", p_bad.stderr)

        # Matching --slot 1 keeps lease isolation while explicit cpuset/image/labels override env defaults.
        p = _dry_run(
            [
                "--slot", "1",
                "--cpuset-cpus", "16-23",
                "--image", "custom/sim:override",
                "--docker-label", "owner.team=sim",
                "--docker-label", "cell=std",
            ],
            env_extra={
                "BUILDPOOL_SIM_SLOT": "1",
                "BUILDPOOL_SIM_CPUSET": "0-7",
                "BUILDPOOL_SIM_RUN_ID": "run-xyz-99",
                "BUILDPOOL_IMAGE": "ghcr.io/junbug331/gazebo_sim:21896fe",
            },
        )
        self.assertEqual(p.returncode, 0, msg=p.stderr)
        out = p.stdout
        self.assertIn("slot=1", out)
        self.assertIn("cpuset=16-23", out)
        docker_line = next(ln for ln in out.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
        self.assertIn("--cpuset-cpus 16-23", docker_line)
        self.assertIn("custom/sim:override", docker_line)
        self.assertNotIn("ghcr.io/junbug331/gazebo_sim:21896fe", docker_line)
        self.assertIn("--label owner.team=sim", docker_line)
        self.assertIn("--label cell=std", docker_line)
        self.assertIn("--label buildpool_run=run-xyz-99", docker_line)

        # Without a pool lease, explicit --slot 3 overrides GAZEBO_SIM_SLOT=1.
        p_unleased = _dry_run(["--slot", "3"], env_extra={"GAZEBO_SIM_SLOT": "1"})
        self.assertEqual(p_unleased.returncode, 0, msg=p_unleased.stderr)
        self.assertIn("slot=3", p_unleased.stdout)

        # Explicit --docker-label buildpool_run=... is not duplicated by BUILDPOOL_SIM_RUN_ID.
        p_dup = _dry_run(
            ["--docker-label", "buildpool_run=explicit-1"],
            env_extra={"BUILDPOOL_SIM_RUN_ID": "env-2"},
        )
        self.assertEqual(p_dup.returncode, 0, msg=p_dup.stderr)
        docker_dup = next(ln for ln in p_dup.stdout.splitlines() if ln.startswith("DRY_RUN_DOCKER_CMD:"))
        self.assertEqual(docker_dup.count("buildpool_run="), 1)
        self.assertIn("--label buildpool_run=explicit-1", docker_dup)

    def test_invalid_docker_label_and_run_id_refused(self) -> None:
        for bad_label in ("no_equals", "=empty_key", "bad key=val"):
            p = _dry_run(["--docker-label", bad_label])
            self.assertEqual(p.returncode, 2, msg=f"expected exit 2 for {bad_label!r}")
            self.assertIn("REFUSED:", p.stderr)

        p_bad_id = _dry_run([], env_extra={"BUILDPOOL_SIM_RUN_ID": "bad id;rm"})
        self.assertEqual(p_bad_id.returncode, 2)
        self.assertIn("REFUSED:", p_bad_id.stderr)

    def test_buildpool_image_is_explicit_and_does_not_fallback_to_latest(self) -> None:
        with tempfile.TemporaryDirectory(prefix="bp_img_preflight_") as td:
            bin_dir = Path(td) / "bin"
            bin_dir.mkdir()
            mock_docker = bin_dir / "docker"
            mock_docker.write_text(
                "#!/usr/bin/env bash\n"
                'if [ "${1:-}" = "info" ]; then exit 0; fi\n'
                'if [ "${1:-}" = "image" ] && [ "${2:-}" = "inspect" ]; then\n'
                '  last="${@: -1}"\n'
                '  if [ "$last" = "ghcr.io/junbug331/gazebo_sim:latest" ]; then echo "{}"; exit 0; fi\n'
                '  echo "No such image" >&2; exit 1\n'
                "fi\n"
                "exit 0\n",
                encoding="utf-8",
            )
            mock_docker.chmod(0o755)
            env = _clean_sim_env(
                {
                    "PATH": f"{bin_dir}:{os.environ.get('PATH', '')}",
                    "BUILDPOOL_IMAGE": "ghcr.io/junbug331/gazebo_sim:21896fe",
                }
            )
            proc = subprocess.run(
                ["bash", str(RUN_SIM_SH), "--headless", "--gpu", "cpu"],
                capture_output=True,
                text=True,
                env=env,
                timeout=20,
                check=False,
            )
            self.assertEqual(proc.returncode, 2, msg=proc.stdout + proc.stderr)
            self.assertIn("SIM_FAIL[IMAGE_MISSING]", proc.stderr)
            self.assertIn("ghcr.io/junbug331/gazebo_sim:21896fe", proc.stderr)
            self.assertNotIn("using local 'ghcr.io/junbug331/gazebo_sim:latest'", proc.stderr)


class PoolSimRtfHeartbeatTests(unittest.TestCase):
    def test_rolling_10s_minimum_of_1s_rtf_and_expiry(self) -> None:
        tracker = hb.RollingRtfTracker(window_s=1.0, horizon_s=10.0)
        sim_s = 0.0
        wall_s = 100.0

        # First 0.9 s: window not yet 1.0 s -> lowest_1s_rtf and mean_horizon_rtf are None (idle).
        for step in range(9):
            w = wall_s + step * 0.1
            s = sim_s + step * 0.1
            self.assertIsNone(tracker.add_sample(w, s))
        self.assertIsNone(tracker.lowest_1s_rtf(wall_s + 0.8))
        self.assertIsNone(tracker.mean_horizon_rtf(wall_s + 0.8))

        # Steady 1.0x from t=0.9..3.0 s.
        w_cur = wall_s + 0.8
        s_cur = sim_s + 0.8
        for _ in range(22):
            w_cur += 0.1
            s_cur += 0.1
            tracker.add_sample(w_cur, s_cur)
        self.assertAlmostEqual(tracker.lowest_1s_rtf(w_cur), 1.0, places=3)
        self.assertAlmostEqual(tracker.mean_horizon_rtf(w_cur), 1.0, places=3)

        # Transient dip: 0.80x for 1.0 s (10 steps of +0.08 s sim per +0.1 s wall).
        for _ in range(10):
            w_cur += 0.1
            s_cur += 0.08
            tracker.add_sample(w_cur, s_cur)
        dip_end_wall = w_cur
        self.assertAlmostEqual(tracker.lowest_1s_rtf(dip_end_wall), 0.80, places=2)
        self.assertAlmostEqual(tracker.mean_horizon_rtf(dip_end_wall), 3.80 / 4.0, places=2)

        # Recover to 1.0x for 5.0 s: dip is still inside last 10 s horizon.
        for _ in range(50):
            w_cur += 0.1
            s_cur += 0.1
            tracker.add_sample(w_cur, s_cur)
        self.assertAlmostEqual(tracker.lowest_1s_rtf(w_cur), 0.80, places=2)
        self.assertAlmostEqual(tracker.mean_horizon_rtf(w_cur), 8.80 / 9.0, places=2)

        # Advance another 6.5 s at 1.0x: dip is now > 10 s old and expires.
        for _ in range(65):
            w_cur += 0.1
            s_cur += 0.1
            tracker.add_sample(w_cur, s_cur)
        self.assertAlmostEqual(tracker.lowest_1s_rtf(w_cur), 1.0, places=3)
        self.assertAlmostEqual(tracker.mean_horizon_rtf(w_cur), 1.0, places=3)

    def test_late_clock_message_spike_keeps_10s_mean_accurate(self) -> None:
        """One late clock message drops worst_1s to ~0.007 while 10 s mean stays ~0.996."""
        tracker = hb.RollingRtfTracker(window_s=1.0, horizon_s=10.0)
        # 10 s of steady 0.996x at 20 Hz.
        for step in range(201):
            w = 100.0 + step * 0.05
            s = step * 0.05 * 0.996
            tracker.add_sample(w, s)
        # Late clock packet arrives 1.0 s later carrying only +0.007 s of sim time,
        # followed 0.05 s later by the caught-up packet at true 0.996x progress.
        tracker.add_sample(111.00, 10.0 * 0.996 + 0.007)
        tracker.add_sample(111.05, 11.05 * 0.996)

        worst_1s = tracker.lowest_1s_rtf(111.05)
        mean_10s = tracker.mean_horizon_rtf(111.05)
        self.assertIsNotNone(worst_1s)
        self.assertIsNotNone(mean_10s)
        assert worst_1s is not None and mean_10s is not None
        self.assertAlmostEqual(worst_1s, 0.007, places=3)
        self.assertAlmostEqual(mean_10s, 0.996, places=3)

    def test_stalled_clock_and_cell_restart_reset(self) -> None:
        tracker = hb.RollingRtfTracker(window_s=1.0, horizon_s=10.0)
        # Stalled sim_s = 5.0 while wall advances 1.2 s -> RTF = 0.0.
        for step in range(13):
            tracker.add_sample(10.0 + step * 0.1, 5.0)
        self.assertAlmostEqual(tracker.lowest_1s_rtf(11.2), 0.0, places=4)
        self.assertAlmostEqual(tracker.mean_horizon_rtf(11.2), 0.0, places=4)

        # New cell starts with sim_s = 0.0 (< 5.0) -> history resets to None until 1.0 s elapses.
        self.assertIsNone(tracker.add_sample(11.3, 0.0))
        self.assertIsNone(tracker.lowest_1s_rtf(11.3))
        self.assertIsNone(tracker.mean_horizon_rtf(11.3))
        for step in range(1, 12):
            tracker.add_sample(11.3 + step * 0.1, step * 0.1)
        self.assertAlmostEqual(tracker.lowest_1s_rtf(12.4), 1.0, places=3)
        self.assertAlmostEqual(tracker.mean_horizon_rtf(12.4), 1.0, places=3)

    def test_atomic_write_and_idle_format(self) -> None:
        with tempfile.TemporaryDirectory(prefix="rtf_hb_") as td:
            rtf_path = Path(td) / "nested" / "sim_run_1.rtf"
            idle_line = hb.atomic_write_heartbeat(rtf_path, 1797512400, None)
            self.assertEqual(idle_line, "1797512400 idle\n")
            self.assertEqual(rtf_path.read_text(encoding="utf-8"), "1797512400 idle\n")

            nan_line = hb.atomic_write_heartbeat(rtf_path, 1797512402, float("nan"), 0.996)
            self.assertEqual(nan_line, "1797512402 idle\n")

            rtf_line = hb.atomic_write_heartbeat(rtf_path, 1797512404, 0.99423)
            self.assertEqual(rtf_line, "1797512404 0.9942\n")
            self.assertEqual(rtf_path.read_text(encoding="utf-8"), "1797512404 0.9942\n")

            rtf_3field = hb.atomic_write_heartbeat(rtf_path, 1797512406, 0.00704, 0.99602)
            self.assertEqual(rtf_3field, "1797512406 0.0070 0.9960\n")
            self.assertEqual(rtf_path.read_text(encoding="utf-8"), "1797512406 0.0070 0.9960\n")

            # No leftover temp files in directory.
            entries = sorted(p.name for p in rtf_path.parent.iterdir())
            self.assertEqual(entries, ["sim_run_1.rtf"])

    def test_live_loopback_sim_clock_and_ground_truth_streams(self) -> None:
        # 1) SimClock binary stream -> active RTF, then server stop -> idle.
        srv_clock = _MockZmtpPubServer(lambda seq, elapsed: _encode_sim_clock_gzs1(int(elapsed * 1e9), seq=seq))
        srv_clock.start()
        try:
            with tempfile.TemporaryDirectory(prefix="rtf_live_clk_") as td:
                rtf_path = Path(td) / "clk.rtf"
                stop_ev = threading.Event()
                worker = threading.Thread(
                    target=hb.run_heartbeat_loop,
                    kwargs={
                        "rtf_file": rtf_path,
                        "sim_clock_port": srv_clock.port,
                        "ground_truth_port": 0,
                        "interval_s": 0.25,
                        "window_s": 0.5,
                        "horizon_s": 5.0,
                        "stale_s": 1.0,
                        "stop_check": stop_ev.is_set,
                    },
                    daemon=True,
                )
                worker.start()
                try:
                    deadline = time.monotonic() + 5.0
                    seen_rtf = None
                    seen_mean = None
                    while time.monotonic() < deadline:
                        if rtf_path.is_file():
                            parts = rtf_path.read_text(encoding="utf-8").strip().split()
                            if len(parts) == 3 and parts[1] != "idle":
                                seen_rtf = float(parts[1])
                                seen_mean = float(parts[2])
                                break
                        time.sleep(0.05)
                    self.assertIsNotNone(seen_rtf, "did not observe 3-field numeric RTF from SimClock stream")
                    self.assertIsNotNone(seen_mean, "did not observe 10 s mean RTF from SimClock stream")
                    assert seen_rtf is not None and seen_mean is not None
                    self.assertTrue(0.7 <= seen_rtf <= 1.3, msg=f"unexpected SimClock worst RTF={seen_rtf}")
                    self.assertTrue(0.7 <= seen_mean <= 1.3, msg=f"unexpected SimClock mean RTF={seen_mean}")

                    srv_clock.stop()
                    deadline = time.monotonic() + 3.0
                    returned_idle = False
                    while time.monotonic() < deadline:
                        parts = rtf_path.read_text(encoding="utf-8").strip().split()
                        if len(parts) == 2 and parts[1] == "idle":
                            returned_idle = True
                            break
                        time.sleep(0.05)
                    self.assertTrue(returned_idle, "heartbeat did not return to idle after stream closed")
                finally:
                    stop_ev.set()
                    worker.join(timeout=3.0)
        finally:
            srv_clock.stop()

        # 2) Ground-truth JSON stream when SimClock port is unavailable.
        srv_gt = _MockZmtpPubServer(
            lambda _seq, elapsed: json.dumps({"sim_time_ns": int(elapsed * 1e9), "x": 0.0}).encode("utf-8")
        )
        srv_gt.start()
        try:
            with tempfile.TemporaryDirectory(prefix="rtf_live_gt_") as td:
                rtf_path = Path(td) / "gt.rtf"
                stop_ev = threading.Event()
                # Pick a closed loopback port for sim_clock_port to verify fallback to ground_truth_port.
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                    s.bind(("127.0.0.1", 0))
                    closed_port = int(s.getsockname()[1])
                worker = threading.Thread(
                    target=hb.run_heartbeat_loop,
                    kwargs={
                        "rtf_file": rtf_path,
                        "sim_clock_port": closed_port,
                        "ground_truth_port": srv_gt.port,
                        "interval_s": 0.25,
                        "window_s": 0.5,
                        "horizon_s": 5.0,
                        "stale_s": 1.0,
                        "stop_check": stop_ev.is_set,
                    },
                    daemon=True,
                )
                worker.start()
                try:
                    deadline = time.monotonic() + 5.0
                    seen_rtf = None
                    seen_mean = None
                    while time.monotonic() < deadline:
                        if rtf_path.is_file():
                            parts = rtf_path.read_text(encoding="utf-8").strip().split()
                            if len(parts) == 3 and parts[1] != "idle":
                                seen_rtf = float(parts[1])
                                seen_mean = float(parts[2])
                                break
                        time.sleep(0.05)
                    self.assertIsNotNone(seen_rtf, "did not observe 3-field numeric RTF from ground-truth stream")
                    self.assertIsNotNone(seen_mean, "did not observe 10 s mean RTF from ground-truth stream")
                    assert seen_rtf is not None and seen_mean is not None
                    self.assertTrue(0.7 <= seen_rtf <= 1.3, msg=f"unexpected GT worst RTF={seen_rtf}")
                    self.assertTrue(0.7 <= seen_mean <= 1.3, msg=f"unexpected GT mean RTF={seen_mean}")
                finally:
                    stop_ev.set()
                    worker.join(timeout=3.0)
        finally:
            srv_gt.stop()

    def test_heartbeat_cli_help_under_isolated_python(self) -> None:
        proc = subprocess.run(
            [sys.executable, "-IB", str(HEARTBEAT_PY), "--help"],
            cwd="/tmp",
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        self.assertIn("--rtf-file", proc.stdout)


class RunPoolSimCellWrapperTests(unittest.TestCase):
    def test_wrapper_exports_env_writes_initial_idle_and_cleans_up_heartbeat(self) -> None:
        with tempfile.TemporaryDirectory(prefix="pool_cell_") as td:
            rtf_path = Path(td) / "run" / "sim_cell_42.rtf"
            env = _clean_sim_env(
                {
                    "BUILDPOOL_SIM_CPUSET": "4-11",
                    "BUILDPOOL_SIM_SLOT": "1",
                    "BUILDPOOL_SIM_RUN_ID": "lease_cell_42",
                    "BUILDPOOL_SIM_RTF_FILE": str(rtf_path),
                    "BUILDPOOL_SIM_CELL": "std",
                }
            )
            probe_py = (
                "import os, pathlib, subprocess, sys; "
                "rtf = pathlib.Path(os.environ['BUILDPOOL_SIM_RTF_FILE']); "
                "assert rtf.is_file(), 'initial rtf file missing'; "
                "line = rtf.read_text().strip(); "
                "parts = line.split(); "
                "assert len(parts) == 2 and parts[0].isdigit() and parts[1] == 'idle', line; "
                "print('GZ_SIM_CPUSET=' + os.environ.get('GZ_SIM_CPUSET', '')); "
                "print('GZ_WEB_CPUSET=' + os.environ.get('GZ_WEB_CPUSET', '')); "
                "print('GZ_WEB_DOCKER_LABELS=' + os.environ.get('GZ_WEB_DOCKER_LABELS', '')); "
                "sys.exit(0)"
            )
            proc = subprocess.run(
                ["bash", str(CELL_WRAPPER_SH), "--", sys.executable, "-c", probe_py],
                env=env,
                capture_output=True,
                text=True,
                timeout=15,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stdout + proc.stderr)
            sys.path.insert(0, str(REPO_ROOT / "scripts" / "runtime"))
            import split_cpuset_by_core as sc
            kv = dict(line.split("=", 1) for line in proc.stdout.splitlines() if "=" in line)
            sim_cpus = set(sc.parse_cpuset(kv["GZ_SIM_CPUSET"]))
            web_cpus = set(sc.parse_cpuset(kv["GZ_WEB_CPUSET"]))
            granted = set(sc.parse_cpuset("4-11"))
            self.assertEqual(sim_cpus | web_cpus, granted)
            self.assertTrue(sim_cpus and web_cpus)
            self.assertEqual(sim_cpus & web_cpus, set())
            self.assertIn("GZ_WEB_DOCKER_LABELS=buildpool_run=lease_cell_42", proc.stdout)

            # Verify no pool_sim_rtf_heartbeat.py process referencing this rtf_path remains alive.
            pgrep = subprocess.run(
                ["pgrep", "-f", str(rtf_path)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(pgrep.returncode, 0, msg=f"leaked heartbeat process: {pgrep.stdout}")

            # Verify non-zero exit code from wrapped command is propagated.
            proc_rc = subprocess.run(
                ["bash", str(CELL_WRAPPER_SH), "--", "bash", "-c", "exit 7"],
                env=env,
                capture_output=True,
                text=True,
                timeout=15,
                check=False,
            )
            self.assertEqual(proc_rc.returncode, 7)

    def test_wrapper_noop_when_buildpool_env_unset(self) -> None:
        env = _clean_sim_env()
        proc = subprocess.run(
            [
                "bash",
                str(CELL_WRAPPER_SH),
                "--",
                sys.executable,
                "-c",
                "import os; print(os.environ.get('GZ_SIM_CPUSET','UNSET'), os.environ.get('GZ_WEB_DOCKER_LABELS','UNSET'))",
            ],
            env=env,
            capture_output=True,
            text=True,
            timeout=15,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        self.assertEqual(proc.stdout.strip(), "UNSET UNSET")


class SplitCpusetByCoreTests(unittest.TestCase):
    @staticmethod
    def _make_fake_sysfs(root: Path, mapping: dict[int, tuple[int, int]]) -> Path:
        for cpu, (pkg, core) in mapping.items():
            topo = root / f"cpu{cpu}" / "topology"
            topo.mkdir(parents=True, exist_ok=True)
            (topo / "physical_package_id").write_text(f"{pkg}\n", encoding="utf-8")
            (topo / "core_id").write_text(f"{core}\n", encoding="utf-8")
        return root

    def test_splits_amd_smt_pairs_into_disjoint_physical_cores(self) -> None:
        sys.path.insert(0, str(REPO_ROOT / "scripts" / "runtime"))
        import split_cpuset_by_core as sc
        with tempfile.TemporaryDirectory() as td:
            sysfs = self._make_fake_sysfs(
                Path(td),
                {0: (0, 0), 1: (0, 1), 2: (0, 2), 3: (0, 3), 16: (0, 0), 17: (0, 1), 18: (0, 2), 19: (0, 3)},
            )
            sim_s, web_s = sc.split_cpuset_by_core("0-3,16-19", sysfs)
            self.assertEqual(sim_s, "0-1,16-17")
            self.assertEqual(web_s, "2-3,18-19")

    def test_splits_interleaved_intel_smt_pairs(self) -> None:
        sys.path.insert(0, str(REPO_ROOT / "scripts" / "runtime"))
        import split_cpuset_by_core as sc
        with tempfile.TemporaryDirectory() as td:
            sysfs = self._make_fake_sysfs(
                Path(td),
                {0: (0, 0), 1: (0, 0), 2: (0, 1), 3: (0, 1), 4: (0, 2), 5: (0, 2), 6: (0, 3), 7: (0, 3)},
            )
            sim_s, web_s = sc.split_cpuset_by_core("0-7", sysfs)
            self.assertEqual(sim_s, "0-3")
            self.assertEqual(web_s, "4-7")

    def test_single_core_and_missing_sysfs_fall_back_unchanged(self) -> None:
        sys.path.insert(0, str(REPO_ROOT / "scripts" / "runtime"))
        import split_cpuset_by_core as sc
        with tempfile.TemporaryDirectory() as td:
            sysfs = self._make_fake_sysfs(Path(td), {0: (0, 0), 16: (0, 0)})
            self.assertEqual(sc.split_cpuset_by_core("0,16", sysfs), ("0,16", "0,16"))
            self.assertEqual(sc.split_cpuset_by_core("0", sysfs), ("0", "0"))
            self.assertEqual(sc.split_cpuset_by_core("0-3,16-19", Path(td) / "missing"), ("0-3,16-19", "0-3,16-19"))


if __name__ == "__main__":
    unittest.main()
