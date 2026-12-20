#!/usr/bin/env python3
"""Unit tests for Path A native ipc:// LiDAR option and same-clock provenance verifier."""

from __future__ import annotations

import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import unittest

REPO_ROOT = Path(__file__).resolve().parents[2]
RUNTIME_DIR = REPO_ROOT / "scripts" / "runtime"
if str(RUNTIME_DIR) not in sys.path:
    sys.path.insert(0, str(RUNTIME_DIR))

from verify_same_clock_ipc import (  # noqa: E402
    ClockIdentity,
    parse_timens_monotonic_offset,
    read_local_clock_identity,
    validate_native_ipc_endpoint,
    verify_same_clock_and_ipc,
)


def _bind_unix_socket(path: Path) -> socket.socket:
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.bind(str(path))
    sock.listen(1)
    return sock


class SameClockIpcVerifierTest(unittest.TestCase):
    def test_valid_same_clock_and_private_unix_socket_passes(self) -> None:
        with tempfile.TemporaryDirectory(prefix="gz_ipc_ok_") as td:
            os.chmod(td, 0o700)
            sock_path = Path(td) / "lidar0_native.ipc"
            srv = _bind_unix_socket(sock_path)
            try:
                sim_id = ClockIdentity("sim:abc", "11111111-2222-3333-4444-555555555555", "time:[4026531834]", (0, 0))
                peer_id = ClockIdentity("receiver:def", "11111111-2222-3333-4444-555555555555", "time:[4026531834]", (0, 0))
                ok, report, errors = verify_same_clock_and_ipc(sim_id, peer_id, [f"ipc://{sock_path}"])
                self.assertTrue(ok, errors)
                self.assertTrue(report["qualified"])
                self.assertEqual(report["boot_id"], sim_id.boot_id)
                self.assertEqual(report["time_ns"], sim_id.time_ns)
                self.assertEqual(len(report["endpoints"]), 1)
                self.assertTrue(report["endpoints"][0]["valid"])
            finally:
                srv.close()

    def test_rejects_boot_id_time_ns_and_timens_offset_mismatches(self) -> None:
        with tempfile.TemporaryDirectory(prefix="gz_ipc_bad_") as td:
            os.chmod(td, 0o700)
            sock_path = Path(td) / "lidar0_native.ipc"
            srv = _bind_unix_socket(sock_path)
            ep = f"ipc://{sock_path}"
            try:
                base = ClockIdentity("sim:a", "11111111-2222-3333-4444-555555555555", "time:[4026531834]", (0, 0))
                # Mismatched boot_id (cross-host / reboot)
                diff_boot = ClockIdentity("peer:b", "aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee", "time:[4026531834]", (0, 0))
                ok, _, errs = verify_same_clock_and_ipc(base, diff_boot, [ep])
                self.assertFalse(ok)
                self.assertTrue(any("boot_id mismatch" in e for e in errs))

                # Distinct time namespaces WITH proven monotonic 0 0 on both sides (Docker 29+ CLONE_NEWTIME)
                diff_ns_zero = ClockIdentity("peer:b", base.boot_id, "time:[4026539999]", (0, 0))
                ok, rep_zero, errs = verify_same_clock_and_ipc(base, diff_ns_zero, [ep])
                self.assertTrue(ok, errs)
                self.assertEqual(rep_zero["clock_proof"], "zero_timens_offsets")

                # Distinct time namespaces MUST fail under strict --require-same-time-ns-inode
                ok, _, errs = verify_same_clock_and_ipc(base, diff_ns_zero, [ep], require_same_time_ns_inode=True)
                self.assertFalse(ok)
                self.assertTrue(any("time namespace mismatch" in e for e in errs))

                # Distinct time namespaces with unreadable (None) timens_offsets MUST fail closed
                diff_ns_unreadable = ClockIdentity("peer:b", base.boot_id, "time:[4026539999]", None)
                ok, _, errs = verify_same_clock_and_ipc(base, diff_ns_unreadable, [ep])
                self.assertFalse(ok)
                self.assertTrue(any("zero monotonic offset" in e for e in errs))

                # Distinct time namespaces with non-zero monotonic offset MUST fail closed
                diff_ns_nonzero = ClockIdentity("peer:b", base.boot_id, "time:[4026539999]", (5, 0))
                ok, _, errs = verify_same_clock_and_ipc(base, diff_ns_nonzero, [ep])
                self.assertFalse(ok)
                self.assertTrue(any("zero monotonic offset" in e for e in errs))

                # Same time namespace with non-zero monotonic offset MUST fail closed
                diff_off = ClockIdentity("peer:b", base.boot_id, base.time_ns, (5, 0))
                ok, _, errs = verify_same_clock_and_ipc(base, diff_off, [ep])
                self.assertFalse(ok)
                self.assertTrue(any("timens monotonic offset" in e for e in errs))

                # Missing proof (empty fields)
                missing = ClockIdentity("peer:b", "", "", None)
                ok, _, errs = verify_same_clock_and_ipc(base, missing, [ep])
                self.assertFalse(ok)
                self.assertGreaterEqual(len(errs), 2)
            finally:
                srv.close()

    def test_rejects_tcp_loopback_proxy_symlink_regular_file_and_world_writable_dir(self) -> None:
        for bad in (
            "tcp://127.0.0.1:26560",
            "tcp://10.0.0.5:26560",
            "ipc://relative.ipc",
            "ipc:///tmp/../escape.ipc",
            "",
        ):
            ok, why, _ = validate_native_ipc_endpoint(bad)
            self.assertFalse(ok, f"expected refusal for {bad!r}")
            self.assertTrue(why)

        with tempfile.TemporaryDirectory(prefix="gz_ipc_fs_") as td:
            os.chmod(td, 0o700)
            reg_file = Path(td) / "not_a_socket.ipc"
            reg_file.write_text("proxy", encoding="utf-8")
            ok, why, _ = validate_native_ipc_endpoint(f"ipc://{reg_file}")
            self.assertFalse(ok)
            self.assertIn("not an AF_UNIX socket", why)

            sock_path = Path(td) / "real.ipc"
            srv = _bind_unix_socket(sock_path)
            try:
                sym = Path(td) / "link.ipc"
                sym.symlink_to(sock_path)
                ok, why, _ = validate_native_ipc_endpoint(f"ipc://{sym}")
                self.assertFalse(ok)
                self.assertIn("symlink", why)

                os.chmod(td, 0o777)
                ok, why, _ = validate_native_ipc_endpoint(f"ipc://{sock_path}")
                self.assertFalse(ok)
                self.assertIn("world-writable", why)
            finally:
                os.chmod(td, 0o700)
                srv.close()

    def test_local_clock_identity_and_timens_parser(self) -> None:
        local = read_local_clock_identity("host")
        self.assertTrue(local.boot_id)
        self.assertTrue(local.time_ns.startswith("time:["))
        self.assertEqual(local.monotonic_offset, (0, 0))
        self.assertEqual(parse_timens_monotonic_offset("monotonic 0 0\nboottime 0 0\n"), (0, 0))
        self.assertEqual(parse_timens_monotonic_offset("monotonic 12 345\n"), (12, 345))
        self.assertIsNone(parse_timens_monotonic_offset("boottime 0 0\n"))


class LauncherNativeLidarIpcCliTest(unittest.TestCase):
    def _run_launcher(self, extra_args: list[str]) -> subprocess.CompletedProcess[str]:
        env = dict(os.environ)
        env.pop("BUILDPOOL_SIM_SLOT", None)
        env.pop("GAZEBO_SIM_SLOT", None)
        cmd = [
            "bash",
            str(REPO_ROOT / "scripts" / "run_gazebo_sim.sh"),
            "--dry-run",
            "--gpu",
            "cpu",
            "--robot",
            "trolley_cart",
            "--world",
            "worlds/basic/calibration_room.sdf",
            "--image",
            "gazebo_sim:local",
            *extra_args,
        ]
        return subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=20, check=False)

    def test_refuses_native_lidar_ipc_with_gpu_lidar_ros2_or_missing_flag(self) -> None:
        for bad_args, needle in (
            (["--native-lidar-ipc", "--lidar-backend", "gpu_lidar"], "swept"),
            (["--native-lidar-ipc", "--", "lidar_backend:=gpu_lidar"], "swept"),
            (["--native-lidar-ipc", "--transport", "ros2"], "GZS1"),
            (["--clock-peer-container", "peer_box"], "--native-lidar-ipc"),
        ):
            with self.subTest(args=bad_args):
                proc = self._run_launcher(bad_args)
                self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
                self.assertIn(needle, proc.stderr)

    def test_dry_run_accepts_native_lidar_ipc_without_adding_host_ports(self) -> None:
        base = self._run_launcher([])
        if base.returncode != 0 and "docker" in (base.stderr + base.stdout).lower():
            self.skipTest("docker daemon unavailable on test host")
        self.assertEqual(base.returncode, 0, base.stdout + base.stderr)

        with_ipc = self._run_launcher(["--native-lidar-ipc"])
        self.assertEqual(with_ipc.returncode, 0, with_ipc.stdout + with_ipc.stderr)
        self.assertIn("native_lidar_ipc=1", with_ipc.stdout)
        self.assertIn("GAZEBO_SIM_NATIVE_LIDAR_IPC=1", with_ipc.stdout)

        base_relay = [ln for ln in base.stdout.splitlines() if ln.startswith("DRY_RUN_HOST_RELAY:")][0]
        ipc_relay = [ln for ln in with_ipc.stdout.splitlines() if ln.startswith("DRY_RUN_HOST_RELAY:")][0]
        # Exact same host TCP port count (zero new host ports).
        self.assertEqual(base_relay.count("--map"), ipc_relay.count("--map"))


if __name__ == "__main__":
    unittest.main()
