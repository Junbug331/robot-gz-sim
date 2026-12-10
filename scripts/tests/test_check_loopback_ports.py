#!/usr/bin/env python3
"""Unit tests for check_loopback_ports.py (names bound port holder PID + cmd, passes when free)."""

import os
import socket
import subprocess
import sys
import unittest

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
CHECKS_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "checks"))
if CHECKS_DIR not in sys.path:
    sys.path.insert(0, CHECKS_DIR)

import check_loopback_ports  # noqa: E402


class LoopbackPortsCheckTests(unittest.TestCase):
    def test_refuses_bound_port_naming_pid_and_command_then_passes_when_released(self) -> None:
        script = os.path.join(CHECKS_DIR, "check_loopback_ports.py")
        holder = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            holder.bind(("127.0.0.1", 0))
            holder.listen(1)
            bound_port = holder.getsockname()[1]

            conflicts = check_loopback_ports.find_port_holders([bound_port])
            self.assertEqual(len(conflicts), 1)
            self.assertEqual(conflicts[0][0], bound_port)
            self.assertIn(f"pid={os.getpid()}", conflicts[0][1])

            proc = subprocess.run(
                [sys.executable, "-B", script, "--ports", str(bound_port)],
                capture_output=True,
                text=True,
                timeout=10.0,
                check=False,
            )
            self.assertEqual(proc.returncode, 1)
            self.assertIn(str(bound_port), proc.stderr)
            self.assertIn(f"pid={os.getpid()}", proc.stderr)
            self.assertIn("cmd=", proc.stderr)
        finally:
            holder.close()

        proc_free = subprocess.run(
            [sys.executable, "-B", script, "--ports", str(bound_port)],
            capture_output=True,
            text=True,
            timeout=10.0,
            check=False,
        )
        self.assertEqual(proc_free.returncode, 0, proc_free.stderr)
        self.assertIn("PORTS_FREE", proc_free.stdout)


if __name__ == "__main__":
    unittest.main()
