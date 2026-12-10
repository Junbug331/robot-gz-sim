#!/usr/bin/env python3
"""Standalone unit tests for tcp_uds_relay.py (both halves, loopback refusal, parent watchdog)."""

import asyncio
import os
import subprocess
import sys
import tempfile
import unittest

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
RUNTIME_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "runtime"))
if RUNTIME_DIR not in sys.path:
    sys.path.insert(0, RUNTIME_DIR)

import tcp_uds_relay  # noqa: E402


def _temp_parent() -> str:
    return os.environ.get("TMPDIR") or tempfile.gettempdir()


class TcpUdsRelayTests(unittest.TestCase):
    def test_accepts_explicit_loopback_literals(self) -> None:
        self.assertEqual(tcp_uds_relay.validate_loopback_host("127.0.0.1"), "127.0.0.1")
        self.assertEqual(tcp_uds_relay.validate_loopback_host("::1"), "::1")
        self.assertEqual(tcp_uds_relay.validate_loopback_host("[::1]"), "::1")

    def test_refuses_non_loopback_bind_hosts_unit_and_cli(self) -> None:
        relay_script = os.path.join(RUNTIME_DIR, "tcp_uds_relay.py")
        bad_hosts = ("0.0.0.0", "localhost", "192.168.1.42", "::", "example.com")
        for bad_host in bad_hosts:
            with self.assertRaises(ValueError) as ctx:
                tcp_uds_relay.validate_loopback_host(bad_host)
            self.assertIn(bad_host, str(ctx.exception))

        with tempfile.TemporaryDirectory(prefix="relay_refuse_", dir=_temp_parent()) as scratch:
            uds_path = os.path.join(scratch, "refused.sock")
            for bad_host in ("0.0.0.0", "localhost", "192.168.1.42"):
                proc = subprocess.run(
                    [
                        sys.executable,
                        "-B",
                        relay_script,
                        "--mode",
                        "tcp-to-uds",
                        "--map",
                        f"{bad_host}:26550={uds_path}",
                    ],
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                    check=False,
                )
                self.assertNotEqual(proc.returncode, 0, f"expected refusal for {bad_host}")
                self.assertIn(bad_host, proc.stderr, f"refusal stderr must quote {bad_host}")
                self.assertFalse(os.path.exists(uds_path))

    def test_roundtrip_both_halves_tcp_to_uds_and_uds_to_tcp(self) -> None:
        async def run_roundtrip() -> None:
            async def echo_handler(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
                try:
                    while True:
                        chunk = await reader.read(4096)
                        if not chunk:
                            break
                        writer.write(chunk)
                        await writer.drain()
                finally:
                    writer.close()
                    await writer.wait_closed()

            echo_srv = await asyncio.start_server(echo_handler, host="127.0.0.1", port=0)
            echo_port = echo_srv.sockets[0].getsockname()[1]

            with tempfile.TemporaryDirectory(prefix="relay_rt_", dir=_temp_parent()) as scratch:
                uds_path = os.path.join(scratch, "bridge.sock")
                uds_srvs, created_uds, uds_tasks = await tcp_uds_relay.start_relay_servers(
                    "uds-to-tcp", [("127.0.0.1", echo_port, uds_path)]
                )
                tcp_srvs, _, tcp_tasks = await tcp_uds_relay.start_relay_servers(
                    "tcp-to-uds", [("127.0.0.1", 0, uds_path)]
                )
                relay_port = tcp_srvs[0].sockets[0].getsockname()[1]

                try:
                    # Verify permissions on created Unix socket are owner-only (0600).
                    mode = os.stat(uds_path).st_mode & 0o777
                    self.assertEqual(mode, 0o600)

                    # Exercise small binary frames + large 256 KiB payload + concurrent clients.
                    payloads = [
                        b"GZS1\x01\x00\x00\x00small-frame-payload",
                        bytes(range(256)) * 1024,
                        b"concurrent-stream-check-" * 200,
                    ]

                    async def check_one(data: bytes) -> None:
                        reader, writer = await asyncio.open_connection("127.0.0.1", relay_port)
                        try:
                            writer.write(data)
                            await writer.drain()
                            writer.write_eof()
                            received = await reader.readexactly(len(data))
                            self.assertEqual(received, data)
                        finally:
                            writer.close()
                            await writer.wait_closed()

                    await asyncio.gather(*(check_one(p) for p in payloads))
                finally:
                    await tcp_uds_relay.close_relay_servers(tcp_srvs, [], tcp_tasks)
                    await tcp_uds_relay.close_relay_servers(uds_srvs, created_uds, uds_tasks)
                    echo_srv.close()
                    await echo_srv.wait_closed()
                    self.assertFalse(os.path.exists(uds_path))

        asyncio.run(run_roundtrip())

    def test_parent_watchdog_triggers_stop_event(self) -> None:
        async def run_watchdog_check() -> None:
            stop_event = asyncio.Event()
            checks = iter([True, True, False])
            await asyncio.wait_for(
                tcp_uds_relay.watch_parent_pid(
                    parent_pid=999999,
                    stop_event=stop_event,
                    poll_interval_s=0.01,
                    alive_fn=lambda _pid: next(checks, False),
                ),
                timeout=2.0,
            )
            self.assertTrue(stop_event.is_set())

        asyncio.run(run_watchdog_check())


if __name__ == "__main__":
    unittest.main()
