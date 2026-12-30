#!/usr/bin/env python3
"""Unit and real-PTY integration tests for scripts/runtime/virtual_io_board.py."""

from __future__ import annotations

import contextlib
import errno
import io
import os
from pathlib import Path
import select
import sys
import tempfile
import termios
import time
import tty
import unittest

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "scripts" / "runtime"))

import virtual_io_board as vib  # noqa: E402


class PtyKtpClient:
    """Minimal raw-serial KTP v1 host client talking over the daemon's PTY symlink."""

    def __init__(self, path: Path) -> None:
        self.fd = os.open(str(path), os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd, termios.TCSANOW)
        self.rx = vib.KtpRx()
        self.seq = 1

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1

    def __enter__(self) -> "PtyKtpClient":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def write_raw(self, data: bytes) -> None:
        view = memoryview(data)
        sent = 0
        deadline = time.monotonic() + 1.0
        while sent < len(data):
            try:
                n = os.write(self.fd, view[sent:])
                sent += n
            except BlockingIOError:
                if time.monotonic() > deadline:
                    raise TimeoutError("PTY write timed out")
                select.select([], [self.fd], [], 0.01)

    def read_packets(self, timeout_s: float = 0.5, max_packets: int = 16) -> list[vib.KtpPacket]:
        packets: list[vib.KtpPacket] = []
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and len(packets) < max_packets:
            remaining = max(0.0, deadline - time.monotonic())
            r, _, _ = select.select([self.fd], [], [], min(0.02, remaining))
            if not r:
                continue
            try:
                chunk = os.read(self.fd, 512)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    continue
                raise
            if not chunk:
                break
            for b in chunk:
                rc, pkt = self.rx.feed(b)
                if rc == vib.KTP_RX_PACKET and pkt is not None:
                    packets.append(pkt)
        return packets

    def exchange(
        self,
        msg_type: int,
        payload: bytes = b"",
        seq: int | None = None,
        timeout_s: float = 0.8,
        version: int = vib.KTP_VERSION,
    ) -> tuple[vib.KtpPacket, list[vib.KtpPacket]]:
        if seq is None:
            seq = self.seq
            self.seq = (self.seq + 1) & 0xFF
        frame = vib.ktp_build(msg_type, seq, payload, version=version)
        self.write_raw(frame)

        unsolicited: list[vib.KtpPacket] = []
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            remaining = max(0.0, deadline - time.monotonic())
            r, _, _ = select.select([self.fd], [], [], min(0.02, remaining))
            if not r:
                continue
            chunk = os.read(self.fd, 512)
            for b in chunk:
                rc, pkt = self.rx.feed(b)
                if rc == vib.KTP_RX_PACKET and pkt is not None:
                    if pkt.msg_type >= 0xA0:
                        unsolicited.append(pkt)
                    elif pkt.seq == seq:
                        return pkt, unsolicited
        raise TimeoutError(f"Timed out waiting for reply to type=0x{msg_type:02X} seq={seq}")


class TestKtpWireCodec(unittest.TestCase):
    def test_crc16_ccitt_false_standard_check_value(self) -> None:
        self.assertEqual(vib.ktp_crc16(b"123456789"), 0x29B1)

    def test_probe_seq_and_golden_identify_frame_contain_no_printable_ascii(self) -> None:
        seq = vib.ktp_probe_seq()
        self.assertEqual(seq, 0x83)
        frame = vib.ktp_build(vib.KTP_IDENTIFY, seq)
        self.assertEqual(frame, bytes.fromhex("0006010383140f00"))
        self.assertTrue(all(b < 0x20 or b > 0x7E for b in frame))

    def test_cobs_roundtrip_and_invalid_rejection(self) -> None:
        for sample in (b"", b"\x00", b"\x00\x00\x00", b"\x11\x22\x00\x33", bytes(range(1, 50))):
            enc = vib.ktp_cobs_encode(sample)
            self.assertNotIn(0, enc)
            self.assertEqual(vib.ktp_cobs_decode(enc), sample)
        self.assertIsNone(vib.ktp_cobs_decode(b"\x00"))
        self.assertIsNone(vib.ktp_cobs_decode(b"\x05\x01\x02"))  # truncated

    def test_single_bit_error_anywhere_in_frame_is_rejected(self) -> None:
        payload = vib.LedCmd(led=0, mode=vib.KTP_LED_BLINK, brightness=180, t1=250, t2=500).encode()
        frame = vib.ktp_build(vib.KTP_SET_LED, 0x42, payload)
        # Flip every bit inside the COBS payload (between leading and trailing 0x00).
        for byte_idx in range(1, len(frame) - 1):
            for bit in range(8):
                corrupted = bytearray(frame)
                corrupted[byte_idx] ^= 1 << bit
                rx = vib.KtpRx()
                got_valid = False
                for b in corrupted:
                    rc, _ = rx.feed(b)
                    if rc == vib.KTP_RX_PACKET:
                        got_valid = True
                self.assertFalse(got_valid, f"bit flip at byte {byte_idx} bit {bit} accepted")

    def test_module_contains_no_product_specific_strings(self) -> None:
        src = (REPO_ROOT / "scripts" / "runtime" / "virtual_io_board.py").read_text(encoding="utf-8")
        self.assertNotIn("agent_" + "drive", src.lower())


class TestVirtualIoBoardPtyDaemon(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory(prefix="virt_io_board_test_")
        self.tmp_dir = Path(self._tmp.name)
        self.pty_link = self.tmp_dir / "tty_io_board"
        self.ctrl_sock = self.tmp_dir / "io_board.sock"
        self.state_file = self.tmp_dir / "state.json"
        self.uid_hex = "52FF68064884534925221687"
        self.daemon = vib.VirtualIoBoardDaemon(
            pty_link=self.pty_link,
            control_socket=self.ctrl_sock,
            state_file=self.state_file,
            uid_hex=self.uid_hex,
        )
        self.daemon.start_background()

    def tearDown(self) -> None:
        self.daemon.stop()
        self._tmp.cleanup()

    def test_identify_does_not_take_control_and_board_is_silent_before_host(self) -> None:
        self.assertTrue(self.pty_link.is_symlink())
        with PtyKtpClient(self.pty_link) as cli:
            # Passive listen: board must stay completely silent before a host takes control.
            self.assertEqual(cli.read_packets(timeout_s=0.12), [])

            reply, unsol = cli.exchange(vib.KTP_IDENTIFY, seq=vib.ktp_probe_seq())
            self.assertEqual(unsol, [])
            self.assertEqual(reply.msg_type, vib.KTP_IDENTITY)
            ident = vib.decode_identity(reply.payload)
            self.assertIsNotNone(ident)
            assert ident is not None
            self.assertEqual(ident["name"], "KT_CART_SW")
            self.assertEqual(ident["device_type"], 0x4B01)
            self.assertEqual(ident["proto"], 1)
            self.assertEqual(ident["fw_major"], 1)
            self.assertEqual(ident["fw_minor"], 1)
            self.assertEqual(ident["uid_hex"], self.uid_hex)

            # Still in failsafe (not host_control) after IDENTIFY.
            snap = vib.send_control_command(self.ctrl_sock, {"cmd": "status"})
            self.assertTrue(snap["ok"])
            self.assertFalse(snap["state"]["host_control"])
            self.assertEqual(snap["state"]["leds"][0]["shown"]["mode"], "breathe")

    def test_ping_led_commands_validation_and_control_readback(self) -> None:
        with PtyKtpClient(self.pty_link) as cli:
            info_pkt, _ = cli.exchange(vib.KTP_PING)
            self.assertEqual(info_pkt.msg_type, vib.KTP_INFO)
            info = vib.decode_info(info_pkt.payload)
            assert info is not None
            self.assertEqual(info["num_sw"], 2)
            self.assertEqual(info["num_led"], 2)

            # Set LED 0 solid ON at brightness 200, LED 1 BLINK 100/200 ms at brightness 128.
            led0 = vib.LedCmd(led=0, mode=vib.KTP_LED_ON, brightness=200, t1=0, t2=0)
            ack0, _ = cli.exchange(vib.KTP_SET_LED, led0.encode())
            self.assertEqual(vib.decode_ack(ack0.payload), (vib.KTP_OK, vib.KTP_SET_LED))

            led1 = vib.LedCmd(led=1, mode=vib.KTP_LED_BLINK, brightness=128, t1=100, t2=200)
            ack1, _ = cli.exchange(vib.KTP_SET_LED, led1.encode())
            self.assertEqual(vib.decode_ack(ack1.payload), (vib.KTP_OK, vib.KTP_SET_LED))

            # Set failsafe for ALL LEDs (0xFF) to breathe 500 ms.
            fail_all = vib.LedCmd(led=vib.KTP_LED_ALL, mode=vib.KTP_LED_BREATHE, brightness=64, t1=500, t2=0)
            ack_f, _ = cli.exchange(vib.KTP_SET_FAILSAFE_LED, fail_all.encode())
            self.assertEqual(vib.decode_ack(ack_f.payload), (vib.KTP_OK, vib.KTP_SET_FAILSAFE_LED))

            # Out-of-range blink timing (< 10 ms) rejected with KTP_E_PARAM and increments err_request.
            bad_led = vib.LedCmd(led=0, mode=vib.KTP_LED_BLINK, brightness=255, t1=5, t2=50)
            ack_bad, _ = cli.exchange(vib.KTP_SET_LED, bad_led.encode())
            self.assertEqual(vib.decode_ack(ack_bad.payload), (vib.KTP_E_PARAM, vib.KTP_SET_LED))

            # Control socket readback shows exact LED state and brightness.
            resp = vib.send_control_command(self.ctrl_sock, {"cmd": "status"})
            self.assertTrue(resp["ok"])
            st = resp["state"]
            self.assertTrue(st["host_control"])
            self.assertEqual(st["leds"][0]["shown"]["mode"], "on")
            self.assertEqual(st["leds"][0]["shown"]["brightness"], 200)
            self.assertAlmostEqual(st["leds"][0]["level"], 200.0 / 255.0, places=3)
            self.assertEqual(st["leds"][1]["shown"]["mode"], "blink")
            self.assertEqual(st["leds"][1]["shown"]["t1_ms"], 100)
            self.assertEqual(st["leds"][1]["shown"]["t2_ms"], 200)
            self.assertEqual(st["leds"][0]["failsafe"]["mode"], "breathe")
            self.assertEqual(st["leds"][1]["failsafe"]["t1_ms"], 500)
            self.assertEqual(st["counters"]["err_request"], 1)

            # RELEASE immediately hands LEDs back to failsafe without counting a link loss.
            ack_rel, _ = cli.exchange(vib.KTP_RELEASE)
            self.assertEqual(vib.decode_ack(ack_rel.payload), (vib.KTP_OK, vib.KTP_RELEASE))
            after_rel = vib.send_control_command(self.ctrl_sock, {"cmd": "status"})["state"]
            self.assertFalse(after_rel["host_control"])
            self.assertEqual(after_rel["leds"][0]["shown"]["mode"], "breathe")
            self.assertEqual(after_rel["counters"]["link_losses"], 0)

    def test_switch_press_toggle_events_and_status_counts(self) -> None:
        with PtyKtpClient(self.pty_link) as cli:
            # Disable periodic status stream so we observe clean SW_EVENT frames.
            cfg = vib.BoardConfig(link_timeout_ms=2000, status_period_ms=0)
            ack, _ = cli.exchange(vib.KTP_CONFIG, cfg.encode())
            self.assertEqual(vib.decode_ack(ack.payload), (vib.KTP_OK, vib.KTP_CONFIG))

            # Momentary press on switch 0 (40 ms duration) -> pressed event + auto-release event.
            r0 = vib.send_control_command(self.ctrl_sock, {"cmd": "press", "sw": 0, "duration_ms": 40})
            self.assertTrue(r0["ok"])
            self.assertTrue(r0["state"]["switches"][0]["pressed"])
            self.assertEqual(r0["state"]["switches"][0]["count"], 1)

            # Toggle switch 1 on, then off.
            r1_on = vib.send_control_command(self.ctrl_sock, {"cmd": "toggle", "sw": 1})
            self.assertTrue(r1_on["state"]["switches"][1]["pressed"])
            self.assertEqual(r1_on["state"]["switches"][1]["count"], 1)

            time.sleep(0.08)  # allow switch 0 auto-release to fire
            r1_off = vib.send_control_command(self.ctrl_sock, {"cmd": "toggle", "sw": 1})
            self.assertFalse(r1_off["state"]["switches"][1]["pressed"])
            self.assertEqual(r1_off["state"]["switches"][1]["count"], 1)

            # Collect unsolicited SW_EVENT frames via PTY.
            ev_pkts = cli.read_packets(timeout_s=0.25, max_packets=10)
            sw_events = [vib.decode_sw_event(p.payload) for p in ev_pkts if p.msg_type == vib.KTP_SW_EVENT]
            self.assertGreaterEqual(len(sw_events), 4)
            sw0_evs = [e for e in sw_events if e is not None and e["sw"] == 0]
            sw1_evs = [e for e in sw_events if e is not None and e["sw"] == 1]
            self.assertEqual([(e["pressed"], e["count"]) for e in sw0_evs], [(True, 1), (False, 1)])
            self.assertEqual([(e["pressed"], e["count"]) for e in sw1_evs], [(True, 1), (False, 1)])

            # Solicited GET_STATUS agrees with counters and released levels.
            st_pkt, _ = cli.exchange(vib.KTP_GET_STATUS)
            self.assertEqual(st_pkt.msg_type, vib.KTP_STATUS)
            st = vib.decode_status(st_pkt.payload)
            assert st is not None
            self.assertEqual(st["sw_state"], 0)
            self.assertEqual(st["sw_count"], [1, 1])
            self.assertTrue(st["host_control"])

    def test_status_stream_heartbeat_and_watchdog_fallback(self) -> None:
        with PtyKtpClient(self.pty_link) as cli:
            cfg = vib.BoardConfig(link_timeout_ms=150, status_period_ms=30)
            ack, _ = cli.exchange(vib.KTP_CONFIG, cfg.encode())
            self.assertEqual(vib.decode_ack(ack.payload), (vib.KTP_OK, vib.KTP_CONFIG))

            # Set LED 0 solid ON while controlled.
            led0 = vib.LedCmd(led=0, mode=vib.KTP_LED_ON, brightness=255)
            ack_l, _ = cli.exchange(vib.KTP_SET_LED, led0.encode())
            self.assertEqual(vib.decode_ack(ack_l.payload), (vib.KTP_OK, vib.KTP_SET_LED))

            # Receive at least two unsolicited STATUS_STREAM frames with consecutive rolling seq.
            pkts = cli.read_packets(timeout_s=0.11, max_packets=5)
            streams = [p for p in pkts if p.msg_type == vib.KTP_STATUS_STREAM]
            self.assertGreaterEqual(len(streams), 2)
            for a, b in zip(streams, streams[1:]):
                self.assertEqual((a.seq + 1) & 0xFF, b.seq)

            # Go silent past link_timeout_ms (150 ms) -> watchdog fires and reverts to failsafe.
            time.sleep(0.22)
            after_wd = vib.send_control_command(self.ctrl_sock, {"cmd": "status"})["state"]
            self.assertFalse(after_wd["host_control"])
            self.assertEqual(after_wd["counters"]["link_losses"], 1)
            self.assertEqual(after_wd["leds"][0]["shown"]["mode"], "breathe")

            # Re-sending GET_STATUS reclaims host control and reports link_losses == 1.
            st_pkt, _ = cli.exchange(vib.KTP_GET_STATUS)
            st = vib.decode_status(st_pkt.payload)
            assert st is not None
            self.assertTrue(st["host_control"])
            self.assertEqual(st["link_losses"], 1)

    def test_disconnect_reconnect_and_reboot_and_clean_shutdown(self) -> None:
        cli = PtyKtpClient(self.pty_link)
        try:
            ack, _ = cli.exchange(vib.KTP_PING)
            self.assertEqual(ack.msg_type, vib.KTP_INFO)

            # Reboot resets counters on the same open PTY.
            vib.send_control_command(self.ctrl_sock, {"cmd": "press", "sw": 0, "duration_ms": 10})
            time.sleep(0.03)
            reb = vib.send_control_command(self.ctrl_sock, {"cmd": "reboot"})
            self.assertTrue(reb["ok"])
            self.assertFalse(reb["state"]["host_control"])
            self.assertEqual(reb["state"]["switches"][0]["count"], 0)

            # Disconnect detaches PTY and removes symlink.
            disc = vib.send_control_command(self.ctrl_sock, {"cmd": "disconnect"})
            self.assertTrue(disc["ok"])
            self.assertFalse(disc["state"]["attached"])
            self.assertFalse(self.pty_link.exists())
        finally:
            cli.close()

        # Reconnect creates a new PTY and symlink; a fresh client completes IDENTIFY + GET_STATUS.
        rec = vib.send_control_command(self.ctrl_sock, {"cmd": "reconnect"})
        self.assertTrue(rec["ok"])
        self.assertTrue(rec["state"]["attached"])
        self.assertTrue(self.pty_link.is_symlink())

        with PtyKtpClient(self.pty_link) as cli2:
            id_pkt, _ = cli2.exchange(vib.KTP_IDENTIFY, seq=vib.ktp_probe_seq())
            self.assertEqual(id_pkt.msg_type, vib.KTP_IDENTITY)
            st_pkt, _ = cli2.exchange(vib.KTP_GET_STATUS)
            self.assertEqual(st_pkt.msg_type, vib.KTP_STATUS)

        # Shutdown command stops daemon and removes symlink + control socket cleanly.
        shut = vib.send_control_command(self.ctrl_sock, {"cmd": "shutdown"})
        self.assertTrue(shut["ok"])
        self.daemon.stop()
        self.assertFalse(self.pty_link.exists())
        self.assertFalse(self.ctrl_sock.exists())

    def test_lamp_bounce_fault_off_by_default_and_syncs_with_led1_blink(self) -> None:
        # Pure model test: default OFF produces zero false switch events on LED 1 blink.
        m_off = vib.VirtualIoBoardModel(now_ms=0)
        self.assertFalse(m_off.lamp_bounce_enabled)
        blink_led1 = vib.LedCmd(led=1, mode=vib.KTP_LED_BLINK, brightness=255, t1=420, t2=420)
        m_off.feed_bytes(vib.ktp_build(vib.KTP_SET_LED, 1, blink_led1.encode()), now_ms=0)
        for t in range(0, 5000, 10):
            m_off.tick(t)
        self.assertEqual(m_off.sw_count, [0, 0])

        # Opt-in lamp bounce: ~143/min rate (2 events per 840 ms LED 1 cycle: sw0 @ +60ms, sw1 @ +550ms)
        m_on = vib.VirtualIoBoardModel(now_ms=0, lamp_bounce_enabled=True)
        m_on.feed_bytes(vib.ktp_build(vib.KTP_SET_LED, 1, blink_led1.encode()), now_ms=0)
        sw_events = []
        for t in range(0, 10000, 10):
            # Keep link alive
            if t % 500 == 0:
                m_on.feed_bytes(vib.ktp_build(vib.KTP_PING, (t // 500) & 0xFF), now_ms=t)
            for frame in m_on.tick(t):
                rx = vib.KtpRx()
                for b in frame:
                    rc, pkt = rx.feed(b)
                    if rc == vib.KTP_RX_PACKET and pkt and pkt.msg_type == vib.KTP_SW_EVENT:
                        ev = vib.decode_sw_event(pkt.payload)
                        if ev and ev["pressed"]:
                            sw_events.append((t, ev["sw"]))
        sw0_times = [t for t, sw in sw_events if sw == 0]
        sw1_times = [t for t, sw in sw_events if sw == 1]
        self.assertGreaterEqual(len(sw0_times), 10)
        self.assertGreaterEqual(len(sw1_times), 10)
        # First rising edge of LED 1 is at t=0 -> sw0 at 60 ms (<100 ms), sw1 at 550 ms (500..600 ms)
        self.assertLess(sw0_times[0], 100)
        self.assertTrue(500 <= sw1_times[0] <= 600, f"sw1_times[0]={sw1_times[0]}")
        rate_per_min = (len(sw0_times) + len(sw1_times)) * 6.0
        self.assertTrue(120.0 <= rate_per_min <= 170.0, f"rate_per_min={rate_per_min}")

        # Control socket toggle on live daemon
        resp = vib.send_control_command(self.ctrl_sock, {"cmd": "lamp_bounce", "enabled": True})
        self.assertTrue(resp["ok"])
        self.assertTrue(resp["state"]["faults"]["lamp_bounce_enabled"])
        resp_off = vib.send_control_command(self.ctrl_sock, {"cmd": "lamp_bounce", "enabled": False})
        self.assertTrue(resp_off["ok"])
        self.assertFalse(resp_off["state"]["faults"]["lamp_bounce_enabled"])

    def test_error_counters_and_cli_client_dispatch(self) -> None:
        with PtyKtpClient(self.pty_link) as cli:
            # Bad version -> KTP_E_VERSION
            ack_v, _ = cli.exchange(vib.KTP_PING, version=99)
            self.assertEqual(vib.decode_ack(ack_v.payload), (vib.KTP_E_VERSION, vib.KTP_PING))

            # Unknown type -> KTP_E_TYPE
            ack_t, _ = cli.exchange(0x7E)
            self.assertEqual(vib.decode_ack(ack_t.payload), (vib.KTP_E_TYPE, 0x7E))

            # Short payload on CONFIG -> KTP_E_LENGTH
            ack_l, _ = cli.exchange(vib.KTP_CONFIG, b"\x01\x02")
            self.assertEqual(vib.decode_ack(ack_l.payload), (vib.KTP_E_LENGTH, vib.KTP_CONFIG))

            # Bad CRC frame (no reply; err_crc increments) + malformed COBS frame (err_frame increments).
            good = bytearray(vib.ktp_build(vib.KTP_GET_STATUS, 0x10))
            good[-2] ^= 0x01
            cli.write_raw(bytes(good))
            cli.write_raw(b"\x00\x05\x01\x00")  # truncated COBS

            # Valid GET_STATUS observes all error counters cleanly.
            st_pkt, _ = cli.exchange(vib.KTP_GET_STATUS)
            st = vib.decode_status(st_pkt.payload)
            assert st is not None
            self.assertEqual(st["err_request"], 3)
            self.assertEqual(st["err_crc"], 1)
            self.assertEqual(st["err_frame"], 1)

        # CLI client dispatch works against the live Unix socket.
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(vib._dispatch_cli_client(self.ctrl_sock, ["press", "0", "20"]), 0)
            self.assertEqual(vib._dispatch_cli_client(self.ctrl_sock, ["toggle", "1"]), 0)
        snap = vib.send_control_command(self.ctrl_sock, {"cmd": "status"})["state"]
        self.assertEqual(snap["switches"][0]["count"], 1)
        self.assertTrue(snap["switches"][1]["pressed"])


if __name__ == "__main__":
    unittest.main()
