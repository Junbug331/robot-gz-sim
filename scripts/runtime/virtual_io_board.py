#!/usr/bin/env python3
"""Standalone virtual KTP v1 switch/LED I/O board over a Linux PTY.

Emulates the binary KTP v1 serial protocol (COBS framing with 0x00 delimiters,
CRC-16/CCITT-FALSE, IDENTIFY/PING/GET_STATUS/SET_LED/SET_FAILSAFE_LED/CONFIG/
RELEASE requests, and unsolicited STATUS_STREAM/SW_EVENT frames) with a local
Unix-domain JSON control socket for operators and automated tests.
"""

from __future__ import annotations

import argparse
import dataclasses
import errno
import fcntl
import json
import math
import os
from pathlib import Path
import pty
import select
import signal
import socket
import struct
import sys
import termios
import threading
import time
import tty
from typing import Any, Callable, Dict, List, Optional, Tuple

# ------------------------------------------------------------------ protocol constants
KTP_VERSION = 1
KTP_HEADER = 3  # ver, type, seq
KTP_CRC_LEN = 2
KTP_MAX_PACKET = 64
KTP_MAX_PAYLOAD = KTP_MAX_PACKET - KTP_HEADER - KTP_CRC_LEN
KTP_MAX_FRAME = KTP_MAX_PACKET + 4

KTP_NUM_SW = 2
KTP_NUM_LED = 2
KTP_LED_ALL = 0xFF

# Host -> board request types
KTP_PING = 0x01
KTP_GET_STATUS = 0x02
KTP_IDENTIFY = 0x03
KTP_SET_LED = 0x10
KTP_SET_FAILSAFE_LED = 0x11
KTP_CONFIG = 0x12
KTP_RELEASE = 0x13

# Board -> host reply types (echo request seq)
KTP_ACK = 0x80
KTP_INFO = 0x81
KTP_STATUS = 0x82
KTP_IDENTITY = 0x83

# Board -> host unsolicited types (rolling board tx_seq)
KTP_STATUS_STREAM = 0xA0
KTP_SW_EVENT = 0xA1

# ACK result codes
KTP_OK = 0
KTP_E_VERSION = 1
KTP_E_TYPE = 2
KTP_E_LENGTH = 3
KTP_E_PARAM = 4

# LED modes
KTP_LED_OFF = 0
KTP_LED_ON = 1
KTP_LED_BLINK = 2
KTP_LED_BREATHE = 3

LED_MODE_NAMES = {
    KTP_LED_OFF: "off",
    KTP_LED_ON: "on",
    KTP_LED_BLINK: "blink",
    KTP_LED_BREATHE: "breathe",
}

# Status flags
KTP_F_HOST_CONTROL = 0x01

# Reset cause bits
KTP_RST_PIN = 0x01
KTP_RST_POWER = 0x02
KTP_RST_SOFTWARE = 0x04
KTP_RST_IWDG = 0x08
KTP_RST_WWDG = 0x10
KTP_RST_LOWPOWER = 0x20

# Validation bounds
KTP_BLINK_MIN_MS = 10
KTP_BREATHE_MIN_MS = 200
KTP_LINK_TIMEOUT_MIN = 100
KTP_STATUS_MIN_MS = 10

# Device identity
KTP_DEVICE_NAME = b"KT_CART_SW"
KTP_DEVICE_TYPE = 0x4B01
KTP_NAME_LEN = 16
KTP_UID_LEN = 12
FW_MAJOR = 1
FW_MINOR = 1
DEFAULT_UID_HEX = "56495254494F424F41524401"  # 12 bytes ("VIRTIOBOARD\x01")

# RX feed return codes
KTP_RX_NONE = 0
KTP_RX_PACKET = 1
KTP_RX_ERR_FRAME = -1
KTP_RX_ERR_CRC = -2


# ------------------------------------------------------------------ wire codec
def ktp_crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflect, no xorout)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def ktp_cobs_encode(data: bytes) -> bytes:
    """Consistent Overhead Byte Stuffing matching kt_cart_proto.h."""
    out = bytearray([0])
    code_at = 0
    code = 1
    for byte in data:
        if byte == 0:
            out[code_at] = code
            code_at = len(out)
            out.append(0)
            code = 1
        else:
            out.append(byte)
            code += 1
            if code == 0xFF:
                out[code_at] = code
                code_at = len(out)
                out.append(0)
                code = 1
    out[code_at] = code
    return bytes(out)


def ktp_cobs_decode(data: bytes, cap: int = KTP_MAX_PACKET) -> Optional[bytes]:
    """Decode COBS frame; returns None on malformed input or overflow."""
    out = bytearray()
    n = len(data)
    r = 0
    while r < n:
        code = data[r]
        r += 1
        if code == 0:
            return None
        for _ in range(1, code):
            if r >= n or len(out) >= cap or data[r] == 0:
                return None
            out.append(data[r])
            r += 1
        if code != 0xFF and r < n:
            if len(out) >= cap:
                return None
            out.append(0)
    return bytes(out)


def ktp_build(msg_type: int, seq: int, payload: bytes = b"", version: int = KTP_VERSION) -> bytes:
    """Build a complete delimited KTP frame: 0x00 | COBS(ver,type,seq,payload,crc16_le) | 0x00."""
    if len(payload) > KTP_MAX_PAYLOAD:
        raise ValueError(f"KTP payload too long ({len(payload)} > {KTP_MAX_PAYLOAD})")
    body = bytes([version & 0xFF, msg_type & 0xFF, seq & 0xFF]) + payload
    crc = ktp_crc16(body)
    pkt = body + struct.pack("<H", crc)
    return b"\x00" + ktp_cobs_encode(pkt) + b"\x00"


def ktp_probe_seq() -> int:
    """Choose the non-printable IDENTIFY probe seq (0x83 for KTP v1)."""
    for s in range(0x80, 0x100):
        frame = ktp_build(KTP_IDENTIFY, s)
        if all(b < 0x20 or b > 0x7E for b in frame):
            return s
    return 0x80


@dataclasses.dataclass
class KtpPacket:
    version: int
    msg_type: int
    seq: int
    payload: bytes


class KtpRx:
    """Streaming COBS/CRC receiver matching ktp_rx_feed."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._overflow = False

    def reset(self) -> None:
        self._buf.clear()
        self._overflow = False

    def feed(self, byte: int) -> Tuple[int, Optional[KtpPacket]]:
        if byte != 0:
            if len(self._buf) < KTP_MAX_FRAME:
                self._buf.append(byte)
            else:
                self._overflow = True
            return KTP_RX_NONE, None

        raw = bytes(self._buf)
        overflow = self._overflow
        self._buf.clear()
        self._overflow = False

        if not raw:
            return KTP_RX_NONE, None
        if overflow:
            return KTP_RX_ERR_FRAME, None

        pkt = ktp_cobs_decode(raw, KTP_MAX_PACKET)
        if pkt is None or len(pkt) < KTP_HEADER + KTP_CRC_LEN:
            return KTP_RX_ERR_FRAME, None

        expected_crc = struct.unpack_from("<H", pkt, len(pkt) - KTP_CRC_LEN)[0]
        if ktp_crc16(pkt[:-KTP_CRC_LEN]) != expected_crc:
            return KTP_RX_ERR_CRC, None

        return KTP_RX_PACKET, KtpPacket(
            version=pkt[0],
            msg_type=pkt[1],
            seq=pkt[2],
            payload=pkt[KTP_HEADER:-KTP_CRC_LEN],
        )


# ------------------------------------------------------------------ payload structs & codecs
@dataclasses.dataclass
class LedCmd:
    led: int = 0
    mode: int = KTP_LED_OFF
    brightness: int = 255
    t1: int = 0
    t2: int = 0

    def same_pattern(self, other: "LedCmd") -> bool:
        return (
            self.mode == other.mode
            and self.brightness == other.brightness
            and self.t1 == other.t1
            and self.t2 == other.t2
        )

    def is_valid(self) -> bool:
        if self.led != KTP_LED_ALL and not (0 <= self.led < KTP_NUM_LED):
            return False
        if self.mode in (KTP_LED_OFF, KTP_LED_ON):
            return True
        if self.mode == KTP_LED_BLINK:
            return self.t1 >= KTP_BLINK_MIN_MS and self.t2 >= KTP_BLINK_MIN_MS
        if self.mode == KTP_LED_BREATHE:
            return self.t1 >= KTP_BREATHE_MIN_MS
        return False

    def encode(self) -> bytes:
        return struct.pack("<BBBHH", self.led, self.mode, self.brightness, self.t1, self.t2)

    @classmethod
    def decode(cls, payload: bytes) -> Optional["LedCmd"]:
        if len(payload) < 7:
            return None
        led, mode, brightness, t1, t2 = struct.unpack_from("<BBBHH", payload, 0)
        return cls(led=led, mode=mode, brightness=brightness, t1=t1, t2=t2)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "mode": LED_MODE_NAMES.get(self.mode, f"unknown({self.mode})"),
            "mode_code": self.mode,
            "brightness": self.brightness,
            "t1_ms": self.t1,
            "t2_ms": self.t2,
        }


@dataclasses.dataclass
class BoardConfig:
    link_timeout_ms: int = 1000
    status_period_ms: int = 100

    def is_valid(self) -> bool:
        return (self.link_timeout_ms == 0 or self.link_timeout_ms >= KTP_LINK_TIMEOUT_MIN) and (
            self.status_period_ms == 0 or self.status_period_ms >= KTP_STATUS_MIN_MS
        )

    def encode(self) -> bytes:
        return struct.pack("<HH", self.link_timeout_ms, self.status_period_ms)

    @classmethod
    def decode(cls, payload: bytes) -> Optional["BoardConfig"]:
        if len(payload) < 4:
            return None
        timeout_ms, period_ms = struct.unpack_from("<HH", payload, 0)
        return cls(link_timeout_ms=timeout_ms, status_period_ms=period_ms)


def encode_ack(code: int, req_type: int) -> bytes:
    return struct.pack("<BB", code & 0xFF, req_type & 0xFF)


def decode_ack(payload: bytes) -> Optional[Tuple[int, int]]:
    if len(payload) < 2:
        return None
    return struct.unpack_from("<BB", payload, 0)


def encode_info(reset_flags: int, uptime_ms: int) -> bytes:
    return struct.pack(
        "<BBBBBBI",
        KTP_VERSION,
        FW_MAJOR,
        FW_MINOR,
        KTP_NUM_SW,
        KTP_NUM_LED,
        reset_flags & 0xFF,
        uptime_ms & 0xFFFFFFFF,
    )


def decode_info(payload: bytes) -> Optional[Dict[str, int]]:
    if len(payload) < 10:
        return None
    proto, fw_major, fw_minor, num_sw, num_led, reset_flags, uptime_ms = struct.unpack_from(
        "<BBBBBBI", payload, 0
    )
    return {
        "proto": proto,
        "fw_major": fw_major,
        "fw_minor": fw_minor,
        "num_sw": num_sw,
        "num_led": num_led,
        "reset_flags": reset_flags,
        "uptime_ms": uptime_ms,
    }


def encode_identity(uid: bytes, device_name: bytes = KTP_DEVICE_NAME, device_type: int = KTP_DEVICE_TYPE) -> bytes:
    if len(uid) != KTP_UID_LEN:
        raise ValueError(f"UID must be exactly {KTP_UID_LEN} bytes")
    padded_name = device_name[:KTP_NAME_LEN].ljust(KTP_NAME_LEN, b"\x00")
    return struct.pack(
        "<16sHBBB12s",
        padded_name,
        device_type & 0xFFFF,
        KTP_VERSION,
        FW_MAJOR,
        FW_MINOR,
        uid,
    )


def decode_identity(payload: bytes) -> Optional[Dict[str, Any]]:
    if len(payload) < 33:
        return None
    raw_name, dev_type, proto, fw_major, fw_minor, uid = struct.unpack_from("<16sHBBB12s", payload, 0)
    return {
        "name": raw_name.split(b"\x00", 1)[0].decode("ascii", errors="replace"),
        "raw_name": raw_name,
        "device_type": dev_type,
        "proto": proto,
        "fw_major": fw_major,
        "fw_minor": fw_minor,
        "uid": uid,
        "uid_hex": uid.hex().upper(),
    }


def encode_status(
    uptime_ms: int,
    sw_state: int,
    sw_count: Tuple[int, int],
    led_mode: Tuple[int, int],
    flags: int,
    link_losses: int,
    err_crc: int,
    err_frame: int,
    err_request: int,
    tx_dropped: int,
) -> bytes:
    return struct.pack(
        "<IBHHBBBHHHHH",
        uptime_ms & 0xFFFFFFFF,
        sw_state & 0xFF,
        sw_count[0] & 0xFFFF,
        sw_count[1] & 0xFFFF,
        led_mode[0] & 0xFF,
        led_mode[1] & 0xFF,
        flags & 0xFF,
        link_losses & 0xFFFF,
        err_crc & 0xFFFF,
        err_frame & 0xFFFF,
        err_request & 0xFFFF,
        tx_dropped & 0xFFFF,
    )


def decode_status(payload: bytes) -> Optional[Dict[str, Any]]:
    if len(payload) < 22:
        return None
    (
        uptime_ms,
        sw_state,
        sw0_cnt,
        sw1_cnt,
        led0_mode,
        led1_mode,
        flags,
        link_losses,
        err_crc,
        err_frame,
        err_request,
        tx_dropped,
    ) = struct.unpack_from("<IBHHBBBHHHHH", payload, 0)
    return {
        "uptime_ms": uptime_ms,
        "sw_state": sw_state,
        "sw_count": [sw0_cnt, sw1_cnt],
        "led_mode": [led0_mode, led1_mode],
        "flags": flags,
        "host_control": bool(flags & KTP_F_HOST_CONTROL),
        "link_losses": link_losses,
        "err_crc": err_crc,
        "err_frame": err_frame,
        "err_request": err_request,
        "tx_dropped": tx_dropped,
    }


def encode_sw_event(sw: int, pressed: bool, count: int, time_ms: int) -> bytes:
    return struct.pack("<BBHI", sw & 0xFF, 1 if pressed else 0, count & 0xFFFF, time_ms & 0xFFFFFFFF)


def decode_sw_event(payload: bytes) -> Optional[Dict[str, Any]]:
    if len(payload) < 8:
        return None
    sw, pressed, count, time_ms = struct.unpack_from("<BBHI", payload, 0)
    return {
        "sw": sw,
        "pressed": bool(pressed),
        "count": count,
        "time_ms": time_ms,
    }


def pattern_level(cmd: LedCmd, elapsed_ms: int) -> float:
    """Compute perceptual LED level in [0, 1] matching cart_io.ino."""
    b = max(0.0, min(1.0, cmd.brightness / 255.0))
    if cmd.mode == KTP_LED_ON:
        return b
    if cmd.mode == KTP_LED_BLINK:
        period = cmd.t1 + cmd.t2
        if period <= 0:
            return 0.0
        return b if (elapsed_ms % period) < cmd.t1 else 0.0
    if cmd.mode == KTP_LED_BREATHE:
        if cmd.t1 <= 0:
            return 0.0
        ph = (elapsed_ms % cmd.t1) / float(cmd.t1)
        return b * (0.5 - 0.5 * math.cos(2.0 * math.pi * ph))
    return 0.0


def parse_uid_hex(uid_hex: str) -> bytes:
    raw = bytes.fromhex(uid_hex.strip())
    if len(raw) != KTP_UID_LEN:
        raise ValueError(f"UID must be {KTP_UID_LEN * 2} hex chars ({KTP_UID_LEN} bytes), got {len(raw)} bytes")
    return raw


# ------------------------------------------------------------------ virtual board state machine
class VirtualIoBoardModel:
    """Pure state machine for the KTP v1 2-switch / 2-LED I/O board."""

    def __init__(self, uid: Optional[bytes] = None, now_ms: int = 0) -> None:
        self.uid = uid if uid is not None else parse_uid_hex(DEFAULT_UID_HEX)
        if len(self.uid) != KTP_UID_LEN:
            raise ValueError(f"UID must be {KTP_UID_LEN} bytes")
        self.sw_pressed: List[bool] = [False] * KTP_NUM_SW
        self._init_boot_state(now_ms=now_ms, reset_flags=KTP_RST_POWER)

    def _init_boot_state(self, now_ms: int, reset_flags: int) -> None:
        self._boot_ms = now_ms
        self.reset_flags = reset_flags
        self.cfg = BoardConfig(link_timeout_ms=1000, status_period_ms=100)
        self.host_control = False
        self.last_rx_ms = 0
        self.last_status_ms = 0
        self.tx_seq = 0
        self.sw_count: List[int] = [0] * KTP_NUM_SW
        self._auto_release_ms: List[Optional[int]] = [None] * KTP_NUM_SW
        self.host_leds: List[LedCmd] = [
            LedCmd(led=i, mode=KTP_LED_OFF, brightness=255, t1=0, t2=0) for i in range(KTP_NUM_LED)
        ]
        self.fail_leds: List[LedCmd] = [
            LedCmd(led=i, mode=KTP_LED_BREATHE, brightness=255, t1=2000, t2=0) for i in range(KTP_NUM_LED)
        ]
        self.shown_leds: List[LedCmd] = [
            LedCmd(led=i, mode=0xFF, brightness=0, t1=0, t2=0) for i in range(KTP_NUM_LED)
        ]
        self._phase_start_ms: List[int] = [0] * KTP_NUM_LED
        self.link_losses = 0
        self.err_crc = 0
        self.err_frame = 0
        self.err_request = 0
        self.tx_dropped = 0
        self.rx = KtpRx()
        self._update_leds(0)

    def uptime_ms(self, now_ms: int) -> int:
        return max(0, now_ms - self._boot_ms) & 0xFFFFFFFF

    def _next_unsol_seq(self) -> int:
        seq = self.tx_seq
        self.tx_seq = (self.tx_seq + 1) & 0xFF
        return seq

    def _update_leds(self, up_ms: int) -> None:
        for i in range(KTP_NUM_LED):
            want = self.host_leds[i] if self.host_control else self.fail_leds[i]
            if not want.same_pattern(self.shown_leds[i]):
                self.shown_leds[i] = dataclasses.replace(want, led=i)
                self._phase_start_ms[i] = up_ms

    def _set_led_table(self, table: List[LedCmd], cmd: LedCmd) -> None:
        for i in range(KTP_NUM_LED):
            if cmd.led == KTP_LED_ALL or cmd.led == i:
                table[i] = dataclasses.replace(cmd, led=i)

    def _build_status_payload(self, up_ms: int) -> bytes:
        sw_state = 0
        for i in range(KTP_NUM_SW):
            if self.sw_pressed[i]:
                sw_state |= 1 << i
        return encode_status(
            uptime_ms=up_ms,
            sw_state=sw_state,
            sw_count=(self.sw_count[0], self.sw_count[1]),
            led_mode=(self.shown_leds[0].mode, self.shown_leds[1].mode),
            flags=KTP_F_HOST_CONTROL if self.host_control else 0,
            link_losses=self.link_losses,
            err_crc=self.err_crc,
            err_frame=self.err_frame,
            err_request=self.err_request,
            tx_dropped=self.tx_dropped,
        )

    def _ack_frame(self, seq: int, req_type: int, code: int) -> bytes:
        if code != KTP_OK:
            self.err_request = (self.err_request + 1) & 0xFFFF
        return ktp_build(KTP_ACK, seq, encode_ack(code, req_type))

    def feed_bytes(self, data: bytes, now_ms: int) -> List[bytes]:
        """Feed raw serial bytes from the host; returns list of wire reply frames."""
        out: List[bytes] = []
        for b in data:
            rc, pkt = self.rx.feed(b)
            if rc == KTP_RX_PACKET and pkt is not None:
                reply = self.handle_packet(pkt, now_ms)
                if reply is not None:
                    out.append(reply)
            elif rc == KTP_RX_ERR_CRC:
                self.err_crc = (self.err_crc + 1) & 0xFFFF
            elif rc == KTP_RX_ERR_FRAME:
                self.err_frame = (self.err_frame + 1) & 0xFFFF
        return out

    def handle_packet(self, pkt: KtpPacket, now_ms: int) -> Optional[bytes]:
        up_ms = self.uptime_ms(now_ms)
        if pkt.version != KTP_VERSION:
            return self._ack_frame(pkt.seq, pkt.msg_type, KTP_E_VERSION)

        reply: Optional[bytes] = None
        if pkt.msg_type == KTP_PING:
            reply = ktp_build(KTP_INFO, pkt.seq, encode_info(self.reset_flags, up_ms))
        elif pkt.msg_type == KTP_IDENTIFY:
            # Never takes host control or refreshes watchdog.
            return ktp_build(KTP_IDENTITY, pkt.seq, encode_identity(self.uid))
        elif pkt.msg_type == KTP_GET_STATUS:
            pass  # Built after host_control & LED state refresh below.
        elif pkt.msg_type in (KTP_SET_LED, KTP_SET_FAILSAFE_LED):
            cmd = LedCmd.decode(pkt.payload)
            if cmd is None:
                return self._ack_frame(pkt.seq, pkt.msg_type, KTP_E_LENGTH)
            if not cmd.is_valid():
                return self._ack_frame(pkt.seq, pkt.msg_type, KTP_E_PARAM)
            target_table = self.host_leds if pkt.msg_type == KTP_SET_LED else self.fail_leds
            self._set_led_table(target_table, cmd)
            reply = self._ack_frame(pkt.seq, pkt.msg_type, KTP_OK)
        elif pkt.msg_type == KTP_CONFIG:
            cfg = BoardConfig.decode(pkt.payload)
            if cfg is None:
                return self._ack_frame(pkt.seq, pkt.msg_type, KTP_E_LENGTH)
            if not cfg.is_valid():
                return self._ack_frame(pkt.seq, pkt.msg_type, KTP_E_PARAM)
            self.cfg = cfg
            reply = self._ack_frame(pkt.seq, pkt.msg_type, KTP_OK)
        elif pkt.msg_type == KTP_RELEASE:
            self.host_control = False
            self._update_leds(up_ms)
            return self._ack_frame(pkt.seq, pkt.msg_type, KTP_OK)
        else:
            return self._ack_frame(pkt.seq, pkt.msg_type, KTP_E_TYPE)

        # Accepted request refreshes watchdog and puts host in control.
        self.last_rx_ms = up_ms
        if not self.host_control:
            self.host_control = True
            self.last_status_ms = up_ms
        self._update_leds(up_ms)
        if pkt.msg_type == KTP_GET_STATUS:
            reply = ktp_build(KTP_STATUS, pkt.seq, self._build_status_payload(up_ms))
        return reply

    def set_switch(self, sw: int, pressed: bool, now_ms: int) -> Optional[bytes]:
        """Set a switch level; increments press count on rising edge and emits SW_EVENT if controlled."""
        if not (0 <= sw < KTP_NUM_SW):
            raise ValueError(f"switch index must be 0..{KTP_NUM_SW - 1}, got {sw}")
        self._auto_release_ms[sw] = None
        new_state = bool(pressed)
        if new_state == self.sw_pressed[sw]:
            return None
        self.sw_pressed[sw] = new_state
        if new_state:
            self.sw_count[sw] = (self.sw_count[sw] + 1) & 0xFFFF
        if self.host_control:
            up_ms = self.uptime_ms(now_ms)
            return ktp_build(
                KTP_SW_EVENT,
                self._next_unsol_seq(),
                encode_sw_event(sw, new_state, self.sw_count[sw], up_ms),
            )
        return None

    def press_switch(self, sw: int, now_ms: int, duration_ms: int = 50) -> Optional[bytes]:
        """Momentary press: presses switch now and schedules release after duration_ms."""
        if not (0 <= sw < KTP_NUM_SW):
            raise ValueError(f"switch index must be 0..{KTP_NUM_SW - 1}, got {sw}")
        if duration_ms < 0:
            raise ValueError("duration_ms must be >= 0")
        frame = self.set_switch(sw, True, now_ms)
        self._auto_release_ms[sw] = now_ms + duration_ms
        return frame

    def toggle_switch(self, sw: int, now_ms: int) -> Optional[bytes]:
        """Toggle a switch between pressed and released."""
        if not (0 <= sw < KTP_NUM_SW):
            raise ValueError(f"switch index must be 0..{KTP_NUM_SW - 1}, got {sw}")
        return self.set_switch(sw, not self.sw_pressed[sw], now_ms)

    def reboot(self, now_ms: int) -> None:
        """Simulate a firmware reboot (resets uptime, counters, LEDs, and host_control)."""
        self._init_boot_state(now_ms=now_ms, reset_flags=KTP_RST_SOFTWARE)

    def tick(self, now_ms: int) -> List[bytes]:
        """Advance scheduled switch auto-releases, link watchdog, and periodic STATUS_STREAM."""
        out: List[bytes] = []
        up_ms = self.uptime_ms(now_ms)

        for i in range(KTP_NUM_SW):
            due = self._auto_release_ms[i]
            if due is not None and now_ms >= due:
                self._auto_release_ms[i] = None
                ev = self.set_switch(i, False, now_ms)
                if ev is not None:
                    out.append(ev)

        if self.host_control and self.cfg.link_timeout_ms > 0 and (up_ms - self.last_rx_ms) > self.cfg.link_timeout_ms:
            self.host_control = False
            self.link_losses = (self.link_losses + 1) & 0xFFFF
            self._update_leds(up_ms)

        if (
            self.host_control
            and self.cfg.status_period_ms > 0
            and (up_ms - self.last_status_ms) >= self.cfg.status_period_ms
        ):
            self.last_status_ms = up_ms
            out.append(ktp_build(KTP_STATUS_STREAM, self._next_unsol_seq(), self._build_status_payload(up_ms)))

        return out

    def state_dict(self, now_ms: int) -> Dict[str, Any]:
        up_ms = self.uptime_ms(now_ms)
        leds_out: List[Dict[str, Any]] = []
        for i in range(KTP_NUM_LED):
            elapsed = max(0, up_ms - self._phase_start_ms[i])
            shown = self.shown_leds[i]
            leds_out.append(
                {
                    "led": i,
                    "shown": shown.to_dict(),
                    "host": self.host_leds[i].to_dict(),
                    "failsafe": self.fail_leds[i].to_dict(),
                    "level": round(pattern_level(shown, elapsed), 4),
                }
            )
        return {
            "device_name": KTP_DEVICE_NAME.decode("ascii"),
            "device_type": KTP_DEVICE_TYPE,
            "uid": self.uid.hex().upper(),
            "fw": f"{FW_MAJOR}.{FW_MINOR}",
            "uptime_ms": up_ms,
            "host_control": self.host_control,
            "config": {
                "link_timeout_ms": self.cfg.link_timeout_ms,
                "status_period_ms": self.cfg.status_period_ms,
            },
            "switches": [
                {"sw": i, "pressed": self.sw_pressed[i], "count": self.sw_count[i]}
                for i in range(KTP_NUM_SW)
            ],
            "leds": leds_out,
            "counters": {
                "link_losses": self.link_losses,
                "err_crc": self.err_crc,
                "err_frame": self.err_frame,
                "err_request": self.err_request,
                "tx_dropped": self.tx_dropped,
            },
        }


# ------------------------------------------------------------------ PTY + control socket daemon
def _now_ms() -> int:
    return int(time.monotonic() * 1000.0)


def _set_nonblocking(fd: int) -> None:
    flags = fcntl.fcntl(fd, fcntl.F_GETFL)
    fcntl.fcntl(fd, fcntl.F_SETFL, flags | os.O_NONBLOCK)


def _safe_unlink(path: Optional[Path]) -> None:
    if path is None:
        return
    try:
        path.unlink()
    except FileNotFoundError:
        pass
    except OSError:
        pass


class VirtualIoBoardDaemon:
    """Runs VirtualIoBoardModel attached to a Linux PTY symlink and a Unix control socket."""

    def __init__(
        self,
        pty_link: Path,
        control_socket: Optional[Path] = None,
        state_file: Optional[Path] = None,
        uid_hex: str = DEFAULT_UID_HEX,
        clock_ms: Callable[[], int] = _now_ms,
    ) -> None:
        self.pty_link = Path(pty_link)
        self.control_socket = Path(control_socket) if control_socket is not None else None
        self.state_file = Path(state_file) if state_file is not None else None
        self._clock_ms = clock_ms
        self.model = VirtualIoBoardModel(uid=parse_uid_hex(uid_hex), now_ms=self._clock_ms())

        self._master_fd: Optional[int] = None
        self._slave_fd: Optional[int] = None
        self._slave_path: Optional[str] = None
        self._ctrl_sock: Optional[socket.socket] = None
        self._stop_event = threading.Event()
        self._ready_event = threading.Event()
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None

    @property
    def attached(self) -> bool:
        return self._master_fd is not None

    @property
    def slave_path(self) -> Optional[str]:
        return self._slave_path

    def _attach_pty(self) -> None:
        if self._master_fd is not None:
            return
        master_fd, slave_fd = pty.openpty()
        try:
            tty.setraw(slave_fd, termios.TCSANOW)
            attrs = termios.tcgetattr(slave_fd)
            attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
            attrs[2] |= termios.CLOCAL | termios.CREAD
            attrs[2] &= ~termios.HUPCL
            termios.tcsetattr(slave_fd, termios.TCSANOW, attrs)
            _set_nonblocking(master_fd)
            slave_path = os.ttyname(slave_fd)
            try:
                os.chmod(slave_path, 0o666)
            except OSError:
                pass
            self.pty_link.parent.mkdir(parents=True, exist_ok=True)
            _safe_unlink(self.pty_link)
            os.symlink(slave_path, self.pty_link)
        except Exception:
            os.close(master_fd)
            os.close(slave_fd)
            raise
        self._master_fd = master_fd
        self._slave_fd = slave_fd
        self._slave_path = slave_path
        self.model.rx.reset()

    def _detach_pty(self) -> None:
        _safe_unlink(self.pty_link)
        if self._master_fd is not None:
            try:
                os.close(self._master_fd)
            except OSError:
                pass
            self._master_fd = None
        if self._slave_fd is not None:
            try:
                os.close(self._slave_fd)
            except OSError:
                pass
            self._slave_fd = None
        self._slave_path = None
        self.model.rx.reset()
        self.model.host_control = False
        self.model._update_leds(self.model.uptime_ms(self._clock_ms()))

    def _open_control_socket(self) -> None:
        if self.control_socket is None:
            return
        self.control_socket.parent.mkdir(parents=True, exist_ok=True)
        _safe_unlink(self.control_socket)
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.bind(str(self.control_socket))
        sock.listen(8)
        sock.setblocking(False)
        self._ctrl_sock = sock

    def _write_frame(self, frame: bytes) -> None:
        if self._master_fd is None:
            return
        try:
            written = os.write(self._master_fd, frame)
            if written != len(frame):
                self.model.tx_dropped = (self.model.tx_dropped + 1) & 0xFFFF
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                self.model.tx_dropped = (self.model.tx_dropped + 1) & 0xFFFF
            elif exc.errno == errno.EIO:
                # No host currently holds the slave end open.
                pass
            else:
                self.model.tx_dropped = (self.model.tx_dropped + 1) & 0xFFFF

    def _publish_state_file(self) -> None:
        if self.state_file is None:
            return
        snap = self.snapshot()
        self.state_file.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.state_file.with_suffix(self.state_file.suffix + ".tmp")
        tmp.write_text(json.dumps(snap, indent=2) + "\n", encoding="utf-8")
        os.replace(tmp, self.state_file)

    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            out = self.model.state_dict(self._clock_ms())
            out["attached"] = self.attached
            out["pty_link"] = str(self.pty_link)
            out["slave_path"] = self._slave_path
            return out

    def execute_command(self, req: Dict[str, Any]) -> Dict[str, Any]:
        cmd = str(req.get("cmd", "")).strip().lower()
        now = self._clock_ms()
        with self._lock:
            if cmd == "status":
                pass
            elif cmd == "press":
                sw = int(req["sw"])
                duration_ms = int(req.get("duration_ms", 50))
                ev = self.model.press_switch(sw, now, duration_ms=duration_ms)
                if ev is not None:
                    self._write_frame(ev)
            elif cmd == "toggle":
                sw = int(req["sw"])
                ev = self.model.toggle_switch(sw, now)
                if ev is not None:
                    self._write_frame(ev)
            elif cmd == "set_switch":
                sw = int(req["sw"])
                pressed = bool(req["pressed"])
                ev = self.model.set_switch(sw, pressed, now)
                if ev is not None:
                    self._write_frame(ev)
            elif cmd == "disconnect":
                self._detach_pty()
            elif cmd == "reconnect":
                self._attach_pty()
            elif cmd == "reboot":
                self.model.reboot(now)
            elif cmd == "shutdown":
                self._stop_event.set()
            else:
                return {"ok": False, "error": f"unknown command '{cmd}'"}

            state = self.model.state_dict(now)
            state["attached"] = self.attached
            state["pty_link"] = str(self.pty_link)
            state["slave_path"] = self._slave_path
        self._publish_state_file()
        return {"ok": True, "state": state}

    def _handle_control_client(self, conn: socket.socket) -> None:
        try:
            conn.settimeout(1.0)
            chunks: List[bytes] = []
            while True:
                data = conn.recv(4096)
                if not data:
                    break
                chunks.append(data)
                if b"\n" in data or sum(len(c) for c in chunks) > 65536:
                    break
            raw = b"".join(chunks).decode("utf-8", errors="replace").strip()
            if not raw:
                resp: Dict[str, Any] = {"ok": False, "error": "empty request"}
            else:
                try:
                    req = json.loads(raw)
                    if not isinstance(req, dict):
                        resp = {"ok": False, "error": "request must be a JSON object"}
                    else:
                        resp = self.execute_command(req)
                except (ValueError, KeyError, TypeError) as exc:
                    resp = {"ok": False, "error": str(exc)}
            conn.sendall((json.dumps(resp) + "\n").encode("utf-8"))
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def start(self) -> None:
        self._attach_pty()
        self._open_control_socket()
        self._publish_state_file()
        self._ready_event.set()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(timeout=2.0)
        self.cleanup()

    def cleanup(self) -> None:
        with self._lock:
            self._detach_pty()
            if self._ctrl_sock is not None:
                try:
                    self._ctrl_sock.close()
                except OSError:
                    pass
                self._ctrl_sock = None
            _safe_unlink(self.control_socket)

    def serve_forever(self) -> None:
        if not self._ready_event.is_set():
            self.start()
        try:
            last_state_publish_ms = self._clock_ms()
            while not self._stop_event.is_set():
                rlist: List[Any] = []
                master_fd = self._master_fd
                if master_fd is not None:
                    rlist.append(master_fd)
                if self._ctrl_sock is not None:
                    rlist.append(self._ctrl_sock)

                try:
                    readable, _, _ = select.select(rlist, [], [], 0.005)
                except (OSError, ValueError):
                    if self._stop_event.is_set():
                        break
                    continue

                now = self._clock_ms()
                state_dirty = False

                if self._ctrl_sock is not None and self._ctrl_sock in readable:
                    try:
                        conn, _ = self._ctrl_sock.accept()
                        self._handle_control_client(conn)
                    except OSError:
                        pass

                if master_fd is not None and master_fd in readable:
                    with self._lock:
                        if self._master_fd == master_fd:
                            try:
                                data = os.read(master_fd, 512)
                            except OSError as exc:
                                data = b""
                                if exc.errno not in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EIO):
                                    pass
                            if data:
                                replies = self.model.feed_bytes(data, now)
                                for frame in replies:
                                    self._write_frame(frame)
                                state_dirty = True

                with self._lock:
                    unsol = self.model.tick(now)
                    for frame in unsol:
                        self._write_frame(frame)
                    if unsol:
                        state_dirty = True

                if self.state_file is not None and (state_dirty or now - last_state_publish_ms >= 200):
                    self._publish_state_file()
                    last_state_publish_ms = now
        finally:
            self.cleanup()

    def start_background(self, ready_timeout_s: float = 2.0) -> None:
        self.start()
        self._thread = threading.Thread(target=self.serve_forever, name="virtual-io-board", daemon=True)
        self._thread.start()
        self._ready_event.wait(timeout=ready_timeout_s)


def send_control_command(socket_path: Path, payload: Dict[str, Any], timeout_s: float = 2.0) -> Dict[str, Any]:
    """Send one JSON command to a running VirtualIoBoardDaemon over its Unix socket."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
        sock.settimeout(timeout_s)
        sock.connect(str(socket_path))
        sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
        chunks: List[bytes] = []
        while True:
            data = sock.recv(4096)
            if not data:
                break
            chunks.append(data)
            if b"\n" in data:
                break
    raw = b"".join(chunks).decode("utf-8", errors="replace").strip()
    if not raw:
        raise RuntimeError("empty response from virtual I/O board control socket")
    return json.loads(raw)


def _build_cli_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Virtual KTP v1 switch/LED I/O board over a Linux PTY + Unix control socket."
    )
    parser.add_argument("--pty-link", type=Path, help="Symlink path exposing the virtual serial PTY.")
    parser.add_argument("--control-socket", type=Path, help="Unix socket path for runtime switch/LED control.")
    parser.add_argument("--state-file", type=Path, default=None, help="Optional JSON snapshot file updated at runtime.")
    parser.add_argument("--uid", default=DEFAULT_UID_HEX, help="24-hex-char (96-bit) board unique ID.")
    parser.add_argument(
        "--control",
        type=Path,
        default=None,
        help="Client mode: send a control command to a running daemon's Unix socket.",
    )
    parser.add_argument(
        "action",
        nargs="*",
        help="Client action: status | press <0|1> [ms] | toggle <0|1> | set-switch <0|1> <0|1> | disconnect | reconnect | reboot | shutdown",
    )
    return parser


def _dispatch_cli_client(sock_path: Path, action: List[str]) -> int:
    if not action:
        action = ["status"]
    verb = action[0].lower()
    req: Dict[str, Any]
    if verb == "status":
        req = {"cmd": "status"}
    elif verb == "press":
        if len(action) < 2:
            raise SystemExit("press requires switch index (0 or 1)")
        req = {"cmd": "press", "sw": int(action[1])}
        if len(action) >= 3:
            req["duration_ms"] = int(action[2])
    elif verb == "toggle":
        if len(action) < 2:
            raise SystemExit("toggle requires switch index (0 or 1)")
        req = {"cmd": "toggle", "sw": int(action[1])}
    elif verb in ("set-switch", "set_switch"):
        if len(action) < 3:
            raise SystemExit("set-switch requires switch index (0 or 1) and state (0 or 1)")
        req = {"cmd": "set_switch", "sw": int(action[1]), "pressed": action[2].lower() in ("1", "true", "on", "pressed")}
    elif verb in ("disconnect", "reconnect", "reboot", "shutdown"):
        req = {"cmd": verb}
    else:
        raise SystemExit(f"unknown action '{verb}'")

    resp = send_control_command(sock_path, req)
    print(json.dumps(resp, indent=2))
    return 0 if resp.get("ok") else 1


def main(argv: Optional[List[str]] = None) -> int:
    parser = _build_cli_parser()
    args = parser.parse_args(argv)

    if args.control is not None:
        return _dispatch_cli_client(args.control, args.action)

    if args.pty_link is None:
        parser.error("--pty-link is required in daemon mode (or pass --control <socket> for client mode)")

    daemon = VirtualIoBoardDaemon(
        pty_link=args.pty_link,
        control_socket=args.control_socket,
        state_file=args.state_file,
        uid_hex=args.uid,
    )

    def _on_signal(_signum: int, _frame: Any) -> None:
        daemon._stop_event.set()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    daemon.start()
    print(
        json.dumps(
            {
                "event": "ready",
                "pty_link": str(daemon.pty_link),
                "slave_path": daemon.slave_path,
                "control_socket": str(daemon.control_socket) if daemon.control_socket else None,
                "uid": daemon.model.uid.hex().upper(),
            }
        ),
        flush=True,
    )
    daemon.serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
