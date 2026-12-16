"""KTP v1 wire protocol constants, COBS/CRC16 framing, and payload codecs."""

from __future__ import annotations

import dataclasses
import math
import struct
from typing import Any, Dict, Optional, Tuple

from .constants import (
    DEFAULT_UID_HEX,
    FW_MAJOR,
    FW_MINOR,
    KTP_ACK,
    KTP_BLINK_MIN_MS,
    KTP_BREATHE_MIN_MS,
    KTP_CONFIG,
    KTP_CRC_LEN,
    KTP_DEVICE_NAME,
    KTP_DEVICE_TYPE,
    KTP_E_LENGTH,
    KTP_E_PARAM,
    KTP_E_TYPE,
    KTP_E_VERSION,
    KTP_F_HOST_CONTROL,
    KTP_GET_STATUS,
    KTP_HEADER,
    KTP_IDENTIFY,
    KTP_IDENTITY,
    KTP_INFO,
    KTP_LED_ALL,
    KTP_LED_BLINK,
    KTP_LED_BREATHE,
    KTP_LED_OFF,
    KTP_LED_ON,
    KTP_LINK_TIMEOUT_MIN,
    KTP_MAX_FRAME,
    KTP_MAX_PACKET,
    KTP_MAX_PAYLOAD,
    KTP_NAME_LEN,
    KTP_NUM_LED,
    KTP_NUM_SW,
    KTP_OK,
    KTP_PING,
    KTP_RELEASE,
    KTP_RST_IWDG,
    KTP_RST_LOWPOWER,
    KTP_RST_PIN,
    KTP_RST_POWER,
    KTP_RST_SOFTWARE,
    KTP_RST_WWDG,
    KTP_RX_ERR_CRC,
    KTP_RX_ERR_FRAME,
    KTP_RX_NONE,
    KTP_RX_PACKET,
    KTP_SET_FAILSAFE_LED,
    KTP_SET_LED,
    KTP_STATUS,
    KTP_STATUS_MIN_MS,
    KTP_STATUS_STREAM,
    KTP_SW_EVENT,
    KTP_UID_LEN,
    KTP_VERSION,
    LED_MODE_NAMES,
)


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
