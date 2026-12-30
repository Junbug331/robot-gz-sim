"""Pure state machine for the virtual KTP v1 2-switch / 2-LED I/O board."""

from __future__ import annotations

import dataclasses
from typing import Any, Dict, List, Optional

from .protocol import (
    DEFAULT_UID_HEX,
    FW_MAJOR,
    FW_MINOR,
    KTP_ACK,
    KTP_CONFIG,
    KTP_DEVICE_NAME,
    KTP_DEVICE_TYPE,
    KTP_E_LENGTH,
    KTP_E_PARAM,
    KTP_E_TYPE,
    KTP_E_VERSION,
    KTP_F_HOST_CONTROL,
    KTP_GET_STATUS,
    KTP_IDENTIFY,
    KTP_IDENTITY,
    KTP_INFO,
    KTP_LED_ALL,
    KTP_LED_BREATHE,
    KTP_LED_OFF,
    KTP_NUM_LED,
    KTP_NUM_SW,
    KTP_OK,
    KTP_PING,
    KTP_RELEASE,
    KTP_RST_POWER,
    KTP_RST_SOFTWARE,
    KTP_RX_ERR_CRC,
    KTP_RX_ERR_FRAME,
    KTP_RX_PACKET,
    KTP_SET_FAILSAFE_LED,
    KTP_SET_LED,
    KTP_STATUS,
    KTP_STATUS_STREAM,
    KTP_SW_EVENT,
    KTP_UID_LEN,
    KTP_VERSION,
    BoardConfig,
    KtpPacket,
    KtpRx,
    LedCmd,
    encode_ack,
    encode_identity,
    encode_info,
    encode_status,
    encode_sw_event,
    ktp_build,
    parse_uid_hex,
    pattern_level,
)


class VirtualIoBoardModel:
    """Pure state machine for the KTP v1 2-switch / 2-LED I/O board."""

    def __init__(
        self,
        uid: Optional[bytes] = None,
        now_ms: int = 0,
        lamp_bounce_enabled: bool = False,
        lamp_bounce_led: int = 1,
        lamp_bounce_sw0_delay_ms: int = 60,
        lamp_bounce_sw1_delay_ms: int = 550,
        lamp_bounce_pulse_ms: int = 40,
    ) -> None:
        self.uid = uid if uid is not None else parse_uid_hex(DEFAULT_UID_HEX)
        if len(self.uid) != KTP_UID_LEN:
            raise ValueError(f"UID must be {KTP_UID_LEN} bytes")
        self.sw_pressed: List[bool] = [False] * KTP_NUM_SW
        self.lamp_bounce_enabled: bool = bool(lamp_bounce_enabled)
        self.lamp_bounce_led: int = int(lamp_bounce_led)
        self.lamp_bounce_sw0_delay_ms: int = max(0, int(lamp_bounce_sw0_delay_ms))
        self.lamp_bounce_sw1_delay_ms: int = max(0, int(lamp_bounce_sw1_delay_ms))
        self.lamp_bounce_pulse_ms: int = max(1, int(lamp_bounce_pulse_ms))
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
        self._lamp_prev_on: bool = False
        self._scheduled_bounce_press_ms: List[Optional[int]] = [None] * KTP_NUM_SW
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
            return ktp_build(KTP_IDENTITY, pkt.seq, encode_identity(self.uid))
        elif pkt.msg_type == KTP_GET_STATUS:
            pass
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

    def set_lamp_bounce(
        self,
        enabled: bool,
        *,
        led: Optional[int] = None,
        sw0_delay_ms: Optional[int] = None,
        sw1_delay_ms: Optional[int] = None,
        pulse_ms: Optional[int] = None,
    ) -> None:
        """Enable/disable opt-in Smart-Cart lamp-1 synchronized switch bounce fault (~143/min on blink)."""
        self.lamp_bounce_enabled = bool(enabled)
        if led is not None:
            if not (0 <= int(led) < KTP_NUM_LED):
                raise ValueError(f"lamp_bounce led must be 0..{KTP_NUM_LED - 1}, got {led}")
            self.lamp_bounce_led = int(led)
        if sw0_delay_ms is not None:
            self.lamp_bounce_sw0_delay_ms = max(0, int(sw0_delay_ms))
        if sw1_delay_ms is not None:
            self.lamp_bounce_sw1_delay_ms = max(0, int(sw1_delay_ms))
        if pulse_ms is not None:
            self.lamp_bounce_pulse_ms = max(1, int(pulse_ms))
        if not self.lamp_bounce_enabled:
            self._scheduled_bounce_press_ms = [None] * KTP_NUM_SW

    def tick(self, now_ms: int) -> List[bytes]:
        """Advance scheduled switch auto-releases, optional lamp-bounce glitches, link watchdog, and STATUS_STREAM."""
        out: List[bytes] = []
        up_ms = self.uptime_ms(now_ms)

        if self.lamp_bounce_enabled and 0 <= self.lamp_bounce_led < KTP_NUM_LED:
            led_i = self.lamp_bounce_led
            elapsed = max(0, up_ms - self._phase_start_ms[led_i])
            is_on = pattern_level(self.shown_leds[led_i], elapsed) >= 0.5
            if is_on and not self._lamp_prev_on:
                self._scheduled_bounce_press_ms[0] = now_ms + self.lamp_bounce_sw0_delay_ms
                self._scheduled_bounce_press_ms[1] = now_ms + self.lamp_bounce_sw1_delay_ms
            self._lamp_prev_on = is_on
            for sw_i in range(KTP_NUM_SW):
                due_p = self._scheduled_bounce_press_ms[sw_i]
                if due_p is not None and now_ms >= due_p:
                    self._scheduled_bounce_press_ms[sw_i] = None
                    ev = self.press_switch(sw_i, now_ms, duration_ms=self.lamp_bounce_pulse_ms)
                    if ev is not None:
                        out.append(ev)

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
            "faults": {
                "lamp_bounce_enabled": self.lamp_bounce_enabled,
                "lamp_bounce_led": self.lamp_bounce_led,
                "lamp_bounce_sw0_delay_ms": self.lamp_bounce_sw0_delay_ms,
                "lamp_bounce_sw1_delay_ms": self.lamp_bounce_sw1_delay_ms,
                "lamp_bounce_pulse_ms": self.lamp_bounce_pulse_ms,
            },
        }
