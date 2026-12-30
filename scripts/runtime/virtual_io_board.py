#!/usr/bin/env python3
"""Standalone virtual KTP v1 switch/LED I/O board over a Linux PTY.

Emulates the binary KTP v1 serial protocol (COBS framing with 0x00 delimiters,
CRC-16/CCITT-FALSE, IDENTIFY/PING/GET_STATUS/SET_LED/SET_FAILSAFE_LED/CONFIG/
RELEASE requests, and unsolicited STATUS_STREAM/SW_EVENT frames) with a local
Unix-domain JSON control socket for operators and automated tests.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import signal
import sys
from typing import Any, Dict, List, Optional

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from virtual_io_lib import (  # noqa: E402, F401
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
    BoardConfig,
    KtpPacket,
    KtpRx,
    LedCmd,
    VirtualIoBoardDaemon,
    VirtualIoBoardModel,
    _now_ms,
    _safe_unlink,
    _set_nonblocking,
    decode_ack,
    decode_identity,
    decode_info,
    decode_status,
    decode_sw_event,
    encode_ack,
    encode_identity,
    encode_info,
    encode_status,
    encode_sw_event,
    ktp_build,
    ktp_cobs_decode,
    ktp_cobs_encode,
    ktp_crc16,
    ktp_probe_seq,
    parse_uid_hex,
    pattern_level,
    send_control_command,
)


def _build_cli_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Virtual KTP v1 switch/LED I/O board over a Linux PTY + Unix control socket."
    )
    parser.add_argument("--pty-link", type=Path, help="Symlink path exposing the virtual serial PTY.")
    parser.add_argument("--control-socket", type=Path, help="Unix socket path for runtime switch/LED control.")
    parser.add_argument("--state-file", type=Path, default=None, help="Optional JSON snapshot file updated at runtime.")
    parser.add_argument("--uid", default=DEFAULT_UID_HEX, help="24-hex-char (96-bit) board unique ID.")
    parser.add_argument(
        "--lamp-bounce",
        action="store_true",
        help="Opt-in Smart-Cart 2026-12-30 fault: inject sw 0 (<0.1 s) & sw 1 (0.5-0.6 s) bounces on LED 1 rising edge.",
    )
    parser.add_argument("--lamp-bounce-sw0-delay-ms", type=int, default=60, help="Delay [ms] from LED 1 on to sw 0 bounce.")
    parser.add_argument("--lamp-bounce-sw1-delay-ms", type=int, default=550, help="Delay [ms] from LED 1 on to sw 1 bounce.")
    parser.add_argument("--lamp-bounce-pulse-ms", type=int, default=40, help="Glitch pulse width [ms] for lamp-bounce fault.")
    parser.add_argument(
        "--control",
        type=Path,
        default=None,
        help="Client mode: send a control command to a running daemon's Unix socket.",
    )
    parser.add_argument(
        "action",
        nargs="*",
        help="Client action: status | press <0|1> [ms] | toggle <0|1> | set-switch <0|1> <0|1> | lamp-bounce <on|off> [sw0_ms sw1_ms] | disconnect | reconnect | reboot | shutdown",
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
    elif verb in ("lamp-bounce", "lamp_bounce"):
        if len(action) < 2:
            raise SystemExit("lamp-bounce requires on|off [sw0_delay_ms] [sw1_delay_ms]")
        req = {
            "cmd": "lamp_bounce",
            "enabled": action[1].lower() in ("1", "true", "on", "enable"),
        }
        if len(action) >= 3:
            req["sw0_delay_ms"] = int(action[2])
        if len(action) >= 4:
            req["sw1_delay_ms"] = int(action[3])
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
        lamp_bounce_enabled=args.lamp_bounce,
        lamp_bounce_sw0_delay_ms=args.lamp_bounce_sw0_delay_ms,
        lamp_bounce_sw1_delay_ms=args.lamp_bounce_sw1_delay_ms,
        lamp_bounce_pulse_ms=args.lamp_bounce_pulse_ms,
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
