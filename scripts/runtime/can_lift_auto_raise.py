#!/usr/bin/env python3
"""Send an ORGO-30 CAN SDO raise command on can2 once the simulated lift controller answers."""

import argparse
import socket
import struct
import sys
import time


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", default="can2", help="SocketCAN interface name (default: can2)")
    parser.add_argument("--timeout-s", type=float, default=10.0, help="Seconds to wait for lift controller reply (default: 10.0)")
    args = parser.parse_args(argv)

    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.settimeout(0.5)
    try:
        sock.bind((args.interface,))
    except OSError as exc:
        print(f"ORGO_AUTO_RAISE: FAILED -- cannot bind {args.interface}: {exc}", file=sys.stderr, flush=True)
        return 1

    query = struct.pack("=IB3x8s", 0x607, 8, bytes.fromhex("4010270000000000"))
    raise_cmd = struct.pack("=IB3x8s", 0x607, 8, bytes.fromhex("2300270000f00000"))

    start = time.monotonic()
    ready = False
    while time.monotonic() - start < args.timeout_s:
        sock.send(query)
        try:
            can_id, _, _ = struct.unpack("=IB3x8s", sock.recv(16))
            if can_id == 0x587:
                ready = True
                break
        except socket.timeout:
            pass

    if not ready:
        sock.close()
        print(
            f"ORGO_AUTO_RAISE: FAILED -- {args.interface} did not answer within {args.timeout_s:.1f} s",
            file=sys.stderr,
            flush=True,
        )
        return 1

    sock.send(raise_cmd)
    try:
        sock.recv(16)
    except socket.timeout:
        sock.close()
        print(f"ORGO_AUTO_RAISE: FAILED -- {args.interface} UP command timed out", file=sys.stderr, flush=True)
        return 1

    sock.close()
    print("ORGO_AUTO_RAISE: OK", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
