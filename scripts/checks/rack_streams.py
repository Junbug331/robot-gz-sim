#!/usr/bin/env python3
"""Record original loopback sensor messages and a monotonic arrival index."""
import argparse
import json
import math
import os
from pathlib import Path
import struct
import sys
import time

for _bridge_dir in (
    Path("/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/scripts"),
    Path(__file__).resolve().parent.parent.parent / "ros2_ws/src/gazebo_sim_bridge/scripts",
):
    if _bridge_dir.is_dir() and str(_bridge_dir) not in sys.path:
        sys.path.insert(0, str(_bridge_dir))
from gzs1_wire import decode_header, decode_lidar_scan

CHANNELS = {26549: (9, 0), 26550: (1, 0), 26560: (2, 0), 26561: (2, 1),
            26570: (3, 0), 26575: (8, 0), 26576: (8, 1)}


def collect(folder, duration, width):
    try:
        import zmq
    except ModuleNotFoundError as exc:
        print(
            f"[rack_streams] REFUSED: missing runtime dependency '{exc.name}' "
            "(install python3-zmq or run inside the gazebo_sim container)",
            file=sys.stderr,
        )
        raise SystemExit(2)

    folder.mkdir()
    poller = zmq.Poller()
    ports = {}
    for port in CHANNELS:
        socket = zmq.Context.instance().socket(zmq.SUB)
        socket.subscribe(b"")
        socket.connect(f"tcp://127.0.0.1:{port}")
        ports[socket] = port
        poller.register(socket, zmq.POLLIN)
    end = time.monotonic() + duration
    counts = dict.fromkeys(CHANNELS, 0)
    with (folder / "index.jsonl").open("x") as index, (folder / "fast.bin").open("xb") as fast:
        while time.monotonic() < end and not (folder / "finish").exists():
            for socket, _ in poller.poll(30):
                packet = socket.recv()
                receipt = time.monotonic_ns()
                port = ports[socket]
                kind, sid, seq, stamp = decode_header(packet)
                if CHANNELS[port] != (kind, sid) or not 0 < stamp <= receipt:
                    raise ValueError(f"Invalid stream identity or timestamp on {port}")
                row = dict(nonce=os.environ.get("RT_NONCE"), sensor_id=sid, port=port, bridge_ns=stamp, seq=seq, stamp_ns=stamp, receipt_ns=receipt, length=len(packet))
                if kind == 9:
                    row["sim_ns"] = struct.unpack_from("<q", packet, 32)[0]
                if kind == 2:
                    scan = decode_lidar_scan(packet)
                    if len(scan["ranges"]) != 811:
                        raise ValueError("Expected 811 beams")
                    row.update(start_ns=scan["scan_start_ns"], end_ns=scan["scan_end_ns"])
                if kind == 8:
                    w, h, enc, reserved = struct.unpack_from("<4I", packet, 32)
                    if (w, h, reserved) != (width, 48 if width == 64 else 480, 0) or enc not in (1, 2):
                        raise ValueError("Unexpected depth producer")
                    pixel_offset = 88 if enc == 2 else 48
                    if len(packet) != pixel_offset + 2 * w * h:
                        raise ValueError("Unexpected depth frame length")
                    if enc == 2:
                        fx, fy, cx, cy, cap_ns = struct.unpack_from("<4dq", packet, 48)
                        if not (math.isfinite(fx) and math.isfinite(fy) and math.isfinite(cx) and math.isfinite(cy) and fx > 0.0 and fy > 0.0 and 0 < cap_ns <= stamp):
                            raise ValueError("Unexpected depth pinhole metadata")
                if kind in (2, 8):
                    row["file"] = f"{port}-{seq}.gzs1"
                    with (folder / row["file"]).open("xb") as out:
                        out.write(packet)
                else:
                    row.update(file="fast.bin", offset=fast.tell())
                    fast.write(packet)
                print(json.dumps(row, separators=(",", ":")), file=index)
                counts[port] += 1
    print("stream counts", counts)
    if not all(counts.values()):
        raise RuntimeError("Missing stream")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--width", type=int, required=True, choices=[64, 640, 848])
    parser.add_argument("--seconds", type=float, required=True)
    args = parser.parse_args()
    collect(args.out, args.seconds, args.width)
