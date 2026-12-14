#!/usr/bin/env python3
"""Observe both rendered CameraInfo streams and join type 8 records after a run."""
import argparse
import collections
import json
import math
import os
from pathlib import Path
import subprocess
import threading
import time


def record(directory, duration, nonce):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo

    def timing(log):
        for line in proc.stdout:
            receipt = time.monotonic_ns()
            if line.startswith("data: "):
                sid, seq, sim, bridge = map(int, json.loads(line[6:]).split(","))
                print(json.dumps(dict(event="render_timing", nonce=nonce, sensor_id=sid, port=26575+sid, seq=seq, sim_ns=sim, bridge_ns=bridge,
                                      receipt_ns=receipt)), file=log, flush=True)

    def camera(msg, sid, topic):
        receipt = time.monotonic_ns()
        sim = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        print(json.dumps(dict(event="camera_info" if topic == "depth" else "raw_camera_info",
                              nonce=nonce, sensor_id=sid, topic=f"/{('front', 'back')[sid]}_d455/{topic}/camera_info", stamp_ns=sim, receipt_ns=receipt,
                              frame_id=msg.header.frame_id, width=msg.width, height=msg.height,
                              k=list(map(float, msg.k)))), file=meta, flush=True)

    directory.mkdir()
    command = ["stdbuf", "-oL", "gz", "topic", "-e", "-t", "/depth/render_timing_v1"]
    with rclpy.init(), (directory/"info.jsonl").open("x") as meta, (directory/"timing.jsonl").open("x") as log:
        node = rclpy.create_node("rendered_timing_observer")
        for sid, name in enumerate(("front_d455", "back_d455")):
            for topic in ("depth", "gz_depth_raw"):
                node.create_subscription(CameraInfo, f"/{name}/{topic}/camera_info",
                                         lambda msg, i=sid, t=topic: camera(msg, i, t), qos_profile_sensor_data)
        with subprocess.Popen(command, stdout=subprocess.PIPE, text=True) as proc:
            thread = threading.Thread(target=timing, args=(log,))
            thread.start()
            end = time.monotonic() + duration
            try:
                while time.monotonic() < end and not (directory/"finish").exists():
                    if not thread.is_alive():
                        raise RuntimeError("Timing stream stopped")
                    rclpy.spin_once(node, timeout_sec=.1)
            finally:
                proc.terminate()
                thread.join(timeout=3)
                node.destroy_node()


def read_rows(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def verify(directory, index, width):
    timing = {}
    info = {}
    reference = {}
    for row in read_rows(directory/"timing.jsonl"):
        key = (row["nonce"], row["sensor_id"], row["seq"], row["bridge_ns"])
        if key in timing or row["receipt_ns"] < row["bridge_ns"]:
            raise ValueError("Duplicate or inconsistent render timing")
        timing[key] = row
    for row in read_rows(directory/"info.jsonl"):
        sid = row["sensor_id"]
        frame = ("front", "back")[sid] + "_d455_depth_optical_frame"
        k = row["k"]
        if ((row["frame_id"], row["width"], row["height"]) != (frame, width, 480)
                or not all(map(math.isfinite, k)) or k[0] <= 0 or k[4] <= 0
                or k != reference.setdefault(sid, k)):
            raise ValueError("Unexpected or changed optical frame, dimensions or K")
        topic = "depth" if row["event"] == "camera_info" else "gz_depth_raw"
        if row["topic"] != f"/{frame.split('_depth')[0]}/{topic}/camera_info":
            raise ValueError("Unexpected topic")
        info[row["nonce"], sid, row["stamp_ns"], topic] = row
    counts = collections.Counter()
    last = {}
    for row in read_rows(index):
        if row["port"] not in (26575, 26576):
            continue
        sid = row["port"] - 26575
        seq = row["seq"]
        if sid in last and seq != last[sid]+1:
            counts["sequence_gaps"] += 1
        last[sid] = seq
        event = timing.get((row["nonce"], sid, seq, row["stamp_ns"]))
        if not event:
            counts["missing_timing"] += 1
            continue
        for topic in ("depth", "gz_depth_raw"):
            if (row["nonce"], sid, event["sim_ns"], topic) not in info:
                counts["missing_" + topic] += 1
        counts[f"paired_{sid}"] += 1
    print(json.dumps(counts))
    if not counts["paired_0"] or not counts["paired_1"] or any(
            key.startswith("missing_") or key == "sequence_gaps" for key in counts):
        raise SystemExit("Incomplete timing evidence")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--seconds", type=float, default=90)
    parser.add_argument("--verify", type=Path, help="Check the observed interval against a rack_streams index")
    parser.add_argument("--width", type=int, choices=[640, 848], default=640)
    args = parser.parse_args()
    if args.verify:
        verify(args.directory, args.verify, args.width)
    else:
        nonce = os.environ.get("RT_NONCE")
        if not nonce:
            parser.error("RT_NONCE environment variable must be set when recording")
        record(args.directory, args.seconds, nonce)
