#!/usr/bin/env python3
"""Read-only Gazebo observer. Model poses are world-relative, link poses model-relative."""
import argparse
import json
from pathlib import Path
import subprocess
import time

NAMES = {"lifter_amr", "base_link", "lift_deck_link", "rolltainer_0", "rack_frame_link"}
NAMES.update(f"caster_{i}_{part}" for i in range(4) for part in ("swivel", "wheel"))


def record(path, duration):
    topic = "/world/rolltainer_pick/pose/info"
    command = ["stdbuf", "-oL", "gz", "topic", "-e", "-t", topic, "--json-output"]
    with path.open("x") as output, subprocess.Popen(command, stdout=subprocess.PIPE) as reader:
        until = time.monotonic() + duration
        try:
            for line in reader.stdout:
                receipt = time.monotonic_ns()
                data = json.loads(line)
                stamp = data["header"]["stamp"]
                poses = {p["name"]: [p["position"], p["orientation"]] for p in data["pose"]
                         if p["name"] in NAMES}
                if "lift_deck_link" in poses:
                    row = dict(sim_ns=int(stamp.get("sec", 0))*10**9 + int(stamp.get("nsec", 0)),
                               receipt_ns=receipt, poses=poses)
                    print(json.dumps(row, separators=(",", ":")), file=output, flush=True)
                if time.monotonic() >= until:
                    return
            raise RuntimeError("Pose stream ended")
        finally:
            reader.terminate()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("--seconds", type=float, default=90)
    args = parser.parse_args()
    record(args.path, args.seconds)
