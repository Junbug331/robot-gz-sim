#!/usr/bin/env python3
"""Trigger physical body disturbances (locked-wheel push/shove or stationary lean) on a running Gazebo robot.

Publishes a command string onto `/gazebo_sim/disturbance` (or `/<robot_ns>/disturbance`) consumed by
`BodyDisturbancePlugin`, which applies real DART forces/torques to `base_link` so the native Gazebo
IMU accelerometer and gyroscope measure the genuine physical push or tilt while wheel encoders stay at 0.

Provenance: disturbance magnitudes are ASSUMED (no real push/lean recording yet).
"""
from __future__ import annotations

import argparse
import shutil
import subprocess
import sys


def build_payload(args: argparse.Namespace) -> str:
    if args.cmd == "clear":
        return "clear"
    if args.cmd == "shove":
        return f"shove {args.fx:.4f} {args.fy:.4f} {args.tz:.4f} {args.duration:.4f} {args.frame}"
    if args.cmd == "shove-disp":
        return f"shove_disp {args.dx:.4f} {args.dy:.4f} {args.dyaw_deg:.4f} {args.duration:.4f} {args.frame}"
    if args.cmd == "lean":
        return f"lean {args.roll_deg:.4f} {args.pitch_deg:.4f} {args.hold:.4f} {args.ramp:.4f}"
    raise ValueError(f"unknown cmd: {args.cmd}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--topic", default="/gazebo_sim/disturbance", help="Gazebo transport disturbance topic")
    parser.add_argument("--dry-run", action="store_true", help="Print payload without publishing")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_shove = sub.add_parser("shove", help="Open-loop smooth C1 raised-cosine force/torque shove")
    p_shove.add_argument("--fx", type=float, default=0.0, help="Peak force X [N]")
    p_shove.add_argument("--fy", type=float, default=260.0, help="Peak force Y [N]")
    p_shove.add_argument("--tz", type=float, default=0.0, help="Peak yaw torque [Nm]")
    p_shove.add_argument("--duration", type=float, default=0.9, help="Pulse duration [s]")
    p_shove.add_argument("--frame", choices=("body", "world"), default="body")

    p_disp = sub.add_parser("shove-disp", help="Closed-loop physical displacement/yaw shove (wheels locked)")
    p_disp.add_argument("--dx", type=float, default=0.0, help="Target displacement X [m]")
    p_disp.add_argument("--dy", type=float, default=0.25, help="Target displacement Y [m]")
    p_disp.add_argument("--dyaw-deg", type=float, default=0.0, help="Target yaw rotation [deg]")
    p_disp.add_argument("--duration", type=float, default=1.0, help="Push duration [s]")
    p_disp.add_argument("--frame", choices=("body", "world"), default="body")

    p_lean = sub.add_parser("lean", help="Stationary body lean without travel (rotates IMU gravity + gyro)")
    p_lean.add_argument("--roll-deg", type=float, default=5.0, help="Peak roll angle [deg], |roll|<=15")
    p_lean.add_argument("--pitch-deg", type=float, default=0.0, help="Peak pitch angle [deg], |pitch|<=15")
    p_lean.add_argument("--hold", type=float, default=2.0, help="Hold duration at peak tilt [s]")
    p_lean.add_argument("--ramp", type=float, default=0.5, help="Ramp up/down duration [s]")

    sub.add_parser("clear", help="Cancel any active body disturbance immediately")

    args = parser.parse_args(argv)
    payload = build_payload(args)
    if args.dry_run:
        print(f"topic={args.topic} payload={payload}")
        return 0
    gz_bin = shutil.which("gz")
    if not gz_bin:
        print("ERROR: 'gz' CLI not found (run inside simulator container)", file=sys.stderr)
        return 2
    cmd = [gz_bin, "topic", "-t", args.topic, "-m", "gz.msgs.StringMsg", "-p", f'data: "{payload}"']
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        print(proc.stderr or proc.stdout, file=sys.stderr)
        return proc.returncode
    print(f"[body_disturbance_ctl] sent '{payload}' to {args.topic}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
