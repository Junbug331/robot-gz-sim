#!/usr/bin/env python3
"""Minimal Smart-Cart worker-following Python prototype using robot_gz_sim.

Connects to an already-running simulator (or launches one with --launch) using pure
ZeroMQ GZS1 v1 with zero ROS 2 dependencies.

Usage (attach to a running simulator on slot 0):
    PYTHONPATH=python python3 examples/python_prototype/smart_cart_follow_proto.py --slot 0 --duration 10

Usage (launch headless Smart-Cart on a worker_follow scene and score):
    PYTHONPATH=python python3 examples/python_prototype/smart_cart_follow_proto.py \
        --launch --world human_interaction/worker_follow_e10_close_pass_right.sdf \
        --image ghcr.io/junbug331/gazebo_sim:latest --duration 12
"""

from __future__ import annotations

import argparse
import math
import time
from contextlib import nullcontext

from robot_gz_sim import LidarScan, RobotSimClient, SimProcess


def find_front_target_xy(
    scan: LidarScan,
    *,
    lidar_yaw_rad: float = -1.592355,
    min_x: float = 0.45,
    max_x: float = 4.0,
    max_abs_y: float = 1.2,
) -> tuple[float, float] | None:
    """Return centroid (x, y) in robot frame of the nearest frontal cluster (toy prototype)."""
    c = math.cos(lidar_yaw_rad)
    s = math.sin(lidar_yaw_rad)
    pts_robot: list[tuple[float, float]] = []
    for lx, ly in scan.to_xy(min_range_m=0.25, max_range_m=max_x + 0.5):
        rx = c * lx - s * ly
        ry = s * lx + c * ly
        if min_x <= rx <= max_x and abs(ry) <= max_abs_y:
            pts_robot.append((rx, ry))
    if len(pts_robot) < 3:
        return None
    # Pick points within 0.35 m of the closest return in the frontal corridor
    nearest = min(pts_robot, key=lambda p: p[0] * p[0] + p[1] * p[1])
    cluster = [p for p in pts_robot if math.hypot(p[0] - nearest[0], p[1] - nearest[1]) <= 0.35]
    cx = sum(p[0] for p in cluster) / len(cluster)
    cy = sum(p[1] for p in cluster) / len(cluster)
    return (cx, cy)


def run_follow_loop(client: RobotSimClient, *, duration_s: float, target_gap_m: float) -> dict:
    client.wait_ready(
        timeout_s=30.0,
        require_wheels=True,
        require_lidar=True,
        require_imu=True,
        require_ground_truth=True,
    )
    lidar_mount = client.kinematics.sensors.get("lidar_0")
    lidar_yaw = lidar_mount.yaw_rad if lidar_mount is not None else -1.592355

    t0 = time.monotonic()
    ticks = 0
    max_body_contacts = 0
    max_wc_contacts = 0
    min_person_dist = float("inf")
    last_print = 0.0

    try:
        while True:
            elapsed = time.monotonic() - t0
            if elapsed >= duration_s:
                break
            snap = client.poll(timeout_s=0.05)
            ticks += 1

            v_cmd = 0.0
            w_cmd = 0.0
            if snap.lidar_0 is not None:
                target = find_front_target_xy(snap.lidar_0, lidar_yaw_rad=lidar_yaw)
                if target is not None:
                    tx, ty = target
                    dist = math.hypot(tx, ty)
                    bearing = math.atan2(ty, tx)
                    v_cmd = max(0.0, min(1.0, 0.8 * (dist - target_gap_m)))
                    w_cmd = max(-1.2, min(1.2, 1.5 * bearing))

            client.send_twist(v_cmd, w_cmd, watchdog_ms=400, decel_mps2=2.0)

            gt = snap.ground_truth
            if gt is not None:
                max_body_contacts = max(max_body_contacts, gt.contact_count)
                max_wc_contacts = max(max_wc_contacts, gt.wheel_caster_contact_count)
                for person in gt.people:
                    d = math.hypot(person.x - gt.x, person.y - gt.y)
                    min_person_dist = min(min_person_dist, d)

            if elapsed - last_print >= 1.0:
                last_print = elapsed
                wv, ww = (
                    client.kinematics.wheel_rad_s_to_twist(
                        snap.wheels.left_vel_rad_s, snap.wheels.right_vel_rad_s
                    )
                    if snap.wheels is not None
                    else (0.0, 0.0)
                )
                n_cam = len(snap.camera_0.jpeg) if snap.camera_0 is not None else 0
                print(
                    f"[t={elapsed:4.1f}s] cmd=({v_cmd:+.2f},{w_cmd:+.2f}) "
                    f"odom=({wv:+.2f},{ww:+.2f}) cam0={n_cam}B "
                    f"contacts=(body={max_body_contacts}, wc={max_wc_contacts})"
                )
    finally:
        client.stop()

    return {
        "ticks": ticks,
        "max_body_contacts": max_body_contacts,
        "max_wc_contacts": max_wc_contacts,
        "min_person_dist_m": None if math.isinf(min_person_dist) else round(min_person_dist, 3),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Smart-Cart Python worker-follow prototype")
    ap.add_argument("--slot", type=int, default=0)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--target-gap", type=float, default=1.4)
    ap.add_argument("--enable-cameras", action="store_true")
    ap.add_argument("--launch", action="store_true", help="Launch simulator automatically")
    ap.add_argument("--world", default="human_interaction/worker_follow_e10_close_pass_right.sdf")
    ap.add_argument("--image", default=None)
    args = ap.parse_args()

    ctx = (
        SimProcess(
            robot="trolley_cart",
            world=args.world,
            slot=args.slot,
            enable_cameras=args.enable_cameras,
            expose_ground_truth=True,
            image=args.image,
        )
        if args.launch
        else nullcontext()
    )
    with ctx:
        with RobotSimClient(
            robot="trolley_cart",
            slot=args.slot,
            host=args.host,
            enable_cameras=args.enable_cameras,
            expose_ground_truth=True,
        ) as client:
            summary = run_follow_loop(
                client, duration_s=args.duration, target_gap_m=args.target_gap
            )
            print("SUMMARY:", summary)


if __name__ == "__main__":
    main()
