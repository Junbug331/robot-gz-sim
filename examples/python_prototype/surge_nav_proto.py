#!/usr/bin/env python3
"""Minimal SURGE-style local navigation Python prototype using robot_gz_sim.

Drives a differential-drive robot (trolley_cart or lifter_amr) toward a relative goal
using wheel odometry, IMU yaw rate, and 2D LiDAR obstacle avoidance with zero ROS 2
dependencies on the client side.

Usage:
    PYTHONPATH=python python3 examples/python_prototype/surge_nav_proto.py \
        --robot trolley_cart --slot 0 --goal-x 4.0 --goal-y 0.0 --duration 15
"""

from __future__ import annotations

import argparse
import math
import time
from contextlib import nullcontext

from robot_gz_sim import LidarScan, RobotSimClient, SimProcess


def wrap_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def front_min_clearance(scan: LidarScan, lidar_yaw_rad: float, half_width_m: float = 0.35) -> float:
    """Closest forward obstacle distance [m] inside a frontal corridor."""
    c = math.cos(lidar_yaw_rad)
    s = math.sin(lidar_yaw_rad)
    min_x = float("inf")
    for lx, ly in scan.to_xy(min_range_m=0.15, max_range_m=5.0):
        rx = c * lx - s * ly
        ry = s * lx + c * ly
        if rx > 0.15 and abs(ry) <= half_width_m:
            min_x = min(min_x, rx)
    return min_x


def run_nav_loop(
    client: RobotSimClient,
    *,
    goal_x: float,
    goal_y: float,
    duration_s: float,
    max_speed: float,
    stop_dist: float,
) -> dict:
    snap = client.wait_ready(
        timeout_s=30.0,
        require_wheels=True,
        require_lidar=True,
        require_imu=True,
    )
    lidar_mount = client.kinematics.sensors.get("lidar_0")
    lidar_yaw = lidar_mount.yaw_rad if lidar_mount is not None else 0.0

    # Simple wheel-odometry pose estimator in start-pose frame
    odom_x = 0.0
    odom_y = 0.0
    odom_yaw = 0.0
    prev_lp = snap.wheels.left_pos_rad if snap.wheels is not None else 0.0
    prev_rp = snap.wheels.right_pos_rad if snap.wheels is not None else 0.0

    t0 = time.monotonic()
    reached = False
    min_front_seen = float("inf")
    max_contacts = 0

    try:
        while time.monotonic() - t0 < duration_s:
            snap = client.poll(timeout_s=0.04)
            if snap.wheels is not None:
                dl = (snap.wheels.left_pos_rad - prev_lp) * client.kinematics.wheel_radius_m
                dr = (snap.wheels.right_pos_rad - prev_rp) * client.kinematics.wheel_radius_m
                prev_lp = snap.wheels.left_pos_rad
                prev_rp = snap.wheels.right_pos_rad
                ds = 0.5 * (dl + dr)
                dyaw = (dr - dl) / client.kinematics.wheel_base_m
                mid_yaw = odom_yaw + 0.5 * dyaw
                odom_x += ds * math.cos(mid_yaw)
                odom_y += ds * math.sin(mid_yaw)
                odom_yaw = wrap_pi(odom_yaw + dyaw)

            dx = goal_x - odom_x
            dy = goal_y - odom_y
            dist = math.hypot(dx, dy)
            if dist <= 0.15:
                reached = True
                client.stop()
                break

            heading_err = wrap_pi(math.atan2(dy, dx) - odom_yaw)
            front_clear = (
                front_min_clearance(snap.lidar_0, lidar_yaw)
                if snap.lidar_0 is not None
                else float("inf")
            )
            min_front_seen = min(min_front_seen, front_clear)

            if front_clear < stop_dist:
                # Yield / pivot gently away from obstacle
                v_cmd = 0.0
                w_cmd = 0.5 if heading_err >= 0.0 else -0.5
            else:
                slow_scale = min(1.0, max(0.0, (front_clear - stop_dist) / 1.0))
                turn_scale = max(0.0, math.cos(heading_err))
                v_cmd = min(max_speed, 0.8 * dist) * slow_scale * turn_scale
                w_cmd = max(-1.0, min(1.0, 1.8 * heading_err))

            client.send_twist(v_cmd, w_cmd, watchdog_ms=400, decel_mps2=2.0)

            if snap.ground_truth is not None:
                max_contacts = max(
                    max_contacts,
                    snap.ground_truth.contact_count,
                    snap.ground_truth.wheel_caster_contact_count,
                )
    finally:
        client.stop()

    return {
        "reached": reached,
        "odom_final_xy": (round(odom_x, 3), round(odom_y, 3)),
        "min_front_clearance_m": None if math.isinf(min_front_seen) else round(min_front_seen, 3),
        "max_contacts": max_contacts,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="SURGE-style local navigation Python prototype")
    ap.add_argument("--robot", default="trolley_cart")
    ap.add_argument("--slot", type=int, default=0)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--goal-x", type=float, default=3.0)
    ap.add_argument("--goal-y", type=float, default=0.0)
    ap.add_argument("--max-speed", type=float, default=0.8)
    ap.add_argument("--stop-dist", type=float, default=0.75)
    ap.add_argument("--duration", type=float, default=15.0)
    ap.add_argument("--launch", action="store_true")
    ap.add_argument("--world", default="basic/calibration_room.sdf")
    ap.add_argument("--image", default=None)
    args = ap.parse_args()

    ctx = (
        SimProcess(
            robot=args.robot,
            world=args.world,
            slot=args.slot,
            expose_ground_truth=True,
            image=args.image,
        )
        if args.launch
        else nullcontext()
    )
    with ctx:
        with RobotSimClient(
            robot=args.robot,
            slot=args.slot,
            host=args.host,
            expose_ground_truth=True,
        ) as client:
            summary = run_nav_loop(
                client,
                goal_x=args.goal_x,
                goal_y=args.goal_y,
                duration_s=args.duration,
                max_speed=args.max_speed,
                stop_dist=args.stop_dist,
            )
            print("SUMMARY:", summary)


if __name__ == "__main__":
    main()
