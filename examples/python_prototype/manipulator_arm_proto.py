#!/usr/bin/env python3
"""Minimal mobile-manipulator Python prototype using robot_gz_sim.

Demonstrates enabling the arm & gripper, executing joint waypoints, opening/closing
the gripper, and optionally reading wrist RGB/depth frames on tb3_pi_omx,
tb3_pi_so101, tb3_burger_omx, or arm_amr with zero ROS 2 on the client.

Usage (attach to a running manipulator sim on slot 0):
    PYTHONPATH=python python3 examples/python_prototype/manipulator_arm_proto.py --robot tb3_pi_omx --slot 0

Usage (launch headless TB3 Waffle Pi + OpenMANIPULATOR-X + gripper and run):
    PYTHONPATH=python python3 examples/python_prototype/manipulator_arm_proto.py \
        --launch --robot tb3_pi_omx --world basic/calibration_room.sdf \
        --image ghcr.io/junbug331/gazebo_sim:latest
"""

from __future__ import annotations

import argparse
import time
from contextlib import nullcontext

from robot_gz_sim import RobotSimClient, SimProcess


def wait_arm_settle(client: RobotSimClient, target: list[float], timeout_s: float = 5.0) -> list[float]:
    deadline = time.monotonic() + timeout_s
    last_pos: list[float] = []
    while time.monotonic() < deadline:
        snap = client.poll(timeout_s=0.05)
        if snap.arm is not None:
            last_pos = list(snap.arm.pos_rad)
            if len(last_pos) == len(target) and max(abs(a - b) for a, b in zip(last_pos, target)) < 0.06:
                break
    return last_pos


def wait_gripper_settle(client: RobotSimClient, target_norm: float, timeout_s: float = 3.0) -> float | None:
    deadline = time.monotonic() + timeout_s
    last_norm: float | None = None
    while time.monotonic() < deadline:
        snap = client.poll(timeout_s=0.05)
        if snap.gripper is not None:
            last_norm = snap.gripper.position_norm
            if abs(last_norm - target_norm) < 0.05:
                break
    return last_norm


def run_manipulator_demo(client: RobotSimClient, *, use_gripper: bool) -> dict:
    snap = client.wait_ready(
        timeout_s=45.0,
        require_wheels=True,
        require_lidar=True,
        require_imu=True,
        require_arm=True,
        require_gripper=use_gripper,
    )
    assert snap.arm is not None
    dof = len(snap.arm.pos_rad)
    home = [0.0] * dof
    reach = [0.35, -0.35, 0.35, 0.20][:dof] + [0.0] * max(0, dof - 4)

    print(f"ARM_READY: model={snap.arm.model_id} dof={dof} pos={[round(q, 3) for q in snap.arm.pos_rad]}")
    client.wait_arm_enabled(timeout_s=5.0)
    if use_gripper:
        client.wait_gripper_enabled(timeout_s=5.0)

    client.move_arm_joints(reach, speed_fraction=0.6, nonblocking=False)
    pos_reach = wait_arm_settle(client, reach, timeout_s=4.0)
    print(f"ARM_REACH: target={reach} actual={[round(q, 3) for q in pos_reach]}")

    grip_open = None
    grip_closed = None
    if use_gripper:
        client.move_gripper(1.0, speed_fraction=0.8, effort_fraction=0.8, nonblocking=False)
        val_open = wait_gripper_settle(client, 1.0, timeout_s=3.0)
        grip_open = round(val_open, 3) if val_open is not None else None
        client.move_gripper(0.15, speed_fraction=0.8, effort_fraction=0.8, nonblocking=False)
        val_closed = wait_gripper_settle(client, 0.15, timeout_s=3.0)
        grip_closed = round(val_closed, 3) if val_closed is not None else None
        print(f"GRIPPER: open={grip_open} closed={grip_closed}")

    client.move_arm_joints(home, speed_fraction=0.6, nonblocking=False)
    pos_home = wait_arm_settle(client, home, timeout_s=4.0)
    return {
        "model_id": snap.arm.model_id,
        "dof": dof,
        "pos_reach": [round(q, 3) for q in pos_reach],
        "pos_home": [round(q, 3) for q in pos_home],
        "gripper_open_norm": grip_open,
        "gripper_closed_norm": grip_closed,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Mobile manipulator Python prototype")
    ap.add_argument("--robot", default="tb3_pi_omx")
    ap.add_argument("--slot", type=int, default=0)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--no-gripper", action="store_true")
    ap.add_argument("--enable-cameras", action="store_true")
    ap.add_argument("--enable-depth", action="store_true")
    ap.add_argument("--wrist-camera", default=None, help="e.g. realsense_d435 or orbbec_gemini_336")
    ap.add_argument("--launch", action="store_true")
    ap.add_argument("--world", default="basic/calibration_room.sdf")
    ap.add_argument("--image", default=None)
    args = ap.parse_args()

    use_gripper = not args.no_gripper
    ctx = (
        SimProcess(
            robot=args.robot,
            world=args.world,
            slot=args.slot,
            enable_arm=True,
            enable_gripper=use_gripper,
            enable_cameras=args.enable_cameras,
            enable_depth=args.enable_depth,
            wrist_camera=args.wrist_camera,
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
            enable_arm=True,
            enable_gripper=use_gripper,
            enable_cameras=args.enable_cameras,
            enable_depth=args.enable_depth,
            expose_ground_truth=True,
        ) as client:
            summary = run_manipulator_demo(client, use_gripper=use_gripper)
            print("SUMMARY:", summary)


if __name__ == "__main__":
    main()
