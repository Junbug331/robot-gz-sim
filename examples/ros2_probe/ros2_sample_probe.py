#!/usr/bin/env python3
"""Minimal standalone ROS 2 probe for a live gazebo_sim container.

Verifies /clock, /gazebo_sim/imu (or /imu), and /gazebo_sim/inject_fault (clear_all).
"""
from __future__ import annotations

import argparse
import glob
import os
import sys
import time

def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Standalone ROS 2 probe for a live gazebo_sim container.")
    parser.add_argument("--timeout-s", type=float, default=15.0, help="Overall timeout in seconds.")
    args = parser.parse_args(argv)

    # Support `python3 -I` (which ignores PYTHONPATH) by adding sourced ROS 2 site-packages.
    for _prefix in [
        *os.environ.get("AMENT_PREFIX_PATH", "").split(":"),
        "/opt/gazebo_sim_ws/install",
        "/opt/ros/lyrical",
    ]:
        if not _prefix:
            continue
        for _sp in sorted(glob.glob(os.path.join(_prefix, "lib", "python3.*", "site-packages"))):
            if _sp not in sys.path:
                sys.path.append(_sp)

    try:
        import rclpy
        from gazebo_sim_bridge.srv import InjectFault
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Imu
    except ModuleNotFoundError as exc:
        print(
            f"[ros2_sample_probe] REFUSED: missing ROS 2 dependency '{exc.name}' "
            "(run inside the gazebo_sim container or a sourced ROS 2 Lyrical environment)",
            file=sys.stderr,
        )
        return 2

    rclpy.init()
    node = Node("gazebo_sim_ros2_sample_probe")
    counts = {"clock": 0, "imu": 0}
    last_clock_s = 0.0

    def on_clock(msg: Clock) -> None:
        nonlocal last_clock_s
        counts["clock"] += 1
        last_clock_s = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_imu(_msg: Imu) -> None:
        counts["imu"] += 1

    reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(Clock, "/clock", on_clock, 10)
    node.create_subscription(Imu, "/gazebo_sim/imu", on_imu, qos_profile_sensor_data)
    node.create_subscription(Imu, "/imu", on_imu, reliable_qos)

    fault_client = node.create_client(InjectFault, "/gazebo_sim/inject_fault")

    deadline = time.monotonic() + args.timeout_s
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if counts["clock"] > 0 and counts["imu"] > 0 and fault_client.service_is_ready():
            break

    if counts["clock"] == 0 or counts["imu"] == 0:
        print(f"ROS2_SAMPLE_PROBE=FAIL missing topics counts={counts}", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    if not fault_client.wait_for_service(timeout_sec=max(0.5, deadline - time.monotonic())):
        print("ROS2_SAMPLE_PROBE=FAIL /gazebo_sim/inject_fault unavailable", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    req = InjectFault.Request()
    req.fault_type = "clear_all"
    req.duration_s = 0.0
    req.magnitude = 0.0
    req.sensor_id = 0
    fut = fault_client.call_async(req)
    while time.monotonic() < deadline and not fut.done():
        rclpy.spin_once(node, timeout_sec=0.05)

    res = fut.result() if fut.done() else None
    node.destroy_node()
    rclpy.shutdown()

    if res is None or not res.accepted:
        msg = res.message if res is not None else "timeout"
        print(f"ROS2_SAMPLE_PROBE=FAIL inject_fault(clear_all) rejected: {msg}", file=sys.stderr)
        return 1

    print(
        f"ROS2_SAMPLE_PROBE clock={counts['clock']} last_clock_s={last_clock_s:.3f} "
        f"imu={counts['imu']} clear_all_accepted={res.accepted}"
    )
    print("ROS2_SAMPLE_PROBE=PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
