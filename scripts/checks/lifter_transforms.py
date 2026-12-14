#!/usr/bin/env python3
"""Export the running lifter's ROS transforms as row-major target_T_source matrices."""
import argparse
import json
import sys
import time


def matrix(transform):
    t, q = transform.translation, transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    return [
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w), t.x],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w), t.y],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y), t.z],
        [0, 0, 0, 1],
    ]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout-s", type=float, default=15.0, help="Transform lookup timeout in seconds (default: 15.0)")
    args = parser.parse_args(argv)

    try:
        import rclpy
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener
    except ModuleNotFoundError as exc:
        print(
            f"[lifter_transforms] REFUSED: missing ROS 2 dependency '{exc.name}' "
            "(run inside the gazebo_sim container or a sourced ROS 2 Lyrical environment)",
            file=sys.stderr,
        )
        return 2

    frames = ("lidar_0_link", "lidar_1_link", "wt901_imu_link",
              "front_depth_link", "back_depth_link",
              "front_d455_depth_optical_frame", "back_d455_depth_optical_frame")
    with rclpy.init():
        node = rclpy.create_node("lifter_transforms")
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        deadline = time.monotonic() + args.timeout_s
        while True:
            missing = [f for f in frames if not buffer.can_transform("base_link", f, Time())]
            if not missing:
                break
            if time.monotonic() >= deadline:
                raise SystemExit(f"No transform from base_link to {missing}")
            rclpy.spin_once(node, timeout_sec=0.2)

        def lookup(target, source):
            return matrix(buffer.lookup_transform(target, source, Time()).transform)

        print(json.dumps({
            "base_link_T_sensor_m": {f: lookup("base_link", f) for f in frames},
            "lidar_0_T_lidar_1_m": lookup("lidar_0_link", "lidar_1_link"),
        }, allow_nan=False))
        listener.unregister()
        node.destroy_node()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
