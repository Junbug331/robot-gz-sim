#!/usr/bin/env python3
"""CLI dispatcher for live Gazebo Harmonic simulator verification gates."""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from gate_imu_and_faults import run_imu_and_faults_gate  # noqa: E402
from gate_oversized_step import run_oversized_step_gate  # noqa: E402
from gate_plugin_overspeed import run_plugin_overspeed_gate  # noqa: E402
from gate_swept_lidar import run_swept_lidar_gate  # noqa: E402
from gate_watchdog import run_watchdog_gate  # noqa: E402
from gate_wheel_drift import run_wheel_drift_gate  # noqa: E402
from gate_wire_freshness import run_wire_freshness_gate  # noqa: E402
from sim_gate_common import CannotRunError  # noqa: E402
from sim_gate_common import DEFAULT_WORLD_SDF_PATH  # noqa: E402
from sim_gate_common import DEFAULT_XACRO_PATH  # noqa: E402
from sim_gate_common import DISCLAIMER  # noqa: E402

GATE_MODES = (
    "swept_lidar",
    "wheel_drift",
    "imu_and_faults",
    "watchdog",
    "oversized_step",
    "plugin_overspeed",
    "wire_freshness",
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--mode", choices=GATE_MODES, required=True)
    parser.add_argument("--expect-red", action="store_true")
    parser.add_argument("--timeout-s", type=float, default=25.0)
    parser.add_argument("--sim-log", default="", help="Path to captured simulator stdout/stderr log.")
    parser.add_argument("--world-name", default="calibration_room", help="Gazebo world name for pause/resume checks.")
    parser.add_argument("--xacro-path", default=DEFAULT_XACRO_PATH, help="Robot xacro for derived watchdog limits.")
    parser.add_argument("--world-path", default=DEFAULT_WORLD_SDF_PATH, help="World SDF for derived physics step.")
    args = parser.parse_args()

    print(DISCLAIMER, flush=True)
    try:
        if args.mode == "swept_lidar":
            ok, red_cause, fault_active, fault_events = run_swept_lidar_gate(args.host, args.timeout_s)
        elif args.mode == "wheel_drift":
            ok, red_cause, fault_active, fault_events = run_wheel_drift_gate(args.host, args.timeout_s)
        elif args.mode == "watchdog":
            ok, red_cause, fault_active, fault_events = run_watchdog_gate(
                args.host, args.timeout_s, args.xacro_path, args.world_path
            )
        elif args.mode == "oversized_step":
            ok, red_cause, fault_active, fault_events = run_oversized_step_gate(
                args.host, args.timeout_s, args.sim_log
            )
        elif args.mode == "plugin_overspeed":
            ok, red_cause, fault_active, fault_events = run_plugin_overspeed_gate(
                args.host, args.timeout_s, args.sim_log
            )
        elif args.mode == "wire_freshness":
            ok, red_cause, fault_active, fault_events = run_wire_freshness_gate(
                args.host, args.timeout_s, args.world_name
            )
        else:
            ok, red_cause, fault_active, fault_events = run_imu_and_faults_gate(args.host, args.timeout_s)
    except CannotRunError as err:
        print(f"CANNOT RUN ({args.mode}): {err}", flush=True)
        return 2

    if fault_active == "not measured":
        ftag = 'fault_active="not measured"'
    else:
        ftag = f"fault_active={'true' if fault_active else 'false'} fault_events={fault_events}"

    if args.expect_red:
        if not ok and red_cause:
            print(f"VERDICT ({args.mode}, expect_red): PASS_RED_CAUGHT {ftag}")
            return 0
        print(f"VERDICT ({args.mode}, expect_red): FAIL_WRONG_RED_OR_FALSE_GREEN ok={ok} red_cause={red_cause} {ftag}")
        return 1

    print(f"VERDICT ({args.mode}): {'PASS' if ok else 'FAIL'} {ftag}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
