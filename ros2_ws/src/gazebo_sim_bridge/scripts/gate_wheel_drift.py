#!/usr/bin/env python3
"""Wheel-odometry drift versus ground-truth verification gate (>10 m drive + turns)."""

import math
import time

import zmq

from gzs1_wire import decode_lidar_scan
from gzs1_wire import decode_wheel_state
from gzs1_wire import encode_wheel_cmd
from sim_gate_common import WHEEL_BASE_M
from sim_gate_common import WHEEL_RADIUS_M
from sim_gate_common import decode_ground_truth
from sim_gate_common import drain_all
from sim_gate_common import drain_latest
from sim_gate_common import open_push
from sim_gate_common import open_sub
from sim_gate_common import wait_for_stream
from sim_gate_common import wall_rms_for_scan


def run_wheel_drift_gate(host, timeout_s):
    ctx = zmq.Context.instance()
    gt_sub = open_sub(ctx, f"tcp://{host}:26595")
    wh_sub = open_sub(ctx, f"tcp://{host}:26550")
    lidar_sub = open_sub(ctx, f"tcp://{host}:26560")
    cmd_pub = open_push(ctx, f"tcp://{host}:26551")
    try:
        gt0 = wait_for_stream(gt_sub, decode_ground_truth, "ground_truth", timeout_s)
        wh0 = wait_for_stream(wh_sub, decode_wheel_state, "wheel_state", timeout_s)
        wait_for_stream(lidar_sub, decode_lidar_scan, "lidar_0", timeout_s)

        ox = gt0["x"]
        oy = gt0["y"]
        oyaw = gt0["yaw"]
        prev_lp = wh0["lp"]
        prev_rp = wh0["rp"]
        gt_dist = 0.0
        prev_gt = gt0
        seq = 1
        fault_events = 0

        def step_drive(v_mps, w_radps, dur_s):
            nonlocal ox
            nonlocal oy
            nonlocal oyaw
            nonlocal prev_lp
            nonlocal prev_rp
            nonlocal gt_dist
            nonlocal prev_gt
            nonlocal seq
            nonlocal fault_events

            wl = (v_mps - 0.5 * WHEEL_BASE_M * w_radps) / WHEEL_RADIUS_M
            wr = (v_mps + 0.5 * WHEEL_BASE_M * w_radps) / WHEEL_RADIUS_M
            t0 = time.monotonic()
            while time.monotonic() - t0 < dur_s:
                cmd_pub.send(encode_wheel_cmd(seq, True, wl, wr))
                seq += 1
                for ws in drain_all(wh_sub, decode_wheel_state):
                    if ws["fault_mask"] != 0:
                        fault_events += 1
                    dl = (ws["lp"] - prev_lp) * WHEEL_RADIUS_M
                    dr = (ws["rp"] - prev_rp) * WHEEL_RADIUS_M
                    prev_lp = ws["lp"]
                    prev_rp = ws["rp"]
                    ds = 0.5 * (dl + dr)
                    dth = (dr - dl) / WHEEL_BASE_M
                    ox += ds * math.cos(oyaw + 0.5 * dth)
                    oy += ds * math.sin(oyaw + 0.5 * dth)
                    oyaw = math.atan2(math.sin(oyaw + dth), math.cos(oyaw + dth))
                gt = drain_latest(gt_sub, decode_ground_truth)
                if gt is not None:
                    gt_dist += math.hypot(gt["x"] - prev_gt["x"], gt["y"] - prev_gt["y"])
                    prev_gt = gt
                time.sleep(0.02)

        segments = [
            (0.85, 0.0, 4.3),
            (0.0, 0.85, 1.95),
            (0.85, 0.0, 4.3),
            (0.0, 0.85, 1.95),
            (0.85, 0.0, 4.3),
            (0.0, 0.0, 0.6),
        ]
        for v_c, w_c, d_s in segments:
            step_drive(v_c, w_c, d_s)
        cmd_pub.send(encode_wheel_cmd(seq, False, 0.0, 0.0))

        gt_end = drain_latest(gt_sub, decode_ground_truth) or prev_gt
        sc_end = wait_for_stream(lidar_sub, decode_lidar_scan, "lidar_0", timeout_s=5.0)
        pos_drift = math.hypot(ox - gt_end["x"], oy - gt_end["y"])
        yaw_diff = math.atan2(math.sin(oyaw - gt_end["yaw"]), math.cos(oyaw - gt_end["yaw"]))
        yaw_drift = abs(math.degrees(yaw_diff))
        _, wall_med = wall_rms_for_scan(sc_end, gt_end["x"], gt_end["y"], gt_end["yaw"], 0.0)

        print(
            f"GATE_WHEEL_DRIFT gt_travel={gt_dist:.2f}m odom=({ox:.3f},{oy:.3f},{math.degrees(oyaw):.1f}deg) "
            f"gt=({gt_end['x']:.3f},{gt_end['y']:.3f},{math.degrees(gt_end['yaw']):.1f}deg) "
            f"pos_drift={pos_drift:.4f}m yaw_drift={yaw_drift:.2f}deg lidar_wall_med={wall_med:.4f}m"
        )
        ok = gt_dist >= 9.0 and (pos_drift >= 0.08 or yaw_drift >= 2.0) and wall_med <= 0.035
        red_cause = gt_dist >= 9.0 and pos_drift < 0.05 and yaw_drift < 1.0 and wall_med <= 0.035
        return ok, red_cause, (fault_events > 0), fault_events
    finally:
        gt_sub.close()
        wh_sub.close()
        lidar_sub.close()
        cmd_pub.close()
