#!/usr/bin/env python3
"""Swept-LiDAR ego-motion distortion and deskew verification gate."""

import time

import zmq

from gzs1_wire import decode_lidar_scan
from gzs1_wire import encode_wheel_cmd
from sim_gate_common import CannotRunError
from sim_gate_common import WHEEL_BASE_M
from sim_gate_common import WHEEL_RADIUS_M
from sim_gate_common import best_wall_rms
from sim_gate_common import decode_ground_truth
from sim_gate_common import drain_latest
from sim_gate_common import open_push
from sim_gate_common import open_sub
from sim_gate_common import wait_for_stream


def run_swept_lidar_gate(host, timeout_s):
    ctx = zmq.Context.instance()
    gt_sub = open_sub(ctx, f"tcp://{host}:26595")
    lidar_sub = open_sub(ctx, f"tcp://{host}:26560")
    cmd_pub = open_push(ctx, f"tcp://{host}:26551")
    try:
        wait_for_stream(gt_sub, decode_ground_truth, "ground_truth", timeout_s)
        wait_for_stream(lidar_sub, decode_lidar_scan, "lidar_0", timeout_s)

        w_wheel = 0.5 * WHEEL_BASE_M * 1.0 / WHEEL_RADIUS_M
        seq = 1
        t_start = time.monotonic()
        steady_gt = None
        while time.monotonic() - t_start < 5.0:
            cmd_pub.send(encode_wheel_cmd(seq, True, -w_wheel, w_wheel))
            seq += 1
            gt = drain_latest(gt_sub, decode_ground_truth)
            if gt is not None and abs(gt["wz"]) >= 0.85 and time.monotonic() - t_start > 1.2:
                steady_gt = gt
                break
            time.sleep(0.02)
        if steady_gt is None:
            raise CannotRunError("robot did not reach steady 1.0 rad/s rotation")

        drain_latest(lidar_sub, decode_lidar_scan)
        scans = []
        gt_samples = []
        t_cap = time.monotonic()
        while time.monotonic() - t_cap < 1.5 and len(scans) < 6:
            cmd_pub.send(encode_wheel_cmd(seq, True, -w_wheel, w_wheel))
            seq += 1
            gt = drain_latest(gt_sub, decode_ground_truth)
            if gt is not None:
                gt_samples.append(gt)
            scan = drain_latest(lidar_sub, decode_lidar_scan)
            if scan is not None:
                scans.append((scan, gt_samples[-1] if gt_samples else steady_gt))
            time.sleep(0.02)
        cmd_pub.send(encode_wheel_cmd(seq, False, 0.0, 0.0))
        if not scans:
            raise CannotRunError("no swept lidar scans captured during spin")

        scan, gt = scans[-1]
        omega = gt["wz"]
        dur_us = (scan["offsets_us"][-1] - scan["offsets_us"][0]) if scan["offsets_us"] else 0
        yaw_start = gt["yaw"] - omega * (dur_us * 1e-6)
        rms_un, _ = best_wall_rms(scan, gt["x"], gt["y"], gt["yaw"], 0.0)
        rms_de, med_de = best_wall_rms(scan, gt["x"], gt["y"], yaw_start, omega)

        best_fit_w = 0.0
        best_fit_rms = 9.9
        for k in range(-20, 41):
            cand_w = k * 0.05
            cand_rms, _ = best_wall_rms(scan, gt["x"], gt["y"], gt["yaw"] - cand_w * (dur_us * 1e-6), cand_w)
            if cand_rms < best_fit_rms:
                best_fit_rms = cand_rms
                best_fit_w = cand_w

        print(
            f"GATE_SWEPT_LIDAR omega={omega:.4f} rad/s offset_span_us={dur_us} "
            f"rms_undeskewed={rms_un:.4f}m rms_deskewed={rms_de:.4f}m "
            f"med_deskewed={med_de:.4f}m fitted_omega={best_fit_w:.3f} rad/s"
        )
        ok = (
            dur_us >= 70000
            and rms_un >= 0.05
            and rms_un >= 5.0 * rms_de
            and rms_de <= 0.035
            and abs(best_fit_w - omega) <= 0.25
        )
        red_cause = dur_us == 0 and rms_un < 0.03 and rms_de <= 0.035 and abs(omega) >= 0.85
        return ok, red_cause, "not measured", None
    finally:
        gt_sub.close()
        lidar_sub.close()
        cmd_pub.close()
