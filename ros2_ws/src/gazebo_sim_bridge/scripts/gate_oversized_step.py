#!/usr/bin/env python3
"""Live oversized physics step (dt_s > 0.1 s) verification gate."""

import os
import re
import time

import zmq

from gzs1_wire import decode_wheel_state
from gzs1_wire import encode_wheel_cmd
from sim_gate_common import CannotRunError
from sim_gate_common import decode_ground_truth
from sim_gate_common import drain_all
from sim_gate_common import open_push
from sim_gate_common import open_sub
from sim_gate_common import strip_ansi
from sim_gate_common import wait_for_stream

OVERSIZED_WARN_RE = re.compile(
    r"\[DiffDriveFidelityPlugin\] oversized physics step dt_s=([0-9.eE+-]+) exceeds max_step_s=0\.1"
)


def _count_oversized_warnings(sim_log_path):
    if not sim_log_path or not os.path.isfile(sim_log_path):
        raise CannotRunError(f"oversized_step gate requires readable --sim-log file (got {sim_log_path!r})")
    matches = []
    with open(sim_log_path, encoding="utf-8", errors="replace") as handle:
        for line in handle:
            clean = strip_ansi(line).strip()
            if OVERSIZED_WARN_RE.search(clean):
                matches.append(clean)
    return matches


def run_oversized_step_gate(host, timeout_s, sim_log_path):
    if not sim_log_path or not os.path.isfile(sim_log_path):
        raise CannotRunError(f"oversized_step gate requires readable --sim-log file (got {sim_log_path!r})")

    ctx = zmq.Context.instance()
    gt_sub = open_sub(ctx, f"tcp://{host}:26595")
    wh_sub = open_sub(ctx, f"tcp://{host}:26550")
    cmd_pub = open_push(ctx, f"tcp://{host}:26551")
    try:
        gt0 = wait_for_stream(gt_sub, decode_ground_truth, "ground_truth", timeout_s)
        wait_for_stream(wh_sub, decode_wheel_state, "wheel_state", timeout_s)

        # Observe two distinct ground_truth frames to verify the world actually steps with dt_s > 0.1 s.
        gt_prev = gt0
        measured_dt_s = 0.0
        t_dt = time.monotonic()
        while time.monotonic() - t_dt < 5.0:
            samples = drain_all(gt_sub, decode_ground_truth)
            for item in samples:
                delta_ns = item["sim_time_ns"] - gt_prev["sim_time_ns"]
                if delta_ns > 0:
                    measured_dt_s = delta_ns * 1e-9
                    gt_prev = item
                    break
            if measured_dt_s > 0.0:
                break
            time.sleep(0.02)
        if measured_dt_s <= 0.1:
            raise CannotRunError(
                f"simulator world step dt_s={measured_dt_s:.4f}s is not > 0.1s; launch with oversized_step_test.sdf"
            )

        start_sim_ns = gt_prev["sim_time_ns"]
        cur_sim_ns = start_sim_ns
        any_enabled = False
        max_abs_lv = 0.0
        max_abs_rv = 0.0
        max_abs_vx = 0.0
        wheel_samples = 0
        wheel_fault_events = 0
        seq = 1
        wall_deadline = time.monotonic() + 15.0

        while (cur_sim_ns - start_sim_ns) < int(1.5 * 1e9):
            if time.monotonic() > wall_deadline:
                raise CannotRunError("simulation clock stalled during oversized_step drive window")
            cmd_pub.send(encode_wheel_cmd(seq, True, 6.25, 6.25, watchdog_ms=400))
            seq += 1
            for gt in drain_all(gt_sub, decode_ground_truth):
                cur_sim_ns = gt["sim_time_ns"]
                max_abs_vx = max(max_abs_vx, abs(gt["vx"]))
            for ws in drain_all(wh_sub, decode_wheel_state):
                wheel_samples += 1
                if ws["fault_mask"] != 0:
                    wheel_fault_events += 1
                if ws["enabled"]:
                    any_enabled = True
                max_abs_lv = max(max_abs_lv, abs(ws["lv"]))
                max_abs_rv = max(max_abs_rv, abs(ws["rv"]))
            time.sleep(0.02)

        cmd_pub.send(encode_wheel_cmd(seq, False, 0.0, 0.0))
        time.sleep(0.15)
        warn_lines = _count_oversized_warnings(sim_log_path)

        print(
            f"GATE_OVERSIZED_STEP measured_dt_s={measured_dt_s:.4f} wheel_samples={wheel_samples} "
            f"any_enabled={any_enabled} max_abs_lv={max_abs_lv:.4f} max_abs_rv={max_abs_rv:.4f} "
            f"max_abs_vx={max_abs_vx:.4f} warn_lines={len(warn_lines)}"
        )
        if warn_lines:
            print(f"GATE_OVERSIZED_STEP_LOG {warn_lines[0]}")

        ok = (
            wheel_samples >= 5
            and not any_enabled
            and max_abs_lv <= 0.05
            and max_abs_rv <= 0.05
            and max_abs_vx <= 0.02
            and len(warn_lines) == 1
        )
        red_cause = any_enabled and max_abs_lv >= 1.0 and len(warn_lines) == 0
        return ok, red_cause, (wheel_fault_events > 0), wheel_fault_events
    finally:
        gt_sub.close()
        wh_sub.close()
        cmd_pub.close()
