#!/usr/bin/env python3
"""Wire command freshness, >64-frame backlog drain, and pause/resume discard gate."""

import sys
import time

import zmq

from gzs1_wire import decode_wheel_state
from gzs1_wire import encode_wheel_cmd
from gzs1_wire import mono_ns
from sim_gate_common import CannotRunError
from sim_gate_common import call_world_pause
from sim_gate_common import decode_ground_truth
from sim_gate_common import drain_all
from sim_gate_common import drain_latest
from sim_gate_common import open_push
from sim_gate_common import open_sub
from sim_gate_common import wait_for_stream


def _observe_sim_window(gt_sub, wh_sub, duration_sim_s):
    gt0 = wait_for_stream(gt_sub, decode_ground_truth, "ground_truth", timeout_s=5.0)
    start_sim_ns = gt0["sim_time_ns"]
    cur_sim_ns = start_sim_ns
    enabled_samples = 0
    max_abs_lv = 0.0
    max_abs_rv = 0.0
    max_abs_vx = 0.0
    wheel_fault_events = 0
    deadline = time.monotonic() + max(10.0, duration_sim_s * 6.0)
    while (cur_sim_ns - start_sim_ns) < int(duration_sim_s * 1e9):
        if time.monotonic() > deadline:
            raise CannotRunError(f"simulation clock stalled during {duration_sim_s:.2f}s observation window")
        for gt in drain_all(gt_sub, decode_ground_truth):
            cur_sim_ns = gt["sim_time_ns"]
            max_abs_vx = max(max_abs_vx, abs(gt["vx"]))
        for ws in drain_all(wh_sub, decode_wheel_state):
            if ws["fault_mask"] != 0:
                wheel_fault_events += 1
            if ws["enabled"]:
                enabled_samples += 1
            max_abs_lv = max(max_abs_lv, abs(ws["lv"]))
            max_abs_rv = max(max_abs_rv, abs(ws["rv"]))
        time.sleep(0.01)
    return enabled_samples, max_abs_lv, max_abs_rv, max_abs_vx, wheel_fault_events


def run_wire_freshness_gate(host, timeout_s, world_name="calibration_room"):
    ctx = zmq.Context.instance()
    gt_sub = open_sub(ctx, f"tcp://{host}:26595")
    wh_sub = open_sub(ctx, f"tcp://{host}:26550")
    cmd_pub = open_push(ctx, f"tcp://{host}:26551", immediate=False)
    paused = False
    try:
        wait_for_stream(gt_sub, decode_ground_truth, "ground_truth", timeout_s)
        wait_for_stream(wh_sub, decode_wheel_state, "wheel_state", timeout_s)
        total_fault_events = 0
        seq = 1

        # 1. Stale wire command (stamp_mono_ns 1.5 s old with watchdog_ms=400) must be refused.
        drain_all(wh_sub, decode_wheel_state)
        stale_stamp = mono_ns() - 1_500_000_000
        for _ in range(10):
            cmd_pub.send(encode_wheel_cmd(seq, True, 6.0, 6.0, watchdog_ms=400, stamp_ns=stale_stamp))
            seq += 1
            time.sleep(0.01)
        stale_en, stale_lv, stale_rv, stale_vx, f1 = _observe_sim_window(gt_sub, wh_sub, 0.35)
        total_fault_events += f1
        stale_ok = stale_en == 0 and stale_lv <= 0.05 and stale_rv <= 0.05 and stale_vx <= 0.02

        # 2. Backlog drain (>64 frames): queue 320 frames rapidly ending with enable=False, vel=0.0.
        drain_all(wh_sub, decode_wheel_state)
        base_stamp = mono_ns()
        for idx in range(319):
            cmd_pub.send(
                encode_wheel_cmd(seq, True, 12.0, 12.0, watchdog_ms=400, accel=40.0, stamp_ns=base_stamp + idx)
            )
            seq += 1
        cmd_pub.send(
            encode_wheel_cmd(seq, False, 0.0, 0.0, watchdog_ms=400, stamp_ns=base_stamp + 320)
        )
        seq += 1
        backlog_en, backlog_lv, backlog_rv, _, f2 = _observe_sim_window(gt_sub, wh_sub, 0.25)
        total_fault_events += f2
        backlog_ok = backlog_en <= 1 and backlog_lv <= 0.12 and backlog_rv <= 0.12

        # 3. Commands arriving while simulation is paused must NOT become fresh upon resume.
        call_world_pause(world_name, True)
        paused = True
        time.sleep(0.15)
        for _ in range(10):
            cmd_pub.send(encode_wheel_cmd(seq, True, 6.0, 6.0, watchdog_ms=400))
            seq += 1
            time.sleep(0.02)
        drain_all(wh_sub, decode_wheel_state)
        call_world_pause(world_name, False)
        paused = False
        pause_en, pause_lv, pause_rv, pause_vx, f3 = _observe_sim_window(gt_sub, wh_sub, 0.45)
        total_fault_events += f3
        pause_ok = pause_en == 0 and pause_lv <= 0.05 and pause_rv <= 0.05 and pause_vx <= 0.02

        # 4. Positive channel control: a brand-new post-resume command moves the wheels normally.
        moved = False
        t_ctrl = time.monotonic()
        while time.monotonic() - t_ctrl < 2.0:
            cmd_pub.send(encode_wheel_cmd(seq, True, 4.0, 4.0, watchdog_ms=400))
            seq += 1
            ws = drain_latest(wh_sub, decode_wheel_state)
            if ws is not None and ws["enabled"] and abs(ws["lv"]) >= 1.5 and abs(ws["rv"]) >= 1.5:
                moved = True
                break
            time.sleep(0.02)
        cmd_pub.send(encode_wheel_cmd(seq, False, 0.0, 0.0, watchdog_ms=400))

        print(
            f"GATE_WIRE_FRESHNESS stale_en={stale_en} stale_lv={stale_lv:.3f} "
            f"backlog_en={backlog_en} backlog_lv={backlog_lv:.3f} "
            f"pause_en={pause_en} pause_lv={pause_lv:.3f} post_resume_moved={moved}"
        )
        ok = stale_ok and backlog_ok and pause_ok and moved
        red_cause = moved and (not stale_ok or not backlog_ok or not pause_ok)
        return ok, red_cause, (total_fault_events > 0), total_fault_events
    finally:
        if paused:
            try:
                call_world_pause(world_name, False)
            except CannotRunError as exc:
                print(f"WARN: failed to resume paused world {world_name}: {exc}", file=sys.stderr)
        gt_sub.close()
        wh_sub.close()
        cmd_pub.close()
