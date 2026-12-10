#!/usr/bin/env python3
"""Direct plugin-topic overspeed (500 rad/s) and 2 s refusal rate-limit verification gate."""

import concurrent.futures
import os
import subprocess
import time

import zmq

from gzs1_wire import decode_wheel_state
from gzs1_wire import encode_plugin_wheel_cmd
from sim_gate_common import CannotRunError
from sim_gate_common import decode_ground_truth
from sim_gate_common import drain_all
from sim_gate_common import open_sub
from sim_gate_common import strip_ansi
from sim_gate_common import wait_for_stream

EXPECTED_PLUGIN_NEEDLE = (
    "[DiffDriveFidelityPlugin] refused wheel_cmd: left_vel_rad_s=500 exceeds max_wheel_speed_rad_s=25"
)
BRIDGE_REFUSAL_NEEDLE = "[GazeboSimLinkBridge] refused GZ_WHEEL_CMD"


def _bytes_to_proto_text(raw):
    return "".join(f"\\{byte:03o}" for byte in raw)


def _publish_one_plugin_msg(raw, topic, timeout_s):
    payload_arg = f'data: "{_bytes_to_proto_text(raw)}"'
    try:
        res = subprocess.run(
            ["gz", "topic", "-t", topic, "-m", "gz.msgs.Bytes", "-p", payload_arg],
            capture_output=True,
            text=True,
            timeout=timeout_s,
        )
    except subprocess.TimeoutExpired as exc:
        raise CannotRunError(f"gz topic publish to {topic} timed out after {timeout_s:.1f}s") from exc
    except OSError as exc:
        raise CannotRunError(f"gz topic publish failed to invoke gz CLI: {exc}") from exc
    if res.returncode != 0:
        raise CannotRunError(f"gz topic publish to {topic} failed rc={res.returncode} err={res.stderr.strip()}")


def _publish_direct_plugin_burst(raw_list, topic="/gazebo_sim/wheel_cmd", timeout_s=6.0):
    if not raw_list:
        return
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(raw_list)) as pool:
        futs = [pool.submit(_publish_one_plugin_msg, raw, topic, timeout_s) for raw in raw_list]
        for fut in futs:
            fut.result()


def _read_clean_log_since(path, offset):
    with open(path, encoding="utf-8", errors="replace") as handle:
        handle.seek(offset)
        return strip_ansi(handle.read())


def run_plugin_overspeed_gate(host, timeout_s, sim_log_path):
    if not sim_log_path or not os.path.isfile(sim_log_path):
        raise CannotRunError(f"plugin_overspeed gate requires readable --sim-log file (got {sim_log_path!r})")

    ctx = zmq.Context.instance()
    gt_sub = open_sub(ctx, f"tcp://{host}:26595")
    wh_sub = open_sub(ctx, f"tcp://{host}:26550")
    try:
        wait_for_stream(gt_sub, decode_ground_truth, "ground_truth", timeout_s)
        ws0 = wait_for_stream(wh_sub, decode_wheel_state, "wheel_state", timeout_s)
        if ws0["enabled"] or abs(ws0["lv"]) > 0.05 or abs(ws0["rv"]) > 0.05:
            raise CannotRunError(f"robot must start disabled at rest before plugin_overspeed gate (got {ws0})")

        log_offset_start = os.path.getsize(sim_log_path)
        any_enabled = False
        max_abs_lv = 0.0
        max_abs_rv = 0.0
        max_abs_vx = 0.0
        wheel_fault_events = 0

        def sample_streams():
            nonlocal any_enabled
            nonlocal max_abs_lv
            nonlocal max_abs_rv
            nonlocal max_abs_vx
            nonlocal wheel_fault_events
            for gt in drain_all(gt_sub, decode_ground_truth):
                max_abs_vx = max(max_abs_vx, abs(gt["vx"]))
            for ws in drain_all(wh_sub, decode_wheel_state):
                if ws["fault_mask"] != 0:
                    wheel_fault_events += 1
                if ws["enabled"]:
                    any_enabled = True
                max_abs_lv = max(max_abs_lv, abs(ws["lv"]))
                max_abs_rv = max(max_abs_rv, abs(ws["rv"]))

        # Burst 1: 3 concurrent direct publishes inside one 2 s rate-limit window -> exactly 1 log line.
        # Use watchdog_ms=2000 so the direct gz-topic packet stays fresh across gz CLI startup latency.
        burst1 = [encode_plugin_wheel_cmd(True, 500.0, 0.0, watchdog_ms=2000, accel=1e9, decel=0.0) for _ in range(3)]
        _publish_direct_plugin_burst(burst1)
        time.sleep(0.25)
        sample_streams()
        burst1_text = _read_clean_log_since(sim_log_path, log_offset_start)
        burst1_hits = [ln.strip() for ln in burst1_text.splitlines() if EXPECTED_PLUGIN_NEEDLE in ln]

        # Wait past the 2 s rate-limit window, publish once more -> second refusal line must appear.
        time.sleep(2.2)
        _publish_direct_plugin_burst(
            [encode_plugin_wheel_cmd(True, 500.0, 0.0, watchdog_ms=2000, accel=1e9, decel=0.0)]
        )
        time.sleep(0.25)
        sample_streams()

        all_new_text = _read_clean_log_since(sim_log_path, log_offset_start)
        all_plugin_hits = [ln.strip() for ln in all_new_text.splitlines() if EXPECTED_PLUGIN_NEEDLE in ln]
        bridge_hits = [ln.strip() for ln in all_new_text.splitlines() if BRIDGE_REFUSAL_NEEDLE in ln]
        saw_suppressed = any("(suppressed " in ln for ln in all_plugin_hits)

        print(
            f"GATE_PLUGIN_OVERSPEED any_enabled={any_enabled} max_abs_lv={max_abs_lv:.4f} "
            f"max_abs_rv={max_abs_rv:.4f} max_abs_vx={max_abs_vx:.4f} "
            f"burst1_plugin_logs={len(burst1_hits)} total_plugin_logs={len(all_plugin_hits)} "
            f"saw_suppressed={saw_suppressed} bridge_logs={len(bridge_hits)}"
        )
        for line in all_plugin_hits[:2]:
            print(f"GATE_PLUGIN_OVERSPEED_LOG {line}")

        ok = (
            not any_enabled
            and max_abs_lv <= 0.05
            and max_abs_rv <= 0.05
            and max_abs_vx <= 0.02
            and len(burst1_hits) == 1
            and len(all_plugin_hits) == 2
            and saw_suppressed
            and len(bridge_hits) == 0
        )
        red_cause = any_enabled and max_abs_lv >= 1.0 and len(all_plugin_hits) == 0
        return ok, red_cause, (wheel_fault_events > 0), wheel_fault_events
    finally:
        gt_sub.close()
        wh_sub.close()
