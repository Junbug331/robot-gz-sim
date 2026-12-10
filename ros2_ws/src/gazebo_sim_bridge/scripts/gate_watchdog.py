#!/usr/bin/env python3
"""Dropped-link wheel watchdog and simulation-time derived max-speed stop-bound gate."""

import time

import zmq

from gzs1_wire import decode_wheel_state
from gzs1_wire import encode_wheel_cmd
from sim_gate_common import CannotRunError
from sim_gate_common import DEFAULT_WORLD_SDF_PATH
from sim_gate_common import DEFAULT_XACRO_PATH
from sim_gate_common import WHEEL_BASE_M
from sim_gate_common import WHEEL_RADIUS_M
from sim_gate_common import decode_ground_truth
from sim_gate_common import derive_rig_watchdog_limits
from sim_gate_common import drain_latest
from sim_gate_common import open_push
from sim_gate_common import open_sub
from sim_gate_common import wait_for_stream

LIVE_GATE_ZERO_THRESH_RAD_S = 0.05


def _fmt_ms(val):
    return "None" if val is None else f"{val:.1f}"


def _stopped_ok(t_dis, t_wz, t_gz, ws, gt, lo_dis, hi_dis, hi_stop):
    return (
        t_dis is not None
        and lo_dis <= t_dis <= hi_dis
        and t_wz is not None
        and t_wz <= hi_stop
        and t_gz is not None
        and t_gz <= hi_stop
        and ws is not None
        and not ws["enabled"]
        and abs(ws["lv"]) <= LIVE_GATE_ZERO_THRESH_RAD_S
        and abs(ws["rv"]) <= LIVE_GATE_ZERO_THRESH_RAD_S
        and gt is not None
        and abs(gt["vx"]) <= 0.02
        and abs(gt["wz"]) <= 0.02
    )


def run_watchdog_gate(host, timeout_s, xacro_path=DEFAULT_XACRO_PATH, world_path=DEFAULT_WORLD_SDF_PATH):
    limits = derive_rig_watchdog_limits(xacro_path, world_path)
    max_wheel_speed_rad_s = limits["max_wheel_speed_rad_s"]
    stop_decel_rad_s2 = limits["stop_decel_rad_s2"]
    max_stop_after_expiry_ms = limits["max_stop_after_expiry_ms"]

    ctx = zmq.Context.instance()
    gt_sub = open_sub(ctx, f"tcp://{host}:26595")
    wh_sub = open_sub(ctx, f"tcp://{host}:26550")
    try:
        wait_for_stream(gt_sub, decode_ground_truth, "ground_truth", timeout_s)
        wait_for_stream(wh_sub, decode_wheel_state, "wheel_state", timeout_s)
        wheel_fault_events = 0

        def drop_and_measure(wl, wr, wire_wd_ms, observe_sim_s, accel=14.0, decel=stop_decel_rad_s2):
            nonlocal wheel_fault_events
            cmd_pub = open_push(ctx, f"tcp://{host}:26551")
            seq = 1
            t0 = time.monotonic()
            moving = False
            drop_sim_ns = None
            want_v = abs(0.5 * (wl + wr) * WHEEL_RADIUS_M)
            want_w = abs((wr - wl) * WHEEL_RADIUS_M / WHEEL_BASE_M)
            try:
                while time.monotonic() - t0 < 5.0:
                    cmd_pub.send(
                        encode_wheel_cmd(seq, True, wl, wr, watchdog_ms=wire_wd_ms, accel=accel, decel=decel)
                    )
                    seq += 1
                    gt = drain_latest(gt_sub, decode_ground_truth)
                    ws = drain_latest(wh_sub, decode_wheel_state)
                    if ws is not None and ws["fault_mask"] != 0:
                        wheel_fault_events += 1
                    speed_ok = (
                        ws is not None
                        and ws["enabled"]
                        and abs(ws["lv"]) >= 0.8 * abs(wl)
                        and abs(ws["rv"]) >= 0.8 * abs(wr)
                    )
                    gt_ok = gt is not None and (
                        abs(gt["vx"]) >= 0.7 * want_v if want_v >= 0.1 else abs(gt["wz"]) >= 0.6 * want_w
                    )
                    if speed_ok and gt_ok:
                        moving = True
                        drop_sim_ns = gt["sim_time_ns"]
                        break
                    time.sleep(0.02)
            finally:
                cmd_pub.close()

            if not moving or drop_sim_ns is None:
                raise CannotRunError(f"robot did not reach steady speed ({wl},{wr}) before link drop")

            cur_sim_ns = drop_sim_ns
            t_dis = None
            t_wz = None
            t_gz = None
            last_ws = None
            last_gt = None
            wall_deadline = time.monotonic() + max(15.0, observe_sim_s * 6.0)
            observe_ns = int(observe_sim_s * 1e9)
            while (cur_sim_ns - drop_sim_ns) < observe_ns:
                if time.monotonic() > wall_deadline:
                    raise CannotRunError(f"simulation clock stalled while observing watchdog ({observe_sim_s:.1f}s)")
                gt = drain_latest(gt_sub, decode_ground_truth)
                if gt is not None:
                    last_gt = gt
                    cur_sim_ns = gt["sim_time_ns"]
                    sim_el_ms = (cur_sim_ns - drop_sim_ns) * 1e-6
                    if t_gz is None and abs(gt["vx"]) <= 0.02 and abs(gt["wz"]) <= 0.02:
                        t_gz = sim_el_ms
                ws = drain_latest(wh_sub, decode_wheel_state)
                if ws is not None:
                    last_ws = ws
                    if ws["fault_mask"] != 0:
                        wheel_fault_events += 1
                    sim_el_ms = (cur_sim_ns - drop_sim_ns) * 1e-6
                    if t_dis is None and not ws["enabled"]:
                        t_dis = sim_el_ms
                    if t_wz is None and abs(ws["lv"]) <= LIVE_GATE_ZERO_THRESH_RAD_S and abs(ws["rv"]) <= LIVE_GATE_ZERO_THRESH_RAD_S:
                        t_wz = sim_el_ms
                time.sleep(0.005)
            return t_dis, t_wz, t_gz, last_ws, last_gt

        d_dis, d_wz, d_gz, ws1, gt1 = drop_and_measure(6.25, 6.25, 0, 1.2)
        def_ok = _stopped_ok(d_dis, d_wz, d_gz, ws1, gt1, 250.0, 520.0, 1050.0)

        w_dis = None
        w_wz = None
        c_dis = None
        c_wz = None
        m_dis = None
        m_wz = None
        m_stop = None
        wire_ok = False
        clamp_ok = False
        max_ok = False
        over_refused = False

        if def_ok:
            w_dis, w_wz, w_gz, ws2, gt2 = drop_and_measure(4.0, 4.0, 200, 1.0)
            wire_ok = _stopped_ok(w_dis, w_wz, w_gz, ws2, gt2, 120.0, 320.0, 720.0)

            c_dis, c_wz, c_gz, ws3, gt3 = drop_and_measure(4.0, 4.0, 30000, 2.8)
            clamp_ok = _stopped_ok(c_dis, c_wz, c_gz, ws3, gt3, 1800.0, 2200.0, 2700.0)

            # Drive at configured max wheel speed with wire decel=0 so the rig's configured stop ramp governs.
            m_dis, m_wz, m_gz, ws4, gt4 = drop_and_measure(
                -max_wheel_speed_rad_s, max_wheel_speed_rad_s, 100, 2.4, accel=50.0, decel=0.0
            )
            m_stop = (m_wz - m_dis) if (m_dis is not None and m_wz is not None) else None
            max_ok = (
                _stopped_ok(m_dis, m_wz, m_gz, ws4, gt4, 40.0, 200.0, 1900.0)
                and m_stop is not None
                and m_stop <= max_stop_after_expiry_ms
            )

            ov_pub = open_push(ctx, f"tcp://{host}:26551", immediate=False)
            try:
                for k in range(1, 12):
                    ov_pub.send(encode_wheel_cmd(k, True, 500.0, 500.0, watchdog_ms=50, accel=1e9, decel=0.0))
                    time.sleep(0.02)
            finally:
                ov_pub.close()

            ws5 = drain_latest(wh_sub, decode_wheel_state)
            if ws5 is not None and ws5["fault_mask"] != 0:
                wheel_fault_events += 1
            over_refused = (
                ws5 is not None
                and not ws5["enabled"]
                and abs(ws5["lv"]) <= LIVE_GATE_ZERO_THRESH_RAD_S
                and abs(ws5["rv"]) <= LIVE_GATE_ZERO_THRESH_RAD_S
            )

        end_en = ws1["enabled"] if ws1 else None
        end_lv = ws1["lv"] if ws1 else 0.0
        end_rv = ws1["rv"] if ws1 else 0.0
        end_vx = gt1["vx"] if gt1 else 0.0
        print(
            f"GATE_WATCHDOG clock=sim_time_ns def_disable_ms={_fmt_ms(d_dis)} def_wheel_zero_ms={_fmt_ms(d_wz)} "
            f"def_gt_zero_ms={_fmt_ms(d_gz)} end_en={end_en} end_lv={end_lv:.3f} end_rv={end_rv:.3f} "
            f"end_vx={end_vx:.3f} wire200_disable_ms={_fmt_ms(w_dis)} wire200_wheel_zero_ms={_fmt_ms(w_wz)} "
            f"wire30000_clamped_disable_ms={_fmt_ms(c_dis)} wire30000_clamped_wheel_zero_ms={_fmt_ms(c_wz)} "
            f"max25_disable_ms={_fmt_ms(m_dis)} max25_wheel_zero_ms={_fmt_ms(m_wz)} "
            f"max25_stop_after_dis_ms={_fmt_ms(m_stop)} bound_ms={max_stop_after_expiry_ms:.1f} "
            f"zero_thresh_rad_s={LIVE_GATE_ZERO_THRESH_RAD_S} timing_ref=latest_gt_sim_time_ns "
            f"overspeed500_refused={over_refused}"
        )
        ok = def_ok and wire_ok and clamp_ok and max_ok and over_refused
        watchdog_disabled_red = (
            d_dis is None
            and ws1 is not None
            and ws1["enabled"]
            and abs(ws1["lv"]) >= 4.0
            and abs(ws1["rv"]) >= 4.0
            and gt1 is not None
            and abs(gt1["vx"]) >= 0.30
        )
        max_bound_red = def_ok and wire_ok and clamp_ok and (
            not max_ok and (m_stop is None or m_stop > max_stop_after_expiry_ms)
        )
        red_cause = watchdog_disabled_red or max_bound_red
        return ok, red_cause, (wheel_fault_events > 0), wheel_fault_events
    finally:
        gt_sub.close()
        wh_sub.close()
