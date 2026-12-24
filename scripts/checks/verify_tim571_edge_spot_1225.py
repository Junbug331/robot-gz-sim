#!/usr/bin/env python3
"""Live headless Gazebo OFF (standard) vs ON (lifter_tim571_edge_1225) verification.

Runs inside a single container (--worker-mode) or drives Docker from a pool host:
  1. Rolltainer under-cart (rolltainer_real_rack_rig1224.sdf):
     - Phase A: stationary 8 s (~120 scans) -> common lone_points.py (all & carried-wheel-excluded),
       full-FOV iso count + run lengths, edge BETWEEN/SHORT rates, static vs stochastic split,
       flickering run lengths, within-run scan-to-scan range step (mm).
     - Phase B: slow rotation & forward/back motion 10 s (~150 scans) -> moving lone_points.py,
       moving BETWEEN/SHORT rates & mix fraction, motion decorrelation check.
  2. RM_1 geometry (rolltainer 1.5 m ahead at 15 deg yaw + wall behind):
     - Stationary 8 s (~120 scans) -> exact lone_points.py on lidar_0/lidar_1, SHORT < 0.25 m rate,
       and share of scans with any point inside the 1.02 m rotate_1 turning circle.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

import numpy as np

# GZS1 lidar wire protocol
_GZS1_MAGIC = b"GZS1"
_GZS1_HDR = struct.Struct("<4sHHqqffffIi")

SIM_MOUNTS = {
    0: (-0.592210, 0.313885, 0.783978),
    1: (0.589487, -0.290578, -2.362682),
}


def decode_gzs1_lidar(pkt: bytes) -> tuple[int, np.ndarray, np.ndarray] | None:
    if len(pkt) < _GZS1_HDR.size:
        return None
    magic, sid, _flags, _s_ns, _e_ns, _amin, _ainc, _rmin, _rmax, _sdir, n = _GZS1_HDR.unpack_from(pkt, 0)
    if magic != _GZS1_MAGIC or n < 10:
        return None
    off = _GZS1_HDR.size
    if len(pkt) < off + n * 8:
        return None
    ranges = np.frombuffer(pkt, dtype="<f4", count=n, offset=off).astype(np.float64)
    inten = np.frombuffer(pkt, dtype="<f4", count=n, offset=off + 4 * n).astype(np.float64)
    ranges = np.where(np.isfinite(ranges) & (ranges >= 0.05) & (ranges <= 25.0), ranges, 0.0)
    return int(sid), ranges, inten


def build_rm1_world_sdf(base_world_path: Path, out_path: Path) -> None:
    """Create an RM_1-geometry world: rolltainer 1.50 m ahead, +0.15 m left, yaw=75 deg (15 deg crooked),
    plus a wall 1.05 m behind it so lidar_1 sees the 0.47 m wheel edge against a ~1.03 m wall."""
    txt = base_world_path.read_text(encoding="utf-8")
    # Shift rolltainer_0 to (1.50, 0.15, 0, 0, 0, 1.309) and add a wall box behind it
    import re
    txt = re.sub(
        r'(<model name="rolltainer_0">\s*<pose>)[^<]+(</pose>)',
        r"\g<1>1.50 0.15 0.0 0 0 1.309\g<2>",
        txt,
        count=1,
    )
    wall_xml = """
    <model name="rm1_back_wall">
      <static>true</static>
      <pose>2.35 0.15 0.50 0 0 0</pose>
      <link name="wall_link">
        <collision name="wall_col"><geometry><box><size>0.10 4.0 1.0</size></box></geometry></collision>
        <visual name="wall_vis"><geometry><box><size>0.10 4.0 1.0</size></box></geometry></visual>
      </link>
    </model>
  </world>"""
    txt = txt.replace("</world>", wall_xml, 1)
    out_path.write_text(txt, encoding="utf-8")


def collect_session(
    world_path: str,
    realism: str,
    seed: int,
    *,
    spawn_x: float,
    spawn_y: float,
    spawn_yaw: float,
    still_s: float,
    move_s: float,
) -> dict[str, Any]:
    import zmq

    env = os.environ.copy()
    env["GAZEBO_SIM_HEADLESS"] = "1"
    env["GAZEBO_SIM_SEED"] = str(seed)

    cmd = [
        "bash", "-lc",
        f"source /opt/ros/*/setup.bash && source /opt/gazebo_sim/ros2_ws/install/setup.bash && "
        f"ros2 launch gazebo_sim_bridge ros2_standard_sim.launch.py "
        f"robot:=lifter_amr world:={world_path} headless:=true transport_mode:=gzs1 "
        f"enable_depth:=false enable_cameras:=false realism:={realism} sim_seed:={seed} "
        f"spawn_x:={spawn_x} spawn_y:={spawn_y} spawn_yaw:={spawn_yaw}",
    ]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env, preexec_fn=os.setsid)

    ctx = zmq.Context()
    sub0 = ctx.socket(zmq.SUB)
    sub0.setsockopt(zmq.SUBSCRIBE, b"")
    sub0.connect("tcp://127.0.0.1:26560")
    sub1 = ctx.socket(zmq.SUB)
    sub1.setsockopt(zmq.SUBSCRIBE, b"")
    sub1.connect("tcp://127.0.0.1:26561")
    push_cmd = ctx.socket(zmq.PUSH)
    push_cmd.setsockopt(zmq.IMMEDIATE, 1)
    push_cmd.setsockopt(zmq.LINGER, 0)
    push_cmd.connect("tcp://127.0.0.1:26551")

    poller = zmq.Poller()
    poller.register(sub0, zmq.POLLIN)
    poller.register(sub1, zmq.POLLIN)

    r_still = {0: [], 1: []}
    i_still = {0: [], 1: []}
    r_move = {0: [], 1: []}
    i_move = {0: [], 1: []}

    def send_wheel(vl_radps: float, vr_radps: float) -> None:
        # GZS1 wheel cmd: magic 4s, seq u64, stamp_ns i64, left_radps f32, right_radps f32
        pkt = struct.pack("<4sQqff", b"GZW1", 0, time.monotonic_ns(), float(vl_radps), float(vr_radps))
        try:
            push_cmd.send(pkt, flags=zmq.NOBLOCK)
        except zmq.Again:
            pass

    try:
        # Wait for first scans from both lidars (up to 45 s)
        t_wait = time.monotonic()
        got0 = got1 = False
        while time.monotonic() - t_wait < 45.0 and not (got0 and got1):
            ev = dict(poller.poll(100))
            if sub0 in ev:
                sub0.recv(flags=zmq.NOBLOCK)
                got0 = True
            if sub1 in ev:
                sub1.recv(flags=zmq.NOBLOCK)
                got1 = True
        if not (got0 and got1):
            raise RuntimeError("Timed out waiting for GZS1 lidar scans")

        # Settle 1.5 s
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.5:
            ev = dict(poller.poll(50))
            if sub0 in ev: sub0.recv(flags=zmq.NOBLOCK)
            if sub1 in ev: sub1.recv(flags=zmq.NOBLOCK)

        # Phase A: stationary
        t_still = time.monotonic()
        while time.monotonic() - t_still < still_s:
            ev = dict(poller.poll(50))
            for sid, sock in ((0, sub0), (1, sub1)):
                if sock in ev:
                    while True:
                        try:
                            dec = decode_gzs1_lidar(sock.recv(flags=zmq.NOBLOCK))
                            if dec is not None:
                                r_still[sid].append(dec[1])
                                i_still[sid].append(dec[2])
                        except zmq.Again:
                            break

        # Phase B: moving (if requested) — slow turn + creep
        if move_s > 0.0:
            t_mv = time.monotonic()
            while time.monotonic() - t_mv < move_s:
                el = time.monotonic() - t_mv
                w_cmd = 0.25 if el < move_s * 0.5 else -0.25
                # wheel radius 0.05, wheelbase 0.617 => delta_radps = w * 0.617 / 0.10 = 6.17 * w
                send_wheel(1.5 - 3.085 * w_cmd, 1.5 + 3.085 * w_cmd)
                ev = dict(poller.poll(25))
                for sid, sock in ((0, sub0), (1, sub1)):
                    if sock in ev:
                        while True:
                            try:
                                dec = decode_gzs1_lidar(sock.recv(flags=zmq.NOBLOCK))
                                if dec is not None:
                                    r_move[sid].append(dec[1])
                                    i_move[sid].append(dec[2])
                            except zmq.Again:
                                break
            send_wheel(0.0, 0.0)
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        except Exception:
            pass
        try:
            proc.wait(timeout=8)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        sub0.close(0)
        sub1.close(0)
        push_cmd.close(0)
        ctx.term()

    return {
        "still": {sid: (np.vstack(r_still[sid]), np.vstack(i_still[sid])) for sid in (0, 1) if r_still[sid]},
        "move": {sid: (np.vstack(r_move[sid]), np.vstack(i_move[sid])) for sid in (0, 1) if r_move[sid]},
    }


def worker_main(args: argparse.Namespace) -> int:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from analyze_tim571_edge_spot_1225 import analyze_edges_per_scan, isolated_full_fov_count, lone_points_common
    from fit_tim571_edge_law_1225 import analyze_mix_power_and_stochastic_edges, lone_points_with_wheel_exclusion

    base_world = Path("/opt/gazebo_sim/worlds/rolltainer/rolltainer_real_rack_rig1224.sdf")
    rm1_world = Path("/tmp/rm1_verify_world.sdf")
    build_rm1_world_sdf(base_world, rm1_world)

    # Approximate rolltainer_real_rack_rig1224 caster positions when robot stands at origin under rack
    under_wheels = [(0.625, 0.375), (0.625, -0.375), (-0.625, 0.375), (-0.625, -0.375)]

    results: dict[str, Any] = {"seed": args.seed, "modes": {}}
    for mode_label, realism in (("off_standard", "standard"), ("on_tim571_edge_1225", "lifter_tim571_edge_1225")):
        print(f"=== Running {mode_label} ({realism}) ===", flush=True)
        # 1. Under rolltainer (still + move)
        s_rack = collect_session(
            str(base_world), realism, args.seed,
            spawn_x=0.0, spawn_y=0.0, spawn_yaw=0.0, still_s=8.0, move_s=8.0,
        )
        # 2. RM_1 geometry (rolltainer 1.5 m ahead at 15 deg yaw, robot standing at origin)
        s_rm1 = collect_session(
            str(rm1_world), realism, args.seed,
            spawn_x=0.0, spawn_y=0.0, spawn_yaw=0.0, still_s=8.0, move_s=0.0,
        )

        m_out: dict[str, Any] = {"rack_still": {}, "rack_move": {}, "rm1_still": {}}
        for lid in (0, 1):
            r_st, i_st = s_rack["still"][lid]
            r_mv, i_mv = s_rack["move"][lid]
            st_mask_all = np.ones(len(r_st), dtype=bool)
            mv_mask_all = np.zeros(len(r_mv), dtype=bool)
            m_out["rack_still"][f"lidar_{lid}"] = {
                "scans": int(len(r_st)),
                "lone": lone_points_common(r_st, SIM_MOUNTS[lid]),
                "lone_wheel_excl": lone_points_with_wheel_exclusion(r_st, SIM_MOUNTS[lid], under_wheels),
                "iso_full_fov": isolated_full_fov_count(r_st),
                "edges": analyze_edges_per_scan(r_st, i_st, st_mask_all),
                "physics": analyze_mix_power_and_stochastic_edges(r_st, st_mask_all),
            }
            m_out["rack_move"][f"lidar_{lid}"] = {
                "scans": int(len(r_mv)),
                "lone": lone_points_common(r_mv, SIM_MOUNTS[lid]),
                "iso_full_fov": isolated_full_fov_count(r_mv),
                "edges": analyze_edges_per_scan(r_mv, i_mv, mv_mask_all),
                "physics": analyze_mix_power_and_stochastic_edges(r_mv, mv_mask_all),
            }
            r_rm, i_rm = s_rm1["still"][lid]
            rm_mask = np.ones(len(r_rm), dtype=bool)
            # Also count share of scans with ANY point inside 1.02 m circle outside robot box (the rotate_1 hold check!)
            ang = -math.pi / 4.0 + np.arange(r_rm.shape[1]) * (math.pi / 540.0) + SIM_MOUNTS[lid][2]
            ca, sa = np.cos(ang), np.sin(ang)
            mx, my, _ = SIM_MOUNTS[lid]
            any_in_turn_circle = 0
            lt25_in_turn_circle = 0
            for row in r_rm:
                ok = (row >= 0.05) & (row < 3.0)
                x = mx + row[ok] * ca[ok]
                y = my + row[ok] * sa[ok]
                in_c = (x * x + y * y < 1.02 ** 2) & ~((np.abs(x) < 0.68) & (np.abs(y) < 0.36))
                if np.any(in_c):
                    any_in_turn_circle += 1
                    if np.any(row[ok][in_c] < 0.25):
                        lt25_in_turn_circle += 1
            m_out["rm1_still"][f"lidar_{lid}"] = {
                "scans": int(len(r_rm)),
                "lone": lone_points_common(r_rm, SIM_MOUNTS[lid]),
                "iso_full_fov": isolated_full_fov_count(r_rm),
                "pct_scans_any_in_1p02m_circle": round(100.0 * any_in_turn_circle / max(1, len(r_rm)), 2),
                "pct_scans_lt25cm_in_1p02m_circle": round(100.0 * lt25_in_turn_circle / max(1, len(r_rm)), 2),
                "edges": analyze_edges_per_scan(r_rm, i_rm, rm_mask),
                "physics": analyze_mix_power_and_stochastic_edges(r_rm, rm_mask),
            }
        results["modes"][mode_label] = m_out

    args.out_json.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    print(f"WROTE {args.out_json}", flush=True)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seed", type=int, default=1224)
    ap.add_argument("--out-json", type=Path, required=True)
    return worker_main(ap.parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
