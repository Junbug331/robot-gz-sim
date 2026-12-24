#!/usr/bin/env python3
"""Live headless Gazebo OFF (standard) vs ON (lifter_tim571_edge_1225) verification.

Evaluates three environments inside the simulator container:
  1. Cluttered 12-18 under-rack world (rolltainer_cluttered_1218_test.sdf, clutter 1-2 m behind rack):
     - Robot spawned under rolltainer_0 at (1.50, 0.0, yaw=0), 3 seeds (1224..1226),
       8 s stationary + 6 s slow creep/turn.
  2. Open 12-24 approach world (rolltainer_real_rack_rig1224.sdf, walls 4-8 m):
     - Robot spawned at (0.0, 0.0, yaw=0), seed 1224, 8 s stationary + 6 s creep/turn.
  3. RM_1 geometry (rolltainer 1.50 m ahead at 15 deg yaw + back wall at 2.35 m):
     - 6 independent seeds (1224..1229), 6 s stationary each, measuring single-edge spread,
       locked BETWEEN rate, within-run noise, and 1.02 m rotate_1 turning-circle hits.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

sys.path.insert(0, "/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/scripts")
import gzs1_wire  # type: ignore  # noqa: E402

SIM_MOUNTS = {
    0: (-0.592210, 0.313885, 0.783978),
    1: (0.589487, -0.290578, -2.362682),
}


def decode_gzs1_lidar(pkt: bytes) -> tuple[int, np.ndarray, np.ndarray] | None:
    try:
        dec = gzs1_wire.decode_lidar_scan(pkt)
    except Exception:
        return None
    ranges = np.asarray(dec["ranges"], dtype=np.float64)
    inten = np.asarray(dec["intensities"], dtype=np.float64) if dec["intensities"] else np.zeros_like(ranges)
    ranges = np.where(np.isfinite(ranges) & (ranges >= 0.05) & (ranges <= 25.0), ranges, 0.0)
    return int(dec["sensor_id"]), ranges, inten


def build_rm1_world_sdf(base_world_path: Path, out_path: Path) -> None:
    txt = base_world_path.read_text(encoding="utf-8")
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
        "ros2", "launch", "gazebo_sim_bridge", "ros2_standard_sim.launch.py",
        "robot:=lifter_amr", f"world:={world_path}", "headless:=true", "transport_mode:=gzs1",
        "enable_depth:=false", "enable_cameras:=false", f"realism:={realism}", f"sim_seed:={seed}",
        f"spawn_x:={spawn_x}", f"spawn_y:={spawn_y}", f"spawn_yaw:={spawn_yaw}",
    ]
    proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env, preexec_fn=os.setsid)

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

    r_still: dict[int, list[np.ndarray]] = {0: [], 1: []}
    i_still: dict[int, list[np.ndarray]] = {0: [], 1: []}
    r_move: dict[int, list[np.ndarray]] = {0: [], 1: []}
    i_move: dict[int, list[np.ndarray]] = {0: [], 1: []}
    cmd_seq = [0]

    def send_wheel(vl_radps: float, vr_radps: float) -> None:
        cmd_seq[0] += 1
        pkt = gzs1_wire.encode_wheel_cmd(cmd_seq[0], True, float(vl_radps), float(vr_radps), watchdog_ms=400)
        try:
            push_cmd.send(pkt, flags=zmq.NOBLOCK)
        except zmq.Again:
            pass

    try:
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

        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.5:
            ev = dict(poller.poll(50))
            if sub0 in ev:
                sub0.recv(flags=zmq.NOBLOCK)
            if sub1 in ev:
                sub1.recv(flags=zmq.NOBLOCK)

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

        if move_s > 0.0:
            t_mv = time.monotonic()
            while time.monotonic() - t_mv < move_s:
                el = time.monotonic() - t_mv
                v_w = 1.6 if el < move_s * 0.5 else -1.6
                w_cmd = 0.06 if el < move_s * 0.5 else -0.06
                send_wheel(v_w - 3.085 * w_cmd, v_w + 3.085 * w_cmd)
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


def turning_circle_hits(ranges: np.ndarray, lid: int) -> tuple[float, float]:
    ang = -math.pi / 4.0 + np.arange(ranges.shape[1]) * (math.pi / 540.0) + SIM_MOUNTS[lid][2]
    ca, sa = np.cos(ang), np.sin(ang)
    mx, my, _ = SIM_MOUNTS[lid]
    any_in = 0
    lt25_in = 0
    for row in ranges:
        ok = (row >= 0.05) & (row < 3.0)
        x = mx + row[ok] * ca[ok]
        y = my + row[ok] * sa[ok]
        in_c = (x * x + y * y < 1.02 ** 2) & ~((np.abs(x) < 0.68) & (np.abs(y) < 0.36))
        if np.any(in_c):
            any_in += 1
            if np.any(row[ok][in_c] < 0.25):
                lt25_in += 1
    n = max(1, len(ranges))
    return round(100.0 * any_in / n, 2), round(100.0 * lt25_in / n, 2)


def worker_main(args: argparse.Namespace) -> int:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from analyze_tim571_edge_spot_1225 import analyze_edges_per_scan, isolated_full_fov_count, lone_points_common
    from fit_tim571_edge_law_1225 import analyze_mix_power_and_stochastic_edges, lone_points_with_wheel_exclusion

    open_world = Path("/opt/gazebo_sim/worlds/rolltainer/rolltainer_real_rack_rig1224.sdf")
    clut_world = Path("/opt/gazebo_sim/worlds/rolltainer/rolltainer_cluttered_1218_test.sdf")
    rm1_world = Path("/tmp/rm1_verify_world.sdf")
    build_rm1_world_sdf(open_world, rm1_world)

    under_wheels = [(0.24, 0.70), (0.24, -0.70), (-0.24, 0.70), (-0.24, -0.70)]
    clut_seeds = [args.seed + k for k in range(args.cluttered_seeds)]
    rm1_seeds = [args.seed + k for k in range(args.rm1_seeds)]

    results: dict[str, Any] = {
        "base_seed": args.seed,
        "cluttered_seeds": clut_seeds,
        "rm1_seeds": rm1_seeds,
        "modes": {},
    }

    for mode_label, realism in (("off_standard", "standard"), ("on_tim571_edge_1225", "lifter_tim571_edge_1225")):
        print(f"=== Running {mode_label} ({realism}) ===", flush=True)
        m_out: dict[str, Any] = {
            "cluttered_1218_seeds": {},
            "open_1224": {"still": {}, "move": {}},
            "rm1_seeds": {},
        }

        # 1. Cluttered 12-18 under-rack (multi-seed)
        for sd in clut_seeds:
            print(f"  cluttered_1218 seed={sd}", flush=True)
            s_clut = collect_session(
                str(clut_world), realism, sd,
                spawn_x=1.50, spawn_y=0.0, spawn_yaw=0.0, still_s=8.0, move_s=6.0,
            )
            sd_out: dict[str, Any] = {"still": {}, "move": {}}
            for lid in (0, 1):
                r_st, i_st = s_clut["still"][lid]
                r_mv, i_mv = s_clut["move"][lid]
                st_m = np.ones(len(r_st), dtype=bool)
                mv_m = np.zeros(len(r_mv), dtype=bool)
                sd_out["still"][f"lidar_{lid}"] = {
                    "scans": int(len(r_st)),
                    "lone": lone_points_common(r_st, SIM_MOUNTS[lid]),
                    "lone_wheel_excl": lone_points_with_wheel_exclusion(r_st, SIM_MOUNTS[lid], under_wheels),
                    "iso_full_fov": isolated_full_fov_count(r_st),
                    "edges": analyze_edges_per_scan(r_st, i_st, st_m),
                    "physics": analyze_mix_power_and_stochastic_edges(r_st, st_m),
                }
                sd_out["move"][f"lidar_{lid}"] = {
                    "scans": int(len(r_mv)),
                    "lone": lone_points_common(r_mv, SIM_MOUNTS[lid]),
                    "iso_full_fov": isolated_full_fov_count(r_mv),
                    "edges": analyze_edges_per_scan(r_mv, i_mv, mv_m),
                    "physics": analyze_mix_power_and_stochastic_edges(r_mv, mv_m),
                }
            m_out["cluttered_1218_seeds"][str(sd)] = sd_out

        # 2. Open 12-24 hall approach
        print(f"  open_1224 seed={args.seed}", flush=True)
        s_open = collect_session(
            str(open_world), realism, args.seed,
            spawn_x=0.0, spawn_y=0.0, spawn_yaw=0.0, still_s=8.0, move_s=6.0,
        )
        for lid in (0, 1):
            r_st, i_st = s_open["still"][lid]
            r_mv, i_mv = s_open["move"][lid]
            st_m = np.ones(len(r_st), dtype=bool)
            mv_m = np.zeros(len(r_mv), dtype=bool)
            m_out["open_1224"]["still"][f"lidar_{lid}"] = {
                "scans": int(len(r_st)),
                "lone": lone_points_common(r_st, SIM_MOUNTS[lid]),
                "iso_full_fov": isolated_full_fov_count(r_st),
                "edges": analyze_edges_per_scan(r_st, i_st, st_m),
                "physics": analyze_mix_power_and_stochastic_edges(r_st, st_m),
            }
            m_out["open_1224"]["move"][f"lidar_{lid}"] = {
                "scans": int(len(r_mv)),
                "lone": lone_points_common(r_mv, SIM_MOUNTS[lid]),
                "iso_full_fov": isolated_full_fov_count(r_mv),
                "edges": analyze_edges_per_scan(r_mv, i_mv, mv_m),
                "physics": analyze_mix_power_and_stochastic_edges(r_mv, mv_m),
            }

        # 3. RM_1 6-seed stationary check
        for sd in rm1_seeds:
            print(f"  rm1 seed={sd}", flush=True)
            s_rm1 = collect_session(
                str(rm1_world), realism, sd,
                spawn_x=0.0, spawn_y=0.0, spawn_yaw=0.0, still_s=6.0, move_s=0.0,
            )
            rm_out: dict[str, Any] = {}
            for lid in (0, 1):
                r_rm, i_rm = s_rm1["still"][lid]
                rm_m = np.ones(len(r_rm), dtype=bool)
                pct_any_c, pct_lt25_c = turning_circle_hits(r_rm, lid)
                rm_out[f"lidar_{lid}"] = {
                    "scans": int(len(r_rm)),
                    "lone": lone_points_common(r_rm, SIM_MOUNTS[lid]),
                    "iso_full_fov": isolated_full_fov_count(r_rm),
                    "pct_scans_any_in_1p02m_circle": pct_any_c,
                    "pct_scans_lt25cm_in_1p02m_circle": pct_lt25_c,
                    "edges": analyze_edges_per_scan(r_rm, i_rm, rm_m),
                    "physics": analyze_mix_power_and_stochastic_edges(r_rm, rm_m),
                }
            m_out["rm1_seeds"][str(sd)] = rm_out

        results["modes"][mode_label] = m_out

    args.out_json.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    print(f"WROTE {args.out_json}", flush=True)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seed", type=int, default=1224)
    ap.add_argument("--cluttered-seeds", type=int, default=3)
    ap.add_argument("--rm1-seeds", type=int, default=6)
    ap.add_argument("--out-json", type=Path, required=True)
    return worker_main(ap.parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
