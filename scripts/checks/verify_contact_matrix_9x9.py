#!/usr/bin/env python3
"""Automated 9x9 Smart-Cart contact-monitor matrix + clean-drive + heartbeat live check.

Verifies ContactMonitorPlugin + GazeboSimLinkBridge end-to-end on real Gazebo physics:
  1. Clean free-travel drive: 0 body contacts, 0 wheel/caster contacts, contact_seq == 0,
     wheel_caster_contact_seq == 0, AND positive monitor heartbeats (contact_monitor_alive,
     contact_monitor_hb_seq >= 2, wc_monitor_alive, wc_monitor_hb_seq >= 2) proving
     silence is never indistinguishable from a dead monitor.
  2. 9x9 live contact matrix driving Smart-Cart (`trolley_cart`) so each of:
       {body, drive_wheel, caster}
     makes deliberate contact with each of:
       {wall, crate, person}
     confirming 9/9 named contacts with both scoped collider names and valid sim_time_ns.

Run inside a gazebo_sim container on a quiet build-pool host (never on `office`).
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import tempfile
import time

import zmq

_GZS1_MAGIC = 0x31535A47


def _encode_wheel_cmd(
    seq: int,
    left_rad_s: float,
    right_rad_s: float,
    enable: bool = True,
    wd_ms: int = 500,
    accel: float = 14.0,
    decel: float = 18.0,
) -> bytes:
    """Encode GZS1 WheelCmd frame (type=101, 32 B header + 40 B payload, matches gzs1_wire.py)."""
    now_ns = time.monotonic_ns()
    hdr = struct.pack("<IHHHHIqII", _GZS1_MAGIC, 1, 101, 0, 0, seq, now_ns, 40, 0)
    body = struct.pack(
        "<B3xIdddd",
        1 if enable else 0,
        int(wd_ms),
        float(left_rad_s),
        float(right_rad_s),
        float(accel),
        float(decel),
    )
    return hdr + body


def _build_contact_world(obstacle_kind: str, part_kind: str) -> str:
    """Build a minimal deterministic Gazebo SDF world positioning an obstacle for the target contact."""
    # trolley_cart geometry:
    #   deck_col:       x in [-0.375, +0.375], y in [-0.225, +0.225], z in [0.130, 0.171]
    #   front_module:   x in [+0.375, +0.440], y in [-0.095, +0.095], z in [0.122, 0.194]
    #   drive_wheel:    sphere r=0.0855 at (0, +-0.144, 0.0855) -> y in [0.0585, 0.2295], z in [0, 0.171]
    #   swivel_caster:  x=+-0.302, y=+-0.170, trail=0.028, r=0.045 -> z in [0, 0.090], x in [0.229, 0.375]
    #
    # Target geometry per (part_kind) — all start with positive clearance at t=0 and drive straight +X:
    #   - "body":        x in [0.54, 0.74], y=0, z in [0.14, 0.90] -> front_module hits cleanly at x=+0.44
    #   - "drive_wheel": low obstacle (z in [0.005, 0.105] < deck 0.130) at x=+0.16, y=+0.085
    #                    (behind front_left_caster x>=0.229 and clear of left_wheel by >=40 mm at t=0!)
    #                    -> driving +X moves front_left_caster away while left_wheel hits cleanly first!
    #   - "caster":      low obstacle (z in [0.005, 0.095] < deck 0.130) at x=+0.52, y=+0.175
    #                    (>=75 mm ahead of front_left_caster at t=0) -> front_left_caster hits cleanly!
    obs_xml = ""
    if part_kind == "clean":
        obs_xml = ""
    elif part_kind == "body":
        ox, oy, oz, sx, sy, sz = 0.64, 0.0, 0.52, 0.20, 0.60, 0.76
        obs_xml = _render_obstacle_xml(obstacle_kind, ox, oy, oz, sx, sy, sz, person_radius=0.075)
    elif part_kind == "caster":
        ox, oy, oz, sx, sy, sz = 0.52, 0.175, 0.050, 0.14, 0.14, 0.090
        obs_xml = _render_obstacle_xml(obstacle_kind, ox, oy, oz, sx, sy, sz, person_radius=0.055)
    elif part_kind == "drive_wheel":
        ox, oy, oz, sx, sy, sz = 0.16, 0.085, 0.055, 0.06, 0.06, 0.100
        obs_xml = _render_obstacle_xml(obstacle_kind, ox, oy, oz, sx, sy, sz, person_radius=0.042)
    else:
        raise ValueError(part_kind)

    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="contact_matrix_{part_kind}_{obstacle_kind}">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="libContactMonitorPlugin.so" name="gazebo_sim::ContactMonitorPlugin">
      <heartbeat_rate_hz>5.0</heartbeat_rate_hz>
    </plugin>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <direction>-0.3 0.2 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
      </link>
    </model>
{obs_xml}
  </world>
</sdf>
"""


def _render_obstacle_xml(
    obstacle_kind: str,
    ox: float,
    oy: float,
    oz: float,
    sx: float,
    sy: float,
    sz: float,
    *,
    person_radius: float = 0.075,
) -> str:
    if obstacle_kind == "wall":
        return f"""    <model name="test_wall">
      <static>true</static>
      <link name="wall_link">
        <collision name="north_wall_col">
          <pose>{ox:.3f} {oy:.3f} {oz:.3f} 0 0 0</pose>
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
        </collision>
      </link>
    </model>"""
    if obstacle_kind == "crate":
        return f"""    <model name="test_crate">
      <static>true</static>
      <link name="body">
        <collision name="crate_col">
          <pose>{ox:.3f} {oy:.3f} {oz:.3f} 0 0 0</pose>
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
        </collision>
      </link>
    </model>"""
    if obstacle_kind == "person":
        return f"""    <model name="walking_worker">
      <static>true</static>
      <pose>{ox:.3f} {oy:.3f} 0 0 0 0</pose>
      <link name="body">
        <collision name="left_leg_col">
          <pose>0 0 {oz:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{person_radius:.3f}</radius><length>{sz:.3f}</length></cylinder></geometry>
        </collision>
      </link>
    </model>"""
    raise ValueError(obstacle_kind)


def run_single_cell(
    part_kind: str,
    obstacle_kind: str,
    *,
    slot: int,
    tmp_dir: Path,
) -> dict:
    world_path = tmp_dir / f"world_{part_kind}_{obstacle_kind}.sdf"
    world_path.write_text(_build_contact_world(obstacle_kind, part_kind), encoding="utf-8")

    # Launch Gazebo + bridge directly inside the container using existing launch script.
    env = dict(**__import__("os").environ)
    env["GZ_PARTITION"] = f"contact9x9_{slot}_{part_kind}_{obstacle_kind}_{int(time.time())}"
    port_off = slot * 100
    gt_port = 26595 + port_off
    cmd_port = 26551 + port_off

    launch_cmd = [
        "ros2", "launch", "gazebo_sim_bridge", "generic_diff_drive_sim.launch.py",
        "robot:=trolley_cart",
        f"world:={world_path}",
        "headless:=true",
        "enable_cameras:=false",
        "spawn_x:=0.0",
        "spawn_y:=0.0",
        "spawn_z:=0.02",
        "spawn_yaw:=0.0",
        f"wheel_state_port:={26550 + port_off}",
        f"wheel_cmd_port:={cmd_port}",
        f"lidar0_port:={26560 + port_off}",
        f"imu_port:={26570 + port_off}",
        f"ground_truth_port:={gt_port}",
        f"sim_clock_port:={26549 + port_off}",
        f"clock_sync_port:={26594 + port_off}",
    ]
    log_path = tmp_dir / f"cell_{part_kind}_{obstacle_kind}.log"
    with log_path.open("w", encoding="utf-8") as log_f:
        proc = subprocess.Popen(
            launch_cmd,
            stdout=log_f,
            stderr=subprocess.STDOUT,
            env=env,
            start_new_session=True,
        )
        ctx = zmq.Context.instance()
        gt_sub = ctx.socket(zmq.SUB)
        gt_sub.setsockopt(zmq.SUBSCRIBE, b"")
        gt_sub.setsockopt(zmq.RCVTIMEO, 200)
        gt_sub.connect(f"tcp://127.0.0.1:{gt_port}")

        cmd_push = ctx.socket(zmq.PUSH)
        cmd_push.setsockopt(zmq.LINGER, 0)
        cmd_push.connect(f"tcp://127.0.0.1:{cmd_port}")

        body_hits: list[dict] = []
        wc_hits: list[dict] = []
        max_body_hb = 0
        max_wc_hb = 0
        max_body_seq = 0
        max_wc_seq = 0
        saw_sim_ready = False
        end_x = 0.0

        try:
            # Wait for first ground truth frame.
            t0 = time.monotonic()
            got_first = False
            while time.monotonic() - t0 < 20.0:
                try:
                    raw = gt_sub.recv()
                    d = json.loads(raw)
                    if int(d.get("sim_time_ns", 0)) > 0:
                        got_first = True
                        break
                except zmq.Again:
                    if proc.poll() is not None:
                        break
            if not got_first:
                return {"cell": f"{part_kind}x{obstacle_kind}", "pass": False, "error": "no ground truth"}

            # Drive straight +X gently (+3.0 rad/s => +0.256 m/s) for up to 3.5 s.
            seq = 0
            drive_end = time.monotonic() + (2.5 if part_kind == "clean" else 3.5)
            while time.monotonic() < drive_end:
                seq += 1
                cmd_push.send(_encode_wheel_cmd(seq, +3.0, +3.0))
                try:
                    raw = gt_sub.recv()
                    d = json.loads(raw)
                except zmq.Again:
                    continue
                if "x" in d:
                    end_x = float(d["x"])
                if d.get("sim_ready"):
                    saw_sim_ready = True
                max_body_hb = max(max_body_hb, int(d.get("contact_monitor_hb_seq", 0)))
                max_wc_hb = max(max_wc_hb, int(d.get("wc_monitor_hb_seq", 0)))
                max_body_seq = max(max_body_seq, int(d.get("contact_seq", 0)))
                max_wc_seq = max(max_wc_seq, int(d.get("wheel_caster_contact_seq", 0)))
                for c in d.get("contacts", []):
                    body_hits.append(c)
                for c in d.get("wheel_caster_contacts", []):
                    wc_hits.append(c)
                if part_kind == "body" and body_hits:
                    break
                if part_kind in ("drive_wheel", "caster") and wc_hits:
                    break
                time.sleep(0.02)
        finally:
            gt_sub.close(0)
            cmd_push.close(0)
            try:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(timeout=6.0)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                try:
                    proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    pass
            time.sleep(0.3)

    if part_kind == "clean":
        ok = (
            len(body_hits) == 0
            and len(wc_hits) == 0
            and max_body_seq == 0
            and max_wc_seq == 0
            and max_body_hb >= 2
            and max_wc_hb >= 2
        )
        return {
            "cell": "clean_drive",
            "pass": ok,
            "end_x": round(end_x, 3),
            "body_hits": len(body_hits),
            "wc_hits": len(wc_hits),
            "contact_seq": max_body_seq,
            "wc_contact_seq": max_wc_seq,
            "body_hb_seq": max_body_hb,
            "wc_hb_seq": max_wc_hb,
            "sim_ready": saw_sim_ready,
        }

    obs_token = {"wall": "wall", "crate": "crate", "person": "walking_worker"}[obstacle_kind]
    if part_kind == "body":
        matched = [c for c in body_hits if "trolley_cart" in c.get("self", "") and obs_token in c.get("other", "")]
        return {
            "cell": f"body_x_{obstacle_kind}",
            "pass": bool(matched),
            "end_x": round(end_x, 3),
            "sample": matched[0] if matched else None,
            "body_hb_seq": max_body_hb,
        }
    if part_kind == "drive_wheel":
        matched = [
            c for c in wc_hits
            if ("left_wheel" in c.get("self", "") or "right_wheel" in c.get("self", ""))
            and "caster" not in c.get("self", "")
            and obs_token in c.get("other", "")
            and int(c.get("sim_time_ns", 0)) > 0
        ]
        return {
            "cell": f"drive_wheel_x_{obstacle_kind}",
            "pass": bool(matched),
            "end_x": round(end_x, 3),
            "sample": matched[0] if matched else None,
            "wc_hb_seq": max_wc_hb,
        }
    matched = [
        c for c in wc_hits
        if "caster" in c.get("self", "")
        and obs_token in c.get("other", "")
        and int(c.get("sim_time_ns", 0)) > 0
    ]
    return {
        "cell": f"caster_x_{obstacle_kind}",
        "pass": bool(matched),
        "end_x": round(end_x, 3),
        "sample": matched[0] if matched else None,
        "wc_hb_seq": max_wc_hb,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--slot", type=int, default=0)
    ap.add_argument("--json-out", type=Path, default=None)
    args = ap.parse_args()

    cells: list[tuple[str, str]] = [("clean", "none")]
    for part in ("body", "drive_wheel", "caster"):
        for obs in ("wall", "crate", "person"):
            cells.append((part, obs))

    results: list[dict] = []
    with tempfile.TemporaryDirectory(prefix="contact_9x9_") as td:
        tmp = Path(td)
        for part, obs in cells:
            res = run_single_cell(part, obs, slot=args.slot, tmp_dir=tmp)
            results.append(res)
            status = "PASS" if res["pass"] else "FAIL"
            print(f"[{status}] {res['cell']}: {json.dumps(res)}", flush=True)

    passed = sum(1 for r in results if r["pass"])
    total = len(results)
    summary = {"passed": passed, "total": total, "all_pass": passed == total, "results": results}
    if args.json_out:
        args.json_out.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"CONTACT_MATRIX_9X9: {'PASS' if passed == total else 'FAIL'} ({passed}/{total})")
    return 0 if passed == total else 1


if __name__ == "__main__":
    raise SystemExit(main())
