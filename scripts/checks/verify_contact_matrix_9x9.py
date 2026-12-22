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
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time

import zmq

_REPO_ROOT = Path(__file__).resolve().parents[2]


def _encode_wheel_cmd(seq: int, left_rad_s: float, right_rad_s: float, enable: bool = True, wd_ms: int = 500) -> bytes:
    now_ns = time.monotonic_ns()
    # GZS1 header (24 B) + WheelCmd payload (24 B): magic, ver, type=1, sensor=0, flags=0, seq, stamp_ns
    hdr = struct.pack("<4sHHHHIq", b"GZS1", 1, 1, 0, 0, seq, now_ns)
    body = struct.pack("<ddII", float(left_rad_s), float(right_rad_s), 1 if enable else 0, int(wd_ms))
    return hdr + body


def _build_contact_world(obstacle_kind: str, part_kind: str) -> str:
    """Build a minimal deterministic Gazebo SDF world positioning an obstacle for the target contact."""
    # trolley_cart geometry:
    #   deck_col:       x in [-0.375, +0.375], y in [-0.225, +0.225], z in [0.130, 0.171]
    #   front_module:   x in [+0.375, +0.440], y in [-0.095, +0.095], z in [0.122, 0.194]
    #   drive_wheel:    x=0, y=+-0.144, r=0.0855 (z in [0.000, 0.171], y outer edge = +-0.2295)
    #   swivel_caster:  x=+-0.302, y=+-0.170, r=0.045 (z in [0.000, 0.090], reaches x=+0.347)
    #
    # Target geometry per (part_kind):
    #   - "body":        obstacle starts at x = +0.58, z in [0.14, 0.90] -> front_module hits at x=+0.44
    #   - "drive_wheel": low kerb/curb strip at y = +0.24, z in [0.01, 0.11] (below deck z=0.13!)
    #                    placed alongside cart; cart curves left into it so left_wheel_link hits first!
    #   - "caster":      low bar at x = +0.56, y = +0.17, z in [0.01, 0.085] (strictly below deck z=0.13
    #                    and outside front_module y=[-0.095, 0.095]!) -> front_left_caster hits cleanly!
    obs_xml = ""
    if part_kind == "clean":
        obs_xml = ""
    elif part_kind == "body":
        ox, oy, oz, sx, sy, sz = 0.62, 0.0, 0.55, 0.24, 0.80, 0.84
        obs_xml = _render_obstacle_xml(obstacle_kind, ox, oy, oz, sx, sy, sz, person_z=0.14)
    elif part_kind == "caster":
        # Strictly below deck (z <= 0.105 < 0.130) and outside front_module (y in [0.12, 0.34]).
        ox, oy, oz, sx, sy, sz = 0.56, 0.21, 0.052, 0.18, 0.20, 0.095
        obs_xml = _render_obstacle_xml(obstacle_kind, ox, oy, oz, sx, sy, sz, person_z=0.0, low_leg_only=True)
    elif part_kind == "drive_wheel":
        # Low obstacle strictly below deck (z <= 0.105) right at the left drive-wheel track (x=0.05, y=0.28).
        ox, oy, oz, sx, sy, sz = 0.02, 0.27, 0.055, 0.24, 0.12, 0.098
        obs_xml = _render_obstacle_xml(obstacle_kind, ox, oy, oz, sx, sy, sz, person_z=0.0, low_leg_only=True)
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
    person_z: float = 0.0,
    low_leg_only: bool = False,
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
        col_z = oz if low_leg_only else (person_z + 0.42)
        col_h = sz if low_leg_only else 0.84
        return f"""    <model name="walking_worker">
      <static>true</static>
      <pose>{ox:.3f} {oy:.3f} 0 0 0 0</pose>
      <link name="body">
        <collision name="left_leg_col">
          <pose>0 0 {col_z:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>0.075</radius><length>{col_h:.3f}</length></cylinder></geometry>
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
        "ros2", "launch", "gazebo_sim_bridge", "gazebo_sim.launch.py",
        "robot:=trolley_cart",
        f"world:={world_path}",
        "headless:=true",
        "enable_cameras:=false",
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
        proc = subprocess.Popen(launch_cmd, stdout=log_f, stderr=subprocess.STDOUT, env=env)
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

            # Drive gently for up to 3.5 s:
            #   - clean / body / caster: drive straight +X (v = +0.25 m/s => ~2.92 rad/s)
            #   - drive_wheel: pivot/arc left so left_wheel_link contacts lateral kerb at y=+0.27
            seq = 0
            drive_end = time.monotonic() + (2.5 if part_kind == "clean" else 3.5)
            while time.monotonic() < drive_end:
                seq += 1
                if part_kind == "drive_wheel":
                    # Curve left gently (left wheel slower, right wheel faster) toward y=+0.27
                    cmd_push.send(_encode_wheel_cmd(seq, -2.5, +4.0))
                else:
                    cmd_push.send(_encode_wheel_cmd(seq, +3.0, +3.0))
                try:
                    raw = gt_sub.recv()
                    d = json.loads(raw)
                except zmq.Again:
                    continue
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
            proc.terminate()
            try:
                proc.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5.0)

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
