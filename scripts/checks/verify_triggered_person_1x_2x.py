#!/usr/bin/env python3
"""Gate check for simulated-time robot-mark person trigger (Lead 2026-12-29 1229_015542).

Drives a robot at 0.5 m/s toward a crossing at x = 3.0 m with a mark 1.40 m before the
crossing (trigger line x = 1.60 m, signed crossing positive->negative or negative->positive).
Runs TWICE at 1x (wall) and TWICE at 2x (fast_forward --sim-speed 2) and verifies that
the robot's exact X position when the person starts moving lies within one simulator step
(<= 0.001 s * 0.5 m/s = 0.5 mm nominal; strict tolerance <= 1.0 mm) across all 4 runs.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time


SIM_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SIM_ROOT / "python"))

TRIGGER_LINE_RE = re.compile(
    r"event trigger latched at sim_time_s=(?P<t>[0-9.]+)\s+robot=\S+\s+robot_xy=\((?P<rx>[-0-9.]+),(?P<ry>[-0-9.]+)\)"
)
FIRST_STEP_RE = re.compile(
    r"first_step sim_time_s=(?P<t>[0-9.]+)\s+robot=\S+\s+robot_xy=\((?P<rx>[-0-9.]+),(?P<ry>[-0-9.]+)\)"
)


def make_crossing_world(dst: Path, *, mark_x: float = 1.60, cross_x: float = 3.00) -> Path:
    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="triggered_crossing_gate">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        </visual>
      </link>
    </model>
    <model name="crossing_person">
      <static>false</static>
      <pose>{cross_x:.3f} 2.200 0.504 0 0 0</pose>
      <link name="body">
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial><mass>70</mass><inertia><ixx>17</ixx><iyy>17</iyy><izz>2</izz></inertia></inertial>
        <collision name="c0"><pose>0 -0.12 0 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>1.0</length></cylinder></geometry></collision>
        <collision name="c1"><pose>0 0.12 0 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>1.0</length></cylinder></geometry></collision>
      </link>
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>1.0</speed_mps>
        <z_m>0.504</z_m>
        <loop>false</loop>
        <preserve_yaw>true</preserve_yaw>
        <trigger_line_xy>{mark_x:.3f} -5.0 {mark_x:.3f} 5.0</trigger_line_xy>
        <trigger_line_crossing>true</trigger_line_crossing>
        <trigger_line_side>negative</trigger_line_side>
        <trigger_robot_model>lifter_amr</trigger_robot_model>
        <publish_truth>true</publish_truth>
        <truth_rate_hz>50</truth_rate_hz>
        <truth_id>crossing_person</truth_id>
        <waypoint>{cross_x:.3f} 2.200</waypoint>
        <waypoint>{cross_x:.3f} -2.200</waypoint>
      </plugin>
    </model>
  </world>
</sdf>
"""
    dst.write_text(sdf, encoding="utf-8")
    return dst


def _drive_and_wait_via_container(image: str, slot: int) -> dict | None:
    """Drive lifter_amr at 0.5 m/s over GZS1 and record first crossing_person move via GT.

    Runs inside the simulator image (--network host) so host Python needs zero external packages.
    """
    code = r"""
import json, socket, struct, sys, time, zmq
slot = int(sys.argv[1])
shift = slot * 100
ctx = zmq.Context.instance()
pub = ctx.socket(zmq.PUB)
pub.connect(f"tcp://127.0.0.1:{26550 + shift}")
sock = socket.create_connection(("127.0.0.1", 26595 + shift), timeout=15.0)
sock.setblocking(False)
buf = b""
seq = 1
sim_start = None
last_sim = 0.0
first_move = None
t0 = time.monotonic()
# lifter_amr wheel_r = 0.050 m -> 0.5 m/s = 10.0 rad/s
wl = wr = 10.0
while time.monotonic() - t0 < 45.0:
    t_ns = time.monotonic_ns()
    payload = struct.pack("<ddqII", wl, wr, t_ns, 500, 0)
    hdr = struct.pack("<4sHHHHIq", b"GZS1", 1, 1, 0, seq, len(payload), t_ns)
    pub.send(hdr + payload)
    seq += 1
    while True:
        try:
            chunk = sock.recv(65536)
            if not chunk:
                break
            buf += chunk
        except BlockingIOError:
            break
    while b"\n" in buf:
        line, buf = buf.split(b"\n", 1)
        if not line.strip():
            continue
        try:
            gt = json.loads(line.decode("utf-8"))
        except Exception:
            continue
        sim_s = float(gt.get("sim_time_ns", 0)) * 1e-9
        if sim_start is None and sim_s > 0.0:
            sim_start = sim_s
        last_sim = sim_s
        for p in gt.get("people") or []:
            if p.get("id") == "crossing_person" and abs(float(p.get("y", 2.2)) - 2.2) > 1e-4:
                if first_move is None:
                    first_move = {
                        "sim_s": sim_s,
                        "robot_x": float(gt.get("x", 0.0)),
                        "robot_y": float(gt.get("y", 0.0)),
                        "person_y": float(p.get("y", 2.2)),
                    }
    if first_move is not None and last_sim >= first_move["sim_s"] + 1.0:
        break
    if sim_start is not None and (last_sim - sim_start) > 10.0:
        break
    time.sleep(0.02)
sock.close()
print(json.dumps({"first_move": first_move, "last_sim_s": round(last_sim, 3)}))
"""
    proc = subprocess.run(
        ["docker", "run", "--rm", "--network", "host", "--entrypoint", "python3", image, "-c", code, str(slot)],
        capture_output=True,
        text=True,
        timeout=75,
        check=True,
    )
    for line in reversed(proc.stdout.splitlines()):
        line = line.strip()
        if line.startswith("{"):
            return json.loads(line)
    return None


def run_once(image: str, world: Path, *, mode: str, speed: float, slot: int, seed: int, tmp: Path) -> dict:
    tag = f"{mode}_{speed:g}x_s{seed}"
    log_file = tmp / f"sim_{tag}.log"
    ready_file = tmp / f"ready_{tag}"
    cmd = [
        "bash",
        str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"),
        "--headless",
        "--gpu", "cpu",
        "--robot", "lifter_amr",
        "--world", str(world),
        "--image", image,
        "--slot", str(slot),
        "--seed", str(seed),
        "--realism", "nominal",
        "--expose-ground-truth",
        "--enable-sim-clock",
        "--clock-mode", mode,
        "--container-log", str(log_file),
        "--ready-file", str(ready_file),
        "--timeout-s", "60",
    ]
    if mode == "fast_forward":
        cmd.extend(["--sim-speed", str(speed)])

    sim_proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    first_person_move = None
    last_sim_s = 0.0
    try:
        deadline = time.monotonic() + 65.0
        while time.monotonic() < deadline:
            if ready_file.is_file() and ready_file.stat().st_size > 0:
                break
            if sim_proc.poll() is not None:
                raise RuntimeError(f"run_gazebo_sim.sh exited early ({sim_proc.returncode}) for {tag}")
            time.sleep(0.1)
        if not ready_file.is_file():
            raise TimeoutError(f"sim did not become ready for {tag}")
        res = _drive_and_wait_via_container(image, slot)
        if res:
            first_person_move = res.get("first_move")
            last_sim_s = float(res.get("last_sim_s", 0.0))
    finally:
        sim_proc.terminate()
        try:
            sim_proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            sim_proc.kill()
            sim_proc.wait(timeout=5)

    log_txt = log_file.read_text(encoding="utf-8", errors="replace") if log_file.is_file() else ""
    m_trig = TRIGGER_LINE_RE.search(log_txt)
    m_step = FIRST_STEP_RE.search(log_txt)
    return {
        "tag": tag,
        "mode": mode,
        "speed": speed,
        "seed": seed,
        "trigger_log": (
            {"sim_s": float(m_trig.group("t")), "robot_x": float(m_trig.group("rx")), "robot_y": float(m_trig.group("ry"))}
            if m_trig
            else None
        ),
        "first_step_log": (
            {"sim_s": float(m_step.group("t")), "robot_x": float(m_step.group("rx")), "robot_y": float(m_step.group("ry"))}
            if m_step
            else None
        ),
        "gt_first_move": first_person_move,
        "last_sim_s": round(last_sim_s, 3),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", required=True)
    ap.add_argument("--slot", type=int, default=0)
    ap.add_argument("--json-out", type=Path, default=None)
    args = ap.parse_args()

    with tempfile.TemporaryDirectory(prefix="verify_trig_1x_2x_") as td:
        tmp = Path(td)
        world = make_crossing_world(tmp / "crossing_mark.sdf", mark_x=1.60, cross_x=3.00)
        results = []
        for mode, spd, seed in (
            ("wall", 1.0, 42),
            ("wall", 1.0, 43),
            ("fast_forward", 2.0, 42),
            ("fast_forward", 2.0, 43),
        ):
            r = run_once(args.image, world, mode=mode, speed=spd, slot=args.slot, seed=seed, tmp=tmp)
            results.append(r)
            print(json.dumps(r))

    trig_xs = [r["trigger_log"]["robot_x"] for r in results if r["trigger_log"]]
    step_xs = [r["first_step_log"]["robot_x"] for r in results if r["first_step_log"]]
    if len(trig_xs) != 4 or len(step_xs) != 4:
        print("FAIL: trigger did not latch in all 4 runs", file=sys.stderr)
        return 1
    spread_trig_mm = (max(trig_xs) - min(trig_xs)) * 1000.0
    spread_step_mm = (max(step_xs) - min(step_xs)) * 1000.0
    max_err_mm = max(abs(x - 1.60) for x in trig_xs) * 1000.0
    summary = {
        "mark_x_m": 1.60,
        "cross_x_m": 3.00,
        "lead_m": 1.40,
        "robot_speed_mps": 0.5,
        "one_step_m": 0.0005,
        "trig_robot_x_m": trig_xs,
        "first_step_robot_x_m": step_xs,
        "spread_trig_mm": round(spread_trig_mm, 4),
        "spread_first_step_mm": round(spread_step_mm, 4),
        "max_err_from_mark_mm": round(max_err_mm, 4),
        "pass": (spread_trig_mm <= 0.6 and spread_step_mm <= 0.6 and max_err_mm <= 0.6),
        "runs": results,
    }
    print("SUMMARY:", json.dumps(summary, indent=2))
    if args.json_out:
        args.json_out.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return 0 if summary["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
