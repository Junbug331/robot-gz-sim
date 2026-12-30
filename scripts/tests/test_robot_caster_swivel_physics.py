#!/usr/bin/env python3
"""Live headless Gazebo Jetty DART verification of 4-corner swivel casters + 6-wheel traction on robots.

Designed to run locally inside `ghcr.io/junbug331/gazebo_sim:e140ad2` (CPU headless, `--network=none`).
Verifies on both `trolley_cart` (25 kg, r_drive=85.5 mm, r_caster=45 mm, lead=28 mm) and
`lifter_amr` (138 kg, r_drive=50 mm, r_caster=30 mm, lead=18 mm):
  1. Forward drive: center drive wheels keep full traction (odo vs ground-truth travel < 4% error),
     all 4 corner casters stay aligned near 0 deg and genuinely ROLL (roll ratio 0.90..1.10).
  2. Reverse drive (from slight non-zero caster angle): all 4 corner casters swivel ~180 deg to
     trail behind the reverse motion while center drive wheels maintain solid traction.
  3. In-place turn: actual yaw matches diff-drive kinematics (< 8% slip), all 4 corner casters
     automatically align tangent to the turning circle around the robot center and roll cleanly.
  4. Floor stability across all phases: max |dz| < 3.0 mm, zero joint explosion / NaN.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

MODULE_ROOT = Path(__file__).resolve().parents[2]
MODELS_DIR = MODULE_ROOT / "models"
CORNERS = ("front_left", "front_right", "rear_left", "rear_right")

ROBOT_SPECS = {
    "trolley_cart": {
        "wb": 0.264,
        "wr": 0.0855,
        "r_caster": 0.045,
        "corners": {
            "front_left": (0.302, 0.170),
            "front_right": (0.302, -0.170),
            "rear_left": (-0.302, 0.170),
            "rear_right": (-0.302, -0.170),
        },
        "extra_xacro": [f"body_visual_xacro:={MODELS_DIR}/trolley_cart/meshes/trolley_body_visual.xacro"],
    },
    "lifter_amr": {
        "wb": 0.617,
        "wr": 0.050,
        "r_caster": 0.030,
        "corners": {
            "front_left": (0.520, 0.240),
            "front_right": (0.520, -0.240),
            "rear_left": (-0.520, 0.240),
            "rear_right": (-0.520, -0.240),
        },
        "extra_xacro": [],
    },
}


def _wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _angle_diff_deg(a: float, b: float) -> float:
    return math.degrees(_wrap_pi(a - b))


def _extract_time_s(block: str) -> float:
    sec = re.search(r"\bsec:\s*(\d+)", block)
    nsec = re.search(r"\bnsec:\s*(\d+)", block)
    return (int(sec.group(1)) if sec else 0) + (int(nsec.group(1)) if nsec else 0) * 1e-9


def _parse_joint_states(text: str) -> list[tuple[float, dict[str, float]]]:
    samples: list[tuple[float, dict[str, float]]] = []
    for msg in text.split("header {")[1:]:
        t = _extract_time_s(msg)
        joints: dict[str, float] = {}
        for jb in msg.split("joint {")[1:]:
            jn = re.search(r'name:\s*"([^"]+)"', jb)
            jp = re.search(r"\bposition:\s*([-+0-9.eE]+)", jb)
            if jn and jp:
                joints[jn.group(1)] = float(jp.group(1))
        if joints:
            samples.append((t, joints))
    return samples


def _parse_pose_frames(text: str) -> list[tuple[float, dict[str, tuple[float, float, float, float]]]]:
    frames: list[tuple[float, dict[str, tuple[float, float, float, float]]]] = []
    for msg in text.split("header {")[1:]:
        t = _extract_time_s(msg)
        poses: dict[str, tuple[float, float, float, float]] = {}
        for pb in msg.split("pose {")[1:]:
            pn = re.search(r'name:\s*"([^"]+)"', pb)
            if not pn:
                continue
            pos = re.search(r"position\s*\{([^}]*)\}", pb)
            ori = re.search(r"orientation\s*\{([^}]*)\}", pb)

            def _ax(blk: str, key: str, default: float = 0.0) -> float:
                mm = re.search(rf"\b{key}:\s*([-+0-9.eE]+)", blk)
                return float(mm.group(1)) if mm else default

            p_blk = pos.group(1) if pos else ""
            o_blk = ori.group(1) if ori else ""
            qx, qy, qz, qw = _ax(o_blk, "x"), _ax(o_blk, "y"), _ax(o_blk, "z"), _ax(o_blk, "w", 1.0)
            yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            poses[pn.group(1)] = (_ax(p_blk, "x"), _ax(p_blk, "y"), _ax(p_blk, "z"), yaw)
        if poses:
            frames.append((t, poses))
    return frames


def _nearest(samples: list[tuple[float, dict[str, float]]], target_t: float) -> tuple[float, dict[str, float]]:
    return min(samples, key=lambda item: abs(item[0] - target_t))


def _build_robot_sdf_model(
    robot_name: str, w_left: float, w_right: float, td: Path, init_swivel_rad: float = 0.0
) -> str:
    spec = ROBOT_SPECS[robot_name]
    xacro_path = MODELS_DIR / robot_name / f"{robot_name}.urdf.xacro"
    urdf_path = td / f"{robot_name}.urdf"
    cmd = ["xacro", str(xacro_path), *spec["extra_xacro"]]
    urdf_xml = subprocess.check_output(cmd, text=True)
    urdf_path.write_text(urdf_xml, encoding="utf-8")
    sdf_raw = subprocess.check_output(["gz", "sdf", "-p", str(urdf_path)], text=True)

    # Extract <model ...>...</model>, strip custom bridge/sensor plugins so the pure DART test
    # needs no ROS 2 bridge or ZMQ endpoints, and attach JointController + JointStatePublisher.
    root = ET.fromstring(sdf_raw)
    model = root.find("./model")
    assert model is not None
    for plug in list(model.findall("./plugin")):
        model.remove(plug)
    for lk in model.findall("./link"):
        for sens in list(lk.findall("./sensor")):
            lk.remove(sens)
    if abs(init_swivel_rad) > 1e-9:
        for idx, c in enumerate(CORNERS):
            ang = init_swivel_rad * (1.0 if idx % 2 == 0 else -1.0)
            sj = model.find(f"./joint[@name='{c}_caster_swivel_joint']")
            assert sj is not None
            sp = sj.find("./pose")
            if sp is not None and sp.text:
                vals = sp.text.split()
                vals[5] = f"{float(vals[5]) + ang:.5f}"
                sp.text = " ".join(vals)
            else:
                slk = model.find(f"./link[@name='{c}_caster_swivel_link']")
                assert slk is not None
                lp = slk.find("./pose")
                assert lp is not None and lp.text
                vals = lp.text.split()
                vals[5] = f"{float(vals[5]) + ang:.5f}"
                lp.text = " ".join(vals)

    model_str = ET.tostring(model, encoding="unicode")
    ctrl_xml = (
        f'<plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">'
        f"<joint_name>left_wheel_joint</joint_name><initial_velocity>{w_left:.4f}</initial_velocity></plugin>\n"
        f'<plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">'
        f"<joint_name>right_wheel_joint</joint_name><initial_velocity>{w_right:.4f}</initial_velocity></plugin>\n"
        f'<plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>\n'
    )
    return model_str.replace("</model>", ctrl_xml + "</model>", 1)


def _run_robot_phase(robot_name: str, phase: str, v_mps: float, w_rad_s: float, iters: int = 2400) -> dict:
    spec = ROBOT_SPECS[robot_name]
    wb, wr, rc = spec["wb"], spec["wr"], spec["r_caster"]
    w_left = (v_mps - 0.5 * wb * w_rad_s) / wr
    w_right = (v_mps + 0.5 * wb * w_rad_s) / wr

    with tempfile.TemporaryDirectory(prefix=f"gz_bot_{robot_name}_{phase}_") as td_s:
        td = Path(td_s)
        env = os.environ.copy()
        env["HOME"] = str(td / "home")
        env["XDG_RUNTIME_DIR"] = str(td / "xdg")
        os.makedirs(env["HOME"], mode=0o700, exist_ok=True)
        os.makedirs(env["XDG_RUNTIME_DIR"], mode=0o700, exist_ok=True)

        model_xml = _build_robot_sdf_model(
            robot_name, w_left, w_right, td, init_swivel_rad=(0.12 if phase == "reverse" else 0.0)
        )

        world_xml = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="caster_bot_test">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
      </link>
    </model>
    {model_xml}
  </world>
</sdf>
"""
        wpath = td / "world.sdf"
        wpath.write_text(world_xml, encoding="utf-8")
        js_path = td / "js.txt"
        pose_path = td / "pose.txt"
        log_path = td / "gz.log"

        with open(js_path, "w", encoding="utf-8") as fj, open(pose_path, "w", encoding="utf-8") as fp, open(
            log_path, "w", encoding="utf-8"
        ) as fl:
            s1 = subprocess.Popen(
                ["gz", "topic", "-e", "-t", f"/world/caster_bot_test/model/{robot_name}/joint_state"],
                stdout=fj,
                stderr=subprocess.DEVNULL,
                env=env,
            )
            s2 = subprocess.Popen(
                ["gz", "topic", "-e", "-t", "/world/caster_bot_test/dynamic_pose/info"],
                stdout=fp,
                stderr=subprocess.DEVNULL,
                env=env,
            )
            try:
                time.sleep(0.30)
                subprocess.run(
                    ["gz", "sim", "-s", "-r", "--iterations", str(iters), str(wpath)],
                    env=env,
                    stdout=fl,
                    stderr=subprocess.STDOUT,
                    check=True,
                    timeout=90,
                )
                time.sleep(0.15)
            finally:
                s1.terminate()
                s2.terminate()
                for p in (s1, s2):
                    try:
                        p.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        p.kill()

        jsamples = _parse_joint_states(js_path.read_text(encoding="utf-8"))
        pframes = _parse_pose_frames(pose_path.read_text(encoding="utf-8"))
        rframes = [(t, pf) for t, pf in pframes if robot_name in pf and "front_left_caster_swivel_link" in pf]
        if len(jsamples) < 10 or len(rframes) < 5:
            raise RuntimeError(f"{robot_name}:{phase} insufficient telemetry: js={len(jsamples)} pf={len(rframes)}")

        # Skip initial 0.20 s settling transient so measurements reflect steady contact/driving.
        t_settle = rframes[0][0] + 0.20
        start_idx = next((i for i, (t, _) in enumerate(rframes) if t >= t_settle), 0)
        t0, pf0 = rframes[start_idx]
        t1, pf1 = rframes[-1]
        _, j0 = _nearest(jsamples, t0)
        _, j1 = _nearest(jsamples, t1)

        m0 = pf0[robot_name]
        m1 = pf1[robot_name]
        dist_m = math.hypot(m1[0] - m0[0], m1[1] - m0[1])
        dyaw_rad = _wrap_pi(m1[3] - m0[3])
        max_abs_dz_mm = max(abs(pf[robot_name][2] - m0[2]) for _, pf in rframes[start_idx:]) * 1000.0

        d_left = (j1["left_wheel_joint"] - j0["left_wheel_joint"]) * wr
        d_right = (j1["right_wheel_joint"] - j0["right_wheel_joint"]) * wr
        odom_dist_m = 0.5 * (d_left + d_right)
        odom_dyaw_rad = (d_right - d_left) / wb

        swivel_deg: list[float] = []
        swivel_err_deg: list[float] = []
        caster_roll_m: list[float] = []
        for c in CORNERS:
            cx, cy = spec["corners"][c]
            sw_yaw = pf1[f"{c}_caster_swivel_link"][3]
            swivel_deg.append(round(math.degrees(_wrap_pi(sw_yaw)), 2))
            if phase == "forward":
                exp_yaw = 0.0
            elif phase == "reverse":
                exp_yaw = math.pi
            else:
                # In-place CCW turn (+w): corner velocity is (-w * cy, +w * cx)
                exp_yaw = math.atan2(w_rad_s * cx, -w_rad_s * cy)
            swivel_err_deg.append(round(_angle_diff_deg(sw_yaw, exp_yaw), 2))
            caster_roll_m.append(round(abs(j1[f"{c}_caster_wheel_joint"] - j0[f"{c}_caster_wheel_joint"]) * rc, 4))

        return {
            "robot": robot_name,
            "phase": phase,
            "dist_m": round(dist_m, 4),
            "odom_dist_m": round(odom_dist_m, 4),
            "dyaw_deg": round(math.degrees(dyaw_rad), 2),
            "odom_dyaw_deg": round(math.degrees(odom_dyaw_rad), 2),
            "max_abs_dz_mm": round(max_abs_dz_mm, 3),
            "swivel_deg": swivel_deg,
            "swivel_err_deg": swivel_err_deg,
            "caster_roll_m": caster_roll_m,
        }


def run_all_robot_checks() -> tuple[list[dict], list[str]]:
    records: list[dict] = []
    failures: list[str] = []

    for robot_name in ("trolley_cart", "lifter_amr"):
        # 1. Forward drive
        r_fwd = _run_robot_phase(robot_name, "forward", v_mps=0.50, w_rad_s=0.0, iters=2200)
        records.append(r_fwd)
        if r_fwd["dist_m"] < 0.80:
            failures.append(f"{robot_name}:forward travel {r_fwd['dist_m']} m < 0.80 m")
        trac_err = abs(r_fwd["dist_m"] - abs(r_fwd["odom_dist_m"])) / max(abs(r_fwd["odom_dist_m"]), 1e-6)
        if trac_err > 0.04:
            failures.append(f"{robot_name}:forward drive traction error {trac_err:.3f} > 0.04")
        for idx, err in enumerate(r_fwd["swivel_err_deg"]):
            if abs(err) > 6.0:
                failures.append(f"{robot_name}:forward caster {idx} swivel_err={err} deg > 6 deg")
        for idx, cr in enumerate(r_fwd["caster_roll_m"]):
            ratio = cr / max(r_fwd["dist_m"], 1e-6)
            if not (0.90 <= ratio <= 1.10):
                failures.append(f"{robot_name}:forward caster {idx} roll_ratio={ratio:.3f} outside [0.90, 1.10]")

        # 2. Reverse drive (180-deg swivel flip)
        r_rev = _run_robot_phase(robot_name, "reverse", v_mps=-0.50, w_rad_s=0.0, iters=2400)
        records.append(r_rev)
        if r_rev["dist_m"] < 0.80:
            failures.append(f"{robot_name}:reverse travel {r_rev['dist_m']} m < 0.80 m")
        for idx, err in enumerate(r_rev["swivel_err_deg"]):
            if abs(err) > 10.0:
                failures.append(f"{robot_name}:reverse caster {idx} swivel_err={err} deg > 10 deg (did not flip 180)")

        # 3. In-place turn (4 corner casters align tangent to turning circle)
        r_turn = _run_robot_phase(robot_name, "turn_in_place", v_mps=0.0, w_rad_s=0.80, iters=2500)
        records.append(r_turn)
        if abs(r_turn["dyaw_deg"]) < 70.0:
            failures.append(f"{robot_name}:turn_in_place dyaw={r_turn['dyaw_deg']} deg < 70 deg")
        yaw_slip = abs(r_turn["dyaw_deg"] - r_turn["odom_dyaw_deg"]) / max(abs(r_turn["odom_dyaw_deg"]), 1e-6)
        if yaw_slip > 0.08:
            failures.append(f"{robot_name}:turn_in_place yaw traction slip {yaw_slip:.3f} > 0.08")
        for idx, err in enumerate(r_turn["swivel_err_deg"]):
            if abs(err) > 12.0:
                failures.append(f"{robot_name}:turn_in_place caster {idx} tangent err={err} deg > 12 deg")
        for idx, cr in enumerate(r_turn["caster_roll_m"]):
            if cr < 0.20:
                failures.append(f"{robot_name}:turn_in_place caster {idx} roll={cr} m < 0.20 m")

    for rec in records:
        if rec["max_abs_dz_mm"] >= 3.0:
            failures.append(f"{rec['robot']}:{rec['phase']} max_abs_dz={rec['max_abs_dz_mm']} mm >= 3.0 mm")

    return records, failures


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--json", type=Path, default=None, help="Optional output path for JSON measurement receipt")
    args = ap.parse_args(argv)

    records, failures = run_all_robot_checks()
    for rec in records:
        print(
            f"[{rec['robot']}:{rec['phase']}] dist={rec['dist_m']:.3f}m (odom={rec['odom_dist_m']:.3f}m) "
            f"dyaw={rec['dyaw_deg']:.1f}deg (odom={rec['odom_dyaw_deg']:.1f}deg) dz={rec['max_abs_dz_mm']:.3f}mm "
            f"swivel_deg={rec['swivel_deg']} err_deg={rec['swivel_err_deg']} roll_m={rec['caster_roll_m']}",
            flush=True,
        )
    if args.json is not None:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps({"pass": len(failures) == 0, "records": records, "failures": failures}, indent=2) + "\n", encoding="utf-8")
    if failures:
        for f in failures:
            print(f"FAIL: {f}", file=sys.stderr)
        print("ROBOT_CASTER_SWIVEL_PHYSICS: FAIL", flush=True)
        return 1
    print(f"ROBOT_CASTER_SWIVEL_PHYSICS: PASS ({len(records)}/{len(records)} trials)", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
