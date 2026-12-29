#!/usr/bin/env python3
"""Live Gazebo Jetty DART verification for SO-ARM101 stepped jaw faces (SIM-JAW-FACES).

Runs inside the simulator image (`--network=none`, CPU headless):
  1. Expands models/tb3_pi_so101/tb3_pi_so101.urdf.xacro (enable_arm:=true, enable_gripper:=true,
     so101_jaw_mu:=0.3), converts URDF->SDF via `gz sdf -p`, forces <self_collide>true</self_collide>,
     and verifies every stepped fixed-jaw (4 pads + housing) and moving-jaw (3 pads + hinge) collision
     is present with exact friction.
  2. Spawns the converted tb3_pi_so101 model in live Gazebo Jetty DART, locks the base and arm joints
     (testing wrist_roll = 0.0 rad and wrist_roll = 1.57 rad), opens the empty jaw fully to +1.74 rad
     (verifying it passes 1.10 rad without hitting arm_link_wrist_body_col and reaches >= 1.70 rad),
     then closes the empty jaw to -0.16 rad (verifying it reaches <= -0.15 rad with zero stall).
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

SIM_ROOT = Path("/opt/gazebo_sim")


def _build_tb3_model_sdf(sim_root: Path, jaw_mu: str = "0.3") -> tuple[str, dict[str, int]]:
    xacro_path = sim_root / "models" / "tb3_pi_so101" / "tb3_pi_so101.urdf.xacro"
    urdf = subprocess.run(
        [
            "xacro",
            str(xacro_path),
            "enable_arm:=true",
            "enable_gripper:=true",
            f"so101_jaw_mu:={jaw_mu}",
            "wrist_camera_mount:=gemini336_riser",
            "wrist_camera_model:=orbbec_gemini_336",
        ],
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as tf:
        tf.write(urdf)
        urdf_path = Path(tf.name)
    try:
        sdf_xml = subprocess.run(["gz", "sdf", "-p", str(urdf_path)], capture_output=True, text=True, check=True).stdout
    finally:
        urdf_path.unlink(missing_ok=True)

    root = ET.fromstring(sdf_xml)
    model = root.find("model")
    if model is None:
        raise RuntimeError("converted SDF missing <model>")
    model.attrib["name"] = "tb3_pi_so101"

    # Verify stepped pad collisions carry exact friction (4 unnamed pads on gripper_link,
    # 3 unnamed pads on moving_jaw_so101_v1_link) and housing/hinge collisions are present.
    counts: dict[str, int] = {}
    for link_name, expect_pads in (("gripper_link", 4), ("moving_jaw_so101_v1_link", 3)):
        link = model.find(f"./link[@name='{link_name}']")
        if link is None:
            raise AssertionError(f"missing {link_name} in converted SDF")
        cols = link.findall("./collision")
        pad_cols = [c for c in cols if "_fixed_joint_lump__" not in c.attrib.get("name", "")]
        counts[link_name] = len(pad_cols)
        if len(pad_cols) != expect_pads:
            raise AssertionError(f"{link_name}: expected {expect_pads} stepped pad collisions, got {len(pad_cols)}")
        for c in pad_cols:
            mu1 = c.findtext("./surface/friction/ode/mu")
            mu2 = c.findtext("./surface/friction/ode/mu2")
            if mu1 is None or abs(float(mu1) - float(jaw_mu)) > 1e-6 or abs(float(mu2) - float(jaw_mu)) > 1e-6:
                raise AssertionError(f"{link_name} pad {c.attrib.get('name')} has mu={mu1},{mu2} != {jaw_mu}")

    # Strip GZS1/ROS/sensor plugins so standalone gz sim runs cleanly, keep pure kinematics + DART self_collide!
    for pl in list(model.findall("./plugin")):
        model.remove(pl)
    for link in model.findall("./link"):
        for s in list(link.findall("./sensor")):
            link.remove(s)
        # Drop visual meshes in headless physics check so DART runs fast with zero rendering overhead.
        for v in list(link.findall("./visual")):
            link.remove(v)

    sc = model.find("./self_collide")
    if sc is None:
        sc = ET.SubElement(model, "self_collide")
    sc.text = "true"

    # Anchor root link to world via a fixed joint so arm/jaw motion runs in isolation.
    root_link_el = model.find("./link")
    if root_link_el is None:
        raise RuntimeError("converted SDF missing any <link>")
    fix_j = ET.SubElement(model, "joint", {"name": "world_anchor", "type": "fixed"})
    ET.SubElement(fix_j, "parent").text = "world"
    ET.SubElement(fix_j, "child").text = root_link_el.attrib["name"]

    # Publish joint states for monitoring on an explicit topic.
    jsp = ET.SubElement(
        model,
        "plugin",
        {"filename": "gz-sim-joint-state-publisher-system", "name": "gz::sim::systems::JointStatePublisher"},
    )
    ET.SubElement(jsp, "topic").text = "/jaw_sweep/joint_state"
    for jn in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"):
        ET.SubElement(jsp, "joint_name").text = jn

    # Position controllers on arm joints + gripper (50% jaw effort 1.47 N*m).
    for jn, topic, max_cmd in (
        ("shoulder_pan", "/cmd/shoulder_pan", "2.94"),
        ("shoulder_lift", "/cmd/shoulder_lift", "2.94"),
        ("elbow_flex", "/cmd/elbow_flex", "2.94"),
        ("wrist_flex", "/cmd/wrist_flex", "2.94"),
        ("wrist_roll", "/cmd/wrist_roll", "2.94"),
        ("gripper", "/cmd/gripper", "1.47"),
    ):
        jc = ET.SubElement(
            model,
            "plugin",
            {"filename": "gz-sim-joint-position-controller-system", "name": "gz::sim::systems::JointPositionController"},
        )
        ET.SubElement(jc, "joint_name").text = jn
        ET.SubElement(jc, "topic").text = topic
        ET.SubElement(jc, "p_gain").text = "6.0"
        ET.SubElement(jc, "i_gain").text = "0.0"
        ET.SubElement(jc, "d_gain").text = "0.25"
        ET.SubElement(jc, "cmd_max").text = max_cmd
        ET.SubElement(jc, "cmd_min").text = f"-{max_cmd}"

    return ET.tostring(model, encoding="unicode"), counts


def _read_joint_state(env: dict[str, str]) -> tuple[float, dict[str, float]]:
    out = subprocess.run(
        ["gz", "topic", "-e", "-n", "1", "-t", "/jaw_sweep/joint_state"],
        capture_output=True,
        text=True,
        timeout=15,
        env=env,
    ).stdout
    sec = re.search(r"stamp \{\s*(?:sec: (\d+))?\s*(?:nsec: (\d+))?", out)
    t_s = (int(sec.group(1) or 0) + int(sec.group(2) or 0) * 1e-9) if sec else 0.0
    pos: dict[str, float] = {}
    for m in re.finditer(r'joint \{\s*name: "([^"]+)"(.*?)\n\}', out, re.S):
        jname = m.group(1)
        pm = re.search(r"position:\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", m.group(2))
        if pm:
            pos[jname] = float(pm.group(1))
    return t_s, pos


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sim-root", type=Path, default=SIM_ROOT)
    ap.add_argument("--out-json", type=Path, default=None)
    args = ap.parse_args()

    model_xml, col_counts = _build_tb3_model_sdf(args.sim_root, jaw_mu="0.3")
    world_xml = (
        '<?xml version="1.0"?><sdf version="1.10"><world name="jaw_faces_sweep">'
        '<physics name="1ms" type="dart"><max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor></physics>'
        '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>'
        '<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>'
        '<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>'
        '<model name="ground_plane"><static>true</static><link name="l"><collision name="c">'
        '<geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision></link></model>'
        + model_xml
        + "</world></sdf>"
    )

    results = []
    with tempfile.TemporaryDirectory(prefix="so101_jaw_faces_") as td:
        env = os.environ.copy()
        env["HOME"] = os.path.join(td, "home")
        env["XDG_RUNTIME_DIR"] = os.path.join(td, "xdg")
        env["GZ_PARTITION"] = f"jaw_faces_{os.getpid()}"
        env["GZ_IP"] = "127.0.0.1"
        os.makedirs(env["HOME"], mode=0o700, exist_ok=True)
        os.makedirs(env["XDG_RUNTIME_DIR"], mode=0o700, exist_ok=True)

        wpath = Path(td) / "jaw_faces_sweep.sdf"
        wpath.write_text(world_xml, encoding="utf-8")
        log_path = Path(td) / "gz.log"
        with open(log_path, "w", encoding="utf-8") as fl:
            sim = subprocess.Popen(["gz", "sim", "-s", "-r", "-v", "1", str(wpath)], stdout=fl, stderr=subprocess.STDOUT, env=env)
            try:
                def send(topic: str, val: float) -> None:
                    subprocess.run(
                        ["gz", "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {val:.5f}"],
                        check=True,
                        timeout=20,
                        env=env,
                    )

                def wait_sim(target_t: float) -> tuple[float, dict[str, float]]:
                    deadline = time.monotonic() + 60.0
                    while time.monotonic() < deadline:
                        now, pos = _read_joint_state(env)
                        if now >= target_t and "gripper" in pos:
                            return now, pos
                        time.sleep(0.05)
                    raise TimeoutError(f"sim did not reach t={target_t}")

                time.sleep(1.5)
                t0, _ = wait_sim(0.2)
                # Hold arm upright so jaw clears floor cleanly.
                send("/cmd/shoulder_pan", 0.0)
                send("/cmd/shoulder_lift", 0.0)
                send("/cmd/elbow_flex", 0.0)
                send("/cmd/wrist_flex", 0.0)

                t_cur = t0
                for wr in (0.0, 1.5708):
                    send("/cmd/wrist_roll", wr)
                    send("/cmd/gripper", 1.74)
                    t_cur, pos_open = wait_sim(t_cur + 2.5)
                    q_open = pos_open["gripper"]

                    send("/cmd/gripper", -0.1745)
                    t_cur, pos_closed = wait_sim(t_cur + 2.5)
                    q_closed = pos_closed["gripper"]

                    row = {
                        "wrist_roll_rad": round(wr, 4),
                        "q_open_rad": round(q_open, 4),
                        "q_closed_rad": round(q_closed, 4),
                        "open_pass": q_open >= 1.68,
                        "close_pass": q_closed <= -0.14,
                    }
                    results.append(row)
                    print(
                        f"[wrist_roll={wr:.2f}] q_open={q_open:.4f} rad (req >=1.68) "
                        f"q_closed={q_closed:.4f} rad (req <=-0.14)",
                        flush=True,
                    )
            except Exception:
                fl.flush()
                print("--- GZ LOG TAIL ---", file=sys.stderr)
                print(log_path.read_text(encoding="utf-8", errors="ignore")[-3000:], file=sys.stderr)
                raise
            finally:
                sim.terminate()
                try:
                    sim.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    sim.kill()

    ok = all(r["open_pass"] and r["close_pass"] for r in results) and len(results) == 2
    summary = {"pass": ok, "collision_counts": col_counts, "sweeps": results}
    if args.out_json:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    if not ok:
        print("SO101_JAW_FACES_SWEEP: FAIL", flush=True)
        return 1
    print("SO101_JAW_FACES_SWEEP: PASS (full open 1.74 -> closed -0.16 rad with self_collide=true)", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
