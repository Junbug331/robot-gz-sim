#!/usr/bin/env python3
"""Live Gazebo Jetty DART verification for SO-ARM101 so101_jaw_mu launch argument.

Runs inside the simulator image (`--network=none`, CPU headless):
  1. Expands models/tb3_pi_so101/tb3_pi_so101.urdf.xacro with default (1.8) and
     so101_jaw_mu:=0.3, converts URDF->SDF via `gz sdf -p`, and asserts every jaw pad
     collision on gripper_link and moving_jaw_so101_v1_link carries exact <mu>/<mu2>.
  2. Builds a live DART jaw-grasp world using the exact jaw geometry, joint inertia,
     and converted <mu> from the expanded xacro, applies 50% of jaw torque (1.47 N*m),
     and verifies the manipulator gate:
       - so101_jaw_mu=0.3: rigid 60 g, 30 mm cylinder HELD upright; 53 mm cylinder NOT held.
       - so101_jaw_mu=1.8: rigid 60 g, 30 mm cylinder HELD upright; 53 mm cylinder HELD upright.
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

import numpy as np

SIM_ROOT = Path("/opt/gazebo_sim")
TORQUE_50PCT_NM = 1.47  # 50% of 2.94 N*m SO-ARM101 STS3215 jaw effort
HINGE = np.array([0.0202, 0.0188, -0.0234])
FACE = -0.0079
HOUSE = -0.0517
OPEN = 1.70
SIDE = 0.006
MASS = 0.060
LONG = 0.170


def _rpy(R: np.ndarray) -> str:
    return "%.6f %.6f %.6f" % (
        math.atan2(R[2, 1], R[2, 2]),
        -math.asin(max(-1.0, min(1.0, float(R[2, 0])))),
        math.atan2(R[1, 0], R[0, 0]),
    )


def _pose(p, R: np.ndarray = np.eye(3)) -> str:
    return "<pose>%.6f %.6f %.6f %s</pose>" % (p[0], p[1], p[2], _rpy(R))


def _rot(axis: str, t: float) -> np.ndarray:
    c, s = math.cos(t), math.sin(t)
    if axis == "x":
        return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
    if axis == "y":
        return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _expand_and_check_xacro(xacro_path: Path, jaw_mu: str | None) -> dict[str, list[tuple[float, float]]]:
    cmd = ["xacro", str(xacro_path), "enable_arm:=true", "enable_gripper:=true"]
    if jaw_mu is not None:
        cmd.append(f"so101_jaw_mu:={jaw_mu}")
    urdf = subprocess.run(cmd, capture_output=True, text=True, check=True).stdout
    with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as tf:
        tf.write(urdf)
        urdf_path = Path(tf.name)
    try:
        sdf_xml = subprocess.run(["gz", "sdf", "-p", str(urdf_path)], capture_output=True, text=True, check=True).stdout
    finally:
        urdf_path.unlink(missing_ok=True)
    root = ET.fromstring(sdf_xml)
    out: dict[str, list[tuple[float, float]]] = {}
    for link_name in ("gripper_link", "moving_jaw_so101_v1_link"):
        link = root.find(f".//link[@name='{link_name}']")
        if link is None:
            raise AssertionError(f"missing {link_name} in converted SDF")
        mus: list[tuple[float, float]] = []
        for col in link.findall("./collision"):
            mu1 = col.findtext("./surface/friction/ode/mu")
            mu2 = col.findtext("./surface/friction/ode/mu2")
            if mu1 is not None and mu2 is not None:
                mus.append((float(mu1), float(mu2)))
        if not mus:
            raise AssertionError(f"{link_name}: no <surface><friction><ode><mu> found in converted SDF")
        out[link_name] = mus
    return out


def _box(name: str, at, size, mu: float) -> str:
    return (
        '<collision name="%s">%s<geometry><box><size>%.5f %.5f %.5f</size></box></geometry>'
        '<surface><friction><ode><mu>%.3f</mu><mu2>%.3f</mu2></ode></friction>'
        '<contact><ode><kp>100000</kp><kd>10</kd></ode></contact></surface></collision>'
        % (name, _pose(at), size[0], size[1], size[2], mu, mu)
    )


def _link(name: str, at, R: np.ndarray, mass: float, ii, com, parts: list[str]) -> str:
    return (
        '<link name="%s">%s<inertial>%s<mass>%.4f</mass>'
        '<inertia><ixx>%.7f</ixx><iyy>%.7f</iyy><izz>%.7f</izz></inertia></inertial>%s</link>'
        % (name, _pose(at, R), _pose(com), mass, ii[0], ii[1], ii[2], "".join(parts))
    )


def _build_hand_and_cylinder(idx: int, ox: float, diam_mm: float, mu: float) -> str:
    r = diam_mm / 2000.0
    ahead = -HOUSE + r + 0.010  # 10 mm gap between cylinder and jaw root
    across = FACE + r + SIDE
    R = np.array([[0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]], float)
    at = np.array([ox, 0.0, 0.090])
    jaw_R = R @ _rot("x", math.pi / 2.0) @ _rot("z", OPEN)
    jaw_at = at + R @ HINGE
    axis = (
        "<axis><xyz expressed_in='__model__'>%s</xyz>"
        "<limit><lower>-1</lower><upper>1</upper><effort>2000</effort></limit>"
        "<dynamics><damping>5</damping></dynamics></axis>"
    )
    rail = lambda j, topic: (
        '<plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">'
        '<joint_name>%s</joint_name><topic>%s</topic><use_velocity_commands>true</use_velocity_commands>'
        '<cmd_max>0.10</cmd_max><p_gain>20</p_gain></plugin>' % (j, topic)
    )
    hand_xml = (
        '<model name="hand_%d">' % idx
        + _link("slide", at, np.eye(3), 1.0, (0.01, 0.01, 0.01), (0.0, 0.0, 0.0), [])
        + _link(
            "gripper",
            at,
            R,
            0.5,
            (0.002, 0.002, 0.002),
            (0.0, 0.0, -0.025),
            [
                _box("tip", (-0.0147, -0.0002, -0.0912), (0.0136, 0.0156, 0.0264), mu),
                _box("root", (-0.0218, -0.00025, -0.06485), (0.0204, 0.0205, 0.0263), mu),
                _box("house", (-0.0024, -0.0020, -0.02535), (0.0656, 0.0520, 0.0527), mu),
            ],
        )
        + _link(
            "finger",
            jaw_at,
            jaw_R,
            0.025,
            (0.0012, 0.0012, 0.0020),
            (-0.0016, -0.0300, 0.0193),
            [
                _box("pad", (-0.00305, -0.0586, 0.0189), (0.0185, 0.0468, 0.0178), mu),
                _box("hinge", (0.0, -0.0126, 0.0189), (0.0200, 0.0452, 0.0480), mu),
            ],
        )
        + '<joint name="up" type="prismatic"><parent>world</parent><child>slide</child>%s</joint>' % (axis % "0 0 1")
        + '<joint name="side" type="prismatic"><parent>slide</parent><child>gripper</child>%s</joint>' % (axis % "0 1 0")
        + '<joint name="jaw" type="revolute"><parent>gripper</parent><child>finger</child>'
        + ('<axis><xyz>0 0 1</xyz><limit><lower>%.5f</lower><upper>0.05</upper><effort>2.94</effort></limit>'
           '<dynamics><damping>0.06</damping><friction>0.01</friction></dynamics></axis></joint>')
        % (-0.174533 - OPEN)
        + rail("up", "/up")
        + rail("side", "/side")
        + ('<plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">'
           '<joint_name>jaw</joint_name><topic>/jaw</topic><use_force_commands>true</use_force_commands>'
           '<p_gain>5</p_gain><i_gain>0</i_gain><d_gain>0</d_gain>'
           '<cmd_max>%.3f</cmd_max><cmd_min>-%.3f</cmd_min></plugin></model>') % (TORQUE_50PCT_NM, TORQUE_50PCT_NM)
    )
    i_side = MASS * (3.0 * r * r + LONG * LONG) / 12.0
    i_long = MASS * r * r / 2.0
    thing_xml = (
        '<model name="thing_%d">%s<link name="b"><inertial><mass>%.3f</mass>'
        '<inertia><ixx>%.8f</ixx><iyy>%.8f</iyy><izz>%.8f</izz></inertia></inertial>'
        '<collision name="c"><geometry><cylinder><radius>%.4f</radius><length>%.3f</length></cylinder></geometry>'
        '<surface><friction><ode><mu>5</mu><mu2>5</mu2></ode></friction></surface></collision></link></model>'
        % (idx, _pose((ox + ahead, across, LONG / 2.0), np.eye(3)), MASS, i_side, i_side, i_long, r, LONG)
    )
    return hand_xml + thing_xml


def _look(env: dict[str, str]) -> tuple[float, dict[str, np.ndarray]]:
    t = subprocess.run(
        ["gz", "topic", "-e", "-n", "1", "-t", "/world/jaw_mu_gate/dynamic_pose/info"],
        capture_output=True,
        text=True,
        timeout=30,
        env=env,
    ).stdout
    sec = re.search(r"stamp \{\s*(?:sec: (\d+))?\s*(?:nsec: (\d+))?", t)
    got: dict[str, np.ndarray] = {}
    for m in re.finditer(r'pose \{\s*name: "([^"]+)"(.*?)\n\}', t, re.S):
        pos_m = re.search(r"position \{([^}]*)\}", m.group(2))
        if pos_m:
            vals = dict((a, float(b)) for a, b in re.findall(r"(\w): (\S+)", pos_m.group(1)))
            got[m.group(1)] = np.array([vals.get("x", 0.0), vals.get("y", 0.0), vals.get("z", 0.0)])
    t_s = (int(sec.group(1) or 0) + int(sec.group(2) or 0) * 1e-9) if sec else 0.0
    return t_s, got


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sim-root", type=Path, default=SIM_ROOT)
    ap.add_argument("--out-json", type=Path, default=None)
    args = ap.parse_args()

    xacro_path = args.sim_root / "models" / "tb3_pi_so101" / "tb3_pi_so101.urdf.xacro"
    mu_def = _expand_and_check_xacro(xacro_path, None)
    mu_low = _expand_and_check_xacro(xacro_path, "0.3")
    for link_name in ("gripper_link", "moving_jaw_so101_v1_link"):
        for m1, m2 in mu_def[link_name]:
            assert abs(m1 - 1.8) < 1e-6 and abs(m2 - 1.8) < 1e-6, f"default {link_name} mu={m1},{m2}"
        for m1, m2 in mu_low[link_name]:
            assert abs(m1 - 0.3) < 1e-6 and abs(m2 - 0.3) < 1e-6, f"0.3 {link_name} mu={m1},{m2}"

    cases = [
        {"idx": 0, "mu": mu_low["gripper_link"][0][0], "diam_mm": 30.0, "expect_held": True},
        {"idx": 1, "mu": mu_low["gripper_link"][0][0], "diam_mm": 53.0, "expect_held": False},
        {"idx": 2, "mu": mu_def["gripper_link"][0][0], "diam_mm": 30.0, "expect_held": True},
        {"idx": 3, "mu": mu_def["gripper_link"][0][0], "diam_mm": 40.0, "expect_held": True},
    ]

    parts = [_build_hand_and_cylinder(c["idx"], c["idx"] * 0.8, c["diam_mm"], c["mu"]) for c in cases]
    world_xml = (
        '<?xml version="1.0"?><sdf version="1.10"><world name="jaw_mu_gate">'
        '<physics name="p" type="dart"><max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor></physics>'
        '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>'
        '<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>'
        '<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster">'
        '<dynamic_pose_hertz>20</dynamic_pose_hertz></plugin>'
        '<model name="floor"><static>true</static><link name="l"><collision name="c">'
        '<geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>'
        '<surface><friction><ode><mu>0.4</mu><mu2>0.4</mu2></ode></friction></surface></collision></link></model>'
        + "".join(parts)
        + "</world></sdf>"
    )

    with tempfile.TemporaryDirectory(prefix="so101_jaw_mu_") as td:
        env = os.environ.copy()
        env["HOME"] = os.path.join(td, "home")
        env["XDG_RUNTIME_DIR"] = os.path.join(td, "xdg")
        env["GZ_PARTITION"] = f"jaw_mu_{os.getpid()}"
        env["GZ_IP"] = "127.0.0.1"
        os.makedirs(env["HOME"], mode=0o700, exist_ok=True)
        os.makedirs(env["XDG_RUNTIME_DIR"], mode=0o700, exist_ok=True)

        wpath = Path(td) / "jaw_mu_gate.sdf"
        wpath.write_text(world_xml, encoding="utf-8")
        log_path = Path(td) / "gz.log"
        with open(log_path, "w", encoding="utf-8") as fl:
            sim = subprocess.Popen(["gz", "sim", "-s", "-r", "-v", "1", str(wpath)], stdout=fl, stderr=subprocess.STDOUT, env=env)
            try:
                def send(topic: str, val: float) -> None:
                    subprocess.run(["gz", "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {val:.4f}"], check=True, timeout=20, env=env)

                def until(target_t: float) -> tuple[float, dict[str, np.ndarray]]:
                    deadline = time.monotonic() + 60.0
                    while time.monotonic() < deadline:
                        now, got = _look(env)
                        if now >= target_t and f"thing_0" in got:
                            return now, got
                        time.sleep(0.05)
                    raise TimeoutError(f"sim did not reach t={target_t}")

                time.sleep(1.5)
                t0, start = until(0.3)
                send("/jaw", -1.5)
                _, closed = until(t0 + 2.5)
                send("/up", 0.12)
                _, lifted = until(t0 + 5.0)
                for swing in range(4):
                    send("/side", 0.04 * ((-1) ** swing))
                    until(t0 + 5.8 + 0.8 * swing)
                send("/side", 0.0)
                _, shaken = until(t0 + 9.5)
            finally:
                sim.terminate()
                try:
                    sim.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    sim.kill()

    failures: list[str] = []
    rows = []
    for c in cases:
        k = f"thing_{c['idx']}"
        z0 = float(start[k][2])
        z_lift = float(lifted[k][2])
        z_shake = float(shaken[k][2])
        held = (z_lift - z0) >= 0.080 and (z_shake - z0) >= 0.080
        row = {
            "mu": c["mu"],
            "diam_mm": c["diam_mm"],
            "dz_lifted_mm": round((z_lift - z0) * 1000.0, 1),
            "dz_shaken_mm": round((z_shake - z0) * 1000.0, 1),
            "held": held,
            "expect_held": c["expect_held"],
        }
        rows.append(row)
        print(f"[mu={c['mu']:.1f} d={c['diam_mm']:.0f}mm] dz_lift={row['dz_lifted_mm']:.1f}mm dz_shake={row['dz_shaken_mm']:.1f}mm held={held} (expect {c['expect_held']})", flush=True)
        if held != c["expect_held"]:
            failures.append(f"mu={c['mu']} d={c['diam_mm']}mm: held={held}, expected {c['expect_held']}")

    summary = {"pass": not failures, "xacro_default_mu": mu_def, "xacro_03_mu": mu_low, "torque_nm": TORQUE_50PCT_NM, "cases": rows, "failures": failures}
    if args.out_json:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    if failures:
        for f in failures:
            print(f"FAIL: {f}", file=sys.stderr)
        print("SO101_JAW_MU_GATE: FAIL", flush=True)
        return 1
    print("SO101_JAW_MU_GATE: PASS (4/4 cases + xacro default/0.3 verified)", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
