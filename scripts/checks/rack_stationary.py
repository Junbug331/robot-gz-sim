#!/usr/bin/env python3
"""Run one stationary scene sequence in a disposable private simulator."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

TARGET = "raised_target"
ZENOH = {
    "ZENOH_ROUTER_CONFIG_URI": "40db821c55650479fe2f9ce34738bbbfaa5dd93e32c337913f9d84d631a9baeb",
    "ZENOH_SESSION_CONFIG_URI": "0fb94459dbce7bc25f49229001e4c7695acea0052eb30baf8fe81bcc3aa3f921",
}


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def check_private():
    require(not os.environ.get("ZENOH_CONFIG_OVERRIDE"), "Zenoh overrides are unsupported")
    links = json.loads(subprocess.check_output(["ip", "-j", "-d", "link"], timeout=3))
    interfaces = {row["ifname"]: row for row in links}
    status = dict(line.split(":", 1) for line in Path("/proc/self/status").read_text().splitlines())
    require(os.getuid() != 0 and not int(status["CapEff"], 16) and int(status["NoNewPrivs"]) == 1,
            "Expected an unprivileged simulator")
    require(set(interfaces) in ({"lo"}, {"lo", "can2"}) and all("UP" in row["flags"] for row in links),
            "Expected private loopback with optional virtual can2")
    if "can2" in interfaces:
        require(interfaces["can2"]["linkinfo"]["info_kind"] == "vcan", "Expected virtual can2")
    require(os.environ.get("RMW_IMPLEMENTATION") == "rmw_zenoh_cpp", "Expected Zenoh")
    for key, digest in ZENOH.items():
        require(hashlib.sha256(Path(os.environ[key]).read_bytes()).hexdigest() == digest,
                "Unexpected Zenoh configuration")


def check_mounts(transforms):
    frames = transforms["base_link_T_sensor_m"]
    for sid, xyz in enumerate(((.580, -.290, .120), (-.580, .290, .120))):
        matrix = frames[f"lidar_{sid}_link"]
        require(tuple(row[3] for row in matrix[:3]) == xyz, "Unexpected scanner order or origin")


def target_xml(center_x):
    geometry = "<geometry><box><size>0.060 0.240 0.080</size></box></geometry>"
    return (f'<sdf version="1.9"><model name="{TARGET}"><static>true</static>'
            f'<pose>{center_x:.3f} 0 0.210 0 0 0</pose><link name="target">'
            f'<visual name="surface">{geometry}</visual><collision name="solid">{geometry}</collision>'
            '</link></model></sdf>')


def change_target(xml):
    from rack_depth_replay import WORLD, gz
    action, kind, request = ("create", "EntityFactory", "sdf: " + json.dumps(xml)) if xml else (
        "remove", "Entity", f'name: "{TARGET}" type: MODEL')
    reply = gz("service", "-s", WORLD + "/" + action, "--reqtype", "gz.msgs." + kind,
               "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", request)
    require("data: true" in reply, "Target change failed")


def validate(poses, rack_x, box_x):
    def near(name, expected):
        pos = poses[name]["position"]
        require(all(math.isclose(pos.get(axis, 0), value, abs_tol=.001)
                    for axis, value in zip("xyz", expected)), "Unexpected pose of " + name)

    near("lifter_amr", (0, 0, 0))
    near("rolltainer_0", (rack_x, 0, 0))
    require("lift_deck_link" in poses and (TARGET in poses) == (box_x is not None), "Unexpected scene")
    if box_x is not None:
        near(TARGET, (box_x, 0, .210))


def silence(out):
    request = "{fault_type: 'lidar_silence', magnitude: 0.0, duration_s: 4.0, sensor_id: 0}"
    start = time.monotonic_ns()
    event = dict(start_ns=start, request=request)
    (out/"attempt.json").write_text(json.dumps(event))
    try:
        call = subprocess.run(["ros2", "service", "call", "/gazebo_sim/inject_fault",
                               "gazebo_sim_bridge/srv/InjectFault", request], timeout=10,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        event.update(response=call.stdout, exit_code=call.returncode)
    except subprocess.TimeoutExpired as error:
        event.update(timeout=True, response=(error.stdout or b"").decode(errors="replace"))
        raise
    except OSError as error:
        event.update(error=str(error))
        raise
    finally:
        event.update(end_ns=time.monotonic_ns())
        (out/"event.json").write_text(json.dumps(event))
    require(call.returncode == 0 and "accepted=True" in call.stdout, "Silence request failed")


def wait_scene(now_ns, start_ns, seconds):
    deadline = time.monotonic() + 35
    last = start_ns
    while time.monotonic() < deadline:
        current = now_ns()
        require(current >= last, "Scene clock moved backwards")
        if current - start_ns >= seconds * 1e9:
            return
        last = current
        time.sleep(.25)
    raise RuntimeError("Scene time deadline")


def run(out, rear):
    from rack_depth_replay import observe, set_scene, stamp_ns
    check_private()
    out.mkdir(mode=0o700)
    transforms = subprocess.check_output([sys.executable, "-B", Path(__file__).with_name("lifter_transforms.py")],
                                         timeout=20)
    check_mounts(json.loads(transforms))
    (out/"tf.json").write_bytes(transforms)

    def snapshot(label, rack_x, box_x):
        snap = observe()
        poses = {p["name"]: p for p in snap["pose"]}
        validate(poses, rack_x, box_x)
        keys = ("lifter_amr", "rolltainer_0", "lift_deck_link", TARGET)
        row = dict(label=label, sim_ns=stamp_ns(snap), receipt_ns=snap["receipt_ns"],
                   poses={key: poses[key] for key in keys if key in poses})
        with (out/"holds.jsonl").open("a") as log:
            print(json.dumps(row), file=log)
        return row["sim_ns"]

    def scene_ns():
        return stamp_ns(observe())

    def hold(label, rack_x=1.5, box_x=None):
        time.sleep(1.5)
        first = snapshot(label + "_start", rack_x, box_x)
        time.sleep(6)
        wait_scene(scene_ns, first, 3.5)
        require(snapshot(label + "_end", rack_x, box_x) - first >= 3.5e9, "Short hold")

    hold("stock")
    if not rear:
        set_scene("parking", 1.353)
        hold("parking", 1.353)
        set_scene("restored", 1.5)
        hold("restored")
    center = -1.030 if rear else 1.030
    xml = target_xml(center)
    (out/"target.sdf").write_text(xml)
    change_target(xml)
    hold("rear" if rear else "target", box_x=center)
    change_target(None)
    hold("removed")
    if rear:
        check_private()
        snapshot("fault_request", 1.5, None)
        silence(out)
        accepted = snapshot("fault_accepted", 1.5, None)
        wait_scene(scene_ns, accepted, 5)
        hold("recovered")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=["front", "rear-loss"])
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    run(args.out, args.case == "rear-loss")
