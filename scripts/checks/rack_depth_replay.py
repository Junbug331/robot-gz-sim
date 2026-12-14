#!/usr/bin/env python3
"""Capture stock and controlled rack observations in a disposable private Gazebo world."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import time

for _bridge_dir in (
    Path("/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/scripts"),
    Path(__file__).resolve().parent.parent.parent / "ros2_ws/src/gazebo_sim_bridge/scripts",
):
    if _bridge_dir.is_dir() and str(_bridge_dir) not in sys.path:
        sys.path.insert(0, str(_bridge_dir))
from gzs1_wire import decode_header

WORLD = "/world/rolltainer_pick"
CASES = {"stock": 1.5, "parking": 1.353, "pose3": 1.349, "shift": 1.753, "absent": None}


# Face coordinates in the nominal stationary base frame. Dimensions are synthetic.
TARGETS = {"A": (.925, .129, .280), "B": (1.027, .246, .350), "C": (1.39, .38, .295),
           "visible": (1.027, .246, .210), "rear": (-1.25, -.059, .26)}
CONTROLS = {"blank": [], "far": ["C"], "thin_A": ["C", "A"], "thin_B": ["C", "B"],
            "control": ["C", "visible"], "removed": ["C"], "restored": ["C", "visible"],
            "rear": ["rear"]}


def target_change(name, add):
    x, y, z = TARGETS[name]
    size = .01 if name in ("A", "B") else .05
    obj = "sample_" + name
    geom = f"<geometry><box><size>0.002 {size} {size}</size></box></geometry>"
    xml = (f"<sdf version='1.9'><model name='{obj}'><static>true</static>"
           f"<pose>{x + math.copysign(.001, x)} {y} {z} 0 0 0</pose><link name='target'>"
           f"<visual name='vis'>{geom}</visual><collision name='col'>{geom}</collision>"
           "</link></model></sdf>")
    service, kind, request = ("create", "EntityFactory", "sdf: " + json.dumps(xml)) if add else (
        "remove", "Entity", f'name: "{obj}" type: MODEL')
    output = gz("service", "-s", WORLD + "/" + service, "--reqtype", "gz.msgs." + kind,
                "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", request)
    if "data: true" not in output:
        raise RuntimeError((obj, output))


def sample_pixels(images, matrix, sid, fx, fy, cx, cy, offset, step):
    import numpy as np

    pixels = {}
    for name, point in TARGETS.items():
        if (name == "rear") != bool(sid):
            continue
        x, y, depth = matrix[:3, :3].T @ (np.array(point) - matrix[:3, 3])
        u, v = fx*x/depth+cx, fy*y/depth+cy
        uc, vc = (round((a-offset)/step)*step+offset for a in (u, v))
        values = images[:, vc, uc].tolist() if 0 <= vc < images.shape[1] and 0 <= uc < images.shape[2] else []
        pixels[name] = dict(uv=[round(float(u), 2), round(float(v), 2)], axial_mm=round(float(depth)*1000),
                            sampled_uv=[uc, vc], values_mm=values)
    return pixels


def gz(*args):
    return subprocess.check_output(["gz", *args], text=True, timeout=7)


def observe():
    snapshot = json.loads(gz("topic", "-e", "-t", WORLD + "/pose/info", "--json-output", "-n", "1"))
    snapshot["receipt_ns"] = time.monotonic_ns()
    return snapshot


def stamp_ns(snapshot):
    stamp = snapshot["header"]["stamp"]
    return int(stamp.get("sec", 0)) * 10**9 + int(stamp.get("nsec", 0))


def set_scene(case, x):
    if case == "stock":
        return
    if x is None:
        service, kind, request = "remove", "Entity", 'name: "rolltainer_0" type: MODEL'
    else:
        service, kind = "set_pose", "Pose"
        request = ('name: "rolltainer_0" position: {x: %s y: 0 z: 0} '
                   'orientation: {z: 0.7071067811865475 w: 0.7071067811865476}') % x
    output = gz("service", "-s", WORLD + "/" + service, "--reqtype", "gz.msgs." + kind,
                "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", request)
    if "data: true" not in output:
        raise RuntimeError((case, output))


def read_timing(path):
    records = {}
    for line in path.read_text().splitlines():
        if line.startswith('data: "') and line.endswith('"'):
            sid, seq, *fields = map(int, line[7:-1].split(","))
            records[sid, seq] = fields
    return records


def capture(folder, width, seconds, count, timing_path, node, info, poller, cameras):
    import rclpy

    snapshot = observe()
    (folder / "world.json").write_text(json.dumps(snapshot))
    start = stamp_ns(snapshot) + 200_000_000
    end = time.monotonic() + seconds
    pending = {}
    frames = [[], []]
    while time.monotonic() < end and min(map(len, frames)) < count:
        for _ in range(8):
            rclpy.spin_once(node, timeout_sec=0)
        for socket, _ in poller.poll(40):
            packet = socket.recv()
            receipt = time.monotonic_ns()
            kind, sid, seq, bridge = decode_header(packet)
            w, h, enc, reserved = struct.unpack_from("<4I", packet, 32)
            if (kind, sid, w, h, reserved) != (8, cameras[socket], width, 48 if width == 64 else 480, 0) or enc not in (1, 2):
                raise ValueError("Unexpected depth source")
            pixel_offset = 88 if enc == 2 else 48
            if len(packet) != pixel_offset + 2*w*h or not 0 < bridge <= receipt:
                raise ValueError("Bad frame length or timestamp")
            if len(frames[sid]) < count:
                pending[sid, seq] = (bridge, receipt, packet)
        timing = read_timing(timing_path)
        for key in list(pending):
            if key not in timing:
                if len(pending) > 60:
                    del pending[key]
                continue
            sid, seq = key
            bridge, receipt, packet = pending[key]
            if width != 64 and (sid, timing[key][0]) not in info and len(pending) < 50:
                continue
            del pending[key]
            sim, *ray, echoed = timing[key]
            if sim < start or len(frames[sid]) >= count:
                continue
            if echoed != bridge or len(ray) != int(width == 64) or (ray and not 0 < ray[0] <= bridge):
                raise ValueError("Inconsistent timing")
            if width != 64 and (sid, sim) not in info:
                continue
            if frames[sid] and sim <= frames[sid][-1]["sim_ns"]:
                raise ValueError("Non-advancing sensor time")
            name = f"{sid}-{seq}.gzs1"
            (folder / name).write_bytes(packet)
            frames[sid].append(dict(file=name, sensor_id=sid, sequence=seq, sim_ns=sim,
                                    ray_start_ns=ray[0] if ray else None, bridge_ns=bridge,
                                    receipt_ns=receipt, camera=info.get((sid, sim))))
    if min(map(len, frames)) < count:
        raise RuntimeError(f"Incomplete capture {list(map(len, frames))} info={len(info)} timing={len(timing)}")
    (folder / "frames.json").write_text(json.dumps(frames, indent=2))
    (folder / "end.json").write_text(json.dumps(observe()))
    return frames


def score(folder, width, frames, transforms):
    import numpy as np

    for sid, stream in enumerate(frames):
        camera = ("front", "back")[sid] + "_d455_depth_optical_frame"
        matrix = np.array(transforms[camera])
        def _load_depth(path):
            raw = path.read_bytes()
            _, _, enc, _ = struct.unpack_from("<4I", raw, 32)
            offset = 88 if enc == 2 else 48
            return np.frombuffer(raw, dtype="<u2", offset=offset).reshape(-1, width)
        images = np.stack([_load_depth(folder / f["file"]) for f in stream])
        if width == 64:
            fx, fy = 32 / math.tan(math.radians(37.5)), 24 / math.tan(math.radians(31))
            cx, cy, step, offset = 31.5, 23.5, 1, 0
        else:
            fx, _, cx, _, fy, cy, *_ = stream[0]["camera"]["k"]
            step, offset = 4, 2
        v, u = np.mgrid[offset:images.shape[1]:step, offset:width:step]
        z = images[:, offset::step, offset::step] * 0.001
        optical = np.stack(((u - cx)*z/fx, (v - cy)*z/fy, z), axis=-1)
        x, y, height = np.moveaxis(optical @ matrix[:3, :3].T + matrix[:3, 3], -1, 0)
        valid = z > 0
        def band(lo, hi, half):
            mask = valid & (x >= lo) & (x <= hi) & (abs(y) <= half)
            return dict(all_z=mask.sum(axis=(1, 2)).tolist(),
                        above_100mm=(mask & (height > .1)).sum(axis=(1, 2)).tolist())
        central = valid & (abs(y) <= 0.31) & (height > .1)
        stable = images[:, (images != 0).all(axis=0)]
        summary = dict(case=folder.name, id=sid, width=width, fx=fx, fy=fy, cx=cx, cy=cy,
                       valid=int(np.count_nonzero(images[-1])), g1=band(.916, .986, .28),
                       pose3=band(.938, 1.023, .31), step=step,
                       forward_edge_m=np.percentile(x[central], [0, 5, 50]).tolist() if sid == 0 and central.any() else [],
                       median_sigma_mm=float(np.median(stable.std(axis=0))) if stable.size else None)
        if folder.name in CONTROLS:
            summary["pixels"] = sample_pixels(images, matrix, sid, fx, fy, cx, cy, offset, step)
        for key in ("sim_ns", "bridge_ns"):
            summary[key + "_hz"] = (len(stream)-1)*1e9/(stream[-1][key]-stream[0][key])
        print(json.dumps(summary), flush=True)


def run(args):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo
    import zmq

    out = args.out
    out.mkdir()
    transforms = json.loads(args.tf.read_text())["base_link_T_sensor_m"]
    (out / "transforms.json").write_bytes(args.tf.read_bytes())
    (out / "scene.sdf").write_bytes(args.world.read_bytes())
    print("world", hashlib.sha256(args.world.read_bytes()).hexdigest(), flush=True)
    info = {}
    node = rclpy.create_node("rack_depth_observer")
    poller = zmq.Poller()
    cameras = {}
    def save_info(sid, name, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if msg.header.frame_id != name + "_depth_optical_frame" or (msg.width, msg.height) != (args.width, 480):
            raise ValueError("Mismatched CameraInfo")
        info[sid, stamp] = dict(frame=msg.header.frame_id, k=list(map(float, msg.k)),
                                width=msg.width, height=msg.height, stamp=stamp)
    for sid, name in enumerate(("front_d455", "back_d455")):
        if args.width != 64:
            node.create_subscription(CameraInfo, f"/{name}/depth/camera_info",
                                     lambda m, i=sid, n=name: save_info(i, n, m), qos_profile_sensor_data)
        socket = zmq.Context.instance().socket(zmq.SUB)
        socket.subscribe(b"")
        socket.setsockopt(zmq.RCVHWM, 10)
        socket.connect(f"tcp://127.0.0.1:{26575+sid}")
        cameras[socket] = sid
        poller.register(socket, zmq.POLLIN)
    timing_path = out / "timing.txt"
    topic = "/depth/timing_v1" if args.width == 64 else "/depth/render_timing_v1"
    with timing_path.open("w") as log:
        reader = subprocess.Popen(["stdbuf", "-oL", "gz", "topic", "-e", "-t", topic], stdout=log)
        try:
            active = set()
            if args.controls:
                set_scene("absent", None)
            for case, x in (CONTROLS if args.controls else CASES).items():
                if args.controls:
                    for name in sorted(active - set(x)):
                        target_change(name, False)
                    for name in sorted(set(x) - active):
                        target_change(name, True)
                    active = set(x)
                else:
                    set_scene(case, x)
                folder = out / case
                folder.mkdir()
                frames = capture(folder, args.width, 15, 8, timing_path, node, info, poller, cameras)
                truth = json.loads((folder / "end.json").read_text())
                poses = {p["name"]: p["position"] for p in truth["pose"]}
                cart = poses.get("rolltainer_0")
                if args.controls or x is None:
                    if cart is not None or {n[7:] for n in poses if n.startswith("sample_")} != active:
                        raise RuntimeError("Unexpected target set")
                elif not cart or abs(cart["x"] - x) > .001:
                    raise RuntimeError("Cart did not settle at requested position")
                if abs(poses["lifter_amr"].get("x", 0)) > .001:
                    raise RuntimeError("Robot left initial position")
                score(folder, args.width, frames, transforms)
        finally:
            reader.terminate()
            reader.wait(timeout=4)
            node.destroy_node()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("world", type=Path)
    parser.add_argument("tf", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--width", required=True, type=int, choices=[64, 640, 848])
    parser.add_argument("--controls", action="store_true", help="Run independent elevated targets without the rack")
    parser.add_argument("--disposable-scene", required=True, action="store_true",
                        help="Allow repositioning and removing the simulated cart")
    args = parser.parse_args()
    try:
        import numpy  # noqa: F401
        import rclpy
        import zmq  # noqa: F401
    except ModuleNotFoundError as exc:
        print(
            f"[rack_depth_replay] REFUSED: missing runtime dependency '{exc.name}' "
            "(run inside the gazebo_sim container or a sourced ROS 2 Lyrical environment)",
            file=sys.stderr,
        )
        raise SystemExit(2)
    with rclpy.init():
        run(args)
