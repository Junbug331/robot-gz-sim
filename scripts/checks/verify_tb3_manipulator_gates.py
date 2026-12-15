#!/usr/bin/env python3
"""Live Gazebo physics, grasp-and-lift, wrist RealSense D435, and swappable 2D LiDAR
verification gates for tb3_pi_omx, tb3_burger_omx, and tb3_pi_so101.

Run on a GPU-capable Docker host after building the robot-gz-sim image:
    python3 -B scripts/checks/verify_tb3_manipulator_gates.py --image gazebo_sim:tb3_phase1 --gpu nvidia

Works with or without host `python3-zmq`: if host lacks `zmq`, ZMQ probes automatically run
inside a short-lived `--network=host` helper invocation of `--image` (which includes python3-zmq).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import signal
import struct
import subprocess
import sys
import time
from pathlib import Path

try:
    import zmq  # type: ignore[import-not-found]
except ImportError:
    zmq = None

SIM_ROOT = Path(__file__).resolve().parents[2]
RUN_SIM = SIM_ROOT / "scripts" / "run_gazebo_sim.sh"
sys.path.insert(0, str(SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"))
import gzs1_wire  # noqa: E402

DEG = math.pi / 180.0


def _quat_to_roll_pitch_deg(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float]:
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi * 0.5, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    return (math.degrees(roll), math.degrees(pitch))


class SimRunner:
    """Context manager around run_gazebo_sim.sh with clean container & process teardown."""

    def __init__(self, image: str, gpu: str, robot: str, extra_args: list[str], launch_args: list[str] | None = None):
        self.image = image
        self.gpu = gpu
        self.robot = robot
        self.extra_args = list(extra_args)
        self.launch_args = list(launch_args or [])
        self.proc: subprocess.Popen | None = None
        self.container_name: str | None = None
        self.log_lines: list[str] = []

    def __enter__(self) -> "SimRunner":
        cmd = [
            "bash", str(RUN_SIM),
            "--headless",
            "--gpu", self.gpu,
            "--image", self.image,
            "--robot", self.robot,
            "--world", "calibration_room.sdf",
            "--seed", "42",
        ] + self.extra_args
        if self.launch_args:
            cmd.append("--")
            cmd.extend(self.launch_args)
        self.proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        deadline = time.monotonic() + 30.0
        assert self.proc.stdout is not None
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                rem = self.proc.stdout.read() or ""
                self.log_lines.append(rem)
                raise RuntimeError(
                    f"run_gazebo_sim.sh exited early rc={self.proc.returncode}:\n{''.join(self.log_lines[-40:])}"
                )
            line = self.proc.stdout.readline()
            if not line:
                time.sleep(0.05)
                continue
            self.log_lines.append(line)
            m = re.search(r"\b(gazebo_sim_[0-9]+_[0-9]+)\b", line)
            if m:
                self.container_name = m.group(1)
            if "container=" in line or "READY" in line or "GazeboSimLinkBridge" in line or "Gzs1" in line:
                break
        return self

    def find_container(self) -> str:
        if self.container_name:
            return self.container_name
        out = subprocess.check_output(["docker", "ps", "--format", "{{.Names}}"], text=True).splitlines()
        cands = [n for n in out if n.startswith("gazebo_sim_")]
        if not cands:
            raise RuntimeError("no running gazebo_sim_* container found")
        self.container_name = cands[0]
        return self.container_name

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.proc is not None:
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                self.proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
                self.proc.wait(timeout=5)
        if self.container_name:
            subprocess.run(["docker", "rm", "-f", self.container_name], capture_output=True, check=False)
        time.sleep(0.5)


def _run_probe(image: str, probe_name: str, payload: dict, on_request=None) -> dict:
    """Run a ZMQ probe either directly (if host has zmq) or inside `--image` with `--network=host`."""
    if zmq is not None and on_request is None:
        return _dispatch_probe(probe_name, payload, read_z=None)

    cmd = [
        "docker", "run", "--rm", "-i", "--network=host",
        "-v", f"{SIM_ROOT}:{SIM_ROOT}:ro",
        image,
        "python3", "-B", str(Path(__file__).resolve()),
        "--probe", probe_name,
        "--probe-json", json.dumps(payload),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    assert proc.stdin is not None and proc.stdout is not None and proc.stderr is not None
    result_line = None
    for line in proc.stdout:
        line_s = line.strip()
        if line_s.startswith("REQ:") and on_request is not None:
            resp = on_request(line_s[4:])
            proc.stdin.write(resp + "\n")
            proc.stdin.flush()
        elif line_s.startswith("RESULT:"):
            result_line = line_s[7:]
        elif line_s:
            print(f"    [probe] {line_s}", flush=True)
    stderr_txt = proc.stderr.read()
    rc = proc.wait(timeout=30)
    if rc != 0 or result_line is None:
        raise RuntimeError(f"probe {probe_name} failed rc={rc}:\n{stderr_txt}")
    return json.loads(result_line)


# ---------------------------------------------------------------------------
# ZMQ probe implementations (executed inside container or directly if zmq available)
# ---------------------------------------------------------------------------

def _wait_for_sub_frame(ctx, port: int, timeout_s: float = 40.0) -> bytes:
    sock = ctx.socket(zmq.SUB)
    sock.setsockopt(zmq.LINGER, 0)
    sock.setsockopt(zmq.SUBSCRIBE, b"")
    sock.setsockopt(zmq.RCVTIMEO, 500)
    sock.connect(f"tcp://127.0.0.1:{port}")
    try:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            try:
                return sock.recv()
            except zmq.Again:
                continue
        raise TimeoutError(f"timed out waiting for GZS1 frame on port {port} after {timeout_s}s")
    finally:
        sock.close()


def _probe_imu_tilt(payload: dict) -> dict:
    duration_s = float(payload.get("duration_s", 3.0))
    ctx = zmq.Context()
    sock = ctx.socket(zmq.SUB)
    sock.setsockopt(zmq.LINGER, 0)
    sock.setsockopt(zmq.SUBSCRIBE, b"")
    sock.setsockopt(zmq.RCVTIMEO, 500)
    sock.connect("tcp://127.0.0.1:26570")
    try:
        deadline = time.monotonic() + 40.0
        while time.monotonic() < deadline:
            try:
                gzs1_wire.decode_imu(sock.recv())
                break
            except zmq.Again:
                continue
        else:
            raise TimeoutError("no IMU sample received on 26570")

        settle_end = time.monotonic() + 1.5
        while time.monotonic() < settle_end:
            try:
                sock.recv()
            except zmq.Again:
                pass

        max_roll = 0.0
        max_pitch = 0.0
        count = 0
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            try:
                raw = sock.recv()
            except zmq.Again:
                continue
            imu = gzs1_wire.decode_imu(raw)
            r_deg, p_deg = _quat_to_roll_pitch_deg(*imu["quat"])
            max_roll = max(max_roll, abs(r_deg))
            max_pitch = max(max_pitch, abs(p_deg))
            count += 1
        return {"max_roll": max_roll, "max_pitch": max_pitch, "samples": count}
    finally:
        sock.close()
        ctx.term()


def _drain_latest(sock, decoder):
    latest = None
    while True:
        try:
            raw = sock.recv(flags=zmq.NOBLOCK)
            latest = decoder(raw)
        except zmq.Again:
            return latest


def _wait_arm_settle(arm_sub, target_rad: list[float], timeout_s: float = 10.0) -> dict:
    deadline = time.monotonic() + timeout_s
    last = None
    while time.monotonic() < deadline:
        try:
            raw = arm_sub.recv()
        except zmq.Again:
            continue
        st = gzs1_wire.decode_arm_state(raw)
        last = st
        if st["status_bits"] & (0x08 | 0x40):  # FAULT (1<<3) or PROTECTIVE_STOP (1<<6)
            raise AssertionError(f"Arm fault/protective_stop during motion: status=0x{st['status_bits']:x}")
        err = max(abs(a - b) for a, b in zip(st["pos_rad"], target_rad))
        if err < 0.05 and (st["status_bits"] & 0x04) == 0:
            return st
    raise TimeoutError(f"arm did not settle near target {target_rad}; last={last}")


def _ask_host(cmd: str) -> str:
    print(f"REQ:{cmd}", flush=True)
    line = sys.stdin.readline()
    if not line:
        raise RuntimeError(f"EOF waiting for host reply to {cmd}")
    return line.strip()


def _probe_grasp(payload: dict) -> dict:
    robot = payload["robot"]
    expected_model_id = payload["expected_model_id"]
    expected_kind = int(payload["expected_kind"])
    pre_deg = payload["pre_deg"]
    grasp_deg = payload["grasp_deg"]
    lift_deg = payload["lift_deg"]

    ctx = zmq.Context()
    arm_sub = ctx.socket(zmq.SUB)
    arm_push = ctx.socket(zmq.PUSH)
    grp_sub = ctx.socket(zmq.SUB)
    grp_push = ctx.socket(zmq.PUSH)
    for s in (arm_sub, grp_sub):
        s.setsockopt(zmq.LINGER, 0)
        s.setsockopt(zmq.SUBSCRIBE, b"")
        s.setsockopt(zmq.RCVTIMEO, 500)
    for s in (arm_push, grp_push):
        s.setsockopt(zmq.LINGER, 0)
    arm_sub.connect("tcp://127.0.0.1:26582")
    arm_push.connect("tcp://127.0.0.1:26583")
    grp_sub.connect("tcp://127.0.0.1:26584")
    grp_push.connect("tcp://127.0.0.1:26585")

    try:
        deadline = time.monotonic() + 40.0
        arm0 = grp0 = None
        while time.monotonic() < deadline and (arm0 is None or grp0 is None):
            if arm0 is None:
                try:
                    arm0 = gzs1_wire.decode_arm_state(arm_sub.recv())
                except zmq.Again:
                    pass
            if grp0 is None:
                try:
                    grp0 = gzs1_wire.decode_gripper_state(grp_sub.recv())
                except zmq.Again:
                    pass
        assert arm0 is not None and grp0 is not None, "missing initial arm/gripper state"
        assert arm0["model_id"] == expected_model_id, f"model_id={arm0['model_id']} != {expected_model_id}"
        assert len(arm0["pos_rad"]) == len(grasp_deg), f"dof={len(arm0['pos_rad'])} != {len(grasp_deg)}"
        assert grp0["kind"] == expected_kind, f"gripper kind={grp0['kind']} != {expected_kind}"

        seq_a = 1
        seq_g = 1
        arm_push.send(gzs1_wire.encode_arm_cmd(seq_a, 1))
        seq_a += 1
        grp_push.send(gzs1_wire.encode_gripper_cmd(seq_g, 1))
        seq_g += 1
        time.sleep(0.3)

        grp_push.send(gzs1_wire.encode_gripper_cmd(seq_g, 4, target=1.0, speed_fraction=1.0, effort_fraction=0.8))
        seq_g += 1
        pre_rad = [v * DEG for v in pre_deg]
        arm_push.send(gzs1_wire.encode_arm_cmd(seq_a, 4, scalar=0.5, target_rad=pre_rad))
        seq_a += 1
        _wait_arm_settle(arm_sub, pre_rad)

        # Ask host to spawn pedestal + cube and report initial Z.
        z_before = float(_ask_host("SPAWN_AND_READ_Z"))

        grasp_rad = [v * DEG for v in grasp_deg]
        arm_push.send(gzs1_wire.encode_arm_cmd(seq_a, 4, scalar=0.4, target_rad=grasp_rad))
        seq_a += 1
        _wait_arm_settle(arm_sub, grasp_rad)
        time.sleep(0.3)

        grp_push.send(gzs1_wire.encode_gripper_cmd(seq_g, 4, target=0.0, speed_fraction=0.7, effort_fraction=0.85))
        seq_g += 1
        grasped = None
        last_g = None
        g_deadline = time.monotonic() + 6.0
        while time.monotonic() < g_deadline:
            try:
                st = gzs1_wire.decode_gripper_state(grp_sub.recv())
            except zmq.Again:
                continue
            last_g = st
            if st["status_bits"] & 0x10:
                grasped = st
                break
        assert grasped is not None, f"{robot}: gripper never latched OBJECT_GRASPED; last={last_g}"

        lift_rad = [v * DEG for v in lift_deg]
        arm_push.send(gzs1_wire.encode_arm_cmd(seq_a, 4, scalar=0.35, target_rad=lift_rad))
        seq_a += 1
        _wait_arm_settle(arm_sub, lift_rad)
        hold_end = time.monotonic() + 3.0
        while time.monotonic() < hold_end:
            time.sleep(0.1)
            ast = _drain_latest(arm_sub, gzs1_wire.decode_arm_state)
            if ast and (ast["status_bits"] & (0x08 | 0x40)):
                raise AssertionError(f"{robot}: arm fault during 3 s hold: status=0x{ast['status_bits']:x}")

        z_lifted = float(_ask_host("READ_Z"))
        gst_hold = _drain_latest(grp_sub, gzs1_wire.decode_gripper_state) or grasped
        dz_lift = z_lifted - z_before
        assert dz_lift >= 0.080, f"{robot}: cube lift dz={dz_lift:.4f} m < 0.080 m (before={z_before:.4f}, lifted={z_lifted:.4f})"
        assert (gst_hold["status_bits"] & 0x10) != 0, f"{robot}: OBJECT_GRASPED lost during 3 s hold (status=0x{gst_hold['status_bits']:x})"

        # Operator STOP must zero grasp effort immediately and clear ENABLED/OBJECT_GRASPED.
        grp_push.send(gzs1_wire.encode_gripper_cmd(seq_g, 3))
        seq_g += 1
        time.sleep(0.5)
        gst_stop = _drain_latest(grp_sub, gzs1_wire.decode_gripper_state)
        assert gst_stop is not None
        assert gst_stop["effort_phys"] < 0.05, f"{robot}: effort after STOP = {gst_stop['effort_phys']}"
        assert (gst_stop["status_bits"] & 0x12) == 0, f"{robot}: ENABLED/OBJECT_GRASPED not cleared after STOP: 0x{gst_stop['status_bits']:x}"

        # Re-enable and open to confirm release.
        grp_push.send(gzs1_wire.encode_gripper_cmd(seq_g, 1))
        seq_g += 1
        time.sleep(0.15)
        grp_push.send(gzs1_wire.encode_gripper_cmd(seq_g, 4, target=1.0, speed_fraction=1.0, effort_fraction=0.8))
        seq_g += 1
        time.sleep(1.0)
        z_after = float(_ask_host("READ_Z"))
        assert z_after < z_lifted - 0.040, f"{robot}: cube did not drop after release (lifted={z_lifted:.4f}, after={z_after:.4f})"

        return {
            "model_id": arm0["model_id"],
            "z_before": z_before,
            "z_lifted": z_lifted,
            "dz_lift_mm": dz_lift * 1000.0,
            "hold_effort": gst_hold["effort_phys"],
            "stop_effort": gst_stop["effort_phys"],
            "z_after": z_after,
        }
    finally:
        for s in (arm_sub, arm_push, grp_sub, grp_push):
            s.close()
        ctx.term()


def _probe_d435(payload: dict) -> dict:
    robot = payload["robot"]
    ctx = zmq.Context()
    try:
        rgb_raw = _wait_for_sub_frame(ctx, 26586, timeout_s=45.0)
        mtype, _sid, _seq, _st = gzs1_wire.decode_header(rgb_raw)
        assert mtype == 6, f"expected GZ_CAMERA_FRAME(6) got {mtype}"
        rw, rh, fourcc, jlen = struct.unpack_from("<IIII", rgb_raw, 32)
        jpeg = rgb_raw[48:48 + jlen]
        assert rw == 640 and rh == 480 and fourcc == 0x47504A4D
        assert len(jpeg) > 500 and jpeg[:2] == b"\xff\xd8" and jpeg[-2:] == b"\xff\xd9"

        dep_sub = ctx.socket(zmq.SUB)
        dep_sub.setsockopt(zmq.LINGER, 0)
        dep_sub.setsockopt(zmq.SUBSCRIBE, b"")
        dep_sub.setsockopt(zmq.RCVTIMEO, 500)
        dep_sub.connect("tcp://127.0.0.1:26575")
        grp_push = ctx.socket(zmq.PUSH)
        grp_push.setsockopt(zmq.LINGER, 0)
        grp_push.connect("tcp://127.0.0.1:26585")
        try:
            grp_push.send(gzs1_wire.encode_gripper_cmd(1, 1))
            time.sleep(0.2)
            out = {"rgb_bytes": len(jpeg), "rgb_w": rw, "rgb_h": rh}
            for state_name, norm in (("open", 1.0), ("closed", 0.0)):
                grp_push.send(gzs1_wire.encode_gripper_cmd(2 if norm > 0.5 else 3, 4, target=norm, speed_fraction=1.0, effort_fraction=0.8))
                time.sleep(1.0)
                for _ in range(30):
                    try:
                        dep_sub.recv(flags=zmq.NOBLOCK)
                    except zmq.Again:
                        break
                deadline = time.monotonic() + 25.0
                dep_raw = None
                while time.monotonic() < deadline:
                    try:
                        dep_raw = dep_sub.recv()
                        break
                    except zmq.Again:
                        continue
                assert dep_raw is not None, f"{robot}: no depth frame on 26575 in state {state_name}"
                dtype, _, _, _ = gzs1_wire.decode_header(dep_raw)
                assert dtype == 8, f"expected GZ_DEPTH_FRAME(8) got {dtype}"
                dw, dh, enc_id, _ = struct.unpack_from("<IIII", dep_raw, 32)
                assert dw == 640 and dh == 480 and enc_id == 2, f"unexpected depth {dw}x{dh} enc={enc_id}"
                fx, fy, cx, cy, _cap_ns = struct.unpack_from("<ddddq", dep_raw, 48)
                assert all(math.isfinite(v) and v > 0 for v in (fx, fy, cx, cy))
                mm = struct.unpack_from(f"<{dw * dh}H", dep_raw, 88)
                valid_mm = [v for v in mm if v > 0]
                occ_lt_120 = sum(1 for v in valid_mm if v < 120)
                min_mm = min(valid_mm) if valid_mm else 0
                assert len(valid_mm) > 1000, f"{robot}/{state_name}: too few valid depth pixels ({len(valid_mm)})"
                assert occ_lt_120 == 0, f"{robot}/{state_name}: self-occlusion ({occ_lt_120} px < 120 mm, min={min_mm} mm)"
                assert min_mm >= 195, f"{robot}/{state_name}: min depth {min_mm} mm < 195 mm"
                out[state_name] = {"fx": fx, "fy": fy, "valid_px": len(valid_mm), "min_mm": min_mm, "occ_lt_120": occ_lt_120}
            return out
        finally:
            dep_sub.close()
            grp_push.close()
    finally:
        ctx.term()


def _probe_lidar(payload: dict) -> dict:
    preset = payload["preset"]
    exp_n = int(payload["exp_n"])
    exp_hz = float(payload["exp_hz"])
    exp_rmin = float(payload["exp_rmin"])
    exp_rmax = float(payload["exp_rmax"])
    ctx = zmq.Context()
    sock = ctx.socket(zmq.SUB)
    sock.setsockopt(zmq.LINGER, 0)
    sock.setsockopt(zmq.SUBSCRIBE, b"")
    sock.setsockopt(zmq.RCVTIMEO, 500)
    sock.connect("tcp://127.0.0.1:26560")
    try:
        scans = []
        deadline = time.monotonic() + 40.0
        while time.monotonic() < deadline and len(scans) < 1:
            try:
                scans.append(gzs1_wire.decode_lidar_scan(sock.recv()))
            except zmq.Again:
                continue
        assert scans, f"{preset}: no scan on 26560"
        t_end = time.monotonic() + 3.2
        while time.monotonic() < t_end:
            try:
                scans.append(gzs1_wire.decode_lidar_scan(sock.recv()))
            except zmq.Again:
                continue
        s0 = scans[-1]
        n_beams = len(s0["ranges"])
        dt_s = (scans[-1]["scan_start_ns"] - scans[0]["scan_start_ns"]) * 1e-9 if len(scans) > 1 else 0.0
        meas_hz = (len(scans) - 1) / dt_s if dt_s > 0 else 0.0
        assert n_beams == exp_n, f"{preset}: beams={n_beams} != {exp_n}"
        assert abs(s0["range_min"] - exp_rmin) < 1e-3, f"{preset}: rmin={s0['range_min']} != {exp_rmin}"
        assert abs(s0["range_max"] - exp_rmax) < 1e-3, f"{preset}: rmax={s0['range_max']} != {exp_rmax}"
        assert abs(meas_hz - exp_hz) / exp_hz < 0.20, f"{preset}: rate={meas_hz:.2f} Hz vs expected {exp_hz} Hz"
        return {
            "beams": n_beams,
            "range_min": s0["range_min"],
            "range_max": s0["range_max"],
            "meas_hz": meas_hz,
            "scans": len(scans),
        }
    finally:
        sock.close()
        ctx.term()


def _dispatch_probe(probe_name: str, payload: dict, read_z=None) -> dict:
    if probe_name == "imu_tilt":
        return _probe_imu_tilt(payload)
    if probe_name == "grasp":
        return _probe_grasp(payload)
    if probe_name == "d435":
        return _probe_d435(payload)
    if probe_name == "lidar":
        return _probe_lidar(payload)
    raise ValueError(f"unknown probe {probe_name}")


# ---------------------------------------------------------------------------
# Host-side gate orchestration
# ---------------------------------------------------------------------------

def _spawn_pedestal_and_cube(container: str, cx: float, cy: float, cz: float) -> None:
    ped_h = cz - 0.020
    ped_sdf = (
        f'<?xml version="1.0"?><sdf version="1.9"><model name="grasp_pedestal"><static>true</static>'
        f"<pose>{cx:.4f} {cy:.4f} {ped_h * 0.5:.4f} 0 0 0</pose>"
        f'<link name="l"><collision name="c"><geometry><box><size>0.055 0.055 {ped_h:.4f}</size></box></geometry>'
        f"<surface><friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction></surface></collision>"
        f'<visual name="v"><geometry><box><size>0.055 0.055 {ped_h:.4f}</size></box></geometry></visual></link></model></sdf>\n'
    )
    cube_sdf = (
        f'<?xml version="1.0"?><sdf version="1.9"><model name="target_cube"><static>false</static>'
        f"<pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>"
        f'<link name="l"><inertial><mass>0.050</mass>'
        f"<inertia><ixx>0.0000133</ixx><iyy>0.0000133</iyy><izz>0.0000133</izz></inertia></inertial>"
        f'<collision name="c"><geometry><box><size>0.040 0.040 0.040</size></box></geometry>'
        f"<surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction>"
        f"<contact><ode><kp>50000</kp><kd>100</kd></ode></contact></surface></collision>"
        f'<visual name="v"><geometry><box><size>0.040 0.040 0.040</size></box></geometry></visual></link></model></sdf>\n'
    )
    for name, xml in (("grasp_pedestal", ped_sdf), ("target_cube", cube_sdf)):
        sdf_path = f"/tmp/{name}.sdf"
        subprocess.run(
            ["docker", "exec", "-i", container, "bash", "-lc", f"cat > {sdf_path}"],
            input=xml,
            text=True,
            check=True,
        )
        proc = subprocess.run(
            [
                "docker", "exec", container, "bash", "-lc",
                f'source /opt/ros/lyrical/setup.bash && gz service -s /world/calibration_room/create '
                f'--reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 '
                f'--req \'sdf_filename: "{sdf_path}"\'',
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode != 0 or "data: true" not in proc.stdout:
            raise RuntimeError(f"failed to spawn {name}: rc={proc.returncode} out={proc.stdout} err={proc.stderr}")


def _read_cube_z(container: str) -> float:
    last_names = []
    for _ in range(5):
        proc = subprocess.run(
            [
                "docker", "exec", container, "bash", "-lc",
                "source /opt/ros/lyrical/setup.bash && gz topic -e -n 1 -t /world/calibration_room/pose/info",
            ],
            capture_output=True,
            text=True,
            timeout=15,
            check=True,
        )
        last_names = re.findall(r'name:\s*"([^"]+)"', proc.stdout)
        for blk in proc.stdout.split("pose {"):
            if 'name: "target_cube"' in blk:
                m = re.search(r"position\s*\{[^}]*z:\s*([-+0-9.eE]+)", blk, re.DOTALL)
                if m:
                    return float(m.group(1))
        time.sleep(0.2)
    raise RuntimeError(f"target_cube not found in /world/calibration_room/pose/info (saw: {last_names[:15]})")


def run_gate_1(image: str, gpu: str) -> None:
    print("\n=== GATE 1: Spawn & Stability (stowed / ready / reach) ===", flush=True)
    cases = [
        ("tb3_pi_omx", "stowed", [], True),
        ("tb3_pi_omx", "ready", [], True),
        ("tb3_pi_omx", "reach", [], True),
        ("tb3_burger_omx", "stowed", [], True),
        ("tb3_burger_omx", "ready", [], True),
        ("tb3_burger_omx", "reach", [], True),
        ("tb3_burger_omx", "reach", ["stock_unballasted:=true"], False),
        ("tb3_pi_so101", "stowed", [], True),
        ("tb3_pi_so101", "ready", [], True),
        ("tb3_pi_so101", "reach", [], True),
    ]
    for robot, pose, extra_launch, must_be_stable in cases:
        largs = [f"arm_init_pose:={pose}"] + extra_launch
        tag = f"{robot}/{pose}" + ("(stock_unballasted)" if extra_launch else "")
        with SimRunner(image, gpu, robot, ["--enable-arm", "--enable-gripper"], largs):
            res = _run_probe(image, "imu_tilt", {"duration_s": 3.0})
        max_r, max_p, n = res["max_roll"], res["max_pitch"], res["samples"]
        status = "PASS" if (not must_be_stable or (max_r < 2.0 and max_p < 2.0 and n >= 50)) else "FAIL"
        print(f"  [GATE1] {tag:38s} samples={n:3d} max_roll={max_r:5.2f}deg max_pitch={max_p:5.2f}deg -> {status}", flush=True)
        if status == "FAIL":
            raise AssertionError(f"Gate 1 stability failed for {tag}: roll={max_r:.2f} pitch={max_p:.2f} n={n}")
    print("GATE 1: PASS", flush=True)


def run_gate_2(image: str, gpu: str) -> None:
    print("\n=== GATE 2: Physical Arm + Gripper Grasp-and-Lift (40 mm 50 g cube) ===", flush=True)
    cases = [
        (
            "tb3_pi_omx", "openmanip_x", 0,
            (0.244, 0.0, 0.209),
            [0.0, 10.0, -25.0, 15.0],
            [0.0, 35.0, -10.0, -25.0],
            [0.0, -5.0, -15.0, 20.0],
        ),
        (
            "tb3_pi_so101", "so_arm101", 1,
            (0.312, 0.018, 0.260),
            [0.0, 10.0, -25.0, 15.0, 90.0],
            [0.0, 25.0, -5.0, -20.0, 90.0],
            [0.0, -15.0, -5.0, 20.0, 90.0],
        ),
    ]
    for robot, model_id, kind, cube_xyz, pre_deg, grasp_deg, lift_deg in cases:
        with SimRunner(image, gpu, robot, ["--enable-arm", "--enable-gripper"]) as sim:
            container = sim.find_container()

            def _handle_req(req_name: str) -> str:
                if req_name == "SPAWN_AND_READ_Z":
                    _spawn_pedestal_and_cube(container, *cube_xyz)
                    time.sleep(0.6)
                    return f"{_read_cube_z(container):.6f}"
                if req_name == "READ_Z":
                    return f"{_read_cube_z(container):.6f}"
                raise ValueError(f"unknown probe req {req_name}")

            res = _run_probe(
                image,
                "grasp",
                {
                    "robot": robot,
                    "expected_model_id": model_id,
                    "expected_kind": kind,
                    "pre_deg": pre_deg,
                    "grasp_deg": grasp_deg,
                    "lift_deg": lift_deg,
                },
                on_request=_handle_req,
            )
            print(
                f"  [GATE2] {robot:14s} model_id={res['model_id']:11s} "
                f"z_before={res['z_before']:.4f}m z_lifted={res['z_lifted']:.4f}m dz=+{res['dz_lift_mm']:.1f}mm "
                f"hold_effort={res['hold_effort']:.2f} stop_effort={res['stop_effort']:.3f} "
                f"z_after={res['z_after']:.4f}m -> PASS",
                flush=True,
            )
    print("GATE 2: PASS", flush=True)


def run_gate_3(image: str, gpu: str) -> None:
    print("\n=== GATE 3: Wrist RealSense D435 RGB (26586) + Depth (26575) & Zero Self-Occlusion ===", flush=True)
    for robot in ("tb3_pi_omx", "tb3_pi_so101"):
        extra = ["--enable-arm", "--enable-gripper", "--enable-cameras", "--enable-gpu-depth"]
        largs = [
            "depth_source:=realsense",
            "d455_depth_width:=640", "d455_depth_height:=480",
            "d455_color_width:=640", "d455_color_height:=480",
            "camera_width:=640", "camera_height:=480",
        ]
        with SimRunner(image, gpu, robot, extra, largs):
            res = _run_probe(image, "d435", {"robot": robot})
        print(
            f"  [GATE3] {robot:14s} RGB={res['rgb_w']}x{res['rgb_h']}({res['rgb_bytes']}B) "
            f"Depth=640x480(enc=2 fx={res['open']['fx']:.1f} fy={res['open']['fy']:.1f}) "
            f"open_min={res['open']['min_mm']}mm(occ={res['open']['occ_lt_120']}) "
            f"closed_min={res['closed']['min_mm']}mm(occ={res['closed']['occ_lt_120']}) -> PASS",
            flush=True,
        )
    print("GATE 3: PASS", flush=True)


def run_gate_4(image: str, gpu: str) -> None:
    print("\n=== GATE 4: Swappable 360-deg 2D LiDAR on tb3_pi_omx ===", flush=True)
    presets = [
        ("lds_01",       360,  5.0,  0.12, 3.5),
        ("lds_02",       360,  5.0,  0.16, 8.0),
        ("ydlidar_tg50", 2857, 7.0,  0.05, 50.0),
        ("ydlidar_tg15", 2857, 7.0,  0.05, 15.0),
        ("rplidar_s3",   3200, 10.0, 0.05, 40.0),
    ]
    for preset, exp_n, exp_hz, exp_rmin, exp_rmax in presets:
        with SimRunner(image, gpu, "tb3_pi_omx", [], [f"lidar_model:={preset}"]):
            res = _run_probe(
                image, "lidar",
                {"preset": preset, "exp_n": exp_n, "exp_hz": exp_hz, "exp_rmin": exp_rmin, "exp_rmax": exp_rmax},
            )
        print(
            f"  [GATE4] {preset:13s} beams={res['beams']:4d} range=[{res['range_min']:.2f},{res['range_max']:.1f}]m "
            f"rate={res['meas_hz']:5.2f}Hz(exp {exp_hz:.1f}Hz) scans={res['scans']} -> PASS",
            flush=True,
        )
    print("GATE 4: PASS", flush=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--image", default="gazebo_sim:tb3_phase1")
    ap.add_argument("--gpu", default="nvidia", choices=("nvidia", "cpu"))
    ap.add_argument("--gates", default="1,2,3,4", help="Comma-separated gate numbers to run (1..4)")
    ap.add_argument("--probe", default=None, help=argparse.SUPPRESS)
    ap.add_argument("--probe-json", default="{}", help=argparse.SUPPRESS)
    args = ap.parse_args()

    if args.probe is not None:
        if zmq is None:
            raise RuntimeError("--probe requires python3-zmq")
        res = _dispatch_probe(args.probe, json.loads(args.probe_json))
        print("RESULT:" + json.dumps(res), flush=True)
        return 0

    selected = {int(x.strip()) for x in args.gates.split(",") if x.strip()}
    if 1 in selected:
        run_gate_1(args.image, args.gpu)
    if 2 in selected:
        run_gate_2(args.image, args.gpu)
    if 3 in selected:
        run_gate_3(args.image, args.gpu)
    if 4 in selected:
        run_gate_4(args.image, args.gpu)
    print("\nALL SELECTED TB3 MANIPULATOR GATES PASSED!", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
