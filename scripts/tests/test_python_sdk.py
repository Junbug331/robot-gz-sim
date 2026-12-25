#!/usr/bin/env python3
"""Unit and loopback ZeroMQ integration tests for the pure-Python robot_gz_sim SDK."""

from __future__ import annotations

import json
import math
import struct
import sys
import threading
import time
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "python"))

import zmq  # noqa: E402

from robot_gz_sim import (  # noqa: E402
    CAMERA_FOURCC_MJPG,
    CAMERA_OP_CATALOG,
    CAMERA_OP_GET,
    GRIPPER_CMD_MOVE_NORM,
    GZS1_HEADER_FLAG_ACQ_TIME_VALID,
    GZS1_MAGIC,
    GZS1_VERSION,
    MSG_CAMERA_FRAME,
    MSG_CAMERA_REP,
    MSG_DEPTH_FRAME,
    MSG_GRIPPER_STATE,
    MSG_IMU_SAMPLE,
    MSG_SIM_CLOCK,
    MSG_WHEEL_STATE,
    RobotSimClient,
    SimProcess,
    SlotEndpoints,
    canonical_robot_name,
    decode_arm_state,
    decode_camera_frame,
    decode_camera_reply,
    decode_depth_frame,
    decode_gripper_state,
    decode_ground_truth,
    decode_imu_sample,
    decode_lidar_scan,
    decode_lift_frame,
    decode_sim_clock,
    decode_wheel_state,
    encode_arm_cmd,
    encode_camera_req,
    encode_gripper_cmd,
    encode_lidar_scan,
    encode_lift_frame,
    encode_wheel_cmd,
    list_builtin_robots,
    load_robot_kinematics,
    mono_ns,
)


def _pack_hdr(mtype: int, sid: int, flags: int, seq: int, stamp: int, pbytes: int) -> bytes:
    return struct.pack(
        "<IHHHHIqII", GZS1_MAGIC, GZS1_VERSION, mtype, sid, flags, seq, stamp, pbytes, 0
    )


class TestGzs1ProtocolGoldenAndExtended(unittest.TestCase):
    def test_golden_frames_byte_for_byte_parity(self) -> None:
        golden_path = REPO_ROOT / "cpp" / "tests" / "golden_frames.json"
        doc = json.loads(golden_path.read_text(encoding="utf-8"))
        self.assertGreaterEqual(len(doc["frames"]), 7)
        for frame in doc["frames"]:
            raw = bytes.fromhex(frame["hex"])
            p = frame["payload"]
            name = frame["name"]
            if name == "wheel_state":
                ws = decode_wheel_state(raw)
                self.assertEqual(ws.seq, frame["seq"])
                self.assertEqual(ws.stamp_mono_ns, frame["stamp_mono_ns"])
                self.assertEqual(ws.left_pos_rad, p["left_pos_rad"])
                self.assertEqual(ws.right_pos_rad, p["right_pos_rad"])
                self.assertEqual(ws.left_vel_rad_s, p["left_vel_rad_s"])
                self.assertEqual(ws.right_vel_rad_s, p["right_vel_rad_s"])
                self.assertEqual(ws.bus_voltage_v, p["bus_voltage_v"])
                self.assertEqual(ws.enabled, p["enabled"])
                self.assertEqual(ws.fault_mask, p["fault_mask"])
            elif name == "wheel_cmd":
                enc = encode_wheel_cmd(
                    frame["seq"],
                    p["enable"],
                    p["left_vel_rad_s"],
                    p["right_vel_rad_s"],
                    p["watchdog_ms"],
                    p["accel_limit_rad_s2"],
                    p["decel_limit_rad_s2"],
                    stamp_mono_ns=frame["stamp_mono_ns"],
                )
                self.assertEqual(enc, raw)
            elif name == "lidar_scan":
                ls = decode_lidar_scan(raw)
                self.assertEqual(ls.sensor_id, frame["sensor_id"])
                self.assertEqual(ls.sweep_direction, p["sweep_direction"])
                self.assertEqual(list(ls.ranges_m), p["ranges_m"])
                self.assertEqual(list(ls.intensities), p["intensities"])
                self.assertEqual(list(ls.beam_time_offset_us), p["beam_time_offset_us"])
                enc = encode_lidar_scan(
                    frame["sensor_id"],
                    frame["seq"],
                    frame["stamp_mono_ns"],
                    p["scan_start_ns"],
                    p["scan_end_ns"],
                    p["angle_min_rad"],
                    p["angle_increment_rad"],
                    p["range_min_m"],
                    p["range_max_m"],
                    p["sweep_direction"],
                    p["ranges_m"],
                    p["intensities"],
                    p["beam_time_offset_us"],
                )
                self.assertEqual(enc, raw)
                xy = ls.to_xy()
                self.assertEqual(len(xy), 2)  # beam 1 is 0.0 -> filtered out
            elif name == "imu_sample":
                imu = decode_imu_sample(raw)
                self.assertEqual(list(imu.accel_mps2), p["accel_mps2"])
                self.assertEqual(list(imu.gyro_rad_s), p["gyro_rad_s"])
                self.assertEqual(list(imu.quat_xyzw), p["quat_xyzw"])
                self.assertTrue(imu.orientation_valid)
            elif name == "lift_frame":
                lf = decode_lift_frame(raw)
                self.assertEqual(lf.can_id, p["can_id"])
                self.assertEqual(lf.dlc, p["dlc"])
                self.assertEqual(list(lf.data), p["data"])
                enc = encode_lift_frame(
                    frame["seq"],
                    p["can_id"],
                    p["data"],
                    dlc=p["dlc"],
                    stamp_mono_ns=frame["stamp_mono_ns"],
                )
                self.assertEqual(enc, raw)
            elif name == "arm_state":
                arm = decode_arm_state(raw)
                self.assertEqual(arm.model_id, p["model_id"])
                self.assertEqual(list(arm.pos_rad), p["pos_rad"])
                self.assertEqual(list(arm.vel_rad_s), p["vel_rad_s"])
                self.assertEqual(list(arm.effort_nm), p["effort_nm"])
            elif name == "arm_cmd":
                enc = encode_arm_cmd(
                    frame["seq"],
                    p["kind"],
                    scalar=p["scalar"],
                    target_rad=p["target_rad"],
                    stamp_mono_ns=frame["stamp_mono_ns"],
                )
                self.assertEqual(enc, raw)

    def test_camera_frame_and_catalog_codec(self) -> None:
        jpeg = b"\xff\xd8\xff\xe0MOCKJPEG\xff\xd9"
        cam_buf = (
            _pack_hdr(MSG_CAMERA_FRAME, 1, 0, 5, 1000, 16 + len(jpeg))
            + struct.pack("<IIII", 640, 480, CAMERA_FOURCC_MJPG, len(jpeg))
            + jpeg
        )
        cf = decode_camera_frame(cam_buf)
        self.assertEqual((cf.sensor_id, cf.width_px, cf.height_px, cf.jpeg), (1, 640, 480, jpeg))

        req = encode_camera_req(3, CAMERA_OP_CATALOG, stamp_mono_ns=2000)
        self.assertEqual(len(req), 44)
        req_get = encode_camera_req(4, CAMERA_OP_GET, device_id=4, cid=10094850, stamp_mono_ns=2001)
        self.assertEqual(len(req_get), 44)

        ep = b"tcp://127.0.0.1:26586"
        entry = struct.pack("<iHHIIIdI", 4, 1, 0, 1920, 1080, CAMERA_FOURCC_MJPG, 30.0, len(ep)) + ep
        rep_payload = struct.pack("<BB2xiII", CAMERA_OP_CATALOG, 1, 0, 0, 1) + entry
        rep = decode_camera_reply(_pack_hdr(MSG_CAMERA_REP, 0, 0, 3, 2005, len(rep_payload)) + rep_payload)
        self.assertTrue(rep.ok)
        self.assertEqual(len(rep.cameras), 1)
        self.assertEqual(rep.cameras[0].device_id, 4)
        self.assertEqual(rep.cameras[0].frame_endpoint, "tcp://127.0.0.1:26586")

    def test_depth_legacy_and_pinhole_and_sim_clock_and_gripper(self) -> None:
        # Depth encoding_id=1 (2x2)
        d1_payload = struct.pack("<IIII4H", 2, 2, 1, 0, 500, 0, 1200, 1500)
        d1 = decode_depth_frame(_pack_hdr(MSG_DEPTH_FRAME, 0, 0, 1, 9000, len(d1_payload)) + d1_payload)
        self.assertEqual((d1.width_px, d1.height_px, d1.encoding_id), (2, 2, 1))
        self.assertEqual(d1.depth_mm, (500, 0, 1200, 1500))

        # Depth encoding_id=2 (pinhole 2x1)
        d2_payload = (
            struct.pack("<IIII", 2, 1, 2, 0)
            + struct.pack("<ddddq", 380.0, 381.0, 320.0, 240.0, 8500)
            + struct.pack("<2H", 1000, 2000)
        )
        d2 = decode_depth_frame(_pack_hdr(MSG_DEPTH_FRAME, 1, 0, 2, 9000, len(d2_payload)) + d2_payload)
        self.assertEqual((d2.fx, d2.fy, d2.capture_mono_ns), (380.0, 381.0, 8500))

        # Reject invalid capture_mono_ns > stamp_mono_ns
        bad_d2 = (
            struct.pack("<IIII", 2, 1, 2, 0)
            + struct.pack("<ddddq", 380.0, 381.0, 320.0, 240.0, 9500)
            + struct.pack("<2H", 1000, 2000)
        )
        with self.assertRaises(ValueError):
            decode_depth_frame(_pack_hdr(MSG_DEPTH_FRAME, 1, 0, 2, 9000, len(bad_d2)) + bad_d2)

        # Sim clock
        clk = decode_sim_clock(_pack_hdr(MSG_SIM_CLOCK, 0, 0, 9, 10000, 16) + struct.pack("<qII", 5_000_000_000, 0, 0))
        self.assertEqual(clk.sim_time_ns, 5_000_000_000)
        self.assertFalse(clk.paused)

        # Gripper state & cmd
        gs = decode_gripper_state(
            _pack_hdr(MSG_GRIPPER_STATE, 0, 0, 2, 11000, 56)
            + struct.pack("<IIdddddd", 3, 0, 0.5, 0.04, 0.0, 1.2, 0.0, 0.08)
        )
        self.assertAlmostEqual(gs.position_norm, 0.5)
        gcmd = encode_gripper_cmd(7, GRIPPER_CMD_MOVE_NORM, target=0.75, speed_fraction=0.5, effort_fraction=0.8)
        self.assertEqual(len(gcmd), 64)

    def test_ground_truth_json_parsing(self) -> None:
        raw = json.dumps(
            {
                "sim_time_ns": 1234000000,
                "x": 1.25,
                "y": -0.5,
                "z": 0.08,
                "yaw": 0.25,
                "qx": 0.0,
                "qy": 0.0,
                "qz": 0.12467,
                "qw": 0.99220,
                "vx": 0.8,
                "vy": 0.0,
                "wz": 0.1,
                "sim_ready": True,
                "contact_count": 1,
                "contact_seq": 3,
                "contacts": [
                    {
                        "sim_time_ns": 1234000000,
                        "self": "trolley_cart::base_link::chassis",
                        "other": "crate::link::box",
                        "px": 1.5,
                        "py": -0.5,
                        "pz": 0.2,
                        "nx": -1.0,
                        "ny": 0.0,
                        "nz": 0.0,
                        "depth_m": 0.002,
                        "force_n": 18.75,
                    }
                ],
                "wheel_caster_contact_count": 0,
                "wheel_caster_contact_seq": 0,
                "wheel_caster_contacts": [],
                "lidar_range_bias_m": {"0": 0.00012},
                "people": [
                    {
                        "id": "worker_0",
                        "model": "human_actor",
                        "role": "target",
                        "sim_time_ns": 1234000000,
                        "x": 3.0,
                        "y": -0.4,
                        "z": 0.0,
                        "yaw": 0.0,
                        "vx": 1.2,
                        "vy": 0.0,
                        "speed_mps": 1.2,
                        "actor_world_x": 2.97,
                        "actor_world_y": -0.4,
                        "actor_world_z": 0.0,
                        "actor_world_yaw": 0.0,
                        "actor_render_sim_time_ns": 1234000000,
                    }
                ],
            }
        ).encode("utf-8")
        gt = decode_ground_truth(raw)
        self.assertTrue(gt.sim_ready)
        self.assertTrue(gt.contacts_available)
        self.assertEqual(gt.contact_count, 1)
        self.assertEqual(gt.contacts[0].other_collider, "crate::link::box")
        self.assertAlmostEqual(gt.contacts[0].force_n, 18.75)
        self.assertEqual(gt.contacts[0].sim_time_ns, 1234000000)
        self.assertEqual(len(gt.people), 1)
        self.assertEqual(gt.people[0].id, "worker_0")
        self.assertAlmostEqual(gt.lidar_range_bias_m[0], 0.00012)


class TestEndpointsKinematicsAndLauncher(unittest.TestCase):
    def test_slot_endpoints_shift(self) -> None:
        ep0 = SlotEndpoints.for_slot(0)
        ep2 = SlotEndpoints.for_slot(2, host="127.0.0.1")
        self.assertEqual(ep0.wheel_state, "tcp://127.0.0.1:26550")
        self.assertEqual(ep0.ground_truth, "tcp://127.0.0.1:26595")
        self.assertEqual(ep2.wheel_state, "tcp://127.0.0.1:26750")
        self.assertEqual(ep2.lidar_0, "tcp://127.0.0.1:26760")
        self.assertEqual(ep2.ground_truth, "tcp://127.0.0.1:26795")

    def test_kinematics_loading_and_twist_roundtrip(self) -> None:
        self.assertEqual(canonical_robot_name("smart_cart"), "trolley_cart")
        self.assertEqual(canonical_robot_name("lifter"), "lifter_amr")
        for name in list_builtin_robots():
            k = load_robot_kinematics(name, repo_root=REPO_ROOT)
            wl, wr = k.twist_to_wheel_rad_s(0.4, 0.25, clamp=False)
            v, w = k.wheel_rad_s_to_twist(wl, wr)
            self.assertAlmostEqual(v, 0.4, places=9)
            self.assertAlmostEqual(w, 0.25, places=9)

        sc = load_robot_kinematics("smart_cart", repo_root=REPO_ROOT)
        wl_c, wr_c = sc.twist_to_wheel_rad_s(99.0, 0.0, clamp=True)
        self.assertAlmostEqual(wl_c, sc.max_wheel_speed_rad_s, places=6)
        self.assertAlmostEqual(wr_c, sc.max_wheel_speed_rad_s, places=6)
        self.assertIn("lidar_0", sc.sensors)

    def test_sim_process_command_assembly(self) -> None:
        sp = SimProcess(
            robot="tb3_pi_omx",
            world="basic/calibration_room.sdf",
            slot=1,
            enable_arm=True,
            enable_gripper=True,
            wrist_camera="orbbec_gemini_336",
            enable_cameras=True,
            expose_ground_truth=True,
            repo_root=REPO_ROOT,
        )
        cmd = sp.build_command(dry_run=True)
        self.assertIn("--robot", cmd)
        self.assertIn("tb3_pi_omx", cmd)
        self.assertIn("--enable-arm", cmd)
        self.assertIn("--enable-gripper", cmd)
        self.assertIn("--wrist-camera", cmd)
        self.assertIn("orbbec_gemini_336", cmd)
        self.assertIn("--slot", cmd)
        self.assertIn("1", cmd)
        self.assertIn("--enable-cameras", cmd)
        self.assertIn("--expose-ground-truth", cmd)
        self.assertIn("--dry-run", cmd)


class TestRobotSimClientLoopback(unittest.TestCase):
    def test_full_zmq_roundtrip_and_clean_stop(self) -> None:
        ctx = zmq.Context()
        w_pub = ctx.socket(zmq.PUB)
        l_pub = ctx.socket(zmq.PUB)
        i_pub = ctx.socket(zmq.PUB)
        gt_pub = ctx.socket(zmq.PUB)
        cmd_pull = ctx.socket(zmq.PULL)
        cam_rep = ctx.socket(zmq.REP)
        for s in (w_pub, l_pub, i_pub, gt_pub, cmd_pull, cam_rep):
            s.setsockopt(zmq.LINGER, 0)

        p_ws = w_pub.bind_to_random_port("tcp://127.0.0.1")
        p_l0 = l_pub.bind_to_random_port("tcp://127.0.0.1")
        p_imu = i_pub.bind_to_random_port("tcp://127.0.0.1")
        p_gt = gt_pub.bind_to_random_port("tcp://127.0.0.1")
        p_wc = cmd_pull.bind_to_random_port("tcp://127.0.0.1")
        p_cr = cam_rep.bind_to_random_port("tcp://127.0.0.1")

        stop_evt = threading.Event()
        received_cmds: list[bytes] = []

        def server_loop() -> None:
            seq = 0
            while not stop_evt.is_set():
                seq += 1
                now = mono_ns()
                ws = (
                    _pack_hdr(MSG_WHEEL_STATE, 0, 0, seq, now, 64)
                    + struct.pack("<dddddddB3xI", 1.0, 1.0, 2.0, 2.0, 0.1, 0.1, 48.0, 1, 0)
                )
                ls = encode_lidar_scan(
                    0,
                    seq,
                    now,
                    now - 10_000_000,
                    now,
                    0.0,
                    math.pi / 2.0,
                    0.05,
                    25.0,
                    1,
                    [1.5, 2.0, 0.0, 3.0],
                    flags=GZS1_HEADER_FLAG_ACQ_TIME_VALID,
                )
                imu = (
                    _pack_hdr(MSG_IMU_SAMPLE, 0, 0, seq, now, 88)
                    + struct.pack("<ddddddddddII", 0.0, 0.0, 9.81, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 1.0, 1, 0)
                )
                gt = json.dumps(
                    {
                        "sim_time_ns": seq * 20_000_000,
                        "x": 0.5,
                        "y": 0.0,
                        "z": 0.0,
                        "yaw": 0.0,
                        "qx": 0.0,
                        "qy": 0.0,
                        "qz": 0.0,
                        "qw": 1.0,
                        "vx": 0.171,
                        "vy": 0.0,
                        "wz": 0.0,
                        "sim_ready": True,
                        "contact_count": 0,
                        "contact_seq": 0,
                        "contacts": [],
                    }
                ).encode("utf-8")
                w_pub.send(ws)
                l_pub.send(ls)
                i_pub.send(imu)
                gt_pub.send(gt)
                while True:
                    try:
                        received_cmds.append(cmd_pull.recv(zmq.NOBLOCK))
                    except zmq.Again:
                        break
                try:
                    _ = cam_rep.recv(zmq.NOBLOCK)
                    ep = b"tcp://127.0.0.1:26586"
                    entry = struct.pack("<iHHIIIdI", 4, 1, 0, 1920, 1080, CAMERA_FOURCC_MJPG, 30.0, len(ep)) + ep
                    payload = struct.pack("<BB2xiII", CAMERA_OP_CATALOG, 1, 0, 0, 1) + entry
                    cam_rep.send(_pack_hdr(MSG_CAMERA_REP, 0, 0, seq, now, len(payload)) + payload)
                except zmq.Again:
                    pass
                time.sleep(0.01)

        t = threading.Thread(target=server_loop, daemon=True)
        t.start()
        try:
            overrides = {
                "wheel_state": f"tcp://127.0.0.1:{p_ws}",
                "lidar_0": f"tcp://127.0.0.1:{p_l0}",
                "imu": f"tcp://127.0.0.1:{p_imu}",
                "ground_truth": f"tcp://127.0.0.1:{p_gt}",
                "wheel_cmd": f"tcp://127.0.0.1:{p_wc}",
                "camera_ctrl": f"tcp://127.0.0.1:{p_cr}",
            }
            with RobotSimClient(
                robot="trolley_cart",
                endpoint_overrides=overrides,
                expose_ground_truth=True,
                zmq_context=ctx,
            ) as client:
                snap = client.wait_ready(
                    timeout_s=5.0,
                    require_ground_truth=True,
                    require_sim_ready_flag=True,
                )
                self.assertIsNotNone(snap.wheels)
                self.assertIsNotNone(snap.lidar_0)
                self.assertTrue(snap.lidar_0.acquisition_time_valid)
                self.assertEqual(len(snap.lidar_0.to_xy()), 3)
                self.assertAlmostEqual(snap.imu.accel_mps2[2], 9.81, places=5)
                self.assertTrue(snap.ground_truth.sim_ready)
                self.assertTrue(snap.ground_truth.contacts_available)

                cats = client.get_camera_catalog(timeout_s=2.0)
                self.assertEqual(len(cats), 1)
                self.assertEqual(cats[0].device_id, 4)

                ok = client.send_twist(0.5, 0.0, watchdog_ms=300, nonblocking=False)
                self.assertTrue(ok)
                time.sleep(0.05)

            # After context exit, stop() and disable() were sent
            time.sleep(0.05)
            self.assertGreaterEqual(len(received_cmds), 3)
            # First cmd: non-zero forward velocity
            en0, wd0, lv0, rv0, _, _ = struct.unpack_from("<B3xIdddd", received_cmds[0], 32)
            self.assertEqual((en0, wd0), (1, 300))
            self.assertAlmostEqual(lv0, 0.5 / 0.0855, places=4)
            self.assertAlmostEqual(rv0, 0.5 / 0.0855, places=4)
            # Last cmd: disable (enable=0)
            en_last, _, lv_last, rv_last, _, _ = struct.unpack_from("<B3xIdddd", received_cmds[-1], 32)
            self.assertEqual((en_last, lv_last, rv_last), (0, 0.0, 0.0))
        finally:
            stop_evt.set()
            t.join(timeout=2.0)
            for s in (w_pub, l_pub, i_pub, gt_pub, cmd_pull, cam_rep):
                s.close(linger=0)
            ctx.term()

    def test_manipulator_arm_and_gripper_loopback(self) -> None:
        from robot_gz_sim import ARM_CMD_MOVE_JOINTS, ARM_CMD_STOP, GRIPPER_CMD_STOP, MSG_ARM_STATE

        ctx = zmq.Context()
        arm_pub = ctx.socket(zmq.PUB)
        grip_pub = ctx.socket(zmq.PUB)
        arm_pull = ctx.socket(zmq.PULL)
        grip_pull = ctx.socket(zmq.PULL)
        for s in (arm_pub, grip_pub, arm_pull, grip_pull):
            s.setsockopt(zmq.LINGER, 0)
        p_as = arm_pub.bind_to_random_port("tcp://127.0.0.1")
        p_gs = grip_pub.bind_to_random_port("tcp://127.0.0.1")
        p_ac = arm_pull.bind_to_random_port("tcp://127.0.0.1")
        p_gc = grip_pull.bind_to_random_port("tcp://127.0.0.1")

        stop_evt = threading.Event()
        arm_cmds: list[bytes] = []
        grip_cmds: list[bytes] = []

        def loop() -> None:
            seq = 0
            while not stop_evt.is_set():
                seq += 1
                now = mono_ns()
                model_b = b"openmanip_x".ljust(16, b"\x00")
                arm_payload = (
                    struct.pack("<II16sII", 3, 4, model_b, 0, 0)
                    + struct.pack("<4d", 0.1, -0.2, 0.3, 0.0)
                    + struct.pack("<4d", 0.0, 0.0, 0.0, 0.0)
                    + struct.pack("<4d", 0.0, 0.0, 0.0, 0.0)
                )
                grip_payload = struct.pack("<IIdddddd", 3, 0, 0.5, 0.049, 0.0, 0.0, 0.02, 0.078)
                arm_pub.send(_pack_hdr(MSG_ARM_STATE, 0, 0, seq, now, len(arm_payload)) + arm_payload)
                grip_pub.send(_pack_hdr(MSG_GRIPPER_STATE, 0, 0, seq, now, len(grip_payload)) + grip_payload)
                for sock, bucket in ((arm_pull, arm_cmds), (grip_pull, grip_cmds)):
                    while True:
                        try:
                            bucket.append(sock.recv(zmq.NOBLOCK))
                        except zmq.Again:
                            break
                time.sleep(0.01)

        th = threading.Thread(target=loop, daemon=True)
        th.start()
        try:
            overrides = {
                "arm_state": f"tcp://127.0.0.1:{p_as}",
                "gripper_state": f"tcp://127.0.0.1:{p_gs}",
                "arm_cmd": f"tcp://127.0.0.1:{p_ac}",
                "gripper_cmd": f"tcp://127.0.0.1:{p_gc}",
            }
            with RobotSimClient(
                robot="tb3_pi_omx",
                endpoint_overrides=overrides,
                enable_arm=True,
                enable_gripper=True,
                zmq_context=ctx,
            ) as client:
                snap = client.wait_ready(
                    timeout_s=5.0,
                    require_wheels=False,
                    require_lidar=False,
                    require_imu=False,
                    require_arm=True,
                    require_gripper=True,
                )
                self.assertEqual(snap.arm.model_id, "openmanip_x")
                self.assertEqual(len(snap.arm.pos_rad), 4)
                self.assertAlmostEqual(snap.gripper.position_norm, 0.5)
                self.assertTrue(bool(client.wait_arm_enabled(timeout_s=2.0).status_bits & 0x02))
                self.assertTrue(bool(client.wait_gripper_enabled(timeout_s=2.0).status_bits & 0x02))
                self.assertTrue(client.move_arm_joints([0.2, -0.3, 0.4, 0.1], speed_fraction=0.5, nonblocking=False))
                self.assertTrue(client.move_gripper(0.8, nonblocking=False))
                time.sleep(0.05)

            time.sleep(0.05)
            # Verify MOVE_JOINTS was received and last arm/gripper commands are STOP sent on close
            self.assertGreaterEqual(len(arm_cmds), 3)
            self.assertTrue(
                any(struct.unpack_from("<IId", c, 32)[:2] == (ARM_CMD_MOVE_JOINTS, 4) for c in arm_cmds)
            )
            kind_arm_stop, _, _ = struct.unpack_from("<IId", arm_cmds[-1], 32)
            self.assertEqual(kind_arm_stop, ARM_CMD_STOP)
            self.assertGreaterEqual(len(grip_cmds), 3)
            kind_grip_stop, _ = struct.unpack_from("<II", grip_cmds[-1], 32)
            self.assertEqual(kind_grip_stop, GRIPPER_CMD_STOP)
        finally:
            stop_evt.set()
            th.join(timeout=2.0)
            for s in (arm_pub, grip_pub, arm_pull, grip_pull):
                s.close(linger=0)
            ctx.term()


if __name__ == "__main__":
    unittest.main()
