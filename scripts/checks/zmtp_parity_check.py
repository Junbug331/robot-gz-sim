#!/usr/bin/env python3
"""Host-side zero-dependency ZMTP 3.0 parity and RTF check over loopback 127.0.0.1.

Connects strictly to host loopback ports (26550, 26551, 26560, 26570, 26595) served
through tcp_uds_relay.py, executes a deterministic scripted drive + spin + scan check,
verifies wall geometry and swept-LiDAR timing, and enforces the RTF >= min_rtf VOID rule
(exit 3 when RTF < min_rtf, never false FAIL).
"""

import argparse
import json
import math
import os
import select
import socket
import struct
import sys
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BRIDGE_SCRIPTS = os.path.abspath(
    os.path.join(SCRIPT_DIR, "..", "..", "ros2_ws", "src", "gazebo_sim_bridge", "scripts")
)
if BRIDGE_SCRIPTS not in sys.path:
    sys.path.insert(0, BRIDGE_SCRIPTS)

from gzs1_wire import decode_imu  # noqa: E402
from gzs1_wire import decode_lidar_scan  # noqa: E402
from gzs1_wire import decode_wheel_state  # noqa: E402
from gzs1_wire import encode_wheel_cmd  # noqa: E402

DISCLAIMER = "Generic diff-drive rig result — claims nothing about any physical robot."
WHEEL_RADIUS_M = 0.08
WHEEL_BASE_M = 0.50
ROOM_HALF_M = 4.90

ZMTP_GREETING = (
    b"\xff\x00\x00\x00\x00\x00\x00\x00\x00\x7f"
    + b"\x03\x00"
    + b"NULL"
    + (b"\x00" * 16)
    + b"\x00"
    + (b"\x00" * 31)
)


class CannotRunError(RuntimeError):
    """Raised when a required loopback simulator stream cannot be reached (exit 2)."""


def _recv_exact(sock: socket.socket, count: int, deadline: float) -> bytes:
    chunks = bytearray()
    while len(chunks) < count:
        rem = deadline - time.monotonic()
        if rem <= 0:
            raise TimeoutError("timed out reading ZMTP stream")
        sock.settimeout(rem)
        data = sock.recv(count - len(chunks))
        if not data:
            raise ConnectionError("ZMTP peer closed connection")
        chunks.extend(data)
    return bytes(chunks)


def _encode_zmtp_frame(flags: int, payload: bytes) -> bytes:
    if len(payload) < 256:
        return bytes((flags, len(payload))) + payload
    return bytes((flags | 0x02,)) + struct.pack(">Q", len(payload)) + payload


def _make_ready_frame(socket_type: str) -> bytes:
    stype = socket_type.encode("ascii")
    prop = b"\x0bSocket-Type" + struct.pack(">I", len(stype)) + stype
    body = b"\x05READY" + prop
    return _encode_zmtp_frame(0x04, body)


class ZmtpClient:
    """Minimal stdlib ZMTP 3.0 NULL-security client supporting SUB and PUSH over loopback TCP."""

    def __init__(self, host: str, port: int, socket_type: str, timeout_s: float = 10.0) -> None:
        self.host = host
        self.port = port
        self.socket_type = socket_type
        self.sock: socket.socket | None = None
        self._connect(timeout_s)

    def _connect(self, timeout_s: float) -> None:
        deadline = time.monotonic() + timeout_s
        last_err: Exception | None = None
        while time.monotonic() < deadline:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(min(1.0, max(0.1, deadline - time.monotonic())))
                sock.connect((self.host, self.port))
                sock.sendall(ZMTP_GREETING)
                peer_greet = _recv_exact(sock, 64, min(deadline, time.monotonic() + 2.0))
                if len(peer_greet) != 64 or peer_greet[0] != 0xFF:
                    raise ConnectionError("invalid ZMTP greeting from peer")
                sock.sendall(_make_ready_frame(self.socket_type))
                self._read_command(min(deadline, time.monotonic() + 2.0), sock)
                if self.socket_type == "SUB":
                    # ZMTP 3.0 subscribe-all (empty prefix): message frame with leading 0x01 byte.
                    sock.sendall(_encode_zmtp_frame(0x00, b"\x01"))
                self.sock = sock
                return
            except OSError as exc:
                last_err = exc
                sock.close()
                time.sleep(0.05)
        raise CannotRunError(f"failed ZMTP {self.socket_type} connect to {self.host}:{self.port}: {last_err}")

    @staticmethod
    def _read_command(deadline: float, sock: socket.socket) -> bytes:
        flags = _recv_exact(sock, 1, deadline)[0]
        if flags & 0x02:
            size = struct.unpack(">Q", _recv_exact(sock, 8, deadline))[0]
        else:
            size = _recv_exact(sock, 1, deadline)[0]
        return _recv_exact(sock, size, deadline)

    def send_message(self, payload: bytes) -> None:
        if self.sock is None:
            raise CannotRunError("ZMTP socket is closed")
        self.sock.settimeout(2.0)
        self.sock.sendall(_encode_zmtp_frame(0x00, payload))

    def recv_message(self, timeout_s: float) -> bytes | None:
        if self.sock is None:
            return None
        deadline = time.monotonic() + max(0.0, timeout_s)
        while True:
            rem = max(0.0, deadline - time.monotonic())
            ready, _, _ = select.select([self.sock], [], [], rem)
            if not ready:
                return None
            read_deadline = max(deadline, time.monotonic()) + 0.5
            flags = _recv_exact(self.sock, 1, read_deadline)[0]
            if flags & 0x02:
                size = struct.unpack(">Q", _recv_exact(self.sock, 8, read_deadline))[0]
            else:
                size = _recv_exact(self.sock, 1, read_deadline)[0]
            body = _recv_exact(self.sock, size, read_deadline)
            if flags & 0x04:
                if timeout_s <= 0.0 or time.monotonic() >= deadline:
                    return None
                continue
            return body

    def drain_all(self) -> list[bytes]:
        frames: list[bytes] = []
        while True:
            frame = self.recv_message(0.0)
            if frame is None:
                return frames
            frames.append(frame)

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            finally:
                self.sock = None


def _wait_stream(client: ZmtpClient, decoder, label: str, timeout_s: float):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = client.recv_message(min(0.2, max(0.01, deadline - time.monotonic())))
        if raw is not None:
            return decoder(raw)
    raise CannotRunError(f"timed out waiting {timeout_s:.1f}s for {label} on {client.host}:{client.port}")


def _wall_median_error(scan: dict, gt_x: float, gt_y: float, yaw: float) -> float:
    errs: list[float] = []
    amin = scan["angle_min"]
    ainc = scan["angle_inc"]
    sdir = scan["sweep_dir"]
    for i, rng in enumerate(scan["ranges"]):
        if rng <= 0.2 or rng >= 12.0:
            continue
        ang = yaw + amin + i * sdir * ainc
        wx = gt_x + 0.18 * math.cos(yaw) + rng * math.cos(ang)
        wy = gt_y + 0.18 * math.sin(yaw) + rng * math.sin(ang)
        if math.hypot(wx - 4.2, wy - 4.1) < 0.45:
            continue
        errs.append(
            min(
                abs(ROOM_HALF_M - wx),
                abs(-ROOM_HALF_M - wx),
                abs(ROOM_HALF_M - wy),
                abs(-ROOM_HALF_M - wy),
            )
        )
    if not errs:
        return 9.9
    errs.sort()
    return errs[len(errs) // 2]


def _host_load_text() -> str:
    try:
        l1, l5, l15 = os.getloadavg()
        return f"{l1:.2f},{l5:.2f},{l15:.2f}"
    except OSError:
        return "unknown"


def _angle_diff_deg(a_rad: float, b_rad: float) -> float:
    diff = math.atan2(math.sin(a_rad - b_rad), math.cos(a_rad - b_rad))
    return abs(math.degrees(diff))


# Derived parity thresholds (generic_diff_drive, calibration_room.sdf, 2.5 s fwd 0.60 m/s + 2.0 s spin 1.0 rad/s):
# C-CLK-1: keep sim-vs-wall skew across one 100 ms LiDAR turn <= 5 ms (0.5 * T_imu @ 100 Hz) ==> RTF >= 0.95.
DEFAULT_MIN_RTF = 0.95
# At the warning threshold, the clock contribution to wheel-odometry error is 1/0.99 - 1 ≈ 1.0101%.
DEFAULT_WARN_RTF = 0.99
# 0.90 * 1.46 m = 1.314 m analytical travel (0.60 m/s * 2.5 s with 14/18 rad/s^2 ramps), 10% slip/radius margin.
MIN_TRAVEL_M = 1.314
# Analytical 87.6 deg spin +/- 5%: 87.6 * 0.95 = 83.22 -> 83.2 deg; 87.6 * 1.05 = 91.98 -> 92.0 deg.
MIN_DYAW_DEG = 83.2
MAX_DYAW_DEG = 92.0
# 2.5 * lidar_noise_std_m (2.5 * 0.008 m, FIDELITY.md B-L4).
MAX_STATIC_WALL_MED_M = 0.020
# (19/20) * 100000 us = 95000 us sweep span (B-L4) minus 1 slice (5000 us).
MIN_OFFSET_SPAN_US = 90000
# ceil(0.85 * expected) over 4.5 s: ceil(38.25) = 39 scans @ 10 Hz; ceil(382.5) = 383 wheel/IMU @ 100 Hz.
MIN_LIDAR_SCANS = 39
MIN_WHEEL_STATES = 383
MIN_IMU_SAMPLES = 383
# SDF default gravity (9.80 m/s^2) +/- 5-sigma mean noise+bias-walk (5*sqrt(0.02^2/383 + 0.001^2*4.5) = 0.012)
# plus chassis pitch margin during 14/18 rad/s^2 ramps (9.80*(1 - cos(0.08)) = 0.031) = 0.043 -> 0.045 m/s^2 (B-I4).
EXPECTED_GRAVITY_MPS2 = 9.80
MAX_IMU_AZ_ERR_MPS2 = 0.045


def run_parity_check(host: str, mode_label: str, min_rtf: float, timeout_s: float) -> int:
    print(DISCLAIMER, flush=True)
    gt_sub = wh_sub = lidar_sub = imu_sub = cmd_push = None
    try:
        gt_sub = ZmtpClient(host, 26595, "SUB", timeout_s=timeout_s)
        wh_sub = ZmtpClient(host, 26550, "SUB", timeout_s=timeout_s)
        lidar_sub = ZmtpClient(host, 26560, "SUB", timeout_s=timeout_s)
        imu_sub = ZmtpClient(host, 26570, "SUB", timeout_s=timeout_s)
        cmd_push = ZmtpClient(host, 26551, "PUSH", timeout_s=timeout_s)

        gt0 = _wait_stream(gt_sub, lambda b: json.loads(b.decode("utf-8")), "ground_truth", timeout_s)
        _wait_stream(wh_sub, decode_wheel_state, "wheel_state", timeout_s)
        scan0 = _wait_stream(lidar_sub, decode_lidar_scan, "lidar_0", timeout_s)
        _wait_stream(imu_sub, decode_imu, "imu", timeout_s)

        # Drain backlog and anchor measurement window on a fresh ground-truth frame.
        gt_sub.drain_all()
        wh_sub.drain_all()
        lidar_sub.drain_all()
        imu_sub.drain_all()
        gt_start = _wait_stream(gt_sub, lambda b: json.loads(b.decode("utf-8")), "ground_truth", 5.0)
        wall_start = time.monotonic()
        sim_start_ns = int(gt_start["sim_time_ns"])

        seq = 1
        gt_prev = gt_start
        gt_travel = 0.0
        wheel_count = 0
        imu_az_vals: list[float] = []
        lidar_scans: list[tuple[dict, dict]] = []

        def run_phase(v_mps: float, w_radps: float, sim_dur_s: float, max_wall_s: float) -> dict:
            nonlocal seq, gt_prev, gt_travel, wheel_count
            wl = (v_mps - 0.5 * WHEEL_BASE_M * w_radps) / WHEEL_RADIUS_M
            wr = (v_mps + 0.5 * WHEEL_BASE_M * w_radps) / WHEEL_RADIUS_M
            phase_sim0 = int(gt_prev["sim_time_ns"])
            phase_wall0 = time.monotonic()
            while True:
                cmd_push.send_message(encode_wheel_cmd(seq, True, wl, wr))
                seq += 1
                for raw in wh_sub.drain_all():
                    decode_wheel_state(raw)
                    wheel_count += 1
                for raw in imu_sub.drain_all():
                    imu_az_vals.append(decode_imu(raw)["accel"][2])
                for raw in gt_sub.drain_all():
                    gt_cur = json.loads(raw.decode("utf-8"))
                    gt_travel += math.hypot(gt_cur["x"] - gt_prev["x"], gt_cur["y"] - gt_prev["y"])
                    gt_prev = gt_cur
                for raw in lidar_sub.drain_all():
                    lidar_scans.append((decode_lidar_scan(raw), gt_prev))
                elapsed_sim_s = (int(gt_prev["sim_time_ns"]) - phase_sim0) * 1e-9
                if elapsed_sim_s >= sim_dur_s or (time.monotonic() - phase_wall0) >= max_wall_s:
                    return gt_prev
                time.sleep(0.02)

        gt_after_fwd = run_phase(0.60, 0.0, sim_dur_s=2.5, max_wall_s=8.0)
        gt_after_spin = run_phase(0.0, 1.0, sim_dur_s=2.0, max_wall_s=7.0)
        cmd_push.send_message(encode_wheel_cmd(seq, False, 0.0, 0.0))
        wall_end = time.monotonic()
        sim_end_ns = int(gt_after_spin["sim_time_ns"])

        wall_s = max(1e-6, wall_end - wall_start)
        sim_s = max(0.0, (sim_end_ns - sim_start_ns) * 1e-9)
        rtf = sim_s / wall_s
        dyaw_deg = _angle_diff_deg(gt_after_spin["yaw"], gt_after_fwd["yaw"])
        static_wall_med = _wall_median_error(scan0, gt0["x"], gt0["y"], gt0["yaw"])
        last_scan = lidar_scans[-1][0] if lidar_scans else scan0
        offset_span_us = (
            (last_scan["offsets_us"][-1] - last_scan["offsets_us"][0]) if last_scan["offsets_us"] else 0
        )
        imu_mean_az = (sum(imu_az_vals) / len(imu_az_vals)) if imu_az_vals else 0.0
        load_str = _host_load_text()

        print(
            f"PARITY_METRICS mode={mode_label} rtf={rtf:.4f} sim_s={sim_s:.3f} wall_s={wall_s:.3f} "
            f"travel_m={gt_travel:.4f} dyaw_deg={dyaw_deg:.2f} static_wall_med_m={static_wall_med:.4f} "
            f"offset_span_us={offset_span_us} lidar_n={len(lidar_scans)} wheel_n={wheel_count} "
            f"imu_n={len(imu_az_vals)} imu_az={imu_mean_az:.3f} host_load={load_str}",
            flush=True,
        )

        if rtf < min_rtf:
            print(
                f"VERDICT (parity, mode={mode_label}): VOID rtf={rtf:.4f} < min_rtf={min_rtf:.2f} "
                f"host_load={load_str}",
                flush=True,
            )
            return 3

        failed: list[str] = []
        if gt_travel < MIN_TRAVEL_M:
            failed.append(f"travel_m={gt_travel:.4f}<{MIN_TRAVEL_M}")
        if not (MIN_DYAW_DEG <= dyaw_deg <= MAX_DYAW_DEG):
            failed.append(f"dyaw_deg={dyaw_deg:.2f} not in [{MIN_DYAW_DEG},{MAX_DYAW_DEG}]")
        if static_wall_med > MAX_STATIC_WALL_MED_M:
            failed.append(f"static_wall_med_m={static_wall_med:.4f}>{MAX_STATIC_WALL_MED_M}")
        if offset_span_us < MIN_OFFSET_SPAN_US:
            failed.append(f"offset_span_us={offset_span_us}<{MIN_OFFSET_SPAN_US}")
        if len(lidar_scans) < MIN_LIDAR_SCANS:
            failed.append(f"lidar_n={len(lidar_scans)}<{MIN_LIDAR_SCANS}")
        if wheel_count < MIN_WHEEL_STATES:
            failed.append(f"wheel_n={wheel_count}<{MIN_WHEEL_STATES}")
        if len(imu_az_vals) < MIN_IMU_SAMPLES:
            failed.append(f"imu_n={len(imu_az_vals)}<{MIN_IMU_SAMPLES}")
        if abs(imu_mean_az - EXPECTED_GRAVITY_MPS2) > MAX_IMU_AZ_ERR_MPS2:
            failed.append(
                f"|imu_az-{EXPECTED_GRAVITY_MPS2:.2f}|={abs(imu_mean_az - EXPECTED_GRAVITY_MPS2):.3f}>{MAX_IMU_AZ_ERR_MPS2}"
            )

        ok = not failed
        fail_suffix = f" failed=[{'; '.join(failed)}]" if failed else ""
        print(
            f"VERDICT (parity, mode={mode_label}): {'PASS' if ok else 'FAIL'} "
            f"rtf={rtf:.4f} min_rtf={min_rtf:.2f} host_load={load_str}{fail_suffix}",
            flush=True,
        )
        return 0 if ok else 1
    except (CannotRunError, ConnectionError, TimeoutError, ValueError, OSError) as exc:
        print(f"CANNOT RUN (parity, mode={mode_label}): {exc}", flush=True)
        return 2
    finally:
        for client in (cmd_push, gt_sub, wh_sub, lidar_sub, imu_sub):
            if client is not None:
                client.close()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--mode-label", default="headless")
    parser.add_argument("--min-rtf", type=float, default=DEFAULT_MIN_RTF)
    parser.add_argument("--timeout-s", type=float, default=25.0)
    parser.add_argument(
        "--print-default-min-rtf",
        action="store_true",
        help="Print the single-source DEFAULT_MIN_RTF (C-CLK-1) and exit 0.",
    )
    args = parser.parse_args(argv)
    if args.print_default_min_rtf:
        print(f"{DEFAULT_MIN_RTF:.2f}")
        return 0
    return run_parity_check(args.host, args.mode_label, args.min_rtf, args.timeout_s)


if __name__ == "__main__":
    sys.exit(main())
