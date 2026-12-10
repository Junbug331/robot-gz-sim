#!/usr/bin/env python3
"""IMU white noise, bias random walk, transport latency, and 7-class fault injection gate."""

import math
import time

import zmq

from gzs1_wire import decode_imu
from gzs1_wire import decode_lidar_scan
from gzs1_wire import decode_wheel_state
from gzs1_wire import mono_ns
from sim_gate_common import CannotRunError
from sim_gate_common import call_fault_service
from sim_gate_common import drain_latest
from sim_gate_common import open_sub
from sim_gate_common import wait_for_stream


def run_imu_and_faults_gate(host, timeout_s):
    ctx = zmq.Context.instance()
    imu_sub = open_sub(ctx, f"tcp://{host}:26570")
    lidar_sub = open_sub(ctx, f"tcp://{host}:26560")
    wh_sub = open_sub(ctx, f"tcp://{host}:26550")
    try:
        wait_for_stream(imu_sub, decode_imu, "imu", timeout_s)
        wait_for_stream(lidar_sub, decode_lidar_scan, "lidar_0", timeout_s)
        wait_for_stream(wh_sub, decode_wheel_state, "wheel_state", timeout_s)

        az_vals = []
        gz_vals = []
        lat_ms = []
        drain_latest(imu_sub, decode_imu)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:
            try:
                raw = imu_sub.recv(zmq.NOBLOCK)
            except zmq.Again:
                time.sleep(0.005)
                continue
            now_ns = mono_ns()
            sample = decode_imu(raw)
            az_vals.append(sample["accel"][2])
            gz_vals.append(sample["gyro"][2])
            lat_ms.append((now_ns - sample["stamp_ns"]) * 1e-6)
        if len(az_vals) < 50:
            raise CannotRunError(f"insufficient IMU samples collected ({len(az_vals)})")

        mean_az = sum(az_vals) / len(az_vals)
        mean_gz = sum(gz_vals) / len(gz_vals)
        std_az = math.sqrt(sum((v - mean_az) ** 2 for v in az_vals) / len(az_vals))
        std_gz = math.sqrt(sum((v - mean_gz) ** 2 for v in gz_vals) / len(gz_vals))
        med_lat = sorted(lat_ms)[len(lat_ms) // 2]
        mid = len(gz_vals) // 2
        bias_walk = abs(
            sum(gz_vals[mid:]) / max(1, len(gz_vals) - mid) - sum(gz_vals[:mid]) / max(1, mid)
        )

        call_fault_service("imu_bias_step", 0.5, 0.55)
        time.sleep(0.12)
        drain_latest(imu_sub, decode_imu)
        step_gz = []
        t1 = time.monotonic()
        while time.monotonic() - t1 < 0.25:
            try:
                step_gz.append(decode_imu(imu_sub.recv(zmq.NOBLOCK))["gyro"][2])
            except zmq.Again:
                time.sleep(0.005)
        mean_step_gz = sum(step_gz) / max(1, len(step_gz))
        time.sleep(0.35)

        call_fault_service("imu_silence", 0.0, 4.0)
        time.sleep(0.15)
        drain_latest(imu_sub, decode_imu)
        time.sleep(0.35)
        imu_silenced = drain_latest(imu_sub, decode_imu) is None
        call_fault_service("clear_all", 0.0, 0.0)
        wait_for_stream(imu_sub, decode_imu, "imu_recovery", timeout_s=5.0)

        call_fault_service("lidar_beam_dropout", 0.5, 0.55, sensor_id=0)
        time.sleep(0.20)
        drain_latest(lidar_sub, decode_lidar_scan)
        sc_drop = wait_for_stream(lidar_sub, decode_lidar_scan, "lidar_drop", timeout_s=5.0)
        valid_drop = sum(1 for r in sc_drop["ranges"] if r > 0.0) / len(sc_drop["ranges"])
        time.sleep(0.45)

        call_fault_service("lidar_silence", 0.0, 4.0, sensor_id=0)
        time.sleep(0.20)
        drain_latest(lidar_sub, decode_lidar_scan)
        time.sleep(0.35)
        lidar_silenced = drain_latest(lidar_sub, decode_lidar_scan) is None
        call_fault_service("clear_all", 0.0, 0.0)
        wait_for_stream(lidar_sub, decode_lidar_scan, "lidar_recovery", timeout_s=5.0)

        call_fault_service("wheel_slip_burst", 8.0, 0.45)
        time.sleep(0.12)
        ws_slip = wait_for_stream(wh_sub, decode_wheel_state, "wheel_slip", timeout_s=5.0)
        slip_bit = (ws_slip["fault_mask"] & 1) != 0
        time.sleep(0.65)

        call_fault_service("encoder_dropout", 0.0, 4.0)
        time.sleep(0.15)
        ws_enc = wait_for_stream(wh_sub, decode_wheel_state, "wheel_enc", timeout_s=5.0)
        enc_bit = (ws_enc["fault_mask"] & 2) != 0

        call_fault_service("wheel_stream_silence", 0.0, 4.0)
        time.sleep(0.15)
        drain_latest(wh_sub, decode_wheel_state)
        time.sleep(0.35)
        wh_silenced = drain_latest(wh_sub, decode_wheel_state) is None
        call_fault_service("clear_all", 0.0, 0.0)
        wait_for_stream(wh_sub, decode_wheel_state, "wheel_recovery", timeout_s=5.0)

        print(
            f"GATE_IMU_AND_FAULTS n_imu={len(az_vals)} mean_az={mean_az:.3f} std_az={std_az:.4f} "
            f"std_gz={std_gz:.5f} bias_walk_delta={bias_walk:.6f} med_lat_ms={med_lat:.2f} "
            f"step_gz={mean_step_gz:.3f} imu_silenced={imu_silenced} lidar_drop_valid={valid_drop:.3f} "
            f"lidar_silenced={lidar_silenced} slip_bit={slip_bit} enc_bit={enc_bit} wh_silenced={wh_silenced}"
        )
        observed_faults = (
            int(abs(mean_step_gz - 0.5) < 0.1)
            + int(imu_silenced)
            + int(0.30 <= valid_drop <= 0.70)
            + int(lidar_silenced)
            + int(slip_bit)
            + int(enc_bit)
            + int(wh_silenced)
        )
        ok = (
            abs(mean_az - 9.81) < 0.3
            and std_az > 0.005
            and std_gz > 0.0005
            and 6.0 <= med_lat <= 35.0
            and observed_faults == 7
        )
        return ok, False, (observed_faults > 0), observed_faults
    finally:
        imu_sub.close()
        lidar_sub.close()
        wh_sub.close()
