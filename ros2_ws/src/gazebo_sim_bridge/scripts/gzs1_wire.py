#!/usr/bin/env python3
"""Minimal GZS1 binary wire encoder/decoder for simulator gate verification.

Matches sim/robot-gz-sim/PROTOCOL.md and sim/robot-gz-sim/cpp/tests/golden_frames.json
byte-for-byte. Run directly (including under python3 -O) with a path to golden_frames.json to
verify all 5 frame types.
"""

import json
import os
import struct
import sys
import time

GZS1_MAGIC = 0x31535A47
GZS1_HEADER_FLAG_ACQ_TIME_VALID = 0x0001
GZS1_HEADER_FLAG_SIM_TIME = 0x0002
PLUGIN_WCMD_MAGIC = 0x444D4357


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def mono_ns():
    return time.monotonic_ns()


def encode_wheel_cmd(seq, enable, left_vel, right_vel, watchdog_ms=400, accel=14.0, decel=18.0, stamp_ns=None):
    hdr = struct.pack(
        "<IHHHHIqII",
        GZS1_MAGIC,
        1,
        101,
        0,
        0,
        seq,
        mono_ns() if stamp_ns is None else int(stamp_ns),
        40,
        0,
    )
    payload = struct.pack(
        "<B3xIdddd",
        1 if enable else 0,
        watchdog_ms,
        float(left_vel),
        float(right_vel),
        float(accel),
        float(decel),
    )
    return hdr + payload


def encode_plugin_wheel_cmd(enable, left_vel, right_vel, watchdog_ms=400, accel=14.0, decel=18.0, stamp_ns=None):
    return struct.pack(
        "<IBIddddq",
        PLUGIN_WCMD_MAGIC,
        1 if enable else 0,
        watchdog_ms,
        float(left_vel),
        float(right_vel),
        float(accel),
        float(decel),
        mono_ns() if stamp_ns is None else int(stamp_ns),
    )


def decode_header_with_flags(buf):
    if len(buf) < 32:
        raise ValueError("short GZS1 frame")
    magic, ver, mtype, sid, flags, seq, stamp_ns, pbytes, _ = struct.unpack_from("<IHHHHIqII", buf, 0)
    if magic != GZS1_MAGIC or ver != 1 or pbytes != len(buf) - 32:
        raise ValueError(f"bad GZS1 header magic={magic:#x} ver={ver} pbytes={pbytes} len={len(buf)}")
    return mtype, sid, flags, seq, stamp_ns


def decode_header(buf):
    mtype, sid, _, seq, stamp_ns = decode_header_with_flags(buf)
    return mtype, sid, seq, stamp_ns


def decode_wheel_state(buf):
    mtype, _, seq, stamp_ns = decode_header(buf)
    if mtype != 1:
        raise ValueError(f"expected type 1 got {mtype}")
    lp, rp, lv, rv, le, re, vbus, en, fmask = struct.unpack_from("<dddddddB3xI", buf, 32)
    return {
        "seq": seq,
        "stamp_ns": stamp_ns,
        "lp": lp,
        "rp": rp,
        "lv": lv,
        "rv": rv,
        "le": le,
        "re": re,
        "vbus": vbus,
        "enabled": en == 1,
        "fault_mask": fmask,
    }


def encode_lidar_scan(
    sensor_id,
    seq,
    stamp_ns,
    scan_start_ns,
    scan_end_ns,
    angle_min,
    angle_inc,
    range_min,
    range_max,
    sweep_dir,
    ranges,
    intensities=(),
    offsets_us=(),
    flags=0,
):
    n = len(ranges)
    ic = len(intensities)
    tc = len(offsets_us)
    payload_bytes = 48 + 4 * n + 4 * ic + 4 * tc
    hdr = struct.pack(
        "<IHHHHIqII",
        GZS1_MAGIC,
        1,
        2,
        int(sensor_id),
        int(flags) & 0xFFFF,
        int(seq),
        int(stamp_ns),
        payload_bytes,
        0,
    )
    meta = struct.pack(
        "<qqffffiIII",
        int(scan_start_ns),
        int(scan_end_ns),
        float(angle_min),
        float(angle_inc),
        float(range_min),
        float(range_max),
        int(sweep_dir),
        n,
        ic,
        tc,
    )
    parts = [hdr, meta]
    if n:
        parts.append(struct.pack(f"<{n}f", *[float(r) for r in ranges]))
    if ic:
        parts.append(struct.pack(f"<{ic}f", *[float(v) for v in intensities]))
    if tc:
        parts.append(struct.pack(f"<{tc}i", *[int(t) for t in offsets_us]))
    return b"".join(parts)


def decode_lidar_scan(buf):
    mtype, sid, flags, seq, stamp_ns = decode_header_with_flags(buf)
    if mtype != 2:
        raise ValueError(f"expected type 2 got {mtype}")
    s_ns, e_ns, amin, ainc, rmin, rmax, sdir, n, ic, tc = struct.unpack_from("<qqffffiIII", buf, 32)
    off = 80
    ranges = struct.unpack_from(f"<{n}f", buf, off)
    off += 4 * n
    intensities = struct.unpack_from(f"<{ic}f", buf, off) if ic else ()
    off += 4 * ic
    offsets_us = struct.unpack_from(f"<{tc}i", buf, off) if tc else ()
    return {
        "sensor_id": sid,
        "flags": flags,
        "seq": seq,
        "stamp_ns": stamp_ns,
        "scan_start_ns": s_ns,
        "scan_end_ns": e_ns,
        "angle_min": amin,
        "angle_inc": ainc,
        "range_min": rmin,
        "range_max": rmax,
        "sweep_dir": sdir,
        "ranges": ranges,
        "intensities": intensities,
        "offsets_us": offsets_us,
    }


def decode_imu(buf):
    mtype, _, seq, stamp_ns = decode_header(buf)
    if mtype != 3:
        raise ValueError(f"expected type 3 got {mtype}")
    vals = struct.unpack_from("<ddddddddddII", buf, 32)
    return {
        "seq": seq,
        "stamp_ns": stamp_ns,
        "accel": vals[0:3],
        "gyro": vals[3:6],
        "quat": vals[6:10],
        "flags": vals[10],
    }


def decode_lift_frame(buf):
    mtype, _, seq, stamp_ns = decode_header(buf)
    if mtype != 4:
        raise ValueError(f"expected type 4 got {mtype}")
    can_id, dlc = struct.unpack_from("<IB3x", buf, 32)
    data = list(buf[40:48])
    return {"seq": seq, "stamp_ns": stamp_ns, "can_id": can_id, "dlc": dlc, "data": data}


def decode_arm_state(buf):
    mtype, _, seq, stamp_ns = decode_header(buf)
    if mtype != 5:
        raise ValueError(f"expected type 5 got {mtype}")
    status_bits, n, raw_model, dio_in, dio_out = struct.unpack_from("<II16sII", buf, 32)
    if n == 0 or n > 12 or len(buf) != 64 + 24 * n:
        raise ValueError(f"bad arm_state joint_count={n} len={len(buf)}")
    model_id = raw_model.split(b"\x00", 1)[0].decode("ascii")
    off = 64
    pos = list(struct.unpack_from(f"<{n}d", buf, off))
    off += 8 * n
    vel = list(struct.unpack_from(f"<{n}d", buf, off))
    off += 8 * n
    eff = list(struct.unpack_from(f"<{n}d", buf, off))
    return {
        "seq": seq,
        "stamp_ns": stamp_ns,
        "status_bits": status_bits,
        "model_id": model_id,
        "digital_in_bits": dio_in,
        "digital_out_bits": dio_out,
        "pos_rad": pos,
        "vel_rad_s": vel,
        "effort_nm": eff,
    }


def encode_arm_cmd(seq, kind, scalar=0.0, target_rad=(), stamp_ns=None):
    n = len(target_rad)
    payload_bytes = 16 + 8 * n
    hdr = struct.pack(
        "<IHHHHIqII",
        GZS1_MAGIC,
        1,
        102,
        0,
        0,
        seq,
        mono_ns() if stamp_ns is None else int(stamp_ns),
        payload_bytes,
        0,
    )
    payload = struct.pack("<IId", int(kind), n, float(scalar))
    if n:
        payload += struct.pack(f"<{n}d", *[float(q) for q in target_rad])
    return hdr + payload


def decode_gripper_state(buf):
    mtype, _, seq, stamp_ns = decode_header(buf)
    if mtype != 10:
        raise ValueError(f"expected type 10 got {mtype}")
    if len(buf) != 88:
        raise ValueError(f"bad gripper_state len={len(buf)} (expected 88)")
    status_bits, kind, pos_norm, pos_phys, vel_phys, eff_phys, min_phys, max_phys = struct.unpack_from(
        "<IIdddddd", buf, 32
    )
    return {
        "seq": seq,
        "stamp_ns": stamp_ns,
        "status_bits": status_bits,
        "kind": kind,
        "position_norm": pos_norm,
        "position_phys": pos_phys,
        "velocity_phys": vel_phys,
        "effort_phys": eff_phys,
        "min_phys": min_phys,
        "max_phys": max_phys,
    }


def encode_gripper_cmd(seq, kind, target=0.0, speed_fraction=1.0, effort_fraction=1.0, stamp_ns=None):
    hdr = struct.pack(
        "<IHHHHIqII",
        GZS1_MAGIC,
        1,
        104,
        0,
        0,
        seq,
        mono_ns() if stamp_ns is None else int(stamp_ns),
        32,
        0,
    )
    payload = struct.pack(
        "<IIddd",
        int(kind),
        0,
        float(target),
        float(speed_fraction),
        float(effort_fraction),
    )
    return hdr + payload


def verify_golden_json(path):
    with open(path, encoding="utf-8") as handle:
        doc = json.load(handle)
    checked = 0
    for frame in doc["frames"]:
        raw = bytes.fromhex(frame["hex"])
        p = frame["payload"]
        name = frame["name"]
        if name == "wheel_state":
            d = decode_wheel_state(raw)
            _require(d["seq"] == frame["seq"] and d["stamp_ns"] == frame["stamp_mono_ns"],
                     f"wheel_state header mismatch: {d}")
            _require(d["lp"] == p["left_pos_rad"] and d["rp"] == p["right_pos_rad"],
                     f"wheel_state pos mismatch: {d}")
            _require(d["lv"] == p["left_vel_rad_s"] and d["rv"] == p["right_vel_rad_s"],
                     f"wheel_state vel mismatch: {d}")
            _require(d["vbus"] == p["bus_voltage_v"] and d["enabled"] == p["enabled"],
                     f"wheel_state status mismatch: {d}")
            _require(d["fault_mask"] == p["fault_mask"], f"wheel_state fault_mask mismatch: {d}")
        elif name == "wheel_cmd":
            enc = encode_wheel_cmd(
                frame["seq"],
                p["enable"],
                p["left_vel_rad_s"],
                p["right_vel_rad_s"],
                p["watchdog_ms"],
                p["accel_limit_rad_s2"],
                p["decel_limit_rad_s2"],
                stamp_ns=frame["stamp_mono_ns"],
            )
            _require(enc == raw, f"wheel_cmd mismatch: {enc.hex()} != {raw.hex()}")
        elif name == "lidar_scan":
            d = decode_lidar_scan(raw)
            _require(d["sensor_id"] == frame["sensor_id"] and d["sweep_dir"] == p["sweep_direction"],
                     f"lidar_scan header mismatch: {d}")
            _require(list(d["ranges"]) == p["ranges_m"] and list(d["intensities"]) == p["intensities"],
                     f"lidar_scan arrays mismatch: {d}")
            _require(list(d["offsets_us"]) == p["beam_time_offset_us"],
                     f"lidar_scan offsets mismatch: {d}")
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
            _require(enc == raw, f"lidar_scan roundtrip mismatch: {enc.hex()} != {raw.hex()}")
        elif name == "imu_sample":
            d = decode_imu(raw)
            _require(list(d["accel"]) == p["accel_mps2"] and list(d["gyro"]) == p["gyro_rad_s"],
                     f"imu_sample vectors mismatch: {d}")
            _require(list(d["quat"]) == p["quat_xyzw"] and d["flags"] == p["flags"],
                     f"imu_sample quat/flags mismatch: {d}")
        elif name == "lift_frame":
            d = decode_lift_frame(raw)
            _require(d["can_id"] == p["can_id"] and d["dlc"] == p["dlc"] and d["data"] == p["data"],
                     f"lift_frame mismatch: {d}")
        elif name == "arm_state":
            d = decode_arm_state(raw)
            _require(d["seq"] == frame["seq"] and d["stamp_ns"] == frame["stamp_mono_ns"],
                     f"arm_state header mismatch: {d}")
            _require(d["status_bits"] == p["status_bits"] and d["model_id"] == p["model_id"],
                     f"arm_state status/model mismatch: {d}")
            _require(d["pos_rad"] == p["pos_rad"] and d["vel_rad_s"] == p["vel_rad_s"]
                     and d["effort_nm"] == p["effort_nm"], f"arm_state arrays mismatch: {d}")
        elif name == "arm_cmd":
            enc = encode_arm_cmd(
                frame["seq"],
                p["kind"],
                p["scalar"],
                p["target_rad"],
                stamp_ns=frame["stamp_mono_ns"],
            )
            _require(enc == raw, f"arm_cmd mismatch: {enc.hex()} != {raw.hex()}")
        else:
            raise ValueError(f"unexpected golden frame: {name}")
        checked += 1
    _require(checked == 7, f"expected 7 golden frames, checked {checked}")
    return checked


if __name__ == "__main__":
    json_path = sys.argv[1] if len(sys.argv) > 1 else os.environ.get(
        "GZS1_GOLDEN_FRAMES_JSON", "/opt/gazebo_sim/golden_frames.json"
    )
    n = verify_golden_json(json_path)
    print(f"GZS1_PYTHON_GOLDEN_PARITY: PASS ({n}/7 frames matched {json_path})")
