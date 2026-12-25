"""GZS1 v1 binary wire codec and GZ_GROUND_TRUTH JSON parser.

Matches PROTOCOL.md and cpp/tests/golden_frames.json byte-for-byte.
All wire integers and IEEE-754 floats/doubles are little-endian with zero
implicit padding.
"""

from __future__ import annotations

import io
import json
import math
import struct
import time
from dataclasses import dataclass, field
from typing import Any, Sequence

GZS1_MAGIC = 0x31535A47  # ASCII "GZS1"
GZS1_VERSION = 1
GZS1_HEADER_BYTES = 32
GZS1_HEADER_FLAG_ACQ_TIME_VALID = 0x0001

MSG_WHEEL_STATE = 1
MSG_LIDAR_SCAN = 2
MSG_IMU_SAMPLE = 3
MSG_LIFT_FRAME = 4
MSG_ARM_STATE = 5
MSG_CAMERA_FRAME = 6
MSG_CAMERA_REP = 7
MSG_DEPTH_FRAME = 8
MSG_SIM_CLOCK = 9
MSG_GRIPPER_STATE = 10

MSG_WHEEL_CMD = 101
MSG_ARM_CMD = 102
MSG_CAMERA_REQ = 103
MSG_GRIPPER_CMD = 104

IMU_FLAG_ORIENTATION_VALID = 0x0001
CAMERA_FOURCC_MJPG = 0x47504A4D  # "MJPG"
MAX_CAMERA_JPEG_BYTES = 2 * 1024 * 1024

CAMERA_OP_CATALOG = 0
CAMERA_OP_GET = 1
CAMERA_OP_SET = 2

ARM_CMD_ENABLE = 1
ARM_CMD_DISABLE = 2
ARM_CMD_STOP = 3
ARM_CMD_MOVE_JOINTS = 4
ARM_CMD_CLEAR_FAULT = 5
ARM_CMD_SPEED_OVERRIDE = 6
ARM_CMD_SET_MODE = 7

GRIPPER_CMD_ENABLE = 1
GRIPPER_CMD_DISABLE = 2
GRIPPER_CMD_STOP = 3
GRIPPER_CMD_MOVE_NORM = 4
GRIPPER_CMD_MOVE_PHYS = 5
GRIPPER_CMD_SET_EFFORT_LIMIT = 6
GRIPPER_CMD_CLEAR_FAULT = 7

_HDR_STRUCT = struct.Struct("<IHHHHIqII")
_WHEEL_STATE_STRUCT = struct.Struct("<dddddddB3xI")
_WHEEL_CMD_STRUCT = struct.Struct("<B3xIdddd")
_LIDAR_META_STRUCT = struct.Struct("<qqffffiIII")
_IMU_STRUCT = struct.Struct("<ddddddddddII")
_LIFT_STRUCT = struct.Struct("<IB3x8B")
_ARM_STATE_HDR_STRUCT = struct.Struct("<II16sII")
_ARM_CMD_HDR_STRUCT = struct.Struct("<IId")
_GRIPPER_STATE_STRUCT = struct.Struct("<IIdddddd")
_GRIPPER_CMD_STRUCT = struct.Struct("<IIddd")
_CAMERA_FRAME_HDR_STRUCT = struct.Struct("<IIII")
_CAMERA_REQ_STRUCT = struct.Struct("<B3xIi")
_CAMERA_REP_HDR_STRUCT = struct.Struct("<BB2xiII")
_CAMERA_CATALOG_ENTRY_STRUCT = struct.Struct("<iHHIIIdI")
_DEPTH_BASE_HDR_STRUCT = struct.Struct("<IIII")
_DEPTH_PINHOLE_EXT_STRUCT = struct.Struct("<ddddq")
_SIM_CLOCK_STRUCT = struct.Struct("<qII")


def mono_ns() -> int:
    """Return Linux CLOCK_MONOTONIC nanoseconds matching GZS1 header stamps."""
    return time.monotonic_ns()


def _check_finite(*values: float, label: str = "value") -> None:
    for v in values:
        if not math.isfinite(v):
            raise ValueError(f"non-finite {label}: {v!r}")


@dataclass(frozen=True, slots=True)
class Gzs1Header:
    msg_type: int
    sensor_id: int
    flags: int
    seq: int
    stamp_mono_ns: int
    payload_bytes: int


@dataclass(frozen=True, slots=True)
class WheelState:
    seq: int
    stamp_mono_ns: int
    left_pos_rad: float
    right_pos_rad: float
    left_vel_rad_s: float
    right_vel_rad_s: float
    left_effort_nm: float
    right_effort_nm: float
    bus_voltage_v: float
    enabled: bool
    fault_mask: int


@dataclass(frozen=True, slots=True)
class LidarScan:
    sensor_id: int
    flags: int
    seq: int
    stamp_mono_ns: int
    scan_start_ns: int
    scan_end_ns: int
    angle_min_rad: float
    angle_increment_rad: float
    range_min_m: float
    range_max_m: float
    sweep_direction: int
    ranges_m: tuple[float, ...]
    intensities: tuple[float, ...] = ()
    beam_time_offset_us: tuple[int, ...] = ()

    @property
    def acquisition_time_valid(self) -> bool:
        return bool(self.flags & GZS1_HEADER_FLAG_ACQ_TIME_VALID)

    def angles_rad(self) -> list[float]:
        """Return device-frame bearing [rad] for every beam."""
        step = self.sweep_direction * self.angle_increment_rad
        a0 = self.angle_min_rad
        return [a0 + i * step for i in range(len(self.ranges_m))]

    def to_xy(
        self,
        *,
        min_range_m: float | None = None,
        max_range_m: float | None = None,
        as_numpy: bool = False,
    ) -> Any:
        """Convert valid beams to 2D points [(x, y), ...] in the LiDAR frame.

        Beams with range <= 0, non-finite range, or outside [min_range_m, max_range_m]
        are filtered out. When ``as_numpy=True``, returns an ``(N, 2)`` float64 ndarray.
        """
        r_lo = self.range_min_m if min_range_m is None else float(min_range_m)
        r_hi = self.range_max_m if max_range_m is None else float(max_range_m)
        step = self.sweep_direction * self.angle_increment_rad
        a0 = self.angle_min_rad

        if as_numpy:
            import numpy as np  # optional dependency

            ranges = np.asarray(self.ranges_m, dtype=np.float64)
            if ranges.size == 0:
                return np.empty((0, 2), dtype=np.float64)
            angles = a0 + np.arange(ranges.size, dtype=np.float64) * step
            mask = np.isfinite(ranges) & (ranges > 0.0) & (ranges >= r_lo) & (ranges <= r_hi)
            valid_r = ranges[mask]
            valid_a = angles[mask]
            return np.column_stack((valid_r * np.cos(valid_a), valid_r * np.sin(valid_a)))

        pts: list[tuple[float, float]] = []
        for i, r in enumerate(self.ranges_m):
            if r > 0.0 and math.isfinite(r) and r_lo <= r <= r_hi:
                a = a0 + i * step
                pts.append((r * math.cos(a), r * math.sin(a)))
        return pts


@dataclass(frozen=True, slots=True)
class ImuSample:
    seq: int
    stamp_mono_ns: int
    accel_mps2: tuple[float, float, float]
    gyro_rad_s: tuple[float, float, float]
    quat_xyzw: tuple[float, float, float, float]
    flags: int

    @property
    def orientation_valid(self) -> bool:
        return bool(self.flags & IMU_FLAG_ORIENTATION_VALID)


@dataclass(frozen=True, slots=True)
class LiftFrame:
    seq: int
    stamp_mono_ns: int
    can_id: int
    dlc: int
    data: tuple[int, ...]


@dataclass(frozen=True, slots=True)
class ArmState:
    seq: int
    stamp_mono_ns: int
    status_bits: int
    model_id: str
    digital_in_bits: int
    digital_out_bits: int
    pos_rad: tuple[float, ...]
    vel_rad_s: tuple[float, ...]
    effort_nm: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class GripperState:
    seq: int
    stamp_mono_ns: int
    status_bits: int
    kind: int
    position_norm: float
    position_phys: float
    velocity_phys: float
    effort_phys: float
    min_phys: float
    max_phys: float


@dataclass(frozen=True, slots=True)
class CameraFrame:
    sensor_id: int
    seq: int
    stamp_mono_ns: int
    width_px: int
    height_px: int
    fourcc: int
    jpeg: bytes

    def decode_rgb(self) -> Any:
        """Decode JPEG bytes into an (H, W, 3) uint8 RGB NumPy array.

        Uses Pillow if installed, falling back to OpenCV (cv2).
        """
        try:
            import numpy as np
            from PIL import Image

            with Image.open(io.BytesIO(self.jpeg)) as img:
                return np.asarray(img.convert("RGB"), dtype=np.uint8)
        except ImportError:
            pass
        try:
            import cv2
            import numpy as np

            arr = np.frombuffer(self.jpeg, dtype=np.uint8)
            bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if bgr is None:
                raise ValueError("cv2.imdecode failed on MJPG payload")
            return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        except ImportError as exc:
            raise ImportError(
                "decode_rgb() requires Pillow+numpy or opencv-python+numpy; "
                "raw JPEG bytes are always available in frame.jpeg"
            ) from exc


@dataclass(frozen=True, slots=True)
class CameraCatalogEntry:
    device_id: int
    sensor_id: int
    width_px: int
    height_px: int
    fourcc: int
    rate_hz: float
    frame_endpoint: str


@dataclass(frozen=True, slots=True)
class CameraReply:
    sensor_id: int
    seq: int
    stamp_mono_ns: int
    op: int
    ok: bool
    value: int
    text: str
    cameras: tuple[CameraCatalogEntry, ...] = ()


@dataclass(frozen=True, slots=True)
class DepthFrame:
    sensor_id: int
    seq: int
    stamp_mono_ns: int
    width_px: int
    height_px: int
    encoding_id: int
    depth_mm: tuple[int, ...]
    fx: float | None = None
    fy: float | None = None
    cx: float | None = None
    cy: float | None = None
    capture_mono_ns: int | None = None

    def to_meters_numpy(self) -> Any:
        """Return an (H, W) float32 depth image in meters (0.0 = invalid)."""
        import numpy as np

        arr = np.asarray(self.depth_mm, dtype=np.float32).reshape((self.height_px, self.width_px))
        return arr * 1e-3


@dataclass(frozen=True, slots=True)
class SimClock:
    seq: int
    stamp_mono_ns: int
    sim_time_ns: int
    paused: bool


@dataclass(frozen=True, slots=True)
class ContactEvent:
    self_collider: str
    other_collider: str
    px: float
    py: float
    pz: float
    nx: float
    ny: float
    nz: float
    depth_m: float
    force_n: float = 0.0
    sim_time_ns: int | None = None


@dataclass(frozen=True, slots=True)
class PersonTruth:
    id: str
    model: str
    role: str
    sim_time_ns: int
    x: float
    y: float
    z: float
    yaw: float
    vx: float
    vy: float
    speed_mps: float
    actor_world_x: float | None = None
    actor_world_y: float | None = None
    actor_world_z: float | None = None
    actor_world_yaw: float | None = None
    actor_render_sim_time_ns: int | None = None
    yield_state: str | None = None
    waiting_for_robot: bool | None = None
    clearance_trunk_m: float | None = None
    clearance_legs_m: float | None = None
    clearance_arms_m: float | None = None
    clearance_min_m: float | None = None
    posture: str | None = None
    posture_progress: float | None = None


@dataclass(frozen=True, slots=True)
class GroundTruth:
    """Scoring-only ground-truth snapshot from port 26595 (+ slot*100)."""

    sim_time_ns: int
    x: float
    y: float
    z: float
    yaw: float
    qx: float
    qy: float
    qz: float
    qw: float
    vx: float
    vy: float
    wz: float
    sim_ready: bool = False
    wall_pause_count: int = 0
    max_wall_pause_s: float = 0.0
    contact_count: int = 0
    contact_seq: int = 0
    contacts: tuple[ContactEvent, ...] = ()
    contacts_available: bool = False
    wheel_caster_contact_count: int = 0
    wheel_caster_contact_seq: int = 0
    wheel_caster_contacts: tuple[ContactEvent, ...] = ()
    people: tuple[PersonTruth, ...] = ()
    lidar_range_bias_m: dict[int, float] = field(default_factory=dict)
    raw: dict[str, Any] = field(default_factory=dict)


def _pack_header(
    msg_type: int,
    sensor_id: int,
    flags: int,
    seq: int,
    stamp_mono_ns: int,
    payload_bytes: int,
) -> bytes:
    return _HDR_STRUCT.pack(
        GZS1_MAGIC,
        GZS1_VERSION,
        int(msg_type) & 0xFFFF,
        int(sensor_id) & 0xFFFF,
        int(flags) & 0xFFFF,
        int(seq) & 0xFFFFFFFF,
        int(stamp_mono_ns),
        int(payload_bytes) & 0xFFFFFFFF,
        0,
    )


def decode_header(buf: bytes | memoryview) -> Gzs1Header:
    """Validate and decode a 32-byte GZS1 v1 header."""
    if len(buf) < GZS1_HEADER_BYTES:
        raise ValueError(f"short GZS1 frame: {len(buf)} < 32")
    magic, ver, mtype, sid, flags, seq, stamp_ns, pbytes, reserved = _HDR_STRUCT.unpack_from(buf, 0)
    if magic != GZS1_MAGIC:
        raise ValueError(f"bad GZS1 magic: {magic:#x}")
    if ver != GZS1_VERSION:
        raise ValueError(f"unsupported GZS1 version: {ver}")
    if reserved != 0:
        raise ValueError(f"non-zero GZS1 reserved field: {reserved}")
    if pbytes != len(buf) - GZS1_HEADER_BYTES:
        raise ValueError(f"GZS1 payload length mismatch: header={pbytes} actual={len(buf) - 32}")
    return Gzs1Header(
        msg_type=mtype,
        sensor_id=sid,
        flags=flags,
        seq=seq,
        stamp_mono_ns=stamp_ns,
        payload_bytes=pbytes,
    )


def decode_wheel_state(buf: bytes | memoryview) -> WheelState:
    hdr = decode_header(buf)
    if hdr.msg_type != MSG_WHEEL_STATE or hdr.payload_bytes != 64:
        raise ValueError(f"bad GZ_WHEEL_STATE type={hdr.msg_type} payload={hdr.payload_bytes}")
    lp, rp, lv, rv, le, re, vbus, en, fmask = _WHEEL_STATE_STRUCT.unpack_from(buf, 32)
    if en > 1:
        raise ValueError(f"invalid wheel enabled flag: {en}")
    return WheelState(
        seq=hdr.seq,
        stamp_mono_ns=hdr.stamp_mono_ns,
        left_pos_rad=lp,
        right_pos_rad=rp,
        left_vel_rad_s=lv,
        right_vel_rad_s=rv,
        left_effort_nm=le,
        right_effort_nm=re,
        bus_voltage_v=vbus,
        enabled=(en == 1),
        fault_mask=fmask,
    )


def encode_wheel_cmd(
    seq: int,
    enable: bool,
    left_vel_rad_s: float,
    right_vel_rad_s: float,
    watchdog_ms: int = 400,
    accel_limit_rad_s2: float = 0.0,
    decel_limit_rad_s2: float = 0.0,
    stamp_mono_ns: int | None = None,
) -> bytes:
    _check_finite(
        left_vel_rad_s, right_vel_rad_s, accel_limit_rad_s2, decel_limit_rad_s2, label="wheel_cmd"
    )
    if watchdog_ms < 0:
        raise ValueError(f"negative watchdog_ms: {watchdog_ms}")
    hdr = _pack_header(
        MSG_WHEEL_CMD,
        0,
        0,
        seq,
        mono_ns() if stamp_mono_ns is None else int(stamp_mono_ns),
        40,
    )
    payload = _WHEEL_CMD_STRUCT.pack(
        1 if enable else 0,
        int(watchdog_ms),
        float(left_vel_rad_s),
        float(right_vel_rad_s),
        float(accel_limit_rad_s2),
        float(decel_limit_rad_s2),
    )
    return hdr + payload


def encode_lidar_scan(
    sensor_id: int,
    seq: int,
    stamp_mono_ns: int,
    scan_start_ns: int,
    scan_end_ns: int,
    angle_min_rad: float,
    angle_increment_rad: float,
    range_min_m: float,
    range_max_m: float,
    sweep_direction: int,
    ranges_m: Sequence[float],
    intensities: Sequence[float] = (),
    beam_time_offset_us: Sequence[int] = (),
    flags: int = 0,
) -> bytes:
    if sweep_direction not in (-1, 1):
        raise ValueError(f"invalid sweep_direction: {sweep_direction}")
    n = len(ranges_m)
    ic = len(intensities)
    tc = len(beam_time_offset_us)
    if n > 65535 or ic not in (0, n) or tc not in (0, n):
        raise ValueError(f"invalid lidar counts n={n} ic={ic} tc={tc}")
    payload_bytes = 48 + 4 * (n + ic + tc)
    hdr = _pack_header(MSG_LIDAR_SCAN, sensor_id, flags, seq, stamp_mono_ns, payload_bytes)
    meta = _LIDAR_META_STRUCT.pack(
        int(scan_start_ns),
        int(scan_end_ns),
        float(angle_min_rad),
        float(angle_increment_rad),
        float(range_min_m),
        float(range_max_m),
        int(sweep_direction),
        n,
        ic,
        tc,
    )
    parts = [hdr, meta]
    if n:
        parts.append(struct.pack(f"<{n}f", *[float(r) for r in ranges_m]))
    if ic:
        parts.append(struct.pack(f"<{ic}f", *[float(v) for v in intensities]))
    if tc:
        parts.append(struct.pack(f"<{tc}i", *[int(t) for t in beam_time_offset_us]))
    return b"".join(parts)


def decode_lidar_scan(buf: bytes | memoryview) -> LidarScan:
    hdr = decode_header(buf)
    if hdr.msg_type != MSG_LIDAR_SCAN or hdr.payload_bytes < 48:
        raise ValueError(f"bad GZ_LIDAR_SCAN type={hdr.msg_type} payload={hdr.payload_bytes}")
    s_ns, e_ns, amin, ainc, rmin, rmax, sdir, n, ic, tc = _LIDAR_META_STRUCT.unpack_from(buf, 32)
    if sdir not in (-1, 1):
        raise ValueError(f"invalid lidar sweep_direction: {sdir}")
    if n > 65535 or ic not in (0, n) or tc not in (0, n):
        raise ValueError(f"invalid lidar beam counts n={n} ic={ic} tc={tc}")
    expected_payload = 48 + 4 * (n + ic + tc)
    if hdr.payload_bytes != expected_payload:
        raise ValueError(f"lidar payload size mismatch: {hdr.payload_bytes} != {expected_payload}")
    off = 80
    ranges = struct.unpack_from(f"<{n}f", buf, off) if n else ()
    off += 4 * n
    intensities = struct.unpack_from(f"<{ic}f", buf, off) if ic else ()
    off += 4 * ic
    offsets_us = struct.unpack_from(f"<{tc}i", buf, off) if tc else ()
    return LidarScan(
        sensor_id=hdr.sensor_id,
        flags=hdr.flags,
        seq=hdr.seq,
        stamp_mono_ns=hdr.stamp_mono_ns,
        scan_start_ns=s_ns,
        scan_end_ns=e_ns,
        angle_min_rad=amin,
        angle_increment_rad=ainc,
        range_min_m=rmin,
        range_max_m=rmax,
        sweep_direction=sdir,
        ranges_m=ranges,
        intensities=intensities,
        beam_time_offset_us=offsets_us,
    )


def decode_imu_sample(buf: bytes | memoryview) -> ImuSample:
    hdr = decode_header(buf)
    if hdr.msg_type != MSG_IMU_SAMPLE or hdr.payload_bytes != 88:
        raise ValueError(f"bad GZ_IMU_SAMPLE type={hdr.msg_type} payload={hdr.payload_bytes}")
    vals = _IMU_STRUCT.unpack_from(buf, 32)
    return ImuSample(
        seq=hdr.seq,
        stamp_mono_ns=hdr.stamp_mono_ns,
        accel_mps2=(vals[0], vals[1], vals[2]),
        gyro_rad_s=(vals[3], vals[4], vals[5]),
        quat_xyzw=(vals[6], vals[7], vals[8], vals[9]),
        flags=vals[10],
    )


def encode_lift_frame(
    seq: int,
    can_id: int,
    data: Sequence[int],
    dlc: int | None = None,
    stamp_mono_ns: int | None = None,
) -> bytes:
    actual_dlc = len(data) if dlc is None else int(dlc)
    if not (0 <= actual_dlc <= 8) or len(data) > 8:
        raise ValueError(f"invalid CAN dlc={actual_dlc} len={len(data)}")
    padded = [int(b) & 0xFF for b in data] + [0] * (8 - len(data))
    hdr = _pack_header(
        MSG_LIFT_FRAME,
        0,
        0,
        seq,
        mono_ns() if stamp_mono_ns is None else int(stamp_mono_ns),
        16,
    )
    return hdr + _LIFT_STRUCT.pack(int(can_id), actual_dlc, *padded)


def decode_lift_frame(buf: bytes | memoryview) -> LiftFrame:
    hdr = decode_header(buf)
    if hdr.msg_type != MSG_LIFT_FRAME or hdr.payload_bytes != 16:
        raise ValueError(f"bad GZ_LIFT_FRAME type={hdr.msg_type} payload={hdr.payload_bytes}")
    vals = _LIFT_STRUCT.unpack_from(buf, 32)
    can_id, dlc = vals[0], vals[1]
    if dlc > 8:
        raise ValueError(f"invalid lift CAN dlc={dlc}")
    return LiftFrame(
        seq=hdr.seq,
        stamp_mono_ns=hdr.stamp_mono_ns,
        can_id=can_id,
        dlc=dlc,
        data=tuple(vals[2:10]),
    )


def decode_arm_state(buf: bytes | memoryview) -> ArmState:
    hdr = decode_header(buf)
    if hdr.msg_type != MSG_ARM_STATE or hdr.payload_bytes < 32:
        raise ValueError(f"bad GZ_ARM_STATE type={hdr.msg_type} payload={hdr.payload_bytes}")
    status_bits, n, raw_model, dio_in, dio_out = _ARM_STATE_HDR_STRUCT.unpack_from(buf, 32)
    if not (1 <= n <= 12) or hdr.payload_bytes != 32 + 24 * n:
        raise ValueError(f"bad GZ_ARM_STATE joint_count={n} payload={hdr.payload_bytes}")
    model_id = raw_model.split(b"\x00", 1)[0].decode("ascii")
    off = 64
    pos = struct.unpack_from(f"<{n}d", buf, off)
    off += 8 * n
    vel = struct.unpack_from(f"<{n}d", buf, off)
    off += 8 * n
    eff = struct.unpack_from(f"<{n}d", buf, off)
    return ArmState(
        seq=hdr.seq,
        stamp_mono_ns=hdr.stamp_mono_ns,
        status_bits=status_bits,
        model_id=model_id,
        digital_in_bits=dio_in,
        digital_out_bits=dio_out,
        pos_rad=pos,
        vel_rad_s=vel,
        effort_nm=eff,
    )


def encode_arm_cmd(
    seq: int,
    kind: int,
    scalar: float = 0.0,
    target_rad: Sequence[float] = (),
    stamp_mono_ns: int | None = None,
) -> bytes:
    if not (1 <= kind <= 7):
        raise ValueError(f"invalid arm cmd kind: {kind}")
    n = len(target_rad)
    if kind == ARM_CMD_MOVE_JOINTS:
        if not (1 <= n <= 12):
            raise ValueError(f"MOVE_JOINTS requires 1..12 joints, got {n}")
    elif n != 0:
        raise ValueError(f"arm cmd kind={kind} must have empty target_rad")
    _check_finite(scalar, *target_rad, label="arm_cmd")
    payload_bytes = 16 + 8 * n
    hdr = _pack_header(
        MSG_ARM_CMD,
        0,
        0,
        seq,
        mono_ns() if stamp_mono_ns is None else int(stamp_mono_ns),
        payload_bytes,
    )
    payload = _ARM_CMD_HDR_STRUCT.pack(int(kind), n, float(scalar))
    if n:
        payload += struct.pack(f"<{n}d", *[float(q) for q in target_rad])
    return hdr + payload


def decode_gripper_state(buf: bytes | memoryview) -> GripperState:
    hdr = decode_header(buf)
    if hdr.msg_type != MSG_GRIPPER_STATE or hdr.payload_bytes != 56:
        raise ValueError(f"bad GZ_GRIPPER_STATE type={hdr.msg_type} payload={hdr.payload_bytes}")
    status_bits, kind, pos_norm, pos_phys, vel_phys, eff_phys, min_phys, max_phys = (
        _GRIPPER_STATE_STRUCT.unpack_from(buf, 32)
    )
    if kind not in (0, 1):
        raise ValueError(f"invalid gripper kind: {kind}")
    return GripperState(
        seq=hdr.seq,
        stamp_mono_ns=hdr.stamp_mono_ns,
        status_bits=status_bits,
        kind=kind,
        position_norm=pos_norm,
        position_phys=pos_phys,
        velocity_phys=vel_phys,
        effort_phys=eff_phys,
        min_phys=min_phys,
        max_phys=max_phys,
    )


def encode_gripper_cmd(
    seq: int,
    kind: int,
    target: float = 0.0,
    speed_fraction: float = 1.0,
    effort_fraction: float = 1.0,
    stamp_mono_ns: int | None = None,
) -> bytes:
    if not (1 <= kind <= 7):
        raise ValueError(f"invalid gripper cmd kind: {kind}")
    _check_finite(target, speed_fraction, effort_fraction, label="gripper_cmd")
    hdr = _pack_header(
        MSG_GRIPPER_CMD,
        0,
        0,
        seq,
        mono_ns() if stamp_mono_ns is None else int(stamp_mono_ns),
        32,
    )
    return hdr + _GRIPPER_CMD_STRUCT.pack(
        int(kind), 0, float(target), float(speed_fraction), float(effort_fraction)
    )


def decode_camera_frame(buf: bytes | memoryview) -> CameraFrame:
    hdr = decode_header(buf)
    if hdr.msg_type != MSG_CAMERA_FRAME or hdr.payload_bytes < 16:
        raise ValueError(f"bad GZ_CAMERA_FRAME type={hdr.msg_type} payload={hdr.payload_bytes}")
    w, h, fourcc, jpeg_len = _CAMERA_FRAME_HDR_STRUCT.unpack_from(buf, 32)
    if w == 0 or h == 0:
        raise ValueError(f"empty camera dimensions: {w}x{h}")
    if fourcc != CAMERA_FOURCC_MJPG:
        raise ValueError(f"unsupported camera fourcc: {fourcc:#x}")
    if jpeg_len == 0 or jpeg_len > MAX_CAMERA_JPEG_BYTES or hdr.payload_bytes != 16 + jpeg_len:
        raise ValueError(f"bad camera jpeg_bytes={jpeg_len} payload={hdr.payload_bytes}")
    jpeg = bytes(buf[48 : 48 + jpeg_len])
    return CameraFrame(
        sensor_id=hdr.sensor_id,
        seq=hdr.seq,
        stamp_mono_ns=hdr.stamp_mono_ns,
        width_px=w,
        height_px=h,
        fourcc=fourcc,
        jpeg=jpeg,
    )


def encode_camera_req(
    seq: int,
    op: int,
    *,
    device_id: int = 0,
    cid: int = 0,
    value: int = 0,
    stamp_mono_ns: int | None = None,
) -> bytes:
    if op not in (CAMERA_OP_CATALOG, CAMERA_OP_GET, CAMERA_OP_SET):
        raise ValueError(f"invalid camera op: {op}")
    hdr = _pack_header(
        MSG_CAMERA_REQ,
        0 if op == CAMERA_OP_CATALOG else int(device_id),
        0,
        seq,
        mono_ns() if stamp_mono_ns is None else int(stamp_mono_ns),
        12,
    )
    return hdr + _CAMERA_REQ_STRUCT.pack(op, int(cid), int(value))


def decode_camera_reply(buf: bytes | memoryview) -> CameraReply:
    hdr = decode_header(buf)
    if hdr.msg_type != MSG_CAMERA_REP or hdr.payload_bytes < 16:
        raise ValueError(f"bad GZ_CAMERA_REP type={hdr.msg_type} payload={hdr.payload_bytes}")
    op, ok_byte, value, text_bytes, cam_count = _CAMERA_REP_HDR_STRUCT.unpack_from(buf, 32)
    if ok_byte > 1 or text_bytes > 1024 or cam_count > 16:
        raise ValueError(
            f"bad GZ_CAMERA_REP ok={ok_byte} text_bytes={text_bytes} cam_count={cam_count}"
        )
    off = 48
    if off + text_bytes > len(buf):
        raise ValueError("truncated GZ_CAMERA_REP text")
    text = bytes(buf[off : off + text_bytes]).decode("utf-8", errors="replace")
    off += text_bytes
    cameras: list[CameraCatalogEntry] = []
    for _ in range(cam_count):
        if off + 32 > len(buf):
            raise ValueError("truncated GZ_CAMERA_REP catalog entry")
        dev_id, sid, _pad, w, h, fourcc, rate_hz, ep_len = (
            _CAMERA_CATALOG_ENTRY_STRUCT.unpack_from(buf, off)
        )
        off += 32
        if not (1 <= ep_len <= 256) or off + ep_len > len(buf):
            raise ValueError(f"bad GZ_CAMERA_REP endpoint_bytes={ep_len}")
        if not math.isfinite(rate_hz) or rate_hz <= 0.0:
            raise ValueError(f"invalid camera rate_hz={rate_hz}")
        ep = bytes(buf[off : off + ep_len]).decode("ascii")
        off += ep_len
        cameras.append(
            CameraCatalogEntry(
                device_id=dev_id,
                sensor_id=sid,
                width_px=w,
                height_px=h,
                fourcc=fourcc,
                rate_hz=rate_hz,
                frame_endpoint=ep,
            )
        )
    if off != len(buf):
        raise ValueError(f"trailing bytes in GZ_CAMERA_REP: {len(buf) - off}")
    return CameraReply(
        sensor_id=hdr.sensor_id,
        seq=hdr.seq,
        stamp_mono_ns=hdr.stamp_mono_ns,
        op=op,
        ok=(ok_byte == 1),
        value=value,
        text=text,
        cameras=tuple(cameras),
    )


def decode_depth_frame(buf: bytes | memoryview) -> DepthFrame:
    hdr = decode_header(buf)
    if hdr.msg_type != MSG_DEPTH_FRAME or hdr.payload_bytes < 16:
        raise ValueError(f"bad GZ_DEPTH_FRAME type={hdr.msg_type} payload={hdr.payload_bytes}")
    w, h, encoding_id, reserved = _DEPTH_BASE_HDR_STRUCT.unpack_from(buf, 32)
    if reserved != 0 or w == 0 or h == 0:
        raise ValueError(f"bad GZ_DEPTH_FRAME dims={w}x{h} reserved={reserved}")
    npx = w * h
    fx = fy = cx = cy = None
    capture_mono_ns = None
    if encoding_id == 1:
        off = 48
        expected_payload = 16 + 2 * npx
    elif encoding_id == 2:
        if hdr.payload_bytes < 56:
            raise ValueError("truncated GZ_DEPTH_FRAME pinhole header")
        fx, fy, cx, cy, capture_mono_ns = _DEPTH_PINHOLE_EXT_STRUCT.unpack_from(buf, 48)
        if not (
            math.isfinite(fx)
            and math.isfinite(fy)
            and math.isfinite(cx)
            and math.isfinite(cy)
            and fx > 0.0
            and fy > 0.0
        ):
            raise ValueError(f"invalid depth pinhole intrinsics: {(fx, fy, cx, cy)}")
        if not (0 < capture_mono_ns <= hdr.stamp_mono_ns):
            raise ValueError(
                f"invalid depth capture_mono_ns={capture_mono_ns} > stamp={hdr.stamp_mono_ns}"
            )
        off = 88
        expected_payload = 56 + 2 * npx
    else:
        raise ValueError(f"unsupported GZ_DEPTH_FRAME encoding_id={encoding_id}")
    if hdr.payload_bytes != expected_payload:
        raise ValueError(f"depth payload mismatch: {hdr.payload_bytes} != {expected_payload}")
    depth_mm = struct.unpack_from(f"<{npx}H", buf, off)
    return DepthFrame(
        sensor_id=hdr.sensor_id,
        seq=hdr.seq,
        stamp_mono_ns=hdr.stamp_mono_ns,
        width_px=w,
        height_px=h,
        encoding_id=encoding_id,
        depth_mm=depth_mm,
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        capture_mono_ns=capture_mono_ns,
    )


def decode_sim_clock(buf: bytes | memoryview) -> SimClock:
    hdr = decode_header(buf)
    if hdr.msg_type != MSG_SIM_CLOCK or hdr.payload_bytes != 16:
        raise ValueError(f"bad GZ_SIM_CLOCK type={hdr.msg_type} payload={hdr.payload_bytes}")
    sim_time_ns, paused, reserved = _SIM_CLOCK_STRUCT.unpack_from(buf, 32)
    if reserved != 0:
        raise ValueError(f"non-zero GZ_SIM_CLOCK reserved={reserved}")
    return SimClock(
        seq=hdr.seq,
        stamp_mono_ns=hdr.stamp_mono_ns,
        sim_time_ns=sim_time_ns,
        paused=(paused != 0),
    )


def _parse_contacts(raw_list: Any) -> tuple[ContactEvent, ...]:
    if not isinstance(raw_list, list):
        return ()
    out: list[ContactEvent] = []
    for item in raw_list:
        if not isinstance(item, dict):
            continue
        out.append(
            ContactEvent(
                self_collider=str(item.get("self", "")),
                other_collider=str(item.get("other", "")),
                px=float(item.get("px", 0.0)),
                py=float(item.get("py", 0.0)),
                pz=float(item.get("pz", 0.0)),
                nx=float(item.get("nx", 0.0)),
                ny=float(item.get("ny", 0.0)),
                nz=float(item.get("nz", 0.0)),
                depth_m=float(item.get("depth_m", 0.0)),
                force_n=float(item.get("force_n", 0.0)),
                sim_time_ns=(int(item["sim_time_ns"]) if "sim_time_ns" in item else None),
            )
        )
    return tuple(out)


def _parse_people(raw_list: Any) -> tuple[PersonTruth, ...]:
    if not isinstance(raw_list, list):
        return ()
    out: list[PersonTruth] = []
    for item in raw_list:
        if not isinstance(item, dict):
            continue
        out.append(
            PersonTruth(
                id=str(item.get("id", "")),
                model=str(item.get("model", "")),
                role=str(item.get("role", "")),
                sim_time_ns=int(item.get("sim_time_ns", 0)),
                x=float(item.get("x", 0.0)),
                y=float(item.get("y", 0.0)),
                z=float(item.get("z", 0.0)),
                yaw=float(item.get("yaw", 0.0)),
                vx=float(item.get("vx", 0.0)),
                vy=float(item.get("vy", 0.0)),
                speed_mps=float(item.get("speed_mps", 0.0)),
                actor_world_x=(
                    float(item["actor_world_x"]) if "actor_world_x" in item else None
                ),
                actor_world_y=(
                    float(item["actor_world_y"]) if "actor_world_y" in item else None
                ),
                actor_world_z=(
                    float(item["actor_world_z"]) if "actor_world_z" in item else None
                ),
                actor_world_yaw=(
                    float(item["actor_world_yaw"]) if "actor_world_yaw" in item else None
                ),
                actor_render_sim_time_ns=(
                    int(item["actor_render_sim_time_ns"])
                    if "actor_render_sim_time_ns" in item
                    else None
                ),
                yield_state=(
                    str(item["yield_state"]) if "yield_state" in item else None
                ),
                waiting_for_robot=(
                    bool(item["waiting_for_robot"])
                    if "waiting_for_robot" in item
                    else None
                ),
                clearance_trunk_m=(
                    float(item["clearance_trunk_m"])
                    if "clearance_trunk_m" in item
                    else None
                ),
                clearance_legs_m=(
                    float(item["clearance_legs_m"])
                    if "clearance_legs_m" in item
                    else None
                ),
                clearance_arms_m=(
                    float(item["clearance_arms_m"])
                    if "clearance_arms_m" in item
                    else None
                ),
                clearance_min_m=(
                    float(item["clearance_min_m"])
                    if "clearance_min_m" in item
                    else None
                ),
                posture=(str(item["posture"]) if "posture" in item else None),
                posture_progress=(
                    float(item["posture_progress"])
                    if "posture_progress" in item
                    else None
                ),
            )
        )
    return tuple(out)


def decode_ground_truth(payload: bytes | str) -> GroundTruth:
    """Decode one GZ_GROUND_TRUTH JSON frame from port 26595 (+ slot*100)."""
    text = payload.decode("utf-8") if isinstance(payload, (bytes, bytearray, memoryview)) else payload
    doc = json.loads(text)
    if not isinstance(doc, dict):
        raise ValueError("ground truth JSON must be an object")

    raw_bias = doc.get("lidar_range_bias_m")
    bias_map: dict[int, float] = {}
    if isinstance(raw_bias, dict):
        for k, v in raw_bias.items():
            try:
                bias_map[int(k)] = float(v)
            except (TypeError, ValueError):
                continue

    return GroundTruth(
        sim_time_ns=int(doc.get("sim_time_ns", 0)),
        x=float(doc.get("x", 0.0)),
        y=float(doc.get("y", 0.0)),
        z=float(doc.get("z", 0.0)),
        yaw=float(doc.get("yaw", 0.0)),
        qx=float(doc.get("qx", 0.0)),
        qy=float(doc.get("qy", 0.0)),
        qz=float(doc.get("qz", 0.0)),
        qw=float(doc.get("qw", 1.0)),
        vx=float(doc.get("vx", 0.0)),
        vy=float(doc.get("vy", 0.0)),
        wz=float(doc.get("wz", 0.0)),
        sim_ready=bool(doc.get("sim_ready", False)),
        wall_pause_count=int(doc.get("wall_pause_count", 0)),
        max_wall_pause_s=float(doc.get("max_wall_pause_s", 0.0)),
        contact_count=int(doc.get("contact_count", 0)),
        contact_seq=int(doc.get("contact_seq", 0)),
        contacts=_parse_contacts(doc.get("contacts")),
        contacts_available=("contacts" in doc),
        wheel_caster_contact_count=int(doc.get("wheel_caster_contact_count", 0)),
        wheel_caster_contact_seq=int(doc.get("wheel_caster_contact_seq", 0)),
        wheel_caster_contacts=_parse_contacts(doc.get("wheel_caster_contacts")),
        people=_parse_people(doc.get("people")),
        lidar_range_bias_m=bias_map,
        raw=doc,
    )
