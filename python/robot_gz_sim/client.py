"""Single-threaded, zero-ROS ZeroMQ client for robot-gz-sim (GZS1 v1)."""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Callable, Mapping, Sequence, TypeVar

import zmq

from .endpoints import RobotKinematics, SlotEndpoints, load_robot_kinematics
from .protocol import (
    ARM_CMD_DISABLE,
    ARM_CMD_ENABLE,
    ARM_CMD_MOVE_JOINTS,
    ARM_CMD_STOP,
    CAMERA_OP_CATALOG,
    CAMERA_OP_GET,
    CAMERA_OP_SET,
    GRIPPER_CMD_DISABLE,
    GRIPPER_CMD_ENABLE,
    GRIPPER_CMD_MOVE_NORM,
    GRIPPER_CMD_STOP,
    ArmState,
    CameraCatalogEntry,
    CameraFrame,
    CameraReply,
    DepthFrame,
    GripperState,
    GroundTruth,
    ImuSample,
    LidarScan,
    LiftFrame,
    SimClock,
    WheelState,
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
    encode_lift_frame,
    encode_wheel_cmd,
)

_T = TypeVar("_T")


@dataclass(slots=True)
class SimSnapshot:
    """Latest sensor & truth samples collected by one RobotSimClient.poll() call."""

    wheels: WheelState | None = None
    lidar_0: LidarScan | None = None
    lidar_1: LidarScan | None = None
    imu: ImuSample | None = None
    camera_0: CameraFrame | None = None
    camera_1: CameraFrame | None = None
    depth_0: DepthFrame | None = None
    depth_1: DepthFrame | None = None
    sim_clock: SimClock | None = None
    arm: ArmState | None = None
    gripper: GripperState | None = None
    lift: LiftFrame | None = None
    ground_truth: GroundTruth | None = None


class RobotSimClient:
    """Pure-Python client speaking GZS1 v1 over ZeroMQ to a running robot-gz-sim.

    Designed for fast, deterministic Python algorithm prototyping (e.g., Smart-Cart
    worker following and SURGE local planning) without requiring ROS 2 on the client.
    No background threads are spawned; every read drains queued frames non-blockingly
    and returns the newest message.
    """

    def __init__(
        self,
        robot: str = "trolley_cart",
        *,
        slot: int = 0,
        host: str = "127.0.0.1",
        endpoints: SlotEndpoints | None = None,
        endpoint_overrides: Mapping[str, str] | None = None,
        kinematics: RobotKinematics | None = None,
        subscribe_lidar_1: bool = False,
        enable_cameras: bool = False,
        enable_depth: bool = False,
        enable_sim_clock: bool = False,
        enable_arm: bool = False,
        enable_gripper: bool = False,
        enable_lift: bool = False,
        expose_ground_truth: bool = False,
        stop_on_close: bool = True,
        zmq_context: zmq.Context | None = None,
    ) -> None:
        self.endpoints = (
            endpoints
            if endpoints is not None
            else SlotEndpoints.for_slot(slot=slot, host=host, overrides=endpoint_overrides)
        )
        self.kinematics = (
            kinematics if kinematics is not None else load_robot_kinematics(robot)
        )
        self._stop_on_close = stop_on_close
        self._owns_ctx = zmq_context is None
        self._ctx = zmq.Context() if zmq_context is None else zmq_context
        self._closed = False

        self._wheel_seq = 0
        self._arm_seq = 0
        self._gripper_seq = 0
        self._lift_seq = 0
        self._camera_req_seq = 0

        self._subs: dict[str, zmq.Socket] = {}
        self._sub_decoders: dict[str, Callable[[bytes], object]] = {}
        self._latest: dict[str, object] = {}
        self._poller = zmq.Poller()
        self._sock_to_name: dict[zmq.Socket, str] = {}

        # Always-on core differential-drive streams
        self._add_sub("wheels", self.endpoints.wheel_state, decode_wheel_state, rcvhwm=32)
        self._add_sub("lidar_0", self.endpoints.lidar_0, decode_lidar_scan, rcvhwm=8)
        self._add_sub("imu", self.endpoints.imu, decode_imu_sample, rcvhwm=64)

        if subscribe_lidar_1:
            self._add_sub("lidar_1", self.endpoints.lidar_1, decode_lidar_scan, rcvhwm=8)
        if enable_cameras:
            self._add_sub("camera_0", self.endpoints.camera_0, decode_camera_frame, rcvhwm=4)
            self._add_sub("camera_1", self.endpoints.camera_1, decode_camera_frame, rcvhwm=4)
        if enable_depth:
            self._add_sub("depth_0", self.endpoints.depth_0, decode_depth_frame, rcvhwm=4)
            self._add_sub("depth_1", self.endpoints.depth_1, decode_depth_frame, rcvhwm=4)
        if enable_sim_clock:
            self._add_sub("sim_clock", self.endpoints.sim_clock, decode_sim_clock, rcvhwm=16)
        if enable_arm:
            self._add_sub("arm", self.endpoints.arm_state, decode_arm_state, rcvhwm=16)
        if enable_gripper:
            self._add_sub("gripper", self.endpoints.gripper_state, decode_gripper_state, rcvhwm=16)
        if enable_lift:
            self._add_sub("lift", self.endpoints.lift_state, decode_lift_frame, rcvhwm=32)
        if expose_ground_truth:
            self._add_sub(
                "ground_truth", self.endpoints.ground_truth, decode_ground_truth, rcvhwm=16
            )

        self._wheel_push = self._make_push(self.endpoints.wheel_cmd)
        self._arm_push = self._make_push(self.endpoints.arm_cmd) if enable_arm else None
        self._gripper_push = self._make_push(self.endpoints.gripper_cmd) if enable_gripper else None
        self._lift_push = self._make_push(self.endpoints.lift_cmd) if enable_lift else None

    def _add_sub(
        self,
        name: str,
        endpoint: str,
        decoder: Callable[[bytes], _T],
        *,
        rcvhwm: int,
    ) -> None:
        sock = self._ctx.socket(zmq.SUB)
        sock.setsockopt(zmq.LINGER, 0)
        sock.setsockopt(zmq.RCVHWM, rcvhwm)
        sock.setsockopt(zmq.SUBSCRIBE, b"")
        sock.connect(endpoint)
        self._subs[name] = sock
        self._sub_decoders[name] = decoder
        self._sock_to_name[sock] = name
        self._poller.register(sock, zmq.POLLIN)

    def _make_push(self, endpoint: str) -> zmq.Socket:
        sock = self._ctx.socket(zmq.PUSH)
        sock.setsockopt(zmq.LINGER, 0)
        sock.setsockopt(zmq.SNDHWM, 8)
        sock.setsockopt(zmq.IMMEDIATE, 1)
        sock.connect(endpoint)
        return sock

    def __enter__(self) -> "RobotSimClient":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def close(self) -> None:
        """Stop the robot (if configured) and release every ZeroMQ socket cleanly."""
        if self._closed:
            return
        sent_stop = False
        sent_arm_stop = False
        sent_grip_stop = False
        if self._stop_on_close:
            if self._wheel_push is not None:
                try:
                    sent_stop = self.stop(nonblocking=True) or sent_stop
                    sent_stop = self.disable(nonblocking=True) or sent_stop
                except Exception:
                    pass
            if self._arm_push is not None:
                try:
                    sent_arm_stop = self.stop_arm(nonblocking=True) or sent_arm_stop
                except Exception:
                    pass
            if self._gripper_push is not None:
                try:
                    sent_grip_stop = self.stop_gripper(nonblocking=True) or sent_grip_stop
                except Exception:
                    pass
        self._closed = True
        for sock in list(self._subs.values()):
            try:
                self._poller.unregister(sock)
            except Exception:
                pass
            sock.close(linger=0)
        self._subs.clear()
        self._sock_to_name.clear()
        if self._wheel_push is not None:
            # Allow a brief flush window when stop/disable actually queued on a live peer
            self._wheel_push.close(linger=50 if sent_stop else 0)
            self._wheel_push = None
        if self._arm_push is not None:
            self._arm_push.close(linger=50 if sent_arm_stop else 0)
            self._arm_push = None
        if self._gripper_push is not None:
            self._gripper_push.close(linger=50 if sent_grip_stop else 0)
            self._gripper_push = None
        if self._lift_push is not None:
            self._lift_push.close(linger=0)
            self._lift_push = None
        if self._owns_ctx and self._ctx is not None:
            self._ctx.term()
            self._ctx = None

    def _drain_latest(self, name: str) -> object | None:
        sock = self._subs.get(name)
        if sock is None:
            return None
        latest_raw: bytes | None = None
        while True:
            try:
                latest_raw = sock.recv(zmq.NOBLOCK)
            except zmq.Again:
                break
        if latest_raw is None:
            return None
        decoded = self._sub_decoders[name](latest_raw)
        self._latest[name] = decoded
        return decoded

    def poll(self, timeout_s: float = 0.05) -> SimSnapshot:
        """Wait up to ``timeout_s`` for any subscribed stream, then drain all newest frames.

        Returns a SimSnapshot populated with the latest received values (cached values
        remain available on ``self.latest``).
        """
        if self._closed:
            raise RuntimeError("RobotSimClient is closed")
        timeout_ms = max(0, int(round(timeout_s * 1000.0)))
        events = dict(self._poller.poll(timeout_ms))
        for sock in events:
            name = self._sock_to_name.get(sock)
            if name is not None:
                self._drain_latest(name)
        # Also sweep any other sockets that became readable before poll returned.
        for name in self._subs:
            if self._subs[name] not in events:
                self._drain_latest(name)
        return self.snapshot()

    def snapshot(self) -> SimSnapshot:
        """Return a snapshot of the most recent sample received on every stream."""
        return SimSnapshot(
            wheels=self._latest.get("wheels"),  # type: ignore[arg-type]
            lidar_0=self._latest.get("lidar_0"),  # type: ignore[arg-type]
            lidar_1=self._latest.get("lidar_1"),  # type: ignore[arg-type]
            imu=self._latest.get("imu"),  # type: ignore[arg-type]
            camera_0=self._latest.get("camera_0"),  # type: ignore[arg-type]
            camera_1=self._latest.get("camera_1"),  # type: ignore[arg-type]
            depth_0=self._latest.get("depth_0"),  # type: ignore[arg-type]
            depth_1=self._latest.get("depth_1"),  # type: ignore[arg-type]
            sim_clock=self._latest.get("sim_clock"),  # type: ignore[arg-type]
            arm=self._latest.get("arm"),  # type: ignore[arg-type]
            gripper=self._latest.get("gripper"),  # type: ignore[arg-type]
            lift=self._latest.get("lift"),  # type: ignore[arg-type]
            ground_truth=self._latest.get("ground_truth"),  # type: ignore[arg-type]
        )

    def read_wheels(self) -> WheelState | None:
        self._drain_latest("wheels")
        return self._latest.get("wheels")  # type: ignore[return-value]

    def read_lidar(self, sensor_id: int = 0) -> LidarScan | None:
        key = f"lidar_{sensor_id}"
        self._drain_latest(key)
        return self._latest.get(key)  # type: ignore[return-value]

    def read_imu(self) -> ImuSample | None:
        self._drain_latest("imu")
        return self._latest.get("imu")  # type: ignore[return-value]

    def read_camera(self, index: int = 0) -> CameraFrame | None:
        key = f"camera_{index}"
        self._drain_latest(key)
        return self._latest.get(key)  # type: ignore[return-value]

    def read_depth(self, sensor_id: int = 0) -> DepthFrame | None:
        key = f"depth_{sensor_id}"
        self._drain_latest(key)
        return self._latest.get(key)  # type: ignore[return-value]

    def read_sim_clock(self) -> SimClock | None:
        self._drain_latest("sim_clock")
        return self._latest.get("sim_clock")  # type: ignore[return-value]

    def read_ground_truth(self) -> GroundTruth | None:
        self._drain_latest("ground_truth")
        return self._latest.get("ground_truth")  # type: ignore[return-value]

    def read_arm(self) -> ArmState | None:
        self._drain_latest("arm")
        return self._latest.get("arm")  # type: ignore[return-value]

    def read_gripper(self) -> GripperState | None:
        self._drain_latest("gripper")
        return self._latest.get("gripper")  # type: ignore[return-value]

    def read_lift(self) -> LiftFrame | None:
        self._drain_latest("lift")
        return self._latest.get("lift")  # type: ignore[return-value]

    def wait_ready(
        self,
        timeout_s: float = 30.0,
        *,
        require_wheels: bool = True,
        require_lidar: bool = True,
        require_imu: bool = True,
        require_arm: bool = False,
        require_gripper: bool = False,
        require_camera: bool = False,
        require_depth: bool = False,
        require_ground_truth: bool = False,
        require_sim_ready_flag: bool = False,
    ) -> SimSnapshot:
        """Block until the requested simulator streams are live, or raise TimeoutError."""
        deadline = time.monotonic() + float(timeout_s)
        required: list[str] = []
        if require_wheels:
            required.append("wheels")
        if require_lidar:
            required.append("lidar_0")
        if require_imu:
            required.append("imu")
        for flag, key, hint in (
            (require_arm, "arm", "enable_arm=True"),
            (require_gripper, "gripper", "enable_gripper=True"),
            (require_camera, "camera_0", "enable_cameras=True"),
            (require_depth, "depth_0", "enable_depth=True"),
        ):
            if flag:
                if key not in self._subs:
                    raise ValueError(f"require_{key} needs {hint}")
                required.append(key)
        if require_ground_truth or require_sim_ready_flag:
            if "ground_truth" not in self._subs:
                raise ValueError(
                    "require_ground_truth/require_sim_ready_flag needs expose_ground_truth=True"
                )
            required.append("ground_truth")

        while True:
            rem = deadline - time.monotonic()
            if rem <= 0.0:
                missing = [k for k in required if k not in self._latest]
                if not missing and require_sim_ready_flag:
                    missing = ["ground_truth.sim_ready"]
                raise TimeoutError(
                    f"simulator not ready within {timeout_s:.1f}s (missing: {missing})"
                )
            snap = self.poll(timeout_s=min(0.1, rem))
            if all(k in self._latest for k in required):
                if not require_sim_ready_flag or (
                    snap.ground_truth is not None and snap.ground_truth.sim_ready
                ):
                    return snap

    def send_wheel_vel(
        self,
        left_rad_s: float,
        right_rad_s: float,
        *,
        enable: bool = True,
        watchdog_ms: int = 400,
        accel_limit_rad_s2: float = 0.0,
        decel_limit_rad_s2: float = 0.0,
        nonblocking: bool = True,
    ) -> bool:
        """Send one GZ_WHEEL_CMD frame in wheel-shaft units [rad/s].

        Returns True if queued on the PUSH socket, False if peer is not yet ready
        under nonblocking ZMQ_IMMEDIATE=1.
        """
        if self._closed or self._wheel_push is None:
            raise RuntimeError("RobotSimClient is closed")
        self._wheel_seq += 1
        frame = encode_wheel_cmd(
            seq=self._wheel_seq,
            enable=enable,
            left_vel_rad_s=left_rad_s,
            right_vel_rad_s=right_rad_s,
            watchdog_ms=watchdog_ms,
            accel_limit_rad_s2=accel_limit_rad_s2,
            decel_limit_rad_s2=decel_limit_rad_s2,
        )
        flags = zmq.NOBLOCK if nonblocking else 0
        try:
            self._wheel_push.send(frame, flags=flags)
            return True
        except zmq.Again:
            return False

    def send_twist(
        self,
        linear_mps: float,
        angular_rad_s: float,
        *,
        watchdog_ms: int = 400,
        accel_mps2: float = 0.0,
        decel_mps2: float = 0.0,
        clamp: bool = True,
        nonblocking: bool = True,
    ) -> bool:
        """Send a differential-drive body velocity command (v [m/s], w [rad/s])."""
        wl, wr = self.kinematics.twist_to_wheel_rad_s(linear_mps, angular_rad_s, clamp=clamp)
        accel_rad_s2 = accel_mps2 / self.kinematics.wheel_radius_m if accel_mps2 > 0.0 else 0.0
        decel_rad_s2 = decel_mps2 / self.kinematics.wheel_radius_m if decel_mps2 > 0.0 else 0.0
        return self.send_wheel_vel(
            wl,
            wr,
            enable=True,
            watchdog_ms=watchdog_ms,
            accel_limit_rad_s2=accel_rad_s2,
            decel_limit_rad_s2=decel_rad_s2,
            nonblocking=nonblocking,
        )

    def stop(self, *, watchdog_ms: int = 400, nonblocking: bool = True) -> bool:
        """Command zero wheel velocity while keeping drive enabled to actively brake."""
        return self.send_wheel_vel(
            0.0, 0.0, enable=True, watchdog_ms=watchdog_ms, nonblocking=nonblocking
        )

    def disable(self, *, nonblocking: bool = True) -> bool:
        """Command drive disable (enable=0)."""
        return self.send_wheel_vel(0.0, 0.0, enable=False, watchdog_ms=0, nonblocking=nonblocking)

    def _camera_rpc(
        self,
        op: int,
        *,
        device_id: int = 0,
        cid: int = 0,
        value: int = 0,
        timeout_s: float = 2.0,
    ) -> CameraReply:
        if self._closed or self._ctx is None:
            raise RuntimeError("RobotSimClient is closed")
        self._camera_req_seq += 1
        req = encode_camera_req(
            self._camera_req_seq, op, device_id=device_id, cid=cid, value=value
        )
        sock = self._ctx.socket(zmq.REQ)
        timeout_ms = max(50, int(round(timeout_s * 1000.0)))
        sock.setsockopt(zmq.LINGER, 0)
        sock.setsockopt(zmq.RCVTIMEO, timeout_ms)
        sock.setsockopt(zmq.SNDTIMEO, timeout_ms)
        try:
            sock.connect(self.endpoints.camera_ctrl)
            sock.send(req)
            raw = sock.recv()
        finally:
            sock.close(linger=0)
        return decode_camera_reply(raw)

    def get_camera_catalog(self, timeout_s: float = 2.0) -> tuple[CameraCatalogEntry, ...]:
        """Query the simulator camera catalog over port 26590 (+ slot*100)."""
        rep = self._camera_rpc(CAMERA_OP_CATALOG, timeout_s=timeout_s)
        if not rep.ok:
            raise RuntimeError(f"camera catalog refused: {rep.text}")
        return rep.cameras

    def get_camera_control(
        self, device_id: int, cid: int, *, timeout_s: float = 2.0
    ) -> CameraReply:
        return self._camera_rpc(CAMERA_OP_GET, device_id=device_id, cid=cid, timeout_s=timeout_s)

    def set_camera_control(
        self, device_id: int, cid: int, value: int, *, timeout_s: float = 2.0
    ) -> CameraReply:
        return self._camera_rpc(
            CAMERA_OP_SET, device_id=device_id, cid=cid, value=value, timeout_s=timeout_s
        )

    def send_arm_cmd(
        self,
        kind: int,
        *,
        scalar: float = 0.0,
        target_rad: Sequence[float] = (),
        nonblocking: bool = True,
    ) -> bool:
        if self._arm_push is None:
            raise RuntimeError("arm channel not enabled (pass enable_arm=True)")
        self._arm_seq += 1
        frame = encode_arm_cmd(self._arm_seq, kind, scalar=scalar, target_rad=target_rad)
        try:
            self._arm_push.send(frame, flags=zmq.NOBLOCK if nonblocking else 0)
            return True
        except zmq.Again:
            return False

    def enable_arm(self, *, nonblocking: bool = True) -> bool:
        return self.send_arm_cmd(ARM_CMD_ENABLE, nonblocking=nonblocking)

    def wait_arm_enabled(self, timeout_s: float = 5.0) -> ArmState:
        """Send ARM_CMD_ENABLE until GZ_ARM_STATE reports ENABLED (bit 1 = 0x02)."""
        deadline = time.monotonic() + float(timeout_s)
        while True:
            self.enable_arm(nonblocking=True)
            rem = deadline - time.monotonic()
            if rem <= 0.0:
                raise TimeoutError(f"arm did not report ENABLED within {timeout_s:.1f}s")
            snap = self.poll(timeout_s=min(0.1, rem))
            if snap.arm is not None and (snap.arm.status_bits & 0x02):
                return snap.arm

    def disable_arm(self, *, nonblocking: bool = True) -> bool:
        return self.send_arm_cmd(ARM_CMD_DISABLE, nonblocking=nonblocking)

    def stop_arm(self, *, nonblocking: bool = True) -> bool:
        return self.send_arm_cmd(ARM_CMD_STOP, nonblocking=nonblocking)

    def move_arm_joints(
        self,
        target_rad: Sequence[float],
        *,
        speed_fraction: float = 0.5,
        nonblocking: bool = True,
    ) -> bool:
        return self.send_arm_cmd(
            ARM_CMD_MOVE_JOINTS,
            scalar=speed_fraction,
            target_rad=target_rad,
            nonblocking=nonblocking,
        )

    def send_gripper_cmd(
        self,
        kind: int,
        *,
        target: float = 0.0,
        speed_fraction: float = 1.0,
        effort_fraction: float = 1.0,
        nonblocking: bool = True,
    ) -> bool:
        if self._gripper_push is None:
            raise RuntimeError("gripper channel not enabled (pass enable_gripper=True)")
        self._gripper_seq += 1
        frame = encode_gripper_cmd(
            self._gripper_seq,
            kind,
            target=target,
            speed_fraction=speed_fraction,
            effort_fraction=effort_fraction,
        )
        try:
            self._gripper_push.send(frame, flags=zmq.NOBLOCK if nonblocking else 0)
            return True
        except zmq.Again:
            return False

    def enable_gripper(self, *, nonblocking: bool = True) -> bool:
        return self.send_gripper_cmd(GRIPPER_CMD_ENABLE, nonblocking=nonblocking)

    def wait_gripper_enabled(self, timeout_s: float = 5.0) -> GripperState:
        """Send GRIPPER_CMD_ENABLE until GZ_GRIPPER_STATE reports ENABLED (bit 1 = 0x02)."""
        deadline = time.monotonic() + float(timeout_s)
        while True:
            self.enable_gripper(nonblocking=True)
            rem = deadline - time.monotonic()
            if rem <= 0.0:
                raise TimeoutError(f"gripper did not report ENABLED within {timeout_s:.1f}s")
            snap = self.poll(timeout_s=min(0.1, rem))
            if snap.gripper is not None and (snap.gripper.status_bits & 0x02):
                return snap.gripper

    def disable_gripper(self, *, nonblocking: bool = True) -> bool:
        return self.send_gripper_cmd(GRIPPER_CMD_DISABLE, nonblocking=nonblocking)

    def stop_gripper(self, *, nonblocking: bool = True) -> bool:
        return self.send_gripper_cmd(GRIPPER_CMD_STOP, nonblocking=nonblocking)

    def move_gripper(
        self,
        position_norm: float,
        *,
        speed_fraction: float = 0.8,
        effort_fraction: float = 0.8,
        nonblocking: bool = True,
    ) -> bool:
        return self.send_gripper_cmd(
            GRIPPER_CMD_MOVE_NORM,
            target=position_norm,
            speed_fraction=speed_fraction,
            effort_fraction=effort_fraction,
            nonblocking=nonblocking,
        )

    def send_lift_frame(
        self, can_id: int, data: Sequence[int], *, dlc: int | None = None, nonblocking: bool = True
    ) -> bool:
        if self._lift_push is None:
            raise RuntimeError("lift channel not enabled (pass enable_lift=True)")
        self._lift_seq += 1
        frame = encode_lift_frame(self._lift_seq, can_id, data, dlc=dlc)
        try:
            self._lift_push.send(frame, flags=zmq.NOBLOCK if nonblocking else 0)
            return True
        except zmq.Again:
            return False
