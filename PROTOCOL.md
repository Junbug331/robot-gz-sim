# Gazebo Sim Link Wire Protocol (`"GZS1"`, Version 1)

One ZeroMQ single-part frame per message. All integers and IEEE-754 floats/doubles are **little-endian**. No struct padding is assumed on the wire; fields are serialized at exact byte offsets.

Header timestamps are Linux `CLOCK_MONOTONIC` nanoseconds (`int64_t`), matching `std::chrono::steady_clock` on Linux.

## Transport & Default Endpoints

- **Sensor & state streams (simulator `PUB` -> client `SUB`):** simulator binds, client connects.
  - Simulation clock (`GZ_SIM_CLOCK`, optional `--enable-sim-clock`): `tcp://127.0.0.1:26549`
  - Wheels state (`GZ_WHEEL_STATE`): `tcp://127.0.0.1:26550`
  - LiDAR 0 (`GZ_LIDAR_SCAN`, `sensor_id=0`): `tcp://127.0.0.1:26560`
  - LiDAR 1 (`GZ_LIDAR_SCAN`, `sensor_id=1`): `tcp://127.0.0.1:26561`
  - IMU (`GZ_IMU_SAMPLE`): `tcp://127.0.0.1:26570`
  - Depth frames (`GZ_DEPTH_FRAME`, optional `--enable-depth`): `tcp://127.0.0.1:26575` (`sensor_id=0` front), `tcp://127.0.0.1:26576` (`sensor_id=1` rear)
  - Lift state fallback (`GZ_LIFT_FRAME`, Wave 2 CI when `vcan0` absent): `tcp://127.0.0.1:26580`
  - Manipulator arm state (`GZ_ARM_STATE`, optional): `tcp://127.0.0.1:26582`
  - Gripper state (`GZ_GRIPPER_STATE`, optional `--enable-gripper`): `tcp://127.0.0.1:26584`
  - Camera frames (`GZ_CAMERA_FRAME`): the endpoint the camera catalog names per camera (`tcp://127.0.0.1:26586`
    for the first camera, `26587` for a second camera)
- **Camera catalog and controls (client `REQ` <-> simulator `REP`, one request per socket, linger 0):**
  `tcp://127.0.0.1:26590` (`26591` reserved)
- **Command channels (client `PUSH` with `ZMQ_IMMEDIATE=1` -> simulator `PULL`):** simulator binds, client connects.
  - Wheels command (`GZ_WHEEL_CMD`): `tcp://127.0.0.1:26551`
  - Lift command fallback (`GZ_LIFT_FRAME`, Wave 2 CI): `tcp://127.0.0.1:26581`
  - Manipulator arm command (`GZ_ARM_CMD`, optional): `tcp://127.0.0.1:26583`
  - Gripper command (`GZ_GRIPPER_CMD`, optional `--enable-gripper`): `tcp://127.0.0.1:26585`
- **Clock sync (`GZCS` probe for multi-host edge relay):** `tcp://127.0.0.1:26594`.
- **Ground truth & faults (simulator verification harness only):** `tcp://127.0.0.1:26595` (disabled unless `--expose-ground-truth`).

## Common Header (32 Bytes)

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 4 | `uint32` | `magic` | `0x31535A47` (ASCII bytes `"GZS1"`) |
| 4 | 2 | `uint16` | `version` | `1` |
| 6 | 2 | `uint16` | `type` | `1`=`GZ_WHEEL_STATE`, `2`=`GZ_LIDAR_SCAN`, `3`=`GZ_IMU_SAMPLE`, `4`=`GZ_LIFT_FRAME`, `5`=`GZ_ARM_STATE`, `6`=`GZ_CAMERA_FRAME`, `7`=`GZ_CAMERA_REP`, `8`=`GZ_DEPTH_FRAME`, `9`=`GZ_SIM_CLOCK`, `10`=`GZ_GRIPPER_STATE`, `101`=`GZ_WHEEL_CMD`, `102`=`GZ_ARM_CMD`, `103`=`GZ_CAMERA_REQ`, `104`=`GZ_GRIPPER_CMD` |
| 8 | 2 | `uint16` | `sensor_id` | LiDAR index (`0`, `1`); a camera frame's catalog `sensor_id`; a camera control request's `camera_devices` id; `0` for wheels/IMU/lift and the catalog |
| 10 | 2 | `uint16` | `flags` | Header flags (`0` by default; for `GZ_LIDAR_SCAN`, bit 0 `0x0001` = `kGzs1HeaderFlagAcquisitionTimeValid`: `scan_start_ns` is a verified conservative lower bound on beam 0 acquisition and `scan_end_ns == stamp_mono_ns` is the unclamped sweep completion instant in `CLOCK_MONOTONIC` ns; `0` means acquisition timing provenance is unknown) |
| 12 | 4 | `uint32` | `seq` | Monotonically increasing sequence number per socket |
| 16 | 8 | `int64` | `stamp_mono_ns` | `CLOCK_MONOTONIC` nanosecond timestamp of the data instant |
| 24 | 4 | `uint32` | `payload_bytes` | Exact byte length of payload following the 32-byte header |
| 28 | 4 | `uint32` | `reserved` | `0` |

A decoder MUST refuse any frame whose total length `< 32`, `magic != 0x31535A47`, `version != 1`, `type` does not match the expected message type, or `payload_bytes != frame_bytes - 32`.

---

## Payload 1: `GZ_WHEEL_STATE` (`type = 1`, 64 Bytes)

Wheel-shaft units in the drive-axis sign (sign of each motor as mounted).

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 8 | `double` | `left_pos_rad` | Left wheel cumulative angle [rad] |
| 8 | 8 | `double` | `right_pos_rad` | Right wheel cumulative angle [rad] |
| 16 | 8 | `double` | `left_vel_rad_s` | Left wheel angular velocity [rad/s] |
| 24 | 8 | `double` | `right_vel_rad_s` | Right wheel angular velocity [rad/s] |
| 32 | 8 | `double` | `left_effort_nm` | Left wheel torque / effort [N*m] |
| 40 | 8 | `double` | `right_effort_nm` | Right wheel torque / effort [N*m] |
| 48 | 8 | `double` | `bus_voltage_v` | Drive DC bus voltage [V] (`0.0` if unmodelled) |
| 56 | 1 | `uint8` | `enabled` | `0` = disabled, `1` = enabled (values `> 1` refused) |
| 57 | 3 | `uint8[3]` | `pad` | `0` |
| 60 | 4 | `uint32` | `fault_mask` | `0` = no fault; non-zero = drive fault bits |

## Payload 2: `GZ_WHEEL_CMD` (`type = 101`, 40 Bytes)

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 1 | `uint8` | `enable` | `0` = disable (coast/stop), `1` = enable (values `> 1` refused) |
| 1 | 3 | `uint8[3]` | `pad` | `0` |
| 4 | 4 | `uint32` | `watchdog_ms` | Drive command watchdog timeout [ms] (`0` = simulator default) |
| 8 | 8 | `double` | `left_vel_rad_s` | Target left wheel angular velocity [rad/s] |
| 16 | 8 | `double` | `right_vel_rad_s` | Target right wheel angular velocity [rad/s] |
| 24 | 8 | `double` | `accel_limit_rad_s2` | Wheel-shaft acceleration limit [rad/s^2] (`0` = drive stored limit) |
| 32 | 8 | `double` | `decel_limit_rad_s2` | Wheel-shaft deceleration limit [rad/s^2] (`0` = drive stored limit) |

## Payload 3: `GZ_LIDAR_SCAN` (`type = 2`, 48 + `4*(N + I + T)` Bytes)

Device-frame scan angles: beam `i` has bearing `angle_min_rad + i * sweep_direction * angle_increment_rad`.

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 8 | `int64` | `scan_start_ns` | `CLOCK_MONOTONIC` ns of beam 0 |
| 8 | 8 | `int64` | `scan_end_ns` | `CLOCK_MONOTONIC` ns of beam `N - 1` (`>= scan_start_ns`) |
| 16 | 4 | `float` | `angle_min_rad` | Bearing of beam 0 [rad] |
| 20 | 4 | `float` | `angle_increment_rad` | Non-negative angular step magnitude between adjacent beams [rad] |
| 24 | 4 | `float` | `range_min_m` | Minimum valid range [m] |
| 28 | 4 | `float` | `range_max_m` | Maximum valid range [m] |
| 32 | 4 | `int32` | `sweep_direction` | `+1` = CCW (increasing angle), `-1` = CW (decreasing angle); other values refused |
| 36 | 4 | `uint32` | `beam_count` | `N` (`0..65535`) |
| 40 | 4 | `uint32` | `intensity_count` | `I` (`0` or `N`; other values refused) |
| 44 | 4 | `uint32` | `offset_count` | `T` (`0` or `N`; other values refused) |
| 48 | `4*N` | `float[N]` | `ranges_m` | Range per beam [m] (`0` = no return) |
| `48+4*N` | `4*I` | `float[I]` | `intensities` | Intensity / RSSI per beam (when `I == N`) |
| `48+4*(N+I)` | `4*T` | `int32[T]` | `beam_time_offset_us` | Per-beam offset [us] from `scan_start_ns` (when `T == N`) |

## Payload 4: `GZ_IMU_SAMPLE` (`type = 3`, 88 Bytes)

Device axes of the IMU as mounted. Specific force (`+9.81 m/s^2` along the axis pointing up at rest).

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 24 | `double[3]` | `accel_mps2` | `ax, ay, az` [m/s^2] |
| 24 | 24 | `double[3]` | `gyro_rad_s` | `gx, gy, gz` [rad/s] |
| 48 | 32 | `double[4]` | `quat_xyzw` | Optional orientation quaternion `[qx, qy, qz, qw]` in right-handed z-up world |
| 80 | 4 | `uint32` | `flags` | Bit 0 (`0x1`): `kImuFlagOrientationValid` (`quat_xyzw` valid) |
| 84 | 4 | `uint32` | `reserved` | `0` |

## Payload 5: `GZ_LIFT_FRAME` (`type = 4`, 16 Bytes)

Wave 2 CI fallback carrying one raw CAN frame for the ORGO-30 CAN lift actuator (`TX 0x607`, `RX 0x587`) when Linux `vcan0` is absent.

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 4 | `uint32` | `can_id` | Standard 11-bit CAN ID (`0x607` or `0x587`) |
| 4 | 1 | `uint8` | `dlc` | Data length code `0..8` (`> 8` refused) |
| 5 | 3 | `uint8[3]` | `pad` | `0` |
| 8 | 8 | `uint8[8]` | `data` | Raw CAN payload bytes |

## Payload 6: `GZ_ARM_STATE` (`type = 5`, `32 + 24*N` Bytes)

Joint-space manipulator state published at `50 Hz` (`N` in `1..12`, `N = 6` for the built-in 6-DOF arm).

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 4 | `uint32` | `status_bits` | Bit 0 (`0x01`): `READY`, bit 1 (`0x02`): `ENABLED`, bit 2 (`0x04`): `MOVING`, bit 3 (`0x08`): `FAULT`, bit 4 (`0x10`): `MANUAL_MODE` (`0`=Automatic, `1`=Manual), bit 5 (`0x20`): `E_STOP`, bit 6 (`0x40`): `PROTECTIVE_STOP` (other bits `0`) |
| 4 | 4 | `uint32` | `joint_count` | `N` (`1..12`; `0` or `> 12` refused) |
| 8 | 16 | `char[16]` | `model_id` | Null-padded ASCII manipulator wire id (`<= 15` chars + NUL, e.g. `"arm"` for 6-DOF FR5, `"openmanip_x"` for 4-DOF OpenMANIPULATOR-X, `"so_arm101"` for 5-DOF SO-ARM101) |
| 24 | 4 | `uint32` | `digital_in_bits` | Optional digital input bitmask (low 16 bits = DI0..DI15) |
| 28 | 4 | `uint32` | `digital_out_bits` | Optional digital output bitmask (low 16 bits = DO0..DO15) |
| 32 | `8*N` | `double[N]` | `pos_rad` | Joint angles `[J1..JN]` [rad] (finite) |
| `32+8*N` | `8*N` | `double[N]` | `vel_rad_s` | Joint angular velocities `[J1..JN]` [rad/s] (finite) |
| `32+16*N` | `8*N` | `double[N]` | `effort_nm` | `0.0` on the wire in Round 1 (the simulator applies no joint force under `JointVelocityCmd` and reports no constraint torque; clients should treat effort as unknown; finite) |

## Payload 7: `GZ_ARM_CMD` (`type = 102`, `16 + 8*N` Bytes)

Joint-space manipulator command sent on `tcp://127.0.0.1:26583`.

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 4 | `uint32` | `kind` | `1`=`ENABLE`, `2`=`DISABLE`, `3`=`STOP`, `4`=`MOVE_JOINTS`, `5`=`CLEAR_FAULT`, `6`=`SPEED_OVERRIDE`, `7`=`SET_MODE` (other values refused) |
| 4 | 4 | `uint32` | `joint_count` | `N` (`1..12` for `MOVE_JOINTS`; `0` for all other kinds) |
| 8 | 8 | `double` | `scalar` | `speed_fraction` in `(0, 1]` for `MOVE_JOINTS`, `override` in `(0, 1]` for `SPEED_OVERRIDE`, `0.0` (Automatic) or `1.0` (Manual) for `SET_MODE`; `0.0` otherwise (finite) |
| 16 | `8*N` | `double[N]` | `target_rad` | Target joint angles `[J1..JN]` [rad] (finite; present iff `kind == 4`) |

## Payload 7b: `GZ_GRIPPER_STATE` (`type = 10`, 56 Bytes)

Optional gripper state published at `50 Hz` on `tcp://127.0.0.1:26584` when `--enable-gripper` / `enable_gripper:=true` is active. Independent of `GZ_ARM_STATE`.

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 4 | `uint32` | `status_bits` | Bit 0 (`0x01`): `READY`, bit 1 (`0x02`): `ENABLED`, bit 2 (`0x04`): `MOVING`, bit 3 (`0x08`): `FAULT`, bit 4 (`0x10`): `OBJECT_GRASPED` (other bits `0`, unknown bits refused) |
| 4 | 4 | `uint32` | `kind` | `0` = `PRISMATIC_PARALLEL`, `1` = `REVOLUTE_JAW` (other values refused) |
| 8 | 8 | `double` | `position_norm` | Normalized opening in `[0.0, 1.0]` (`0.0` closed, `1.0` open; finite) |
| 16 | 8 | `double` | `position_phys` | Physical opening (total jaw span `[m]` for prismatic, jaw angle `[rad]` for revolute; finite) |
| 24 | 8 | `double` | `velocity_phys` | Physical opening velocity (`[m/s]` or `[rad/s]`; finite) |
| 32 | 8 | `double` | `effort_phys` | Applied grasp effort magnitude (`[N]` or `[N*m]`; finite) |
| 40 | 8 | `double` | `min_phys` | Physical closed bound (`[m]` or `[rad]`; finite) |
| 48 | 8 | `double` | `max_phys` | Physical open bound (`[m]` or `[rad]`; finite, `> min_phys`) |

## Payload 7c: `GZ_GRIPPER_CMD` (`type = 104`, 32 Bytes)

Optional gripper command sent on `tcp://127.0.0.1:26585` when `--enable-gripper` / `enable_gripper:=true` is active.

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 4 | `uint32` | `kind` | `1`=`ENABLE`, `2`=`DISABLE`, `3`=`STOP`, `4`=`MOVE_NORM`, `5`=`MOVE_PHYS`, `6`=`SET_EFFORT_LIMIT`, `7`=`CLEAR_FAULT` (other values refused) |
| 4 | 4 | `uint32` | `reserved` | `0` (non-zero refused) |
| 8 | 8 | `double` | `target` | `[0, 1]` for `MOVE_NORM`, physical span/angle for `MOVE_PHYS`, `0.0` otherwise (finite) |
| 16 | 8 | `double` | `speed_fraction` | Speed fraction in `(0, 1]` for `MOVE_NORM`/`MOVE_PHYS` (finite) |
| 24 | 8 | `double` | `effort_fraction` | Effort fraction in `(0, 1]` for `MOVE_NORM`/`MOVE_PHYS`/`SET_EFFORT_LIMIT` (finite) |

## Payload 8: `GZ_CAMERA_FRAME` (`type = 6`, 16 + `jpeg_bytes` Bytes)

One camera frame as baseline JPEG bytes (the client checks and decodes it as a USB camera's own MJPG frame).
`stamp_mono_ns` is the render instant. A decoder refuses `payload_bytes != 16 + jpeg_bytes`, `jpeg_bytes` outside
`1..2097152`, a `fourcc` other than `MJPG` and an empty size. The client drops a message over 4 MiB unread.

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 4 | `uint32` | `width_px` | Picture width [px] |
| 4 | 4 | `uint32` | `height_px` | Picture height [px] |
| 8 | 4 | `uint32` | `fourcc` | `0x47504A4D` (`"MJPG"`) |
| 12 | 4 | `uint32` | `jpeg_bytes` | `J` |
| 16 | `J` | `uint8[J]` | `jpeg` | The JPEG bytes |

## Payload 9: `GZ_CAMERA_REQ` (`type = 103`, 12 Bytes)

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 1 | `uint8` | `op` | `0` = catalog, `1` = get, `2` = set (other values refused) |
| 1 | 3 | `uint8[3]` | `pad` | `0` |
| 4 | 4 | `uint32` | `cid` | V4L2 control id (get, set): `V4L2_CID_EXPOSURE_AUTO`, `V4L2_CID_EXPOSURE_ABSOLUTE` |
| 8 | 4 | `int32` | `value` | Set: the value (UVC units; `auto_exposure` 1 = manual, 3 = aperture priority) |

## Payload 10: `GZ_CAMERA_REP` (`type = 7`, 16 + `T` + entries Bytes)

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 1 | `uint8` | `op` | The request's `op` |
| 1 | 1 | `uint8` | `ok` | `1` done; `0` refused, `text` says why (values `> 1` refused) |
| 2 | 2 | `uint8[2]` | `pad` | `0` |
| 4 | 4 | `int32` | `value` | Get, set: the value the camera holds after the request |
| 8 | 4 | `uint32` | `text_bytes` | `T` (`<= 1024`) |
| 12 | 4 | `uint32` | `camera_count` | `C` (`<= 16`; catalog only) |
| 16 | `T` | `char[T]` | `text` | Why not `ok` |
| 16+`T` | | entries | `cameras` | `C` catalog entries, each below |

Catalog entry (32 + `E` bytes): `int32 device_id` (its `camera_devices` id), `uint16 sensor_id` (of its frames),
`uint16 pad`, `uint32 width_px`, `uint32 height_px`, `uint32 fourcc` (`MJPG`), `float64 rate_hz` (finite, `> 0`),
`uint32 endpoint_bytes` `E` (`1..256`), `char[E] frame_endpoint`. A reply with bytes after its last entry is refused.

## Optional depth and simulation time streams

For a single robot, subscribe to these ZeroMQ PUB streams with an empty subscription.
The 32-byte header carries the bridge's monotonic timestamp in nanoseconds. Compare
it with the receiver's monotonic clock only when both share the same timebase.
The simulation clock payload advances with the simulated world.

| Launch option | Loopback port | Type | Sensor ID | Payload in wire order |
|---|---:|---:|---:|---|
| `--enable-depth` | 26575 | 8 | 0 front | Four uint32 values (`width`, `height`, `encoding_id`, `reserved=0`); for `encoding_id=1` (legacy): `width × height` uint16 axial depth in mm; for `encoding_id=2` (rectified pinhole): four little-endian `float64` (`fx`, `fy`, `cx`, `cy` in pixels, `fx > 0`, `fy > 0`, all finite) + `int64 capture_mono_ns` (`0 < capture_mono_ns <= header.stamp_mono_ns`), then `width × height` uint16 axial depth in mm |
| `--enable-depth` | 26576 | 8 | 1 rear | Same layout as front |
| `--enable-sim-clock` | 26549 | 9 | 0 | int64 simulation time in ns, uint32 paused flag, uint32 reserved 0 |

The lifter's plugin outputs 64 × 48 depth images. Zero indicates missing depth.
When `encoding_id=2` is used, the payload header is 56 bytes (total header before pixels = 88 bytes, 8-byte aligned) and carries the actual rectified pinhole intrinsics matching the image alongside the monotonic exposure/capture timestamp `capture_mono_ns` (`capture_steady_ns` for the analytic raycaster; bridge callback receipt on `CLOCK_MONOTONIC` for rendered ROS images). Encoders and decoders MUST reject non-finite or non-positive focal lengths, non-finite principal point coordinates, non-zero `reserved`, or `capture_mono_ns` outside `(0, header.stamp_mono_ns]`.
The bridge currently writes zero for the paused flag. Monitor timestamp progression
and message freshness to detect a stalled stream.

### Selecting a single lifter depth source

The ROS launch arguments `enable_depth:=true depth_source:=analytic` select the
64 × 48 raycaster. `enable_depth:=true depth_source:=d455 d455_depth_width:=640`
selects both rendered cameras at 640 × 480, nominal 30 Hz, 75° horizontal,
0.32–6 m. Width 848 selects the 87° comparator at 0.35–6 m. No resampling.
The bridge subscribes to one producer per ID. It never switches on stream loss.
For rendered depth the relay subscribes to both `/{front,back}_d455/depth/camera_info`
and `image_rect_raw` (16UC1 mm) and emits `encoding_id=2` frames carrying the
actual rectified pinhole `(fx, fy, cx, cy)` from the matching `CameraInfo`
(refusing frames when matching valid `CameraInfo` is absent or non-finite; never
substituting a nominal lens). Optical transforms remain external to type 8. A
receiver restricted to the analytic grid must reject rendered frames.

The type 8 header stamps bridge callback receipt on the steady clock, including
when processing rendered ROS images. Collect these optional Gazebo StringMsg
records before starting a measurement. Fields are decimal CSV in this order.

| Topic | Fields |
|---|---|
| `/depth/timing_v1` | sensor_id, seq, sim_ns, raycast_start_steady_ns, bridge_receipt_steady_ns |
| `/depth/render_timing_v1` | sensor_id, seq, sim_ns, bridge_receipt_steady_ns |

Join within one run by sensor ID, sequence and matching receipt stamp. The
analytic plugin supplies `capture_steady_ns` before collecting primitives.
The lifter launch rejects analytic messages without this metadata. Rendered
images carry the simulation sample stamp. Steady exposure time is unknown.
Record receiver arrival independently. Never subtract simulation time from
host time. A dropped timing record leaves a gap in the evidence.

## Authoritative Contact Stream (`/gazebo_sim/contacts` and `GZ_GROUND_TRUTH`)

`ContactMonitorPlugin` publishes the **one authoritative contact stream** as compact JSON on Gazebo transport topic `/gazebo_sim/contacts` (`gz.msgs.StringMsg`), and `GazeboSimLinkBridge` merges the latest contact state directly into every `GZ_GROUND_TRUTH` JSON frame on `tcp://127.0.0.1:26595` (when `--expose-ground-truth` is active).

- **`/gazebo_sim/contacts` JSON schema:**
  ```json
  {
    "sim_ns": 1234567890,
    "contact_seq": 1,
    "contact_count": 1,
    "contacts": [
      {
        "self": "<model>::<link>::<collision>",
        "other": "<other_model>::<link>::<collision>",
        "px": 1.250000, "py": -0.100000, "pz": 0.200000,
        "nx": -1.000000, "ny": 0.000000, "nz": 0.000000,
        "depth_m": 0.004200
      }
    ]
  }
  ```
- **`GZ_GROUND_TRUTH` merged fields:** every ground-truth JSON object carries `"contact_count"`, `"contact_seq"`, and `"contacts": [...]` alongside `"sim_time_ns"`.
- **No brittle protobuf text scraping:** harnesses and benchmarks MUST consume `/gazebo_sim/contacts` JSON (or `GZ_GROUND_TRUTH` `contacts[]`) via `scripts/runtime/record_contacts.py` rather than brace-counting raw `gz topic -e` protobuf text output.
- **Explicit `contacts_available` semantics:** recorders and evaluators MUST emit `"contacts_available": true` only after observing at least one valid contact envelope (or `GZ_GROUND_TRUTH` frame carrying `"contacts"`), and `"contacts_available": false` otherwise so an unwired or silent contact stream is never misreported as zero collisions.
