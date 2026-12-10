# Gazebo Sim Link Wire Protocol (`"GZS1"`, Version 1)

One ZeroMQ single-part frame per message. All integers and IEEE-754 floats/doubles are **little-endian**. No struct padding is assumed on the wire; fields are serialized at exact byte offsets.

All timestamps are Linux `CLOCK_MONOTONIC` nanoseconds (`int64_t`), matching `std::chrono::steady_clock` on Linux.

## Transport & Default Endpoints

- **Sensor & state streams (simulator `PUB` -> client `SUB`):** simulator binds, client connects.
  - Wheels state (`GZ_WHEEL_STATE`): `tcp://127.0.0.1:26550`
  - LiDAR 0 (`GZ_LIDAR_SCAN`, `sensor_id=0`): `tcp://127.0.0.1:26560`
  - LiDAR 1 (`GZ_LIDAR_SCAN`, `sensor_id=1`): `tcp://127.0.0.1:26561`
  - IMU (`GZ_IMU_SAMPLE`): `tcp://127.0.0.1:26570`
  - Lift state fallback (`GZ_LIFT_FRAME`, Wave 2 CI when `vcan0` absent): `tcp://127.0.0.1:26580`
  - Manipulator arm state (`GZ_ARM_STATE`, optional): `tcp://127.0.0.1:26582`
- **Command channels (client `PUSH` with `ZMQ_IMMEDIATE=1` -> simulator `PULL`):** simulator binds, client connects.
  - Wheels command (`GZ_WHEEL_CMD`): `tcp://127.0.0.1:26551`
  - Lift command fallback (`GZ_LIFT_FRAME`, Wave 2 CI): `tcp://127.0.0.1:26581`
  - Manipulator arm command (`GZ_ARM_CMD`, optional): `tcp://127.0.0.1:26583`
- **Ground truth & faults (simulator verification harness only):** `tcp://127.0.0.1:26595` (disabled unless `--expose-ground-truth`).

## Common Header (32 Bytes)

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 4 | `uint32` | `magic` | `0x31535A47` (ASCII bytes `"GZS1"`) |
| 4 | 2 | `uint16` | `version` | `1` |
| 6 | 2 | `uint16` | `type` | `1`=`GZ_WHEEL_STATE`, `2`=`GZ_LIDAR_SCAN`, `3`=`GZ_IMU_SAMPLE`, `4`=`GZ_LIFT_FRAME`, `5`=`GZ_ARM_STATE`, `101`=`GZ_WHEEL_CMD`, `102`=`GZ_ARM_CMD` |
| 8 | 2 | `uint16` | `sensor_id` | LiDAR index (`0`, `1`); `0` for wheels/IMU/lift |
| 10 | 2 | `uint16` | `flags` | Reserved header flags (`0`) |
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

Wave 2 CI fallback carrying one raw CAN frame for `OrgoLiftTool` (`TX 0x607`, `RX 0x587`) when Linux `vcan0` is absent.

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
| 0 | 4 | `uint32` | `status_bits` | Bit 0 (`0x1`): `READY`, bit 1 (`0x2`): `ENABLED`, bit 2 (`0x4`): `MOVING`, bit 3 (`0x8`): `FAULT` (other bits `0`) |
| 4 | 4 | `uint32` | `joint_count` | `N` (`1..12`; `0` or `> 12` refused) |
| 8 | 16 | `char[16]` | `model_id` | Null-padded ASCII manipulator catalog id (e.g. `"arm"`) |
| 24 | 4 | `uint32` | `digital_in_bits` | Optional digital input bitmask (`0` in Round 1) |
| 28 | 4 | `uint32` | `digital_out_bits` | Optional digital output bitmask (`0` in Round 1) |
| 32 | `8*N` | `double[N]` | `pos_rad` | Joint angles `[J1..JN]` [rad] (finite) |
| `32+8*N` | `8*N` | `double[N]` | `vel_rad_s` | Joint angular velocities `[J1..JN]` [rad/s] (finite) |
| `32+16*N` | `8*N` | `double[N]` | `effort_nm` | `0.0` on the wire in Round 1 (the simulator applies no joint force under `JointVelocityCmd` and reports no constraint torque); `GazeboManipulator::readState()` leaves `State::effort` empty (unknown) per `manipulator.h` (finite) |

## Payload 7: `GZ_ARM_CMD` (`type = 102`, `16 + 8*N` Bytes)

Joint-space manipulator command sent on `tcp://127.0.0.1:26583`.

| Offset | Size | Type | Field | Description |
|---|---:|---|---|---|
| 0 | 4 | `uint32` | `kind` | `1`=`ENABLE`, `2`=`DISABLE`, `3`=`STOP`, `4`=`MOVE_JOINTS`, `5`=`CLEAR_FAULT`, `6`=`SPEED_OVERRIDE` (other values refused) |
| 4 | 4 | `uint32` | `joint_count` | `N` (`1..12` for `MOVE_JOINTS`; `0` for all other kinds) |
| 8 | 8 | `double` | `scalar` | `speed_fraction` in `(0, 1]` for `MOVE_JOINTS` or `override` in `(0, 1]` for `SPEED_OVERRIDE`; `0.0` otherwise (finite) |
| 16 | `8*N` | `double[N]` | `target_rad` | Target joint angles `[J1..JN]` [rad] (finite; present iff `kind == 4`) |
