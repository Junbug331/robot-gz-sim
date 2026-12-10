# sim/robot-gz-sim/adapters/agent_drive — Contract

`sim/robot-gz-sim/adapters/agent_drive` is the ROS-free `agent_drive` adapter for the standalone Gazebo Harmonic + ROS 2 Jazzy simulator module ([`sim/robot-gz-sim/CONTRACT.md`](../../CONTRACT.md)) over the `"GZS1"` ZeroMQ binary wire ([PROTOCOL.md](../../PROTOCOL.md)). Built only when `-DBUILD_ROS_GAZEBO_SIM=ON` (default `OFF`). Configuring `BUILD_SIM_ONLY=ON` and `BUILD_ROS_GAZEBO_SIM=ON` together is refused at configure time.

Gazebo Sim uses disjoint default loopback ports (`26550..26595`) and zero external simulator targets or headers.

## Real Drivers Over Real Transports First

`agent_drive` runs in hardware mode (`simulation_enabled: false`) so it sees no difference from a physical robot:

1. **Primary path (physical robots):** the `"GZS1"` wire ends in standalone transport bridges feeding `agent_drive`'s real drivers over their real transports:
   - `gazebo_serial_bridge`: subscribes to `"GZS1"` `GZ_LIDAR_SCAN` (`26560`/`26561`) and `GZ_IMU_SAMPLE` (`26570`), encodes them with independent STL-27L and WT901 wire encoders (text-pinned against the real driver decoders), and writes them to pseudo-terminals linked under `--link-root`. Real `STL27LDriver` and `Wt901ImuSource` open those links unchanged.
   - The ULAMR ORGO-30 controller is available via `run_orgo_deck.sh` (invoking `run_gazebo_sim.sh --robot lifter_amr --can-lift-deck`) on permitted hosts with `vcan` loaded.
2. **Optional `gazebo` device classes:** `GazeboLidarDriver` (`type: gazebo`), `GazeboImuSource` (`vendor: gazebo`), and `GazeboMotorStack` (`motor.yaml` `gazebo:` block) are permitted ONLY for:
   - the generic configurable diff-drive rig (`robots/generic_diff_drive/FIDELITY.md`, whose results state on line 1 that they claim nothing about any physical robot), or
   - a physical robot whose `FIDELITY.md` carries an explicit `INTENDED` row stating the exact reason and fidelity cost.

## Inputs -> Outputs

| Profile / CLI Selector | Class / Binary | Input (`"GZS1"` wire) | Output (`agent_drive` type / transport) |
|---|---|---|---|
| `gazebo_serial_bridge --link-root <dir/> --device stl27l,<tcp>,<link>` | `GazeboSerialDeviceBridge` + `GazeboStl27lWireEncoder` | `GZ_LIDAR_SCAN` on `tcp://127.0.0.1:26560` | 47-byte LDROBOT STL-27L packets on PTY symlink for real `STL27LDriver` |
| `gazebo_serial_bridge --link-root <dir/> --device wt901,<tcp>,<link>` | `GazeboSerialDeviceBridge` + `GazeboWt901WireEncoder` | `GZ_IMU_SAMPLE` on `tcp://127.0.0.1:26570` | 11-byte WT901 `0x51`/`0x52`(+`0x53`) packets on PTY symlink for real `Wt901ImuSource` |
| `lidar.lidar_i.type: gazebo`, `simulated_model`, `lidar_ip`, `lidar_port` | `GazeboLidarDriver : lidar::LidarDriver` | `GZ_LIDAR_SCAN` on `tcp://<ip>:<port>` (default `26560`) | `lidar::ScanData` in device frame (`angles_rad`, `ranges_m`, `intensities`, `time_increment_s` derived from `beam_time_offset_us` or scan span, `rx_steady_us` clamped to arrival, `acquisition_steady_us = 0`); factory mirror, bearing correction, recording tap, and supervisor wrap on top |
| `imu.vendor: gazebo`, `imu.gazebo.endpoint`, `imu.gazebo.b_T_imu`, `imu.gazebo.stamp_path` | `GazeboImuSource : sensors::IImuSource` | `GZ_IMU_SAMPLE` on `tcp://127.0.0.1:26570` | `rovi::imu::ImuSample` via `EmissionCore` (`sample_clock` default or `device_clock`), optional on-chip orientation (`Fixed` heading zero), `linkPresent()` via ZeroMQ socket monitor |
| `motor.yaml` `gazebo:` block (`state_endpoint`, `command_endpoint`, optional `watchdog_ms`, `drive_bus_voltage_v`); `motor_type` unchanged | `GazeboMotorStack : motor::MotorStack` of two `GazeboActuator` | `GZ_WHEEL_STATE` (`26550`) -> `GZ_WHEEL_CMD` (`26551`) | `motor::JointState` per wheel (`position_rad`, `velocity_rad_s`, `statusword`, `fault_code`), `read_bus_voltage()`, `raw_drive_registers()`, `write_velocity()` carrying drive ramp limits and `watchdog_ms` |

## Guarantees

- **Zero ROS in `agent_drive`:** enforced by `tools/verify/check_ros_boundary.py` (CMake, `.cmake.in`/`.in`, and C/C++ sources outside `sim/robot-gz-sim/`, restricting CMake entry/sources inside `sim/robot-gz-sim/` strictly to `sim/robot-gz-sim/cpp/` and `sim/robot-gz-sim/policy/`) and `tools/verify/check_ros_boundary_binaries.py` (ELF `DT_NEEDED` and `nm` symbols of the built shipped binaries, covering submodules and generated code).
- **Silent simulator looks like a dead device:** no scan triggers `SupervisedLidarDriver` stall/reconnect; no IMU sample marks `isStale()`; stale `GZ_WHEEL_STATE` fails `read()` with `::motor::kBusUnhealthyFault`.
- **Stop checks honored:** `GazeboLidarDriver` honors `LidarDriver::setStopCheck`; `GazeboImuSource` passes `stopCheck()` to `sensors::waitForInit`.
- **No stale commands:** `CommandSender` sets `ZMQ_IMMEDIATE=1`, so commands are queued only to a connected simulator and never delivered late after a restart.
- **Clocks:** all wire timestamps are Linux `CLOCK_MONOTONIC` nanoseconds (`std::chrono::steady_clock`). Future timestamps beyond host arrival are clamped to arrival and logged across LiDAR, IMU (`device_clock`), and wheel-state streams; invalid `imu.gazebo.stamp_path` values are refused with `yaml_read::ConfigError`.
- **Malformed frames:** decoders validate magic, version, message type, length, and bounds; malformed frames are dropped and rate-limit logged (first, then every 1000th) with the offending value.
- **PTY safety:** `GazeboSerialPtyEndpoint` opens descriptors with `O_CLOEXEC`, locks `<link>.lock`, requires `--link-root` to be an absolute directory ending in `/` outside `/dev/`, `/proc/`, `/sys/`, refuses non-symlink collisions, and unlinks on close.
- **Log tag families (complying with `sink_coverage.py` and `check_log_tags.py`):**
  - `[LiDAR-Gazebo]` (direct LiDAR driver -> `SLAM_LOG_SAVE`)
  - `[LiDAR-GazeboSerial]` (serial bridge STL-27L stream -> `SLAM_LOG_SAVE`)
  - `[GazeboIMU]` (direct IMU source -> `SLAM_LOG_SAVE`, `FMS_LOG_SAVE`)
  - `[IMU-GazeboSerial]` (serial bridge WT901 stream -> `SLAM_LOG_SAVE`, `FMS_LOG_SAVE`)
  - `[MotorDrive] vendor=gazebo` (wheel stack -> `MOTOR_LOG_SAVE`, `FMS_LOG_SAVE`)

## Tests

`sim/robot-gz-sim/adapters/agent_drive/tests/` runs in `-DBUILD_ROS_GAZEBO_SIM=ON -DBUILD_TESTS=ON` builds with zero GPU and zero Gazebo container:
- `test_gazebo_sim_link`: `"GZS1"` codec round-trip, malformed-frame refusals, and loopback `FrameSubscriber`/`CommandSender`.
- `test_gazebo_sim_golden`: C++ codec verified byte-for-byte against `sim/robot-gz-sim/cpp/tests/golden_frames.json`.
- `test_gazebo_model_conformance`: verifies `sim/robot-gz-sim/adapters/agent_drive/robots/*.robot.yaml` (`sim_model:` mapping) matches `sim/robot-gz-sim/scripts/run_gazebo_sim.sh --describe-models --json` (also runs under `GAZEBO=OFF`).
- `test_gazebo_serial_bridge`: independent STL-27L and WT901 encoders tested against real `stl27l_parse.h` / `Wt901Driver::feedBytes`, text-pinned invariants, and end-to-end PTY delivery into real `STL27LDriver` and `Wt901ImuSource`.
- `test_gazebo_lidar_driver`, `test_gazebo_imu_source`, `test_gazebo_motor`: device classes and factory hooks against in-process loopback fakes on kernel-assigned ephemeral ports (`0`).
- `ros_boundary_law` + selftest, `ros_boundary_binaries_law` + selftest, and `gazebo_sim_fidelity_registers_law` + selftest run in every `BUILD_TESTS=ON` build (including default `GAZEBO=OFF`).
