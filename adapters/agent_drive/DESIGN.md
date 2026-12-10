# sim/robot-gz-sim/adapters/agent_drive — Architecture & Design

Independent, optional ROS 2 Jazzy + Gazebo Harmonic simulator integration for `agent_drive`, split between the standalone simulator module (`sim/robot-gz-sim/`) and the ROS-free adapter (`sim/robot-gz-sim/adapters/agent_drive/`).

## 1. Requirements & Hard Boundaries

| ID | Requirement | Mechanism |
|---|---|---|
| R1 | Optional build (`BUILD_ROS_GAZEBO_SIM`, default `OFF`), mutually exclusive with `BUILD_SIM_ONLY`. | Root `CMakeLists.txt` option + `FATAL_ERROR` guard (old `BUILD_WITH_GAZEBO_SIM` name fails closed). Default `OFF` builds and needs nothing of Gazebo or ROS, producing identical product binaries and `compile_commands.json` relative to `main`. |
| R2 | `agent_drive` remains 100% ROS-free. | `tools/verify/check_ros_boundary.py` forbids ROS/Gazebo tokens in CMake, `.cmake.in`/`.in`, and compiled C/C++ outside `sim/robot-gz-sim/`, restricts CMake entry/sources inside `sim/robot-gz-sim/` strictly to the ROS-free `sim/robot-gz-sim/CMakeLists.txt` entry plus `sim/robot-gz-sim/cpp/` and `sim/robot-gz-sim/policy/`, and `tools/verify/check_ros_boundary_binaries.py` verifies built shipped binaries carry no ROS/Gazebo `DT_NEEDED` libraries or symbols (covering submodules and generated code). |
| R3 | Self-contained wire protocol and port range. | Independent `"GZS1"` wire codec, independent STL-27L/WT901 encoders (text-pinned), disjoint port range `26550..26595`. |
| R4 | Hardware-mode fidelity (`FIDELITY.md`). | Real drivers over real transports first (`gazebo_serial_bridge` PTY; private `vcan` `can2` for ORGO-30). `gazebo` device classes are policy-limited to the generic rig or explicit `INTENDED` rows in `<robot>/FIDELITY.md`. `tools/verify/check_gazebo_sim_fidelity_registers.py` enforces register shape, 1:1 robot pairing, status/scope vocabulary, unique IDs, the generic-rig line-1 disclaimer, and the tie requiring every `gazebo` device selector under `sim/robot-gz-sim/adapters/agent_drive/config/<profile>/{main.yaml,motor.yaml}` to carry an explicit `INTENDED` row with reason in its robot's `FIDELITY.md`. |
| R5 | Vendor wall and logging law compliance. | `vendor | sim/robot-gz-sim/adapters/agent_drive | gazebo` in `vendor_wall.txt`; device-class log tags; `check_sensor_source_waits.py` and `check_lidar_driver_waits.py` extended to `sim/robot-gz-sim/adapters/agent_drive/{src,include}` and `sim/robot-gz-sim/cpp`. |

## 2. Process Boundary

```text
Container 1: gazebo_sim (standalone module sim/robot-gz-sim/, Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic)
  sim/robot-gz-sim/                (the ONLY place ROS 2 / Gazebo code may live)
    Gazebo Harmonic (DART 500-1000 Hz) + custom gz::sim::System plugins + ROS 2 bridge
         │
         │  ZeroMQ "GZS1" (127.0.0.1:26550..26595) | private vcan can2 (--can-lift-deck)
         ▼
Container 2: agent_drive (100% ROS-free, -DBUILD_ROS_GAZEBO_SIM=ON, default OFF)
  sim/robot-gz-sim/{policy,cpp}     ROS-free C++17 wire policy & gazebo_sim_link_client SDK
  sim/robot-gz-sim/adapters/agent_drive/
    robots/*.robot.yaml           maps agent_drive profiles -> neutral sim_model names
    src/gazebo_serial_bridge      PTY bridge -> real stl27l + wt901 drivers
    src/Gazebo{LidarDriver,ImuSource,MotorStack}  (generic rig & INTENDED rows only)
    arm/GazeboManipulator         optional manipulator plugin
```

## 3. Exact Seams Outside `sim/robot-gz-sim/adapters/agent_drive/`

- **Production files:** `CMakeLists.txt`, `drivers/lidar_driver/lidar_abstract/LidarMath.{h,cpp}`, `LidarModels.cpp`, `LidarScanTiming.cpp`, `drivers/lidar_driver/factory/LidarFactory.cpp`, `drivers/imu_driver/include/imu_driver/ImuSourceTraits.h`, `drivers/imu_driver/ImuSourceRows.cpp`, `ImuSourceFactory.cpp`, `drivers/motor_backend/MotorBackend.cpp`.
- **Module CLI boundary:** `sim/robot-gz-sim/adapters/agent_drive/scripts/` and `sim/robot-gz-sim/adapters/agent_drive/tests/` never read `sim/robot-gz-sim/{models,worlds}/` directly; all model/world queries go through `sim/robot-gz-sim/scripts/run_gazebo_sim.sh` (`--version`, `--list-models`, `--describe-models --json`, `--export-urdf`, `--resolve-world`) and `sim/robot-gz-sim/scripts/generators/generate_world_map.py`.
- **Verify laws:** `vendor_wall.txt`, `check_ros_boundary.py` (+ selftest), `check_ros_boundary_binaries.py` (+ selftest), `check_gazebo_sim_fidelity_registers.py` (+ selftest), `test_gazebo_model_conformance.py`, and `test_orgo_protocol_conformance` registered in `tools/tests/CMakeLists.txt`.
