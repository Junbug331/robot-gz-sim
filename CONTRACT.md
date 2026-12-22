# `gazebo_sim` Module Public Contract (v1.0.0)

This module (`robot-gz-sim`) is a standalone Gazebo Jetty + ROS 2 Lyrical mobile-robot simulator. Consumers interact with it strictly through the surfaces below; internal plugin code, model directories, and world files are private implementation details.

## 1. Versioning & Compatibility

| Layer | Version Source | Mismatch Behavior |
|---|---|---|
| **Module release** | `VERSION` (`1.0.0`), CMake `project(gazebo_sim VERSION 1.0.0)`, `project(gazebo_sim_link_client VERSION 1.0.0)`, OCI label `org.opencontainers.image.version` | Reported by `scripts/run_gazebo_sim.sh --version` and in the `READY` metadata line. |
| **Wire protocol (`GZS1`)** | `kVersion = 1` in `cpp/include/gazebo_sim_link/GazeboSimLinkMessages.h`, `ros2_ws/src/gazebo_sim_bridge/include/gazebo_sim_bridge/Gzs1Codec.h`, `ros2_ws/src/gazebo_sim_bridge/scripts/gzs1_wire.py`, OCI label `gazebo_sim.protocol_version=1` | Every decoder refuses `header.version != 1`; `scripts/run_gazebo_sim.sh` refuses container images whose `gazebo_sim.protocol_version` label is not `1`. |
| **Model schema** | `model_schema_version: 1` in `models/<model>/model.yaml` | `scripts/run_gazebo_sim.sh`, `scripts/tests/test_stop_bound.py`, and `generic_diff_drive_sim.launch.py` fail closed on missing or unsupported `model_schema_version`. |

## 2. Wire Protocol (`"GZS1"`, Version 1)

Single-part little-endian ZeroMQ frames on loopback (`127.0.0.1` / `::1` only; `0.0.0.0` and `localhost` refused). See [`PROTOCOL.md`](PROTOCOL.md) and `cpp/tests/golden_frames.json` for exact byte offsets.

- **Sensor streams (`ZMQ_PUB` -> `ZMQ_SUB`):** `26549` (`GZ_SIM_CLOCK`, optional), `26550` (`GZ_WHEEL_STATE`), `26560` (`GZ_LIDAR_SCAN` id=0), `26561` (`GZ_LIDAR_SCAN` id=1, optional), `26570` (`GZ_IMU_SAMPLE`), `26575`/`26576` (`GZ_DEPTH_FRAME` id=0/1, optional), `26580` (`GZ_LIFT_FRAME`), `26582` (`GZ_ARM_STATE`, optional), `26586`/`26587` (`GZ_CAMERA_FRAME`, optional).
- **Camera catalog & controls (`ZMQ_REQ` <-> `ZMQ_REP`):** `26590` (`GZ_CAMERA_REQ`/`GZ_CAMERA_REP`, optional; `26591` reserved).
- **Command channels (`ZMQ_PUSH` with `ZMQ_IMMEDIATE=1` -> `ZMQ_PULL`):** `26551` (`GZ_WHEEL_CMD`), `26581` (`GZ_LIFT_FRAME`), `26583` (`GZ_ARM_CMD`, optional).
- **Clock sync (`GZCS` probe, multi-host edge relay):** `26594`.
- **Ground truth & authoritative contacts (verification harness only):** `26595` (`GZ_GROUND_TRUTH` JSON with merged `contact_count`, `contact_seq`, and `contacts[]`, disabled unless `--expose-ground-truth`) and Gazebo topic `/gazebo_sim/contacts` JSON (`gz.msgs.StringMsg`). This JSON stream is the ONE authoritative contact channel (never parse raw `gz topic -e` protobuf text with brace counting); recorders such as `scripts/runtime/record_contacts.py` MUST report explicit `contacts_available: true|false` metadata so an unreceived stream is never mistaken for zero collisions.
- **CAN lift actuator (`--can-lift-deck`):** Container-private `can2` (`vcan`) answering ORGO-30 SDO frames (`0x607` -> `0x587`); see [`docs/ORGO30_CAN_PROTOCOL.md`](docs/ORGO30_CAN_PROTOCOL.md) and `cpp/tests/orgo30_golden_frames.json`.

## 3. ROS 2 Topics & Services

Confined to loopback (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_DOMAIN_ID=77`, `GZ_IP=127.0.0.1`, `GZ_PARTITION=gazebo_sim_local`):

- **Topics (`transport_mode:=gzs1`):** `/clock`, `/robot_description`, `/tf`, `/tf_static`, `/gazebo_sim/imu_raw`, `/gazebo_sim/imu`, `/gazebo_sim/fault/imu`.
- **Standard ROS 2 topics (`transport_mode:=ros2` or `both`):** `/cmd_vel`, `/odom`, `/scan`, `/scan_1`, `/imu`, `/joint_states`, `/depth_0/image`, `/depth_1/image`, `/tf`, `/tf_static`.
- **Service:** `/gazebo_sim/inject_fault` (`gazebo_sim_bridge/srv/InjectFault`).

## 4. Clocks, Frames, Units, and Pacing

- **Frames:** Right-handed REP-103 (`+X` forward, `+Y` left, `+Z` up, CCW `+yaw`); `base_link`, `lidar_0_link`, optional `lidar_1_link`, `imu_link`, optional `lift_deck`, optional manipulator joints (`arm_j1..arm_j6`).
- **Units:** Pure SI (`m`, `rad`, `s`, `m/s`, `rad/s`, `rad/s^2`, `N*m`, `V`).
- **Clocks:** Kernel `CLOCK_MONOTONIC` (`int64` ns) on the `"GZS1"` wire; clients and simulator must share one host kernel clock. Physics runs at `max_step_size=0.001 s` default (`RTF >= 0.99` for timing claims; `< 0.95` is `VOID` exit `3`).

## 5. Stated Launcher & Inspection CLI

External consumers query models and worlds strictly through these commands rather than reading `models/` or `worlds/` directly:

- `scripts/run_gazebo_sim.sh --version` — print module, wire protocol, and model schema versions.
- `scripts/run_gazebo_sim.sh --list-models` (alias `--list-robots`) — list built-in model stems (`arm_amr`, `compact_amr_wb461`, `compact_amr_wb474`, `dual_lidar_amr`, `generic_diff_drive`, `lifter_amr`, `tb3_burger_omx`, `tb3_pi_omx`, `tb3_pi_so101`, `trolley_cart`).
- `scripts/run_gazebo_sim.sh --list-worlds [--json]` — list built-in world SDF paths (pass `--json` for structured metadata).
- `scripts/run_gazebo_sim.sh --describe-models --json` — emit machine-readable JSON specs for all built-in models.
- `scripts/run_gazebo_sim.sh --export-urdf <model> --out <path> [-- <xacro_args...>]` — expand a built-in model's URDF via `xacro`.
- `scripts/run_gazebo_sim.sh --resolve-world <name>` — print the absolute path of a built-in world SDF (accepts both `category/name.sdf` and short `name.sdf`).
- `scripts/run_gazebo_sim.sh --print-resource-path` — print `GZ_SIM_RESOURCE_PATH` for local native launches.
- `scripts/generators/generate_world_map.py --world <name_or_path> --write-map <map.pcd> [--write-nodes <nodes.json>]` — generate a deterministic 2D ASCII PCD map and optionally stage the world's companion waypoint graph.

## 6. CMake & Standalone C++ Targets

- Top-level `CMakeLists.txt` (`project(gazebo_sim VERSION 1.0.0 LANGUAGES CXX)`) builds the ROS-free C++17 `gazebo_sim_policy` header-only library and `gazebo_sim_link_client` static library offline.
- Options: `GAZEBO_SIM_BUILD_TESTS` (default `ON`, requires local `GTest` and `spdlog`, zero network fetches), `GAZEBO_SIM_BUILD_EXAMPLES` (default `OFF`, builds `examples/cpp_gzs1_driver` against `gazebo_sim_link_client`), `GAZEBO_SIM_BUILD_SIMULATOR` (default `OFF`, builds plugins and ROS 2 bridge via `scripts/build_simulator.sh`).
