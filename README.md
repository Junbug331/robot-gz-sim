# Gazebo Jetty + ROS 2 Lyrical Simulator Module

Standalone, vendor-neutral simulator module shipping an Ubuntu 26.04 + ROS 2 Lyrical + Gazebo Jetty (`gz-sim 10.7.0`) container image, 6 Gazebo Jetty C++ system plugins, a ROS 2 Lyrical `"GZS1"` ZeroMQ bridge, built-in diff-drive and manipulator models, primitive-checked worlds, a Gazebo-free cross-distro ROS 2 adapter (`ros2_adapters/gzs1_ros2_adapter/`), and sample C++/ROS 2 consumers (`examples/`). See [`CONTRACT.md`](CONTRACT.md) for the public interface and [`ROS2_QUICKSTART.md`](ROS2_QUICKSTART.md) for conventional Nav2 / `slam_toolbox` usage.

## Inputs and Outputs

- **GZS1 Binary ZeroMQ Wire Link (loopback `127.0.0.1` only, zero ROS/Gazebo deps in clients):**
  - `tcp://127.0.0.1:26551` (`ZMQ_PULL`, max frame `4096` B): `"GZS1"` `GZ_WHEEL_CMD` wheel velocity targets, enable bit, drive ramps, and watchdog timeout (`[50, 2000]` ms). Validated in both `decodeWheelCmd` and `DiffDriveFidelityPlugin` via `policy/include/gazebo_sim_policy/WheelCommandPolicy.h` (hard ceiling `40.0 rad/s`, per-robot xacro ceiling, stale/paused/oversized-step fail-closed to zero velocity).
  - `tcp://127.0.0.1:26550` (`ZMQ_PUB`): `GZ_WHEEL_STATE` wheel encoder positions, velocities, effort proxy, bus voltage, enabled bit, and fault mask.
  - `tcp://127.0.0.1:26560` (and optional `26561`) (`ZMQ_PUB`): `GZ_LIDAR_SCAN` swept 2D LiDAR scans with per-beam `beam_time_offset_us` and `sweep_direction`.
  - `tcp://127.0.0.1:26570` (`ZMQ_PUB`): `GZ_IMU_SAMPLE` rotated, noise/bias-walk/latency-delayed IMU samples.
  - `tcp://127.0.0.1:26582` / `26583` (`enable_arm:=true`): `GZ_ARM_STATE` / `GZ_ARM_CMD`.
  - `tcp://127.0.0.1:26549` (`enable_sim_clock:=true`, opt-in): `SimClock` (type 9) from `/clock`.
  - `tcp://127.0.0.1:26575` / `26576` (`enable_depth:=true`, opt-in): `DepthFrame` (type 8, `16UC1` mm).
  - `tcp://127.0.0.1:26595` (`--expose-ground-truth`, verification only): JSON ground-truth pose and twist.
- **Native ROS 2 Lyrical Front-End (`ros2_standard_sim.launch.py`, `transport_mode:=ros2` or `both`):**
  - Exposes REP-103/REP-105 `/clock`, `/cmd_vel`, `/odom`, `/tf`, `/tf_static`, `/joint_states`, `/scan` (+ `/scan_1`), `/imu`, `/depth_{0,1}/{image,camera_info}`, `/arm_controller/joint_trajectory`, and `/gazebo_sim/inject_fault`.
  - **`simulation_interfaces` 2.1.0:** pass `sim_backend:=gzserver` (default `cli`) to run `ros_gz_sim`'s `GzServer` component exposing `/gzserver/{get_simulator_features,get_simulation_state,set_simulation_state,step_simulation,reset_simulation,spawn_entity,delete_entity,get_entity_state,set_entity_state}`.
  - **Opt-in `rmw_zenoh_cpp`:** set `GAZEBO_SIM_RMW=zenoh` in `docker/container_launch.sh` to run loopback-only `rmw_zenohd` (`tcp/127.0.0.1:7447`, multicast/gossip disabled) under `--network=none`.
  - **Offline 2D Occupancy Grid Export:** `scripts/export_occupancy_grid.py` uses `models/map_probe/model.sdf` (`FreeSpaceExplorer` + noiseless 360-deg `SweptLidarPlugin`) to write Nav2 P5 `.pgm` + `.yaml` planner/costmap fixtures (never attached to driving robots).
- **Cross-Distro ROS 2 Humble (22.04) / Jazzy (24.04) Consumer Adapter (`ros2_adapters/gzs1_ros2_adapter/`):**
  - Apache-2.0, Gazebo-free `ament_cmake` package linking only `libzmq` (`<zmq.h>`) + `GazeboSimLinkMessages` + `GazeboSimLinkExtMessages` + `gazebo_sim_policy` so Humble/Jazzy stacks connect to Ubuntu 26.04 Lyrical + Gazebo Jetty with zero cross-distro DDS.

Core wire layouts are specified in `PROTOCOL.md` (pinned against `cpp/tests/golden_frames.json` by C++ `test_gzs1_golden_parity` and Python `gzs1_wire.py`); additive opt-in extensions (`DepthFrame=8`, `SimClock=9`) live in `cpp/include/gazebo_sim_link/GazeboSimLinkExtMessages.h`.

## Network Confinement and Non-Root Execution

- `docker/entrypoint.sh` locks `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_DOMAIN_ID=77`, `GZ_IP=127.0.0.1`, `GZ_PARTITION=gazebo_sim_local`, restricts `RMW_IMPLEMENTATION` to `{rmw_fastrtps_cpp, rmw_zenoh_cpp}` and `ZENOH_{ROUTER,SESSION}_CONFIG_URI` strictly to `/opt/gazebo_sim/zenoh/{router,session}_local.json5`, and refuses external DDS/Zenoh peer or relay variables (`ROS_STATIC_PEERS`, `ROS_DISCOVERY_SERVER`, `GZ_RELAY`, `GZ_DISCOVERY_SERVER`, `FASTRTPS_DEFAULT_PROFILES_FILE`, `FASTDDS_DEFAULT_PROFILES_FILE`, `RMW_FASTRTPS_USE_QOS_FROM_XML`, `CYCLONEDDS_URI`, `NDDS_QOS_PROFILES`, `ZENOH_CONFIG_OVERRIDE`).
- `gazebo_sim_link_bridge_node` binds strictly to loopback IPs (`127.0.0.1`, `::1`, `[::1]`). Client and simulator must share one host kernel `CLOCK_MONOTONIC` so `checkWireCommandFreshness` can validate command timestamps.
- Runtime containers run non-root (`uid 1234` default or `--user $(id -u):$(id -g)`) with `--network=none`, `--pull=never`, GLVND + Mesa `llvmpipe` fallback (zero `nvidia-driver-*` packages), and loopback TCP <-> UDS relaying (`scripts/tcp_uds_relay.py`).

## Standalone Build, Examples, and Verification

```bash
# 1. Standalone ROS-free C++ SDK + tests + sample GZS1 driver (zero parent repo required)
cmake -G Ninja -S sim/robot-gz-sim -B /tmp/gazebo_sim_build \
    -DCMAKE_BUILD_TYPE=Release \
    -DGAZEBO_SIM_BUILD_TESTS=ON \
    -DGAZEBO_SIM_BUILD_EXAMPLES=ON
cmake --build /tmp/gazebo_sim_build
ctest --test-dir /tmp/gazebo_sim_build --output-on-failure --no-tests=error

# 2. Build simulator container image (Ubuntu 26.04 + ROS 2 Lyrical + Gazebo Jetty 10.7.0)
docker build -t gazebo_sim:local sim/robot-gz-sim

# 3. Run headless simulator & exercise standalone C++ and ROS 2 sample consumers
sim/robot-gz-sim/scripts/run_gazebo_sim.sh --headless --expose-ground-truth --check-mode parity
/tmp/gazebo_sim_build/examples/cpp_gzs1_driver/gzs1_sample_driver --timeout-s 15
# Inside a running simulator container:
# /usr/local/bin/gazebo_sim_entrypoint.sh python3 -I -B /opt/gazebo_sim/examples/ros2_probe/ros2_sample_probe.py
```

## Dynamic Warehouse Worlds (`dynamic_logistics_warehouse` and `gazebosim/jetty_demo`)

- **`dynamic_logistics_warehouse.sdf`** (100% clean-room primitive-collision warehouse generated by `scripts/generate_dynamic_warehouse.py`, pre-exported Nav2 occupancy grid at `worlds/dynamic_logistics_warehouse.{pgm,yaml}`): multi-aisle pallet racks, stacked cargo, pallet jacks, packing desks, bins, and 7 multi-waypoint `WalkingPersonPlugin` dynamic workers (leg cylinders spanning `z = 0.120 m` for 2D LiDAR + torso/head colliders for 3D depth cameras). Default open robot spawn is `(0.0, 0.0)`.
- **`jetty_demo.sdf`** and **`jetty_warehouse_dynamic.sdf`**: the `Dockerfile` (`ARG INCLUDE_JETTY_DEMO=1`, default `1`) downloads and SHA-256 verifies the pinned Apache-2.0 `gazebosim/jetty_demo` release tarball (`docker/package_versions.env`) without committing `.glb` binaries to git, baking its `LICENSE` (`/opt/gazebo_sim/licenses/jetty_demo_LICENSE`), `models/` (`/opt/gazebo_sim/models/jetty_demo/`, added to `GZ_SIM_RESOURCE_PATH`), and `worlds/jetty.sdf` (`/opt/gazebo_sim/worlds/jetty_demo.sdf`). `Distribution_Warehouse` and all warehouse furniture models use `.glb` visuals with primitive `<box>`/`<cylinder>` collisions inside each `model.sdf`. `jetty_warehouse_dynamic.sdf` pairs those offline `jetty_demo` models (zero Fuel URLs) with 7 multi-waypoint dynamic walking workers patrolling the warehouse aisles (open main cross-aisle spawn `(0.0, -4.0)`).

```bash
# Clean-room primitive-collision dynamic warehouse (with pre-exported Nav2 map)
sim/robot-gz-sim/scripts/run_gazebo_sim.sh --headless --world dynamic_logistics_warehouse.sdf

# Official gazebosim/jetty_demo warehouse + dynamic multi-waypoint workers (100% offline under --network=none)
sim/robot-gz-sim/scripts/run_gazebo_sim.sh --headless --world jetty_warehouse_dynamic.sdf

# Upstream gazebosim/jetty_demo showcase world (baked into image at /opt/gazebo_sim/worlds/jetty_demo.sdf)
sim/robot-gz-sim/scripts/run_gazebo_sim.sh --headless --world jetty_demo.sdf
```

## Docker Compose (NVIDIA GPU + Repo/Workspace Mounts)

`docker-compose.yml` builds from `./Dockerfile` (`image: ${GAZEBO_SIM_IMAGE:-gazebo_sim:local}`), mounts the repo at `/opt/robot-gz-sim` and `${ROBOT_GZ_SIM_WORKSPACE_DIR:-.}` at `/workspace` (`working_dir: /workspace`), and provides `cpu`, `gui-cpu`, `nvidia`, and `gui-nvidia` profiles under `network_mode: none`:

```bash
# Build the local simulator image via Compose
docker compose -f sim/robot-gz-sim/docker-compose.yml --profile nvidia build

# Run headless NVIDIA GPU simulator with your workspace mounted at /workspace
GAZEBO_SIM_UID=$(id -u) GAZEBO_SIM_GID=$(id -g) GAZEBO_SIM_SOCKET_DIR="$UDS_DIR" \
  ROBOT_GZ_SIM_WORKSPACE_DIR="$PWD" \
  docker compose -f sim/robot-gz-sim/docker-compose.yml --profile nvidia run --rm gazebo_sim_nvidia

# Run Qt6 GUI + NVIDIA GPU simulator (after staging per-run X11 socket + 0600 Xauth)
GAZEBO_SIM_UID=$(id -u) GAZEBO_SIM_GID=$(id -g) GAZEBO_SIM_SOCKET_DIR="$UDS_DIR" \
  ROBOT_GZ_SIM_WORKSPACE_DIR="$PWD" DISPLAY="$DISPLAY" \
  GAZEBO_SIM_X11_SOCKET=/tmp/.X11-unix/X0 GAZEBO_SIM_XAUTH_FILE="$XAUTH_FILE" \
  docker compose -f sim/robot-gz-sim/docker-compose.yml --profile gui-nvidia run --rm gazebo_sim_gui_nvidia
```

Additional verification helpers: `scripts/compare_headless_gui.py`, `scripts/verify_gpu_host.sh`, `scripts/measure_relay_latency.py`, `scripts/check_world_primitives.py`, `scripts/check_gazebo_sim_meshes.py`, and `ros2_ws/src/gazebo_sim_bridge/scripts/verify_sim_gates.py`.
