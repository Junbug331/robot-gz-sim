# robot-gz-sim

Standalone Gazebo Jetty (`10.7.0`) + ROS 2 Lyrical simulator container, plugins, worlds, and ROS-free C++ GZS1 client SDK. See [`CONTRACT.md`](CONTRACT.md), [`PROTOCOL.md`](PROTOCOL.md), and [`ROS2_QUICKSTART.md`](ROS2_QUICKSTART.md).

## 1. Build the Container Image

Build `gazebo_sim:local` from the repo root using `docker/docker-compose.yml` (`context: ..`, `dockerfile: docker/Dockerfile`):

```bash
docker compose -f docker/docker-compose.yml --profile cpu build
```

## 2. Run with Docker Compose

Compose runs with `network_mode: none`, `privileged: true`, `/tmp/.X11-unix:/tmp/.X11-unix:rw`, `/dev:/dev` (joystick hot-plug), `..:/opt/robot-gz-sim`, and `${ROBOT_GZ_SIM_WORKSPACE_DIR:-..}:/workspace`:

```bash
# Headless CPU
mkdir -p /tmp/gz_sock
GAZEBO_SIM_SOCKET_DIR=/tmp/gz_sock ROBOT_GZ_SIM_WORKSPACE_DIR="$PWD" \
  docker compose -f docker/docker-compose.yml --profile cpu run --rm gazebo_sim_cpu

# GUI CPU (allow local X11 first)
xhost +local:docker
GAZEBO_SIM_SOCKET_DIR=/tmp/gz_sock ROBOT_GZ_SIM_WORKSPACE_DIR="$PWD" DISPLAY="$DISPLAY" \
  docker compose -f docker/docker-compose.yml --profile gui-cpu run --rm gazebo_sim_gui_cpu

# Headless NVIDIA GPU
GAZEBO_SIM_SOCKET_DIR=/tmp/gz_sock ROBOT_GZ_SIM_WORKSPACE_DIR="$PWD" \
  docker compose -f docker/docker-compose.yml --profile nvidia run --rm gazebo_sim_nvidia

# GUI NVIDIA GPU
xhost +local:docker
GAZEBO_SIM_SOCKET_DIR=/tmp/gz_sock ROBOT_GZ_SIM_WORKSPACE_DIR="$PWD" DISPLAY="$DISPLAY" \
  docker compose -f docker/docker-compose.yml --profile gui-nvidia run --rm gazebo_sim_gui_nvidia
```

## 3. Select Worlds (`category/name.sdf` or Short Name)

Pass `--world` (or `GAZEBO_SIM_WORLD`) as either `category/name.sdf` or the old short name; all AMR worlds (including `jetty_warehouse_dynamic.sdf`) use `DART` (`1 ms`), while `walking_person_kinematic_contacts.sdf` and the view-only upstream showcase `jetty_demo.sdf` use `bullet-featherstone`:

```bash
# Basic calibration room (short name or category path)
scripts/run_gazebo_sim.sh --headless --world basic/calibration_room.sdf
scripts/run_gazebo_sim.sh --headless --world calibration_room.sdf

# Dynamic logistics warehouse (DART 1 ms, pre-exported Nav2 map in worlds/warehouse/)
scripts/run_gazebo_sim.sh --headless --world warehouse/dynamic_logistics_warehouse.sdf

# Official gazebosim/jetty_demo warehouse + 7 walking workers (DART 1 ms with simplified static colliders, offline)
scripts/run_gazebo_sim.sh --headless --world warehouse/jetty_warehouse_dynamic.sdf

# Upstream gazebosim/jetty_demo showcase world (baked into image, bullet-featherstone, view-only for robots)
scripts/run_gazebo_sim.sh --headless --world warehouse/jetty_demo.sdf
```

## 4. Check Joystick Devices Inside Compose

With `privileged: true` and `/dev:/dev`, hot-plugged `/dev/input/js*` pads appear live inside a running container:

```bash
docker exec -it <container_name> ls -l /dev/input/js*
```

## 5. Export a Nav2 Occupancy Map

Export a P5 `.pgm` + `.yaml` map from any world offline under `--network=none`:

```bash
docker run --rm --network=none --pull=never -v "$PWD/out:/out" gazebo_sim:local \
  python3 -B /opt/gazebo_sim/scripts/export_occupancy_grid.py \
    --world /opt/gazebo_sim/worlds/warehouse/dynamic_logistics_warehouse.sdf \
    --out-prefix /out/map --width 360 --height 260 --resolution 0.10
```

## 6. Multi-Robot Fleet Mode (`fleet.yaml`, Opt-In)

Single-robot runs stay the zero-overhead default. Pass `--fleet <fleet.yaml>` to spawn `N >= 2` robots in one world with per-robot namespaces, TF `frame_prefix`, stride-`100` GZS1 port blocks (`26550 + 100*i`), independent noise seeds, and `--network=none` kept inside the simulator container:

```bash
# Validate a fleet config and inspect resolved port blocks
python3 -B scripts/checks/check_fleet_config.py fleets/trolley_cart_convoy_3.fleet.yaml --json

# Run a 2-cart or 3-cart KT-Cart convoy (same-host loopback)
scripts/run_gazebo_sim.sh --headless --fleet fleets/trolley_cart_convoy_2.fleet.yaml
scripts/run_gazebo_sim.sh --headless --fleet fleets/trolley_cart_convoy_3.fleet.yaml

# Multi-host follower attachment (B1 default: SSH loopback tunnel + clock translation + 100 ms SimClock gate)
python3 -B scripts/runtime/gzs1_edge_relay.py \
  --ssh-host <sim_host> --sim-port-base 26750 --local-port-base 26550

# Opt-in fleet-only LAN bind (B2: explicit RFC1918 IPv4 only; 0.0.0.0/::/hostnames/public IPs refused)
scripts/run_gazebo_sim.sh --headless --fleet fleets/trolley_cart_convoy_3.fleet.yaml --fleet-bind-ip 192.168.1.50

# Opt-in unprivileged D2D wireless impairment proxy (default d2d.mode is passthrough)
python3 -B scripts/runtime/d2d_link_impair.py --mode udp \
  --listen 127.0.0.1:5600 --target 127.0.0.1:5557 --latency-ms 15 --jitter-ms 5 --loss-prob 0.01

# Per-robot reset / despawn / spawn without disturbing other robots
python3 -B scripts/runtime/fleet_ctl.py --fleet fleets/trolley_cart_convoy_3.fleet.yaml --container <name> reset cart_1
```

**What is real vs simulated in fleet mode:**
- **Real:** each robot's unmodified hardware-mode navigation stack (`simulation_enabled: false`), 2D SLAM, collision prevention, planner/follow controller, and D2D application sockets (`d2d.mode: passthrough` by default).
- **Simulated:** Gazebo 3D physics, wheel slip/encoders, 2D swept LiDAR rays with inter-robot occlusion, IMU noise/bias/latency, optional D455 streams, and optional D2D RF impairment (`d2d.mode: impaired` via `scripts/runtime/d2d_link_impair.py`).

## 7. Build and Test Standalone C++ SDK

Build and run all ROS-free C++ and Python unit tests without a parent repo:

```bash
cmake -G Ninja -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DGAZEBO_SIM_BUILD_TESTS=ON -DGAZEBO_SIM_BUILD_EXAMPLES=ON
cmake --build build
ctest --test-dir build --output-on-failure --no-tests=error
```

## 8. Repository Layout

- `docker/` — `Dockerfile`, `docker-compose.yml`, `entrypoint.sh`, `container_launch.sh`, `package_versions.env`, `patches/`, `zenoh/`
- `fleets/` — example `fleet.yaml` files (`trolley_cart_convoy_2.fleet.yaml`, `trolley_cart_convoy_3.fleet.yaml`, `mixed_warehouse_fleet.fleet.yaml`)
- `scripts/` — `run_gazebo_sim.sh` and `build_simulator.sh` (top-level CLI), plus `runtime/` (helpers, relay, edge proxy, D2D impairment, fleet_ctl, map export), `checks/` (guards, fleet validator, parity, GPU checks), `generators/` (world/map generators), `tests/` (unit/contract tests)
- `worlds/` — `basic/`, `warehouse/`, `human_interaction/`, `rolltainer/`, `cp_on_cells/`
