# robot-gz-sim

3D robot simulator on Gazebo Sim (`10.7.0`) and ROS 2 Lyrical.

---

## 1. Quick Start

Launchers enforce `--pull=never`, so pull a pre-built image or build one locally first:

```bash
# Option A: pull a pre-built image and point the launcher at it
docker pull ghcr.io/junbug331/gazebo_sim:latest
export GAZEBO_SIM_IMAGE=ghcr.io/junbug331/gazebo_sim:latest

# Option B: build locally (creates gazebo_sim:local, the default image)
./scripts/build_simulator.sh

# Check host readiness (Docker, GPU, vcan, image, ports)
./sim.sh doctor

# Launch the interactive menu
./sim.sh
```

---

## 2. Common Workflows

### Single Robot (GUI / Headless)

```bash
# Smart-Cart (360° LiDAR + IMU)
./sim.sh --robot trolley --world cluttered_indoor_room --realism realistic

# Smart-Cart with dual ceiling IR + fisheye cameras (vision + LiDAR SLAM / worker tracking; needs GPU)
# Add --disable-camera-0 for single-camera cam4 worker-following (keeps >= 0.95 RTF in dense 16-person crowd scenes)
./sim.sh --robot trolley --world vision_lidar/vision_lidar_benchmark.sdf --enable-cameras --realism realistic

# Lifter AMR (2× LiDAR + 2× D455 depth + IMU + CAN lift)
./sim.sh --robot lifter --world pick --can-lift-deck --enable-depth --realism realistic

# Lifter headless on GPU (GPU LiDAR + GPU stereo depth)
./sim.sh --sim-only --headless --gpu nvidia --robot lifter --world warehouse \
  --lidar-backend gpu_lidar --enable-gpu-depth --realism realistic

# Straddle Trolley AMR (tall dual-mast differential-drive carrier + lift + LiDAR + IMU)
./sim.sh --robot straddle_trolley_amr --world warehouse --realism realistic

# Smart-Cart with opt-in corridor/glass-door realism (3-day 12-28 recording: AR(1) resonant IMU vibration, corridor/glass camera AE/AWB/glare/noise, STL-27L intensity/jitter)
./sim.sh --robot trolley --world cluttered_indoor_room --realism trolley_cart_corridor_1228

# Smart-Cart with opt-in world-anchored wall-texture LiDAR scatter (1.2 mm white + 2.4 mm C1 wall profile)
./sim.sh --robot trolley --world cluttered_indoor_room --realism cart_wall_texture_1228

# Fast-forward simulated clock (1 ms physics & full realism on sim time; --wait-for-unpause holds t=0 until client sends GZST_OP_UNPAUSE)
./sim.sh --sim-only --headless --robot trolley --world warehouse --realism realistic --clock-mode fast_forward --sim-speed 2 --wait-for-unpause

# Close-up human interaction start (reduce person-robot spawn clearance margin from default 0.20 m without disabling overlap checks)
./sim.sh --robot trolley --world human_interaction/worker_follow.sdf --actor-spawn-margin 0.05 --realism realistic

# Note: omitting --realism logs a loud warning and runs nominal (ideal sensors); pass --realism realistic (or standard / a named preset) for real-sensor fidelity.
# 2D LiDAR finite-spot edge returns (launch args: lidar_edge_spot_enabled, lidar_0_edge_spot_enabled, lidar_1_edge_spot_enabled)
# Defaults: lifter_amr (TiM571) ON (auto-off when lidar_noise_std_m:=0.0), tb3_* (LDS-01) opt-in OFF, trolley_cart (STL-27L) OFF.
# Override example: --launch-arg lidar_edge_spot_enabled:=false  (or lidar_0_edge_spot_enabled:=false)

# TB3 Waffle Pi + arm + gripper + wrist camera (default D435, or --wrist-camera orbbec_gemini_336; optional -- wrist_camera_mount:=gemini336_riser so101_jaw_mu:=0.3)
./sim.sh --sim-only --gui --robot tb3_pi_omx --world calib --enable-arm --enable-gripper --enable-depth --enable-cameras
./sim.sh --sim-only --gui --robot tb3_pi_omx --world calib --wrist-camera orbbec_gemini_336 --enable-arm --enable-gripper --enable-depth --enable-cameras
./sim.sh --sim-only --gui --robot tb3_pi_so101 --world calib --enable-arm --enable-gripper --enable-depth --enable-cameras
```

### Two-Shell Manual Mode (Host Gazebo + Separate Client Container)

```bash
# Shell 1 (host): starts Gazebo and prints the exact Shell 2 command
./sim.sh manual --robot trolley --world cluttered_indoor_room --realism realistic
```

### Python Prototyping SDK (Zero ROS 2 on Client)

Test Python algorithms (Smart-Cart worker following, SURGE local planners, sensor probes) directly against `robot-gz-sim` over its native GZS1 ZeroMQ ports (`pyzmq` only; optional `numpy`/`Pillow`):

```bash
# Install editable on host (or simply set PYTHONPATH=python)
pip install -e python/

# Option 1: attach to a running simulator on slot 0
PYTHONPATH=python python3 examples/python_prototype/smart_cart_follow_proto.py --slot 0 --duration 10

# Option 2: launch a headless simulator and run a SURGE navigation prototype in one command
PYTHONPATH=python python3 examples/python_prototype/surge_nav_proto.py \
  --launch --robot trolley_cart --world basic/calibration_room.sdf \
  --image "${GAZEBO_SIM_IMAGE:-ghcr.io/junbug331/gazebo_sim:latest}" --goal-x 3.0

# Option 3: run a mobile-manipulator (arm + gripper) Python prototype
PYTHONPATH=python python3 examples/python_prototype/manipulator_arm_proto.py \
  --launch --robot tb3_pi_omx --world basic/calibration_room.sdf \
  --image "${GAZEBO_SIM_IMAGE:-ghcr.io/junbug331/gazebo_sim:latest}"
```

Minimal Python snippet:

```python
from robot_gz_sim import RobotSimClient

with RobotSimClient(robot="trolley_cart", slot=0, expose_ground_truth=True) as sim:
    sim.wait_ready()
    snap = sim.poll(timeout_s=0.05)
    pts_xy = snap.lidar_0.to_xy()          # [(x, y), ...] or to_xy(as_numpy=True)
    sim.send_twist(linear_mps=0.5, angular_rad_s=0.0, decel_mps2=2.0)
```

Inside the `ghcr.io/junbug331/gazebo_sim` container, `robot_gz_sim` is pre-installed on `PYTHONPATH` (`/opt/gazebo_sim/python`).

### Standard ROS 2, Fleets & Live Controls

```bash
# Standard ROS 2 topics (Nav2 / slam_toolbox / RViz2)
./sim.sh --sim-only --ros2 --robot generic --world calib

# Multi-robot fleet (2-cart convoy, 3-cart convoy, or mixed warehouse fleet)
./sim.sh --fleet fleets/trolley_cart_convoy_2.fleet.yaml

# Live sensor fault testing (in another terminal while running)
./sim.sh sensor status
./sim.sh sensor unplug imu
./sim.sh sensor replug imu

# Stop running simulator containers cleanly
./sim.sh down --all
```

### Discover Built-in Assets

```bash
./sim.sh --list-robots
./sim.sh --list-worlds
./sim.sh --list-fleets
```

---

## 3. Parallel Slots, Ground Truth & Verification

```bash
# Run 2 isolated simulations side by side (ports shift by slot * 100)
./scripts/run_gazebo_sim.sh --headless --slot 0 --cpuset-cpus 0-7 --robot dual_lidar_amr --world warehouse
./scripts/run_gazebo_sim.sh --headless --slot 1 --cpuset-cpus 8-15 --robot dual_lidar_amr --world warehouse

# Expose ground-truth pose + contacts (robot & carried/floor load:<part> with force_n and sim_time_ns) + monitor heartbeat + sim_ready + people[] + lidar_range_bias_m (port 26595 + slot*100)
# Add --native-lidar-ipc for opt-in same-clock local ipc:// LiDAR transport
./scripts/run_gazebo_sim.sh --headless --robot trolley_cart --world docking/precision_docking_smart_cart_realgap.sdf \
  --realism realistic --seed 42 --expose-ground-truth

# Verify body / drive-wheel / caster x wall / crate / person contacts + 2 Hz monitor heartbeat (inside container)
python3 scripts/checks/verify_contact_matrix_9x9.py --slot 0

# Build a tagged release image without moving :latest (optional: --push, --rollout "host1,host2")
./scripts/release_image.sh --no-latest --jobs 8

# Run host checks (shell syntax, Python tests, adapter parity) + optional container sanity check
./scripts/checks/run_full_verification.sh
./scripts/checks/run_full_verification.sh --image "${GAZEBO_SIM_IMAGE:-gazebo_sim:local}"
```

---

## 4. Robots

| `tb3_pi_omx` | `tb3_pi_so101` | `lifter_amr` |
| :---: | :---: | :---: |
| <img src="docs/images/robot_tb3_pi_omx.jpg" width="260" alt="tb3_pi_omx" /> | <img src="docs/images/robot_tb3_pi_so101.jpg" width="260" alt="tb3_pi_so101" /> | <img src="docs/images/robot_lifter_amr.jpg" width="260" alt="lifter_amr" /> |
| TB3 Waffle Pi + OpenMANIPULATOR-X + gripper + D435 + LiDAR + IMU | TB3 Waffle Pi + SO-ARM101 + gripper + D435 + LiDAR + IMU | Lift AMR + 2× LiDAR + 2× D455 + IMU + CAN lift |

| `trolley_cart` | `arm_amr` | `dual_lidar_amr` |
| :---: | :---: | :---: |
| <img src="docs/images/robot_trolley_cart.jpg" width="260" alt="trolley_cart" /> | <img src="docs/images/robot_arm_amr.jpg" width="260" alt="arm_amr" /> | <img src="docs/images/robot_dual_lidar_amr.jpg" width="260" alt="dual_lidar_amr" /> |
| Motorized cart + 360° LiDAR + IMU + cameras | Mobile base + 6-DOF arm + gripper + 2× LiDAR + IMU | Dual-LiDAR warehouse AMR + IMU |

| `compact_amr_wb474` / `wb461` | `rolltainer` |
| :---: | :---: |
| <img src="docs/images/robot_compact_amr.jpg" width="260" alt="compact_amr" /> | <img src="docs/images/object_rolltainer.jpg" width="260" alt="rolltainer" /> |
| Compact AMR bases + corner LiDARs + IMU | Rolling rack payload + 4 swivel casters |

Also included: `straddle_trolley_amr` (tall dual-mast straddle carrier + lift + LiDAR + IMU), `tb3_burger_omx`, `generic_diff_drive`, plus offline SimReady warehouse props (`models/simready/`).

---

## 4.1 Fast-Forward Simulated Clock (`--clock-mode fast_forward`)

Runs 1 ms physics and all CPU/GPU sensors on simulated time (`sim_time_ns`). Use `fast_forward` (never `lockstep`) for real-time hardware-mode robot clients so compute latency still consumes simulated time.

- **Clock stream (`26549`):** `500 Hz` in `fast_forward` (`100 Hz` in `wall`), `20 Hz` `paused=1` heartbeat while paused (including at `t = 0`), and a final `kGzs1HeaderFlagSimShutdown` (`1 << 2`) frame on clean stop.
- **Zero-loss startup (`--wait-for-unpause`):** Holds Gazebo paused at `t = 0.000 s` until the client sends `GZST_OP_UNPAUSE` on `26594`.
- **Automatic `OK` / `VOID` self-check:** Every run logs `SIM_RUN_HEALTH: OK|VOID ...` on exit (flags `VOID` on backward clock/sensor stamps, dropped LiDAR scans, steady wall stalls `> 0.50 s`, late camera/depth frames, or steady RTF `< 0.90 × target_rtf`).
- **1× `wall` note:** Below `0.99` RTF, `wall` mode scales IMU turn rate and LiDAR sweep duration; `fast_forward` keeps exact sim-time rates.

| Workload (RTX 4060, 8-core cell) | Reliable Speed | Limiter | Parity vs 1× (measured) |
|---|---:|---|---|
| Smart-Cart LiDAR + crossing people | **2×–3×** (`3.1×` max) | CPU physics + swept LiDAR | `0.0 mm` clearance diff, `0` dropped scans |
| TB3 LiDAR + IMU alone | **2×–2.7×** (`2.76×` max) | CPU physics | `0.0–0.2 mm` / `0.00–0.02°` |
| Lifter + load (depth OFF) | **2×–4×** (`4.8×` max; `k=8` → `3.16×`/slot) | CPU physics + dual TiM571 | Identical carry/lift/contacts (`k=2` at `2×` holds) |
| Lifter + load + dual GPU D455 depth ON | **1.5×** (`1.67×` max) | Dual 848×480 OGRE2 depth | `0.2 mm` person dist, `2.8 mm` depth, `30.0 Hz` |
| TB3 + SO-ARM101 + Gemini 336 RGB+Depth | **1.7×** (`1.79×` max; `1.9×` on 4070 Ti) | GPU RGB + stereo depth | `0.0–0.1 mm` pose, exact arm & jaw angles |
| Smart-Cart 1080p camera follow (`--disable-camera-0`) | **1×** (`1.47×` 2 ppl, `1.05×` 16 ppl) | Single-thread 6-face cubemap render | `0.09/255` RGB match; keep camera follow at `1×` |

## 4.2 Sensor Realism & Guard Highlights

- **LiDAR (`SweptLidarPlugin`):** TiM571 (`lifter_amr`) signal-loss, multipath, standing-edge rest-flip & neighbor pairs; STL-27L (`trolley_cart`) signal-loss, `cart_wall_texture_1228`, `trolley_cart_corridor_1228`; LDS-01 (`tb3_*`) range-scatter hump & edge-spot.
- **Rolltainer casters:** Default `fitted_uniform` (`0.018 Nm / 0.040 Nms`); opt-in `--caster-swivel-profile fitted_c_1229` (represents **one real rack C whose free wheels swing**, not racks in general) or `loose_spread_est`.
- **IMU & contacts:** 0.5 s sustained-rest ref-gravity lock (`SimRateScaler.h`); carried & floor rolltainer contacts emitted as `load:<part>`; Smart-Cart Gazebo collision body carries `5–13 mm` tolerance vs 6-corner `config/Smart-Cart` footprint.
- **Pedestrian triggers & crowds:** SDF `<trigger_line_xy>` (endpoints), `<trigger_line_crossing>` (bool switch), `<trigger_line_side>`, `<trigger_arm_topic>` run on 1 ms sim time; `clearance_min_m` works on full 3-part and two-leg/single-link actors; 20 offline actors (`models/human_actor_*`) + `--lighting varied`.
- **TB3 arm & wrist camera:** Raised ~30° Gemini 336 mount (`wrist_camera_mount:=gemini336_riser`) and launch-configurable jaw friction (`so101_jaw_mu`, default `1.8`).
- **Live profile staging:** `stage_robot_profile.py` stages live from the active client robot config + `profile_overlays.yaml`; `check_boot_footprint.py` refuses footprint or revision mismatches.

---

## 5. Worlds

| Cluttered Indoor Room (`basic/cluttered_indoor_room.sdf`) | Jetty Warehouse (`warehouse/jetty_demo_warehouse.sdf`) |
| :---: | :---: |
| <img src="docs/images/world_cluttered_indoor_room.jpg" width="340" alt="Cluttered indoor room" /> | <img src="docs/images/world_jetty_demo.jpg" width="340" alt="Jetty warehouse" /> |

| Loaded Aisle (`warehouse/loaded_aisle_warehouse.sdf`) | Mega Distribution (`warehouse/mega_distribution_center.sdf`) |
| :---: | :---: |
| <img src="docs/images/world_loaded_aisle_warehouse.jpg" width="340" alt="Loaded aisle warehouse" /> | <img src="docs/images/world_mega_distribution_center.jpg" width="340" alt="Mega distribution center" /> |

| Rolltainer Pick (`rolltainer/rolltainer_real_rack.sdf`) | Worker Follow (`human_interaction/worker_follow.sdf`) |
| :---: | :---: |
| <img src="docs/images/world_rolltainer_pick.jpg" width="340" alt="Rolltainer pick" /> | <img src="docs/images/world_worker_follow.jpg" width="340" alt="Worker follow" /> |

More world folders (run `./sim.sh --list-worlds` for all 115): `basic/`, `warehouse/`, `factory/` (`factory_workcells.sdf`), `docking/` (`precision_docking_*`), `rolltainer/`, `human_interaction/` (including realistic Smart-Cart worker-follow suites `F1-F4`, `E1-E9`, `S6` with rounded corners, diverse human actors, and cart-triggered passers), `narrow_passage/`, `passable_shapes/`, `cp_on_cells/`, `vision_lidar/`.

---

## 6. Project Layout

```text
robot-gz-sim/
├── sim.sh              # Main CLI launcher (up, manual, doctor, sensor, down, list)
├── models/             # 11 robot models, rolltainers, SimReady props, and 20 offline human actor models + model.yaml
├── worlds/             # 115 SDF worlds by scenario family (basic, warehouse, human_interaction, docking, ...)
├── fleets/             # Multi-robot fleet YAML configs
├── plugins/            # Modular Gazebo C++ plugins (drive, LiDAR, depth, fisheye GPU camera, walking person, contacts, arm, gripper, lift)
├── policy/             # Pure C++17 header-only physics, trajectory, contact/truth JSON, camera LUT, parallel row pool, OBB cache, timing & noise modules
├── python/             # Pure-Python GZS1 client SDK (`robot_gz_sim`) & container launcher (zero ROS 2 required on client)
├── examples/           # Runnable Python prototype examples (`python_prototype/`) and ROS 2 probes (`ros2_probe/`)
├── ros2_ws/            # ROS 2 bridge (GazeboSimLinkBridge, triple-buffered GPU camera relay, modular GPU LiDAR composer, D455 depth), launch files, realism YAML
├── adapters/           # Client adapters, profiles & two-shell manual tutorial
├── scripts/            # Core CLI (run_gazebo_sim.sh, build_simulator.sh, release_image.sh) + lib/runtime/generators/checks/tests
├── tools/              # 3D mesh export & studio renderer
├── docker/             # Dockerfile & Compose files
└── docs/               # Sensor/camera/clock/pedestrian/protocol docs & preview images
```

---

## 7. Docs

- [adapters/README.md](adapters/README.md) — Two-shell manual tutorial (Host Gazebo + separate client container)
- [docs/EXTENDING.md](docs/EXTENDING.md) — How to add a world, robot model, sensor, plugin, or client adapter
- [CONTRACT.md](CONTRACT.md) — Module boundaries & stability rules
- [PROTOCOL.md](PROTOCOL.md) — GZS1 binary protocol & port map
- [ROS2_QUICKSTART.md](ROS2_QUICKSTART.md) — Nav2, `slam_toolbox`, and RViz2 guide
- [docs/GPU_SENSORS_AND_NOISE.md](docs/GPU_SENSORS_AND_NOISE.md) — GPU LiDAR, GPU depth & noise presets
- [docs/FISHEYE_CAMERA_MODEL.md](docs/FISHEYE_CAMERA_MODEL.md) · [docs/SINGLE_CLOCK_DESIGN.md](docs/SINGLE_CLOCK_DESIGN.md) — Camera optics & clock design
- [docs/DYNAMIC_WAREHOUSE_AND_PEDESTRIAN_YIELD.md](docs/DYNAMIC_WAREHOUSE_AND_PEDESTRIAN_YIELD.md) — Pedestrian motion, rounded corners, triggers & human actor catalog
- [models/IMU_FIDELITY.md](models/IMU_FIDELITY.md) · [models/MANIPULATOR_FIDELITY.md](models/MANIPULATOR_FIDELITY.md) — Calibrated IMU & arm tables
