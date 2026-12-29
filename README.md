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

# Fast-forward simulated clock (free-running as fast as CPU/GPU allows; preserves 1 ms physics & full sensor realism)
# Note: for agent_drive in hardware mode, ONLY fast_forward is used — never lockstep (lockstep freezes sim time during compute).
./sim.sh --sim-only --headless --robot trolley --world warehouse --realism realistic --clock-mode fast_forward --sim-speed 0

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

## 4.1 Sensor Realism & Performance Highlights

- **Fast-Forward Simulated Clock (`--clock-mode fast_forward --sim-speed 0`):**
  - Runs Gazebo physics (`1 ms` fixed step) and all CPU/GPU sensors at full CPU/GPU speed while keeping all sensor noise, motion distortion, IMU scaling, and physics on simulated time (`sim_time_ns`).
  - Streams `MSG_SIM_CLOCK` at `500 Hz` of simulated time in `fast_forward` (`100 Hz` in `wall`) plus a `20 Hz` host-time `paused=1` heartbeat while paused (silence on shutdown).
  - For `agent_drive` in hardware mode, only `fast_forward` is used — never `lockstep`, because lockstep pauses simulated time while the client computes.
  - **1x `wall`-mode caveat (`RTF < 0.99`):** when a 1x `wall` run dips below `0.99` real-time factor, `SimRateScaler` scales IMU turn rate and LiDAR sweep duration by RTF (e.g. at `0.98×`, `0.537` vs `0.550 rad/s` and `203.6` vs `199.5 ms`), so a 1x run under `0.99` is not exact there; `fast_forward` keeps exact simulated-time rates (`0.5500 rad/s`, `199.47 ms`).
  - **Verified parity & 32-core throughput (`23293cb`):**
    - All-GPU `tb3_pi_so101` (`gpu_lidar` + GPU stereo depth + RGB camera, 3× each at exact `10.000 s` mid-turn): `1x vs 1x` spread `0.32 mm / 0.032°`, `lockstep vs lockstep` `0.00 mm / 0.000°`, `fast_forward` (`3.04–3.21×`) vs `1x` `0.70–2.91 mm / 0.16–0.38°`.
    - 32-core whole-machine throughput (`lifter_amr`, swept LiDAR, `office-desktop-rtx4060`): `k=1` `4.78` vs `1.00` (`4.78×`), `k=4` `15.85` vs `4.00` (`3.96×`), `k=8` `25.25` vs `8.00` sim-s/wall-s (`3.16×`, `3.12–3.19×` per slot).
- **Calibrated LiDAR, IMU & Camera Realism (`SweptLidarPlugin` / `policy/`):**
  - **TiM571 (`lifter_amr`):** unified signal-loss & multipath-behind law, contrast-gated standing-edge rest-flip & neighbor-pair law, bounded crystal scan-period jitter, and calibrated wheel/caster geometry (default `fitted_uniform` `0.018 Nm / 0.040 Nms` from `1cb7cee`; opt-in `--caster-swivel-profile fitted_c_1229` per-corner C-fit with kingpin cant, or `loose_spread_est` estimate).
  - **STL-27L, IMU & Camera (`trolley_cart`):** unified signal-loss law with `< 5 m` stray-point suppression, far multipath range table, opt-in world-anchored `C^1` wall-texture scatter (`cart_wall_texture_1228`), and opt-in `trolley_cart_corridor_1228` preset (3-axis AR(1) resonant moving IMU vibration, backlit corridor/glass-door camera AE/AWB/veiling glare + CMOS noise, 3-day STL-27L intensity/jitter).
  - **LDS-01 (`tb3_*`) & Gemini 336 (`tb3_pi_so101`):** opt-in distance-dependent range-scatter hump (`k_r2 = 0.0033`), beam-correlated edge-spot law, raised swept-back ~30° downward-tilted Gemini 336 riser mount (`wrist_camera_mount:=gemini336_riser`), and configurable jaw contact friction (`so101_jaw_mu`, default `1.8`, e.g. `0.3` for bare printed plastic).
- **Simulated-Time Pedestrian Triggers & Crowd Scenes (`WalkingPersonPlugin` / `make_crowd_gz_1228.py`):**
  - SDF `<trigger_line_crossing>`, `<trigger_line_side>`, `<trigger_min_sim_s>`, `<trigger_arm_topic>`, and `<preserve_yaw>` latch pedestrian motion inside Gazebo's 1 ms `PreUpdate` loop on simulated time (identical trigger position at `1x` and `2x` fast-forward within 1 physics step).
  - Single-camera Smart-Cart option (`--disable-camera-0`) plus `30 Hz` bystander updates keep dense 16-person crowd scenes (`crowd15`, `turn_among`) above `0.95` RTF alongside `agent_drive`; `make_crowd_gz_1228.py --lighting varied` generates opt-in varied-lighting corridor worlds for camera appearance-drift testing.
- **IMU & Ground-Truth Contacts:** 0.5 s sustained-rest window before locking IMU sub-unity rate-scale reference gravity (`SimRateScaler.h`); carried and floor-standing rolltainer load contacts recorded as `load:<part>` alongside robot contacts (`ContactMonitorPlugin`).
  - **Smart-Cart (`trolley_cart`) contact-body tolerance:** `models/trolley_cart/trolley_cart.urdf.xacro` uses two rectangular boxes (`deck_col` `0.750 × 0.450 m`, `front_module_col` `0.065 × 0.190 m` at `x = +0.4075 m`) plus four swivel casters rather than a tapered 6-corner prism. Against `config/Smart-Cart`'s 6-corner `robot_footprint` (`x -0.375..+0.430 m`, deck `x +0.380 m`, `y ±0.230 m`, nose `y ±0.090 m`), Gazebo contact geometry carries a **5 to 13 mm contact tolerance** (rear `0 mm`, deck front & sides `-5 mm`, front nose `+10 mm` longer and `+5 mm` wider per side, sideways-swiveled casters `+13 mm` past `±0.230 m`).
- **Live Profile Staging & Boot Guards (`adapters/agent_drive/`):** `stage_robot_profile.py` generates real-backed profiles live from the active `agent_drive/config/<Robot>` tree plus the single declarative overlay list in `adapters/agent_drive/profile_overlays.yaml` (never silently falling back to another checkout from a worktree), logs the staged tree path and git commit into `staged_meta.json` / `staged_profile_meta*.json` / `READY_FILE`, and `check_boot_footprint.py` refuses any run whose `[Boot] robot_footprint` or `[BOOT]`/`[Build]` revision differs from the staged tree.
- **Diverse Human Actor Catalog (`models/human_actor_*`):** 20 offline animated actors (`1.58–1.90 m`, 7 distinct low-poly CC0/CC-BY-4.0 rigs, woven cloth textures, coats/jackets/bags/backpacks/shorts, plus 2 exact-worker-clothes different-body look-alikes) for multi-person tracking and crossing benchmarks.
- **Modular C++ Hot-Path Optimizations (zero realism loss):**
  - Bounded RAII `ParallelRowPool` for bit-identical multi-threaded 1080p fisheye remapping (`FisheyeCameraRemap.h`) and fast deterministic 848×480 stereo depth noise (`StereoDepthNoiseModel.h`).
  - Single-pass tagged LiDAR low-remission raycasting (`RayGrid2D`) with stationary 2D slice basis hoisting and scratch buffer reuse.
  - Zero-allocation steady-state JSON & binary wire serialization (`JsonFastAppend.h`, `ContactMonitorCore.h`, `GroundTruthJsonMerge.h`, `PluginWireCodec.h`, `DiffDriveFidelityPlugin`).
  - Cached per-robot 2D body OBB (`RobotObbCache.h`) in `WalkingPersonPlugin` with automatic invalidation on tilt, caster swivel, or arm motion.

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
