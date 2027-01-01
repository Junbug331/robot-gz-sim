# robot-gz-sim

3D robot simulator on Gazebo Sim (`10.7.0`) and ROS 2 Lyrical.

---

## 1. Quick Start

Launchers enforce `--pull=never`. Pull a pre-built image or build one locally first:

```bash
# Option A: use a pre-built image
docker pull ghcr.io/junbug331/gazebo_sim:latest
export GAZEBO_SIM_IMAGE=ghcr.io/junbug331/gazebo_sim:latest

# Option B: build locally (creates gazebo_sim:local)
./scripts/build_simulator.sh

# Check host setup (Docker, GPU, vcan, image, ports) and open the interactive menu
./sim.sh doctor
./sim.sh
```

---

## 2. Common Commands

### Single Robot

```bash
# Smart-Cart (LiDAR + IMU)
./sim.sh --robot trolley --world cluttered_indoor_room --realism realistic

# Smart-Cart with cameras (add --disable-camera-0 to keep >= 0.95 RTF in dense crowds)
./sim.sh --robot trolley --world vision_lidar/vision_lidar_benchmark.sdf --enable-cameras --realism realistic

# Lifter AMR (2x LiDAR + 2x D455 depth + IMU + CAN lift)
./sim.sh --robot lifter --world pick --can-lift-deck --enable-depth --realism realistic

# Lifter on GPU (GPU LiDAR + GPU depth) or with 12-29 rig calibration
./sim.sh --sim-only --headless --gpu nvidia --robot lifter --world warehouse --lidar-backend gpu_lidar --enable-gpu-depth --realism realistic
./sim.sh --robot lifter --world pick --can-lift-deck --realism lifter_rig_1229

# Straddle Trolley AMR
./sim.sh --robot straddle_trolley_amr --world warehouse --realism realistic

# TB3 + arm + gripper + wrist camera (D435 default, or Orbbec Gemini 336 + riser + jaw friction)
./sim.sh --sim-only --gui --robot tb3_pi_omx --world calib --enable-arm --enable-gripper --enable-depth --enable-cameras
./sim.sh --sim-only --gui --robot tb3_pi_so101 --world calib --wrist-camera orbbec_gemini_336 \
  --enable-arm --enable-gripper --enable-depth --enable-cameras -- wrist_camera_mount:=gemini336_riser so101_jaw_mu:=0.3

# Fast-forward simulated clock (1 ms physics; --wait-for-unpause holds t=0 until client unpauses)
./sim.sh --sim-only --headless --robot trolley --world warehouse --realism realistic --clock-mode fast_forward --sim-speed 2 --wait-for-unpause

# Two-shell manual mode (host Gazebo + separate client container)
./sim.sh manual --robot trolley --world cluttered_indoor_room --realism realistic
```

> Omitting `--realism` logs a warning and runs ideal sensors. Use `realistic` (or a named preset like `trolley_cart_corridor_1228`, `cart_wall_texture_1228`, `lifter_rig_1229`) for real-sensor fidelity.

### Multi-Robot Fleets, D2D Mesh, ROS 2 & Live Controls

```bash
# 3-cart convoy + simulated D2D wireless mesh (UDP + radio-over-TCP proxy + live HTTP /fault API)
./sim.sh --fleet fleets/smart_cart_convoy_3_d2d.fleet.yaml
./sim.sh --fleet fleets/smart_cart_convoy_3_d2d_vision.fleet.yaml

# Standard ROS 2 topics (Nav2 / slam_toolbox / RViz2)
./sim.sh --sim-only --ros2 --robot generic --world calib

# Live sensor fault injection & cleanup
./sim.sh sensor status
./sim.sh sensor unplug imu
./sim.sh sensor replug imu
./sim.sh down --all

# List built-in assets
./sim.sh --list-robots
./sim.sh --list-worlds
./sim.sh --list-fleets
```

### Python SDK (Zero ROS 2 on Client)

```bash
pip install -e python/   # or set PYTHONPATH=python
PYTHONPATH=python python3 examples/python_prototype/smart_cart_follow_proto.py --slot 0 --duration 10
```

```python
from robot_gz_sim import RobotSimClient

with RobotSimClient(robot="trolley_cart", slot=0, expose_ground_truth=True) as sim:
    sim.wait_ready()
    snap = sim.poll(timeout_s=0.05)
    pts_xy = snap.lidar_0.to_xy()
    sim.send_twist(linear_mps=0.5, angular_rad_s=0.0, decel_mps2=2.0)
```

---

## 3. Parallel Slots, Ground Truth & Verification

```bash
# Run parallel simulations side by side (ports shift by slot * 100)
./scripts/run_gazebo_sim.sh --headless --slot 0 --cpuset-cpus 0-7 --robot dual_lidar_amr --world warehouse
./scripts/run_gazebo_sim.sh --headless --slot 1 --cpuset-cpus 8-15 --robot dual_lidar_amr --world warehouse

# Ground truth pose, contacts, people[], and heartbeat (port 26595 + slot*100)
./scripts/run_gazebo_sim.sh --headless --robot trolley_cart --world warehouse --realism realistic --seed 42 --expose-ground-truth

# Build a tagged release image without moving :latest, or run host checks
./scripts/release_image.sh --no-latest --jobs 8
./scripts/checks/run_full_verification.sh
```

---

## 4. Fast-Forward Simulated Clock (`--clock-mode fast_forward`)

Runs 1 ms physics and all CPU/GPU sensors on simulated time (`sim_time_ns`). For real-time hardware-mode robot clients, always use `fast_forward` (never `lockstep`) so compute time still costs simulated time.

- **Clock stream (`26549`):** `500 Hz` in `fast_forward` (`100 Hz` in `wall`), `20 Hz` `paused=1` heartbeat while paused, and a clean shutdown flag (`1 << 2`) on exit.
- **Zero-loss start (`--wait-for-unpause`):** Holds Gazebo at `t = 0.000 s` until the client sends `GZST_OP_UNPAUSE` on `26594`.
- **Self-check (`SIM_RUN_HEALTH`):** Every run prints `OK` or `VOID` on exit (flags backward stamps, dropped LiDAR scans, IMU or wheel silence `> 0.10 s` outside startup, unpaused stalls `> 0.50 s`, late GPU frames, 1x `wall` RTF `< 0.90`, or `fast_forward` speed above `--max-proven-speed`; in `fast_forward`, slower `achieved_rtf` is reported, not void).
- **1x `wall` note:** Below `0.99` RTF, `wall` mode scales IMU turn rate and LiDAR sweep duration; `fast_forward` keeps exact sim-time rates.

| Workload | Reliable Speed | Limiter | Parity vs 1x |
|---|---:|---|---|
| Smart-Cart LiDAR + people | **2x–3x** (`k=2` @ `2x–3x`) | CPU physics + swept LiDAR | `0.0 mm` clearance diff, `0` dropped scans |
| TB3 LiDAR + IMU | **2x–2.5x** (`2.76x` max) | CPU physics | `0.0–0.2 mm` / `0.00–0.02 deg` |
| Lifter + load (depth OFF) | **2x–3x** (`k=2` @ `2x–2.5x`) | CPU physics + dual TiM571 | Identical carry, lift, and contacts |
| Lifter + load + dual GPU D455 depth ON | **1.5x–1.7x** | Dual 848x480 OGRE2 depth | `0.6–1.4 mm` goal err, `0` late depth |
| TB3 + SO-ARM101 + Gemini 336 RGB+Depth | **1.7x** (`1.9x` on 4070 Ti) | GPU RGB + stereo depth | `0.0–0.1 mm` pose, exact arm & jaw angles |
| Smart-Cart 1080p camera follow (`--disable-camera-0`) | **1x** (`1.05x` @ 16 ppl) | Single-thread cubemap render | Keep camera follow at `1x` |

---

## 5. Key Capabilities & Realism

- **LiDAR (`SweptLidarPlugin`):** TiM571 (`lifter_amr`) dropouts, multipath, edge-spot & standing-edge flip; STL-27L (`trolley_cart`) signal-loss, `cart_wall_texture_1228`, `trolley_cart_corridor_1228`; LDS-01 (`tb3_*`) range-scatter hump & edge-spot.
- **IMU & lift:** 0.5 s sustained-rest ref-gravity lock (`SimRateScaler.h`); calibrated `lifter_rig_1229` IMU/LiDAR/1.61 m short-echo/wheel-slip preset (a green run with lifter_rig_1229 does not prove that the short-echo filter is sufficient; the recordings do); carried and floor rolltainer contacts reported as `load:<part>`.
- **Rolltainer casters:** Default `fitted_uniform` (`0.018 Nm / 0.040 Nms`); opt-in `--caster-swivel-profile fitted_c_1229` (models one real rack C whose free wheels swing, not racks in general) or `loose_spread_est`.
- **Pedestrians & crowds:** Sim-time `<trigger_line_xy>` triggers, 20 offline actors (`models/human_actor_*`), `--lighting varied`, and `--actor-spawn-margin`.
- **3-cart convoy & D2D wireless mesh (`d2d_mesh_sim.py`):** Single-world convoy scenes (`smart_cart_convoy_3_turn`, `G1–G6`), per-robot `d2d_link_port`, silent blackout/out-of-range TCP hold (plus `action=reset`), pipelined delay + exponential TCP RTO (`>= 200 ms`), wall/sim time base, and live `min_1s_rtf` summary.
- **TB3 manipulators:** Raised Gemini 336 mount (`wrist_camera_mount:=gemini336_riser`), configurable jaw friction (`so101_jaw_mu`, default `1.8`), and STL-matched stepped SO-ARM101 finger faces.
- **Live profile staging:** `stage_robot_profile.py` stages live from the active client config; `check_boot_footprint.py` refuses footprint or revision mismatches. Smart-Cart Gazebo body carries `5–13 mm` contact tolerance vs its 6-corner footprint.

---

## 6. Robots

| `tb3_pi_omx` | `tb3_pi_so101` | `lifter_amr` |
| :---: | :---: | :---: |
| <img src="docs/images/robot_tb3_pi_omx.jpg" width="260" alt="tb3_pi_omx" /> | <img src="docs/images/robot_tb3_pi_so101.jpg" width="260" alt="tb3_pi_so101" /> | <img src="docs/images/robot_lifter_amr.jpg" width="260" alt="lifter_amr" /> |
| TB3 Waffle Pi + OpenMANIPULATOR-X + D435 + LiDAR + IMU | TB3 Waffle Pi + SO-ARM101 + Gemini 336/D435 + LiDAR + IMU | Lift AMR + 2x LiDAR + 2x D455 + IMU + CAN lift |

| `trolley_cart` | `arm_amr` | `dual_lidar_amr` |
| :---: | :---: | :---: |
| <img src="docs/images/robot_trolley_cart.jpg" width="260" alt="trolley_cart" /> | <img src="docs/images/robot_arm_amr.jpg" width="260" alt="arm_amr" /> | <img src="docs/images/robot_dual_lidar_amr.jpg" width="260" alt="dual_lidar_amr" /> |
| Motorized cart + 360 deg LiDAR + IMU + cameras | Mobile base + 6-DOF arm + 2x LiDAR + IMU | Dual-LiDAR warehouse AMR + IMU |

| `compact_amr_wb474` / `wb461` | `rolltainer` |
| :---: | :---: |
| <img src="docs/images/robot_compact_amr.jpg" width="260" alt="compact_amr" /> | <img src="docs/images/object_rolltainer.jpg" width="260" alt="rolltainer" /> |
| Compact AMR bases + corner LiDARs + IMU | Rolling rack payload + 4 swivel casters |

Also included: `straddle_trolley_amr`, `tb3_burger_omx`, `generic_diff_drive`, and offline SimReady warehouse props (`models/simready/`).

---

## 7. Worlds

| Cluttered Indoor Room | Jetty Warehouse |
| :---: | :---: |
| <img src="docs/images/world_cluttered_indoor_room.jpg" width="340" alt="Cluttered indoor room" /> | <img src="docs/images/world_jetty_demo.jpg" width="340" alt="Jetty warehouse" /> |

| Loaded Aisle | Mega Distribution |
| :---: | :---: |
| <img src="docs/images/world_loaded_aisle_warehouse.jpg" width="340" alt="Loaded aisle warehouse" /> | <img src="docs/images/world_mega_distribution_center.jpg" width="340" alt="Mega distribution center" /> |

| Rolltainer Pick | Worker Follow |
| :---: | :---: |
| <img src="docs/images/world_rolltainer_pick.jpg" width="340" alt="Rolltainer pick" /> | <img src="docs/images/world_worker_follow.jpg" width="340" alt="Worker follow" /> |

World families (`./sim.sh --list-worlds`): `basic/`, `warehouse/` (incl. `warehouse_map_{baseline,changed}_1230`), `factory/`, `docking/`, `rolltainer/` (incl. `rolltainer_demo_1230_{straight,tilted16}`), `human_interaction/` (worker-follow, `smart_cart_1230_*` incl. exact-mirror `coworker_flank_{right,left}`, and 3-cart convoy `G1–G7`), `narrow_passage/`, `passable_shapes/`, `cp_on_cells/`, `vision_lidar/`.

### Opt-in Hardware-Gap Presets & Fault Tools (`--realism <preset>`)

- `lifter_rig_1230`: TiM571 two-echo phasor edge model (`P=1.594 m`, bit-15 marked strong returns in `1.5*P`, unmarked in `0.5*P`, partial at-rest persistence) + turning-point offset `(-3.4, +12 mm)` & turn slip. *(A green run does not prove short-echo/edge filtering is sufficient; real recordings do.)*
- `smart_cart_1230`: tilted left-edge LiDAR floor line (`1.55–2.70 m`), `2.8 deg` chassis IMU tilt, variable camera 4 cadence (`12.5 Hz` middle, `8.0 Hz` worst tenth, `+20–50 ms` extra age), and slow gray-world AWB drift (`1.8 s` tau).
- `smart_cart_nov_15hz`: clean November Smart-Cart baseline with even `15.3 Hz` camera 4 spacing and fixed `4600 K` white balance.
- Physical body push/lean (with IMU accel/gyro): `scripts/runtime/body_disturbance_ctl.py shove-disp|shove|lean|clear` (wheels stay locked; assumed magnitudes until recorded).
- I/O board lamp-1 bounce fault: `scripts/runtime/virtual_io_board.py --lamp-bounce` (or control cmd `lamp-bounce on|off`).
- Camera 0 mount tilt injection: `camera_0_tilt_error_deg:=2.9`.

---

## 8. Layout & Docs

- `sim.sh`, `scripts/` — CLI launchers, build/release scripts, runtime tools, generators, and tests
- `models/`, `worlds/`, `fleets/` — Robot xacros/STLs, SDF worlds, and multi-robot fleet configs
- `plugins/`, `policy/`, `ros2_ws/` — Gazebo C++ plugins, C++17 physics/noise headers, and ROS 2 bridge
- `python/`, `examples/`, `adapters/` — Pure-Python GZS1 SDK, runnable examples, and client adapters

Guides: [adapters/README.md](adapters/README.md) · [docs/EXTENDING.md](docs/EXTENDING.md) · [CONTRACT.md](CONTRACT.md) · [PROTOCOL.md](PROTOCOL.md) · [ROS2_QUICKSTART.md](ROS2_QUICKSTART.md) · [docs/GPU_SENSORS_AND_NOISE.md](docs/GPU_SENSORS_AND_NOISE.md) · [docs/FISHEYE_CAMERA_MODEL.md](docs/FISHEYE_CAMERA_MODEL.md) · [docs/SINGLE_CLOCK_DESIGN.md](docs/SINGLE_CLOCK_DESIGN.md) · [docs/DYNAMIC_WAREHOUSE_AND_PEDESTRIAN_YIELD.md](docs/DYNAMIC_WAREHOUSE_AND_PEDESTRIAN_YIELD.md) · [models/IMU_FIDELITY.md](models/IMU_FIDELITY.md) · [models/MANIPULATOR_FIDELITY.md](models/MANIPULATOR_FIDELITY.md)
