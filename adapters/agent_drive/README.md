# Gazebo Sim for agent_drive

Independent, optional ROS 2 Lyrical + Gazebo Jetty simulation integration (`sim/robot-gz-sim/adapters/agent_drive/` adapter + standalone `sim/robot-gz-sim/` module). `agent_drive` itself stays 100% ROS-free and builds the adapter and simulator module only with `-DBUILD_ROS_GAZEBO_SIM=ON` (default `OFF`, mutually exclusive with `BUILD_SIM_ONLY=ON`; passing `-DGAZEBO_SIM_BUILD_SIMULATOR=OFF` builds the ROS-free adapter alone in non-ROS containers). The Python tooling unit tests and zero-ROS `gazebo_stop_bound_oracle` target under `sim/robot-gz-sim/adapters/agent_drive/tests/CMakeLists.txt` are also registered only when `BUILD_ROS_GAZEBO_SIM=ON` so default `OFF` build registration stays unchanged.

- Architecture and design: [DESIGN.md](DESIGN.md)
- Device and bridge contract: [CONTRACT.md](CONTRACT.md)
- Binary wire specification (`"GZS1"`): [sim/robot-gz-sim/PROTOCOL.md](../../PROTOCOL.md)
- Hardware-mode fidelity procedure and registers: [FIDELITY.md](FIDELITY.md) and `robots/<robot>/FIDELITY.md`
- Simulator module contract & container package: [sim/robot-gz-sim/CONTRACT.md](../../CONTRACT.md) and [sim/robot-gz-sim/README.md](../../README.md)

## Network Isolation (`--network=none` + Loopback UDS Relay)

The simulator container ALWAYS runs with **`--network=none`**, `--rm`, `--pull=never`, non-root `--user`, `cap-drop ALL`, and `no-new-privileges`. All Gazebo discovery and Fast DDS RTPS UDP sockets remain physically trapped inside the container's loopback-only namespace.

`sim/robot-gz-sim/scripts/runtime/tcp_uds_relay.py` (stdlib-only `asyncio`) bridges ONLY explicit loopback TCP (`127.0.0.1`) on the host to a per-run `0700` Unix-domain socket directory mounted at `/run/gazebo_sim_bridge`, so `agent_drive` connects unchanged to `tcp://127.0.0.1:26550..26570`. Pre-launch port conflicts are checked separately by `scripts/checks/check_loopback_ports.py`, which refuses startup naming the holder's PID and command line. For `--gui` runs, per-run `0600` Xauthority is staged in a separate `0700` directory outside the read-write UDS directory and bind-mounted read-only at `/run/gazebo_sim_xauth`.

> **Same-machine monotonic clock requirement:** `agent_drive` and the simulator MUST run on the **same machine** (sharing one kernel `CLOCK_MONOTONIC` with no separate time namespace). Wire freshness compares `stamp_mono_ns` against the simulator's `steady_clock`; any command stamped by another machine's clock (leading by `> 50 ms` or older than the clamped watchdog) is refused, failing closed so the wheels stop.

| Device / Stream | Default Endpoint / Transport | Profile / Bridge Setting |
|---|---|---|
| Wheels (state / cmd) | `tcp://127.0.0.1:26550` / `26551` | `motor.yaml` `gazebo:` block (`INTENDED` row) or `vcan0` |
| LiDAR 0 / LiDAR 1 | `tcp://127.0.0.1:26560` / `26561` | `gazebo_serial_bridge` PTY (real `stl27l`) or `type: gazebo` |
| IMU | `tcp://127.0.0.1:26570` | `gazebo_serial_bridge` PTY (real `wt901`) or `imu.vendor: gazebo` |
| ORGO-30 (ULAMR) | Simulator-private SocketCAN `can2` (`type vcan`), request `0x607`, reply `0x587` | Launch `run_orgo_deck.sh` on a host with `vcan` loaded. Per-run tool settings seed `interface: "can2"` and `start_at_boot: true` (`allow_motion: false`), so the real tool connects at boot and reads the measured deck position. |
| Cameras (optional) | Catalog and controls `tcp://127.0.0.1:26590` (REQ/REP); frames on the catalog's endpoints (`26586` / `26587` for cameras 0 / 4); `26591` reserved | `camera_source: gazebo` in the robot profile (PROTOCOL.md, camera source); no host change |
| Ground truth & faults | `tcp://127.0.0.1:26595` (OFF by default; `--expose-ground-truth`) | Verification harness only; never read by `agent_drive` |

All ports (`26550..26595`) are disjoint from the e2e lease pool (`27000..65535`). Running a second `agent_drive_web_live` requires overriding product ZMQ ports (`5556`/`5557`) and the web HTTP port in the Gazebo launch config.

## GPU Opt-In, Single GPU Door, and Verification Rules

- **GPU by default where safe (`--gpu auto`) and ONE gated door to GPU:** `run_gazebo_sim.sh`, `run_gazebo_robot.sh`, and `run_orgo_deck.sh` default to `--gpu auto` (while `sim_gpu_preflight.sh` and `verify_gpu_host.sh` keep `--gpu cpu` as their standalone default, and `docker/docker-compose.yml` ships CPU-only profiles `cpu`/`gui-cpu`). Every GPU run still goes strictly through `run_gazebo_sim.sh`, which enforces `sim_gpu_preflight.sh` (including `--check-container-egl` on headless and real `--gui`), `check_world_primitives.py`, `check_camera_sensors.py`, and `check_loopback_ports.py` before `docker run`. `sim_gpu_preflight.sh` audits all compute and graphics GPU processes via `nvidia-smi -q -x` (`check_gpu_processes.py`), failing closed on any failed query, malformed/unavailable XML, unreadable/non-numeric PID, unreadable `/proc/<pid>`, or foreign-UID compute or graphics process. Under `--gpu auto`, any preflight or container-EGL failure falls back to CPU (`llvmpipe`) with one log line naming the reason (including any foreign holder `uid` and process) on non-camera worlds, and refuses startup on camera-sensor worlds (where CPU rendering is VOID at RTF `0.49–0.59`; explicit `--gpu cpu` prints a `VOID` warning). Here "foreign" means another user ID (`UID`): a GPU process of the same user passes, and concurrent same-user GPU runs are kept apart by scheduling until a per-GPU lease exists.
- **What headless `--gpu nvidia` PASS proves:** Headless `sim_gpu_preflight.sh` / `verify_gpu_host.sh --gpu nvidia` proves that the NVIDIA Container Toolkit, GLVND, and surfaceless NVIDIA EGL work inside an isolated `--network=none` container (`eglinfo` probe under `DISPLAY=""`). For the current `generic_diff_drive` rig, `SweptLidarPlugin` uses CPU primitive raycasting and there are no rendering camera sensors yet, so the headless simulator itself records `VRAM delta = 0 MB`; active Ogre2 GPU rendering is exercised by camera sensors or `--gui --gpu nvidia`. No `nvidia-driver-*` package is ever installed in the image, and launchers make zero host modifications.
- **Primitive-only collision worlds:** `SweptLidarPlugin` ray-traces `Box`, `Cylinder`, and `Sphere` collision geometry only. `run_gazebo_sim.sh` runs `check_world_primitives.py` before startup, enforcing a strict `<box>`/`<cylinder>`/`<sphere>` (+ world-horizontal `<plane>` inside an exact `<model name="ground_plane">` following SDFormat `<include><pose>` override semantics and refusing `<placement_frame>` on plane chains) allowlist across the world SDF and recursively resolved `<include>`d models.
- Gazebo and the driver use two clocks held equal by pacing. Wheel state carries unscaled simulated rad/s and a host monotonic timestamp. For timing claims, verify whole-run and claim-window RTF of at least `0.99` and record the worst one-second bucket. At the bar, wall-time wheel odometry reads about `1.01 %` long (`1/RTF - 1`). A whole run or claim window below `0.95` is VOID. Both thresholds live in `sim/robot-gz-sim/scripts/checks/zmtp_parity_check.py`. Software rendering defaults to two llvmpipe threads. Each swept LiDAR publishes GUI markers off the physics thread at up to 5 Hz.
- In the five-robot stationary test (60 s × 3 per mode), office-desktop-rtx4060 met the 0.99 pacing bar in 30/30 windows. On jun-ubuntu-desktop, 27/30 passed. Each stationary claim covers the whole 60 s. The lowest whole-window RTF was 0.971902. The individual robot fidelity registers list every mode, run, load and worst one-second value.
- ULAMR straight-drive odometry (Item 3) remains a GAP. The 0.1-point tolerance applies after subtracting the clock contribution, 100 × (1/RTF − 1), from the measured distance error in percent. On RTX, 3 of 4 drives met that tolerance (headless 2/2, GUI 1/2). Across all eight RTX and Jun lane runs, residuals ranged from −0.1221 to +0.2328 points. Product odometry samples the latest wheel velocity on host control ticks. The residual reached +0.2328 points on RTX at RTF 0.999601 and +0.2028 on Jun at 0.999527, where the removed velocity scale was approximately 1.0. This sampling effect predates the lane. [ULAMR fidelity register](robots/ulamr_a600_vesc/FIDELITY.md#straight-drive-measurements)
- The cold GUI comparison (Item 11) did not meet the 0.99 bar. GUI RTF rounded to 0.978 on three hosts at loads 14.1, 8.5 and 4.9. About 0.10 s was lost in the first GUI second (RTF about 0.90). On the paired host, GUI RTF improved from 0.8427 on main to 0.9781 on the lane. Main ran slowly throughout its window. The cause of the lane’s first-second stall is unknown and is assigned to G-CLK-a2.
- **C++ vs Python stop-bound oracle parity:** Runs strictly in `docker/Dockerfile` Stage 2 (`test_stop_bound.py --cpp-oracle`) during every simulator image build, and in host `ctest` (`gazebo_sim_stop_bound_test --cpp-oracle`) only where the `gazebo_stop_bound_oracle` target exists (`BUILD_ROS_GAZEBO_SIM=ON`), failing hard if the oracle binary is missing.
- **Tracked comparison & latency tools:** Headless-vs-GUI parity is verified by `scripts/checks/compare_headless_gui.py` (with guarded timeout/SIGINT reclaim); relay transport delay (`C-NET-1`) is measured by `scripts/checks/measure_relay_latency.py` (microbenchmark isolating both relay halves on identical asyncio sockets, plus `--live-gzs1 --container <name>`).

## Operator Quickstart

> **EXCLUDED HOSTS — NEVER RUN GAZEBO GPU WORKLOADS HERE:**
> - Shared training servers where GPUs belong to other users' training containers (`0` Gazebo GPU runs; `sim_gpu_preflight.sh` also fails closed on foreign or unreadable compute or graphics processes).
> - Offline or maintenance-excluded machines.

Build the simulator image once on a builder host and move it to GPU hosts via `docker save gazebo_sim:local | ssh <gpu-host> docker load` (never push to a registry; never build on a GPU host beside another build).

| Target Role | Mode | Exact Single Command | What Appears (`<= 15 s`) |
|---|---|---|---|
| `<gpu-host>` | Headless GPU | `ssh <gpu-host> 'cd ~/agent_drive_ws/agent_drive && sim/robot-gz-sim/scripts/run_gazebo_sim.sh --headless --gpu nvidia'` | NVIDIA EGL probe PASS, `gz sim -r -s` live under `--network=none` with loopback `127.0.0.1:26550..26570` |
| `<gpu-host>` | Remote GUI (`ssh -X`) | `ssh -X <gpu-host> 'cd ~/agent_drive_ws/agent_drive && sim/robot-gz-sim/scripts/run_gazebo_sim.sh --gui --gpu nvidia'` | Gazebo Jetty window showing generic diff-drive rig, calibration room, checkerboard, and live LiDAR ray fan (zero `xhost`, separate `0600` Xauth `:ro`) |
| `<laptop-host>` | Local GUI (Optimus) | `sim/robot-gz-sim/scripts/run_gazebo_sim.sh --gui --gpu nvidia` | Local Gazebo window on NVIDIA Optimus offload (`__NV_PRIME_RENDER_OFFLOAD=1`, read-only `/tmp/.X11-unix/X<N>` + separate `0600` Xauth `:ro`) |
| Any host | Auto default / CPU fallback | `sim/robot-gz-sim/scripts/run_gazebo_sim.sh --headless` | Uses `--gpu auto` by default: passes the fail-closed GPU gate on clean NVIDIA hosts, falls back to Mesa `llvmpipe` with one log line on non-camera worlds when GPU is unavailable/busy, refuses camera worlds on CPU, and `--gpu nvidia` refuses naming the failure |
| Any desktop / `ssh -X` | 3D robot models (`--robot`) | `sim/robot-gz-sim/adapters/agent_drive/scripts/run_gazebo_robot.sh --gui --robot <smart_cart\|moons\|leadshine1\|leadshine2\|leadshine3\|ulamr_a600_vesc>` | Maps each `agent_drive` profile via `sim_model:` (`trolley_cart`, `arm_amr`, `dual_lidar_amr`, `compact_amr_wb474`, `compact_amr_wb461`, `lifter_amr`), stages `model.stl` per run, and opens Gazebo Jetty with `agent_drive_web_live` |

For automated CI/proof runs without touching any desktop session, `--gui-virtual` starts in-container `Xvfb :99` ONLY in that mode (never in `--headless` or `--gui`) and `--dry-run` prints exact container and relay arguments without starting Docker.

## End-User Launch Workflows (`run_gazebo_robot.sh`, `run_gazebo_fleet.sh`, `run_orgo_deck.sh`)

All adapter scripts work identically from either a standalone `robot-gz-sim` checkout (with sibling `../agent_drive`) or a nested `agent_drive/sim/robot-gz-sim` submodule checkout. Pass `--agent-drive-root <path>` or set `AGENT_DRIVE_ROOT=<path>` whenever `agent_drive` lives elsewhere.

```bash
# Single robot (auto-selects running NetworkMode=host agent_drive container, else ephemeral --web-image)
adapters/agent_drive/scripts/run_gazebo_robot.sh --robot ulamr_a600_vesc --gui

# Single robot with ORGO-30 physics lift on private can2 + D455 depth + sim clock
adapters/agent_drive/scripts/run_gazebo_robot.sh --robot ulamr_a600_vesc \
  --world rolltainer/rolltainer_real_rack.sdf --can-lift-deck --enable-depth --enable-sim-clock

# Multi-robot fleet with isolated per-robot agent_drive_web_live instances (pass --sim-only to skip web_live)
adapters/agent_drive/scripts/run_gazebo_fleet.sh --fleet fleets/trolley_cart_convoy_2.fleet.yaml --headless

# Paired hardware-mode agent_drive_slam_only (LiDAR + IMU, :9090) + client_dev_mock (Gazebo wheels, :9091)
adapters/agent_drive/scripts/run_gazebo_slam_only_pair.sh --robot leadshine1 --gui
# Leadshine 2/3, optional front/rear D455 depth, slot shift, HTTP peer forwarding, or --manual 3-terminal mode:
adapters/agent_drive/scripts/run_gazebo_slam_only_pair.sh --robot leadshine2 --slot 1 --enable-depth --peer-http auto --manual
```

## Rolltainer Room Map for Localization and SURGE

From either a standalone or nested checkout on a host with the `agent_drive` dev image (`MAP_IMAGE`, default `rovifylab/agent_drive_dev:latest`), built `p2d_extract_map` (`P2D_EXTRACT_MAP`), and the offline SURGE builder (`SURGE_TOPOLOGY_DIR`), run:

```bash
adapters/agent_drive/scripts/build_rolltainer_map.sh
```

This creates a fresh `<agent_drive>/maps/gz_rolltainer/` folder (an optional first positional argument selects a new destination; existing destinations are refused; `--scan-z <m>` sets the LiDAR slice height, default `0.120`; `--keep-scratch` preserves intermediate inputs).

Choose `maps/gz_rolltainer/gz_rolltainer_2d.pcd` for localization. `p2d_extract_map` reads the 3D PCD and cuts a slab `120 ± 50 mm` above the fitted floor, flattened to `z=0`. The companion binary `gz_rolltainer.pcd` includes floor points and obstacle surfaces, and SURGE uses the generated tiles and topology in the same folder. Both clouds use world XY in metres with no leveling or origin shift; initialize the robot at the SDF spawn pose `(0, 0, 0 yaw)`.

For an isolated adapter run with the paired map folder:

```bash
adapters/agent_drive/scripts/run_gazebo_robot.sh --robot ulamr_a600_vesc \
  --map-folder ../agent_drive/maps/gz_rolltainer
```

When `--world` is omitted, `run_gazebo_robot.sh` auto-selects the world filename recorded in `<map-folder>/world.sha256` (e.g. `rolltainer_real_rack.sdf`) and verifies the exact SDF and map hashes before staging the folder. Without `--map-folder`, the deterministic 2D-only flow remains available.

## Standing `BUILD_ROS_GAZEBO_SIM=ON` Build, Seam Tests & Link Smoke

Inside the `agent_drive` container at `/root/agent_drive` (`NetworkMode=host`; on shared build hosts, run build invocations through the host build-slot wrapper):

```bash
sim/robot-gz-sim/adapters/agent_drive/scripts/verify_agent_drive_on_gate.sh --jobs 6
```

Use `--skip-live-smoke` to run offline build + seam tests + `gazebo_stop_bound_oracle` parity + `imu_vendor_answers_gazebo_sim.golden` + ROS boundary laws without a running simulator container. `verify_agent_drive_on_gate.sh` refuses to overwrite any existing `--build-dir` it did not create and holds an exclusive non-blocking `flock` so concurrent runs cannot share or delete each other's build directory.
