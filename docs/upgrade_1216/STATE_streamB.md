# Stream B State — Modular CLI, Official GPU Runtime, and Manual Terminal Workflow

- **Branch:** `feat/gz-upgrade-stream-b-modular-cli`
- **Worktree:** `robot-gz-sim_up_streamB` (sibling of `robot-gz-sim`)
- **Primary Implementation Commit SHA:** `0343b7da218db31888906d0b66f298df44dde357` (pushed to `origin/feat/gz-upgrade-stream-b-modular-cli`)
- **Status:** **COMPLETE** (all deliverables implemented, tested on host + in-container, live GPU + 2-terminal manual workflow + clean teardown verified on `jun-ubuntu-desktop`, pushed to `origin`).

## Before / After Line Counts (Split & Upgraded Files)

| File | Before | After | Split Modules |
|---|---:|---:|---|
| `ros2_ws/src/gazebo_sim_bridge/launch/generic_diff_drive_sim.launch.py` | 1,404 | 291 | `launch_lib/`: `__init__.py` (1), `model_loader.py` (400), `sensor_nodes.py` (407), `transport_nodes.py` (182), `world_setup.py` (187), `xacro_spawn.py` (150) |
| `scripts/run_gazebo_sim.sh` | 1,238 | 105 | `scripts/lib/`: `args.sh` (366), `preflight.sh` (287), `docker_run.sh` (282), `lifecycle.sh` (222) |
| `adapters/<client>/scripts/run_gazebo_robot.sh` | 1,092 | 359 | `adapters/<client>/scripts/lib/`: `args.sh` (387), `staging.sh` (358), `lifecycle.sh` (336), `manual_mode.sh` (255) |
| `adapters/<client>/scripts/gazebo_robot_helpers.sh` | 770 | 407 | Delegates lifecycle helpers to `lib/lifecycle.sh` |
| `scripts/runtime/sim_launcher.py` | 790 | 665 | Extracted `scripts/lib/sim_cli_ops.py` (395) |
| `scripts/runtime/sim_gpu_preflight.sh` | 418 | 445 | Added `--gpu-runtime auto\|gpus\|runtime`, official `--gpus all` + `--runtime=nvidia` bidirectional fallback, `--check-ogre2` |
| `scripts/runtime/sensor_switch.py` | 428 | 449 | Post-subcommand global flags + graceful optional sensor handling |
| `adapters/<client>/scripts/print_manual_hint.py` | 74 | 183 | Added `--manual-banner` (Terminal 2 Option A/B + Terminal 3 sensor commands) while keeping 2-arg legacy mode |

## Verified Results

1. **Shell Syntax (`bash -n`):** PASS on all core and adapter shell scripts and `lib/*.sh`.
2. **Module Boundaries (`test_module_boundaries.py` + `test_user_scripts_core.py`):** 2/2 PASS — zero client-adapter references outside `adapters/`, zero hardcoded user paths.
3. **Unit Tests (16 suites, including new `test_stream_b_cli_and_gpu.py` & `test_manual_workflow.py`):**
   - **Host:** `117 tests — OK (skipped=1)` (`xacro` unavailable on host).
   - **In-Container (`rovifylab/gazebo_sim:8c2a1a3-rscale-bleed-depthopt`, `-u 0:0`):** `117 tests — OK` (0 skipped, 0 failed).
4. **Live GPU & 2-Terminal Manual Workflow on `jun-ubuntu-desktop` (`NVIDIA GeForce RTX 3060`, driver `580.196.07`, read-only image `rovifylab/gazebo_sim:8c2a1a3-rscale-bleed-depthopt`):**
   - `./sim.sh doctor --gpu-runtime gpus`: PASS — `--gpus all` EGL renderer `NVIDIA GeForce RTX 3060/PCIe/SSE2`, Gazebo OGRE2 `READY --headless-rendering (gz=10.7.0 ogre2=libgz-rendering-ogre2.so)`, `vcan` loaded, GZS1 ports free.
   - **Terminal 1 (`./sim.sh manual --robot lifter --world pick --gpu nvidia --gpu-runtime gpus --lidar-backend auto --realism realistic --local-assets --headless`):** Booted with `--gpus all`, `gz-rendering-ogre2`, `GpuLidarComposer` (lidar_0 + lidar_1 on 26560/26561), verified `wheels=LIVE(:26550), LiDAR=LIVE(:26560), IMU=LIVE(:26570)`, wrote `env.sh`, printed `GAZEBO_MANUAL_READY` banner.
   - **Terminal 2 (client runtime sourcing `env.sh`):** HTTP `/api/status` & `/api/motor/status` reported `motor_connected=true`, `imu_connected=true` (`imu_age_ms=4.43`), `lidar_connected=true` (both LiDARs `811 pts`, `link=up`, `ok=true`).
   - **Terminal 3 (`./sim.sh sensor`):** `status`, `unplug imu`, `replug imu`, `unplug lidar_0`, `replug lidar_0` all PASS.
   - **Clean Teardown (`SIGTERM` + `./sim.sh down --all`):** `T1_EXITED=1`, `ORPHAN_CONTAINERS=[]`, `ORPHAN_RELAYS=[]`, `BOUND_GZS1_PORTS=[]` — PASS.
   - **Remote host cleanup:** Zero `gazebo_sim_*` containers, zero relays, `/tmp/streamB_verify` removed.

## Remaining Work & Resume Command

- **Remaining:** None — ready for lead integration/merge with Streams A and C.
- **Exact re-verify command (if needed after merge):**
  ```bash
  cd <worktree>/robot-gz-sim_up_streamB && python3 -m unittest scripts/tests/test_module_boundaries.py scripts/tests/test_user_scripts_core.py scripts/tests/test_launch_sensor_params.py scripts/tests/test_stream_b_cli_and_gpu.py adapters/<client>/tests/test_user_scripts_adapter.py adapters/<client>/tests/test_manual_workflow.py
  ```
