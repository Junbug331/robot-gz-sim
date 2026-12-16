# Stream B Impact Analysis — Modular CLI, Official Gazebo GPU Support, and Manual Terminal Workflow

## 1. Scope & Files Touched

### Modified Owned Files
- `sim.sh` — unified CLI entry point delegating to `scripts/runtime/sim_launcher.py` (keeps all legacy flags).
- `scripts/runtime/sim_launcher.py` — adds subcommands (`up`, `manual`, `doctor`, `sensor`, `down`, `list`) while keeping 100% of legacy flags (`--robot`, `--world`, `--fleet`, `--sim-only`, `--ros2`, `--doctor`, `--list-*`, interactive menu). Extracts subcommand helpers to `scripts/lib/sim_cli_ops.py` with inline fallback so isolated-copy tests still run cleanly.
- `scripts/runtime/sensor_switch.py` — keeps existing CLI/API intact; ensures clean invocation via `./sim.sh sensor <status|unplug|replug|toggle> ...` including flexible flag ordering.
- `scripts/runtime/sim_gpu_preflight.sh` — adds official Docker `--gpus all` (NVIDIA Container Toolkit / CDI) detection and bidirectional automatic fallback with `--runtime=nvidia`, emits `GPU_DOCKER_MODE=gpus|runtime`, and supports `--check-ogre2` for Gazebo Jetty OGRE2 surfaceless EGL (`--headless-rendering`) verification.
- `scripts/run_gazebo_sim.sh` — refactored into clean <=400-line composition root sourcing `scripts/lib/{args,preflight,docker_run,lifecycle}.sh`. Adds realism aliases (`ideal`/`realistic`/`harsh` -> `nominal`/`standard`/`field`) and `--lidar-backend auto|swept|gpu_lidar`. Removes dead duplicate branch inside single-robot port setup.
- `ros2_ws/src/gazebo_sim_bridge/launch/generic_diff_drive_sim.launch.py` — refactored into clean <=350-line composition root delegating to `ros2_ws/src/gazebo_sim_bridge/launch/launch_lib/{world_setup,model_loader,sensor_nodes,transport_nodes}.py`.
- `adapters/<client>/scripts/run_gazebo_robot.sh` — refactored into clean <=400-line composition root sourcing `adapters/<client>/scripts/lib/{args,staging,manual_mode}.sh`. Adds first-class `--manual`, `--save-config-back`, `--agent-drive` (alias for `--agent-drive-root`), `--lidar-backend`, and `--realism`.
- `adapters/<client>/scripts/gazebo_robot_helpers.sh` — split lifecycle/teardown/wait helpers into `adapters/<client>/scripts/lib/lifecycle.sh` and sources it transparently so every existing caller (`run_gazebo_robot.sh`, `run_gazebo_fleet.sh`, `run_orgo_deck.sh`) sees the exact same function namespace.
- `adapters/<client>/scripts/print_manual_hint.py` — upgraded to emit copy-pasteable Terminal 2 (Option A inside dev container, Option B host `docker exec` / bare host) and Terminal 3 (`./sim.sh sensor` live unplug/replug for IMU, LiDAR, depth camera, wheels) banners while keeping the legacy 2-argument positional invocation compatible.
- `scripts/tests/test_user_scripts_core.py`, `scripts/tests/test_launch_sensor_params.py`, `adapters/<client>/tests/test_user_scripts_adapter.py` — updated/extended for modular layout, `test_module_boundaries.py` self-reference exclusion in `test_user_scripts_core.py`, and new unit tests.

### New Owned Files
- `ros2_ws/src/gazebo_sim_bridge/launch/launch_lib/{__init__,world_setup,model_loader,sensor_nodes,transport_nodes,xacro_spawn}.py`
- `scripts/lib/{args,preflight,docker_run,lifecycle}.sh`, `scripts/lib/sim_cli_ops.py`
- `adapters/<client>/scripts/lib/{args,staging,manual_mode,lifecycle}.sh`
- `scripts/tests/test_stream_b_cli_and_gpu.py`
- `adapters/<client>/tests/test_manual_workflow.py`

### Explicitly Untouched (Disjoint Ownership)
- `plugins/**`, `policy/**`, `cpp/**`, `ros2_ws/src/gazebo_sim_bridge/src/**`, `models/**`, `scripts/runtime/fleet_ctl.py`, `scripts/runtime/fleet_seed.py`, `scripts/runtime/fleet_allocator.py`, `scripts/runtime/virtual_io_board.py`, `adapters/<client>/scripts/run_gazebo_multi_robots.sh`, `adapters/<client>/scripts/run_gazebo_fleet.sh`.

---

## 2. Callers & Downstream Contracts

| Component | Callers / Consumers | Preserved Contract |
|---|---|---|
| `generic_diff_drive_sim.launch.py` | `docker/container_launch.sh`, `ros2_standard_sim.launch.py`, `scripts/checks/check_dart_driving_invariance.py`, `test_launch_sensor_params.py`, `test_depth_and_worker_track_staging.py`, `test_gpu_sensors_and_noise.py`, `test_transport_timing_and_failures.py`, `test_ros2_portability_contract.py` | 1) `CMakeLists.txt` installs `launch/` recursively, so `launch/launch_lib/` installs automatically. 2) `generic_diff_drive_sim.launch.py` adds its directory to `sys.path` for `importlib.util.spec_from_file_location`. 3) Module globals (`MODELS_ROOT`, `WORLDS_ROOT`, `SCRIPTS_ROOT`) and SplitMix64 AST helpers (`_UINT64_MASK`, `_SENSOR_SEED_STREAMS`, `_splitmix64_next`, `_derive_sensor_seed`, `_resolve_sim_seed`) stay directly in `generic_diff_drive_sim.launch.py`. 4) Re-exports `_load_robot_kinematics`, `_load_robot_defaults`, `_xacro_declares_arg`, `_resolve_d455_min_depth_m`, `_ensure_world_plugins`, `_ensure_world_sensors_plugin`, `_read_world_pose_meta`, `_build_robot_nodes`, `CameraSensorSpec`. 5) Launch ROS node classes (`Node`, `ExecuteProcess`, `LaunchConfiguration`, etc.) are passed from `generic_diff_drive_sim.launch.py` into `launch_lib` at call time so per-test stubbed `_FakeNode` classes never collide across `unittest` runs. 6) Required contract tokens in `test_ros2_portability_contract.py` remain present and zero robot-name hardcodes exist. |
| `scripts/run_gazebo_sim.sh` | `sim_launcher.py`, `run_gazebo_robot.sh`, `run_gazebo_fleet.sh`, `run_gazebo_multi_robots.sh`, `run_orgo_deck.sh`, `build_rolltainer_map.sh`, `measure_lift_sync.py`, `gz_rolltainer_gate.py`, `verify_tb3_manipulator_gates.py`, `compare_headless_gui.py`, `verify_gpu_host.sh`, `test_user_scripts_core.py`, `test_sim_gpu_preflight.py`, `test_depth_and_worker_track_staging.py`, `test_gpu_sensors_and_noise.py`, `test_transport_timing_and_failures.py`, `test_joystick_passthrough.py` | 1) All existing CLI flags, exit codes (`0`/`1`/`2`/`3`), `SIM_FAIL[...]` tokens, `DRY_RUN*` output format, `READY` and `run_meta_file` schemas preserved verbatim. 2) `LIB_DIR` uses `readlink -f` fallback so symlinked fake test trees find `scripts/lib/*.sh`. 3) `--lidar-backend` defaults to `swept` (preserving all existing tests) and adds `auto` (resolves to `gpu_lidar` when `RESOLVED_GPU=nvidia` and `MODE != gui-virtual`, else `swept`). 4) `--realism` accepts `ideal`/`realistic`/`harsh` mapped to `nominal`/`standard`/`field` while preserving canonical names. |
| `scripts/runtime/sim_gpu_preflight.sh` | `scripts/run_gazebo_sim.sh`, `scripts/lib/sim_cli_ops.py` (`./sim.sh doctor`), `test_sim_gpu_preflight.py` | 1) Keeps `--runtime=nvidia` as primary when `nvidia` runtime is registered in `docker info` (preserving `test_sim_gpu_preflight.py` assertions), with automatic fallback to official `--gpus all` if `--runtime=nvidia` is absent (CDI / NVIDIA Container Toolkit) or fails with a runtime error. 2) Adds `--gpu-runtime auto|gpus|runtime` (and `GAZEBO_SIM_DOCKER_GPU_MODE`) to prefer `--gpus all` explicitly with fallback to `--runtime=nvidia`. 3) Emits `GPU_DOCKER_MODE=runtime|gpus` in `--print-env`. 4) Adds `--check-ogre2` verifying OGRE2 render engine plugin + surfaceless EGL inside the simulator image. |
| `sim.sh` & `scripts/runtime/sim_launcher.py` | End users, `test_user_scripts_core.py`, `test_sim_launcher_end_user.py`, `test_sim_launcher_adapter_discovery.py` | 1) All legacy invocations (`./sim.sh --robot ...`, `--sim-only`, `--ros2`, `--fleet`, `--doctor`, `--list-*`, interactive menu) remain 100% backward compatible. 2) Isolated-copy tests (`make_tree` copying only `sim_launcher.py`) still work without sibling `scripts/lib/sim_cli_ops.py`. 3) Zero client adapter names hardcoded in `sim.sh` or `scripts/**` (`test_module_boundaries.py` 100% clean). 4) `discover_robots()` includes directories with `model.yaml` OR explicitly referenced by the selected adapter's `sim_model` (fixing isolated test trees while keeping prop folders excluded). |
| `adapters/<client>/scripts/run_gazebo_robot.sh` & `gazebo_robot_helpers.sh` | `sim_launcher.py`, `run_gazebo_fleet.sh`, `run_orgo_deck.sh`, `verify_cart_vision_lidar_e2e.py`, `test_user_scripts_adapter.py`, `test_run_gazebo_robot_gpu_default.py` | 1) All existing flags, dry-run output lines, banners (`WEB_RUNTIME_DESC`, `loopback relay into --network container:${META_CONTAINER_ID}`), and helper function names preserved verbatim. 2) Both `run_gazebo_robot.sh` and `gazebo_robot_helpers.sh` resolve `lib/` via `SCRIPT_DIR/lib` with `readlink -f` fallback so `test_run_gazebo_robot_gpu_default.py` and `test_user_scripts_adapter.py` (which symlink only top-level scripts) work seamlessly. 3) New `--manual` mode stages isolated runtime dir + `env.sh`, waits for all active sensor/actuator streams (wheels, IMU, LiDAR, optional depth/cameras/arm/lift), prints Terminal 2 + Terminal 3 commands, and cleans up spotlessly on Ctrl-C (optionally saving modified UI configs when `--save-config-back` is requested). |

---

## 3. Concurrency, Lifecycle & Cleanup Invariants

- **No blocking locks / no daemon mutations:** All scripts are host-side/container-launch orchestration; zero modifications to C++ real-time safety, sensor, motor, or lift locks.
- **Pause / stop / Ctrl-C / SIGTERM / SIGHUP / SIGKILL:**
  - `scripts/lib/lifecycle.sh` retains `RUN_META_FILE` pre-write before `docker run`, `watch_sim_parent` pidfd watchdog, `remove_own_container` (by ID + `gazebo_sim_run_id` label), `tcp_uds_relay.py` termination verified by cmdline, and temp UDS/xauth/control directory cleanup.
  - `adapters/<client>/scripts/lib/manual_mode.sh` + `run_gazebo_robot.sh` `cleanup()` trap runs optional `--save-config-back` BEFORE removing `RUN_DIR`, stops speed monitor, stops `run_gazebo_sim.sh` and sweeps container/relays via `stop_sim_process`, leaving zero orphan containers, zero orphan `tcp_uds_relay.py` processes, and zero stale bound loopback ports.
  - `./sim.sh down [--all]` removes only simulator containers (`label=gazebo_sim_run_id` or image/name matching `gazebo_sim`), never touching user dev containers, and reaps matching orphaned relay processes and temp UDS dirs.
- **Missing / stale data / two callers at once:**
  - Loopback port check (`check_loopback_ports.py`) fails closed with exit 2 if a second simulator tries to claim already-bound GZS1 ports.
  - Manual mode stream health waiter (`wait_for_sim_streams_healthy`) verifies actual live ZMTP frames (wheels, IMU, LiDAR, plus optional depth/cameras/arm and `can2` when `--can-lift-deck`) and fails fast if `run_gazebo_sim.sh` exits early.
  - `--save-config-back` compares staged profile files against their initial SHA-256 manifest, writes only genuinely modified files atomically, and never touches repo config files unless `--save-config-back` is explicitly passed.

---

## 4. Risks & Verification Matrix

| Potential Regression | Guard / Verification |
|---|---|
| `importlib` loading of `generic_diff_drive_sim.launch.py` fails to find `launch_lib/` or caches stale stub `_FakeNode` across test modules | `test_launch_sensor_params.py`, `test_depth_and_worker_track_staging.py`, `test_gpu_sensors_and_noise.py`, `test_ros2_portability_contract.py`, `test_transport_timing_and_failures.py` all run together in one `unittest` process |
| Symlinked test harnesses (`test_run_gazebo_robot_gpu_default.py`, `test_user_scripts_adapter.py`) fail to find `lib/*.sh` | `readlink -f` fallback for `LIB_DIR` verified by running both tests unmodified |
| Isolated `sim_launcher.py` copy tests fail if `sim_cli_ops.py` isn't copied | Lazy import with inline fallback verified by `test_sim_launcher_adapter_discovery.py` and `test_user_scripts_core.py` |
| Client name leaks into `sim.sh` or `scripts/**` | `test_module_boundaries.py` + `test_user_scripts_core.py` zero-leak checks |
| GPU preflight breaks `--runtime=nvidia` contract or fails on `--gpus all`-only hosts | `test_sim_gpu_preflight.py` (unmodified) + new `test_stream_b_cli_and_gpu.py` covering `--gpus all` auto-detect, bidirectional fallback, and `--check-ogre2` |
| Manual 2-terminal workflow fails on real GPU host or leaks containers/ports on teardown | Live E2E test on `jun-ubuntu-desktop` with GPU active (`gpu_lidar` + OGRE2 + `env.sh` + live client web server `/api/status` + `./sim.sh sensor` unplug/replug + `./sim.sh down` zero stray processes/containers) |
