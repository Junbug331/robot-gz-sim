# Stream C Impact Analysis: Multi-Robot Resource Allocator, Multi-Binary Runner & Virtual I/O Board Modularization

## 1. Scope & Owned Files

Only Stream C owned paths are created or modified:

| Path | Action | Callers / Consumers |
|---|---|---|
| `scripts/runtime/fleet_allocator.py` | New (<=400 lines) | `adapters/<client>/scripts/fleet_runner.py`, `scripts/tests/test_fleet_suite.py`, direct operator CLI |
| `scripts/runtime/fleet_ctl.py` | Update (<=310 lines) | `adapters/<client>/scripts/run_gazebo_fleet.sh`, `scripts/tests/test_fleet_suite.py`, `scripts/tests/test_user_scripts_core.py`, operator CLI |
| `scripts/runtime/fleet_seed.py` | Unchanged / verified (46 lines) | `scripts/checks/check_fleet_config.py`, `scripts/runtime/fleet_allocator.py`, `scripts/tests/test_fleet_suite.py` |
| `scripts/runtime/virtual_io_board.py` | Modular facade (202 lines, from 1,164) | `scripts/tests/test_virtual_io_board.py`, operator/test CLI |
| `scripts/runtime/virtual_io_lib/{__init__,constants,protocol,model,daemon}.py` | New split modules (each <=436 lines) | `scripts/runtime/virtual_io_board.py` |
| `adapters/<client>/scripts/fleet_runner.py` | New (<=450 lines) | `adapters/<client>/scripts/run_gazebo_multi_robots.sh`, `adapters/<client>/scripts/run_gazebo_fleet.sh`, `adapters/<client>/tests/test_multi_robot_binaries.py`, direct operator CLI |
| `adapters/<client>/scripts/run_gazebo_multi_robots.sh` | Streamline (358 lines, from 755) | `adapters/<client>/tests/test_multi_cart_n_launcher.py`, `adapters/<client>/tests/test_multi_robot_binaries.py`, `adapters/<client>/tests/test_user_scripts_adapter.py`, operators |
| `adapters/<client>/scripts/run_gazebo_fleet.sh` | Update (per-robot binary + `--lidar-backend` + `--manual`) | `adapters/<client>/scripts/run_gazebo_multi_robots.sh`, `scripts/runtime/sim_launcher.py`, `adapters/<client>/tests/test_user_scripts_adapter.py`, `adapters/<client>/tests/test_multi_cart_n_launcher.py`, `scripts/tests/test_joystick_passthrough.py` |
| `scripts/tests/test_fleet_suite.py` | Extend with `fleet_allocator` + `fleet_ctl --manifest` + GPU LiDAR topic/port isolation tests | CI / `unittest` |
| `adapters/<client>/tests/test_multi_robot_binaries.py` | New offline unit & CLI contract tests | CI / `unittest` |

Untouched (strictly out of scope): `plugins/**`, `policy/**`, `cpp/**`, `ros2_ws/**`, `sim.sh`, `scripts/run_gazebo_sim.sh`, `adapters/<client>/scripts/run_gazebo_robot.sh`, `docker/Dockerfile`.

Note on `docker/Dockerfile`: `scripts/runtime/virtual_io_board.py` imports from `virtual_io_lib` relative to its own directory; when container images are rebuilt in the integration stream, `COPY scripts/runtime/virtual_io_lib /opt/gazebo_sim/scripts/virtual_io_lib` should accompany `COPY scripts/runtime/virtual_io_board.py`.

## 2. Threads, Locks, Blocking & Failure-Isolation Analysis

- **`fleet_allocator.py`:** Pure single-threaded Python planning/validation module. Optional pre-launch port availability check opens `AF_INET`/`AF_INET6` TCP bind probes and immediately closes each socket; no persistent threads or locks.
- **`virtual_io_board.py` & `virtual_io_lib/daemon.py`:** Preserves the exact locking contract of `VirtualIoBoardDaemon`:
  - `self._lock` protects only in-memory `VirtualIoBoardModel` transitions, PTY attach/detach, and short non-blocking `os.read` / `os.write` on the PTY master FD.
  - `_publish_state_file()` writes atomic temp files strictly **outside** `self._lock` (acquires lock only inside `snapshot()` to copy state dict).
  - Control socket `accept()` and `recv()`/`sendall()` execute outside `self._lock`; only `execute_command()` acquires `self._lock` for the in-memory transition.
  - `stop()` sets `_stop_event`, joins the daemon thread (when called from another thread), and calls `cleanup()` unconditionally to close FDs and unlink the PTY symlink and Unix control socket.
- **`fleet_runner.py` & shell launchers:**
  - Single-process orchestrator managing child subprocesses (`run_gazebo_sim.sh`, N client web-live binaries or ephemeral containers).
  - Failure isolation preserved: one client binary exiting does NOT kill Gazebo or peer robots; only Gazebo exiting or operator signal (`SIGINT`/`SIGTERM`/`SIGHUP`) or `--stop` triggers fleet shutdown.
  - HTTP `/api/status` health polling uses bounded socket timeouts (`1.5 s` per poll) with no locks held.

## 3. Port, `vcan`, Topic & Config Isolation Invariants

For any fleet of `N` robots (`1 <= N <= 32`, homogeneous or heterogeneous):

1. **Namespaces:** Unique valid identifiers matching `^[a-z][a-z0-9_]{0,31}$`, excluding reserved names (`world`, `clock`, `tf`, `tf_static`, `gazebo_sim`, `fleet`).
2. **GZS1 Port Blocks:** Each robot `i` gets a disjoint contiguous reservation `[port_base_i - 1 .. port_base_i + 45]` with `port_stride >= 50` (default `100`, default `port_base=26550`), strictly inside `[1024 .. 32767]`:
   - `sim_clock` (`-1`), `wheel_state` (`+0`), `wheel_cmd` (`+1`), `odom` (`+2`), `lidar_0` (`+10`), `lidar_1` (`+11`), `gpu_lidar_0_composer` (`+12`), `gpu_lidar_1_composer` (`+13`), `imu` (`+20`), `depth_0` (`+25`), `depth_1` (`+26`), `arm_state` (`+32`), `arm_cmd` (`+33`), `gripper_state` (`+34`), `gripper_cmd` (`+35`), `camera_0` (`+36`), `camera_1` (`+37`), `camera_control` (`+40`), `clock_sync` (`+44`), `ground_truth` (`+45`).
3. **OGRE2 GPU Sensor Topics:** Every robot gets isolated namespaced topics: `/<ns>/lidar_0/gpu_raw`, `/<ns>/lidar_1/gpu_raw`, `/<ns>/lidar_0/scan`, `/<ns>/lidar_1/scan`, `/<ns>/imu/raw`, `/<ns>/imu`, `/<ns>/depth_0/image`, `/<ns>/depth_1/image`, `/<ns>/camera_0/image`, `/<ns>/camera_1/image`, `/<ns>/reset`.
4. **Auxiliary Ports (globally disjoint from all GZS1 blocks and from each other):**
   - HTTP web port: `web_port_base + i` (default `8080` in `fleet_allocator.py`; `9091` in `run_gazebo_multi_robots.sh` to preserve existing contracts).
   - FMS TCP port: `fms_port_base + i` (default `5611`, `5612`, ...).
   - Tool ports: `rgr_node_link` (auto-shifted above `fms_range` when needed), `rgr_action_link`, `dm_gripper_remote` (`7710 + i*10`). All allocated ports across all robots are checked in a single unified collision table.
   - D2D ZMQ ports: `d2d_pub_port = 5556 + i*10`, `d2d_sub_port = 5557 + i*10`.
5. **Virtual CAN (`vcan`):** Unique per-robot interface `vcan{vcan_base + i}` (default `vcan10`, `vcan11`, ...), verified unique across the fleet.
6. **Spawn Geometry:** Pairwise XY separation `hypot(x_i - x_j, y_i - y_j) >= min_separation_m` (default `0.80 m`) validated before launch; all spatial variables follow `coordinate-convention.md` (`world_t_robot`, `world_yaw_robot`).
7. **Config/Runtime/Log Isolation:** Each robot receives isolated `runtime_dir`, `config_dir`, `log_dir`, `HOME`, tools dir, error log dir, and `env_<robot>.sh`; checked-in adapter config directories are never mutated.
8. **Module Boundary Invariant:** Zero client-specific references outside `adapters/<client>/`; zero hardcoded user/workspace paths anywhere.

## 4. State Transitions & Teardown Guarantees

- **Missing/Invalid Input or Busy Port:** Fail-closed with exit code `2` and `REFUSED:` message before spawning any container or child process (no partial leaks).
- **Custom Per-Robot Binaries:** Every distinct binary path specified via `--binary`, `--robot profile@x,y,yaw:/path/to/bin`, or `fleet.yaml` `binary:` is checked for existence, executability, and Gazebo sim build markers before launch.
- **Pause / Stop / Restart / Two Callers:**
  - Two concurrent runs with overlapping ports fail fast at the port-availability probe on the second caller without disturbing the first caller.
  - `--manual` mode writes self-contained `env_<robot>.sh` scripts so operators can start, stop, and restart each robot binary independently without restarting Gazebo.
  - `Ctrl-C` (`SIGINT`), `SIGTERM`, `SIGHUP`, or `--stop <state_dir>` terminates every tracked robot binary PID and ephemeral container (`docker rm -f`), terminates the Gazebo simulator process and container (`docker rm -f`), removes transient run directories/PID files/sockets, and preserves persistent logs.

## 5. Regression Risks & Verification Plan

| Risk | Mitigation | Verification |
|---|---|---|
| Existing `virtual_io_board.py` callers or tests fail to import symbols | Re-export all constants, codecs, dataclasses, `VirtualIoBoardModel`, `VirtualIoBoardDaemon`, `send_control_command`, `_build_cli_parser`, `_dispatch_cli_client`, `main` in `virtual_io_board.py` | `scripts/tests/test_virtual_io_board.py` (all unit + real-PTY tests) |
| Existing `run_gazebo_multi_robots.sh` or `run_gazebo_fleet.sh` CLI flags or stdout/stderr tags regress | Preserve all flags, defaults, `DRY_RUN_MULTI_ROBOTS: PASS`, `DRY_RUN_FLEET: PASS`, `MULTI_ROBOT_SIM_PLAN`, `REFUSED:` exit 2, checked-in `smart_cart`/`smart_cart2`/`smart_cart3` reuse, joystick args, image auto-fallback | `adapters/<client>/tests/test_multi_cart_n_launcher.py`, `adapters/<client>/tests/test_user_scripts_adapter.py`, `scripts/tests/test_joystick_passthrough.py` |
| `fleet_ctl.py` flat-directory execution or data-driven visual check breaks | Keep `fleet_ctl.py` self-contained without hardcoding model names; keep `--fleet` default and add optional `--manifest` | `scripts/tests/test_fleet_suite.py`, `scripts/tests/test_user_scripts_core.py` |
| Client name leaks outside `adapters/` | Keep `fleet_allocator.py`, `virtual_io_lib/`, and `docs/` 100% client-agnostic | `scripts/tests/test_module_boundaries.py`, `scripts/tests/test_user_scripts_core.py` |
| Multi-binary live runtime fails under OGRE2 GPU or leaves orphan processes | Run live 2-robot E2E proof on `jun-laptop` with two distinct binary paths, NVIDIA GPU rendering, independent `/api/status` + IMU/wheel/LiDAR + mutual LiDAR visibility + motion + `--manual` + teardown verification | Live run on `jun-laptop` + `adapters/<client>/tests/test_multi_robot_binaries.py` |
