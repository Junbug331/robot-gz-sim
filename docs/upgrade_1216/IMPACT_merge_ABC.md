# Impact Analysis — Merging Streams A, B, and C onto `feat/gz-fundamental-upgrade-1216`

- **Base commit:** `755cfea` (`main 7de3dca` + fidelity hardening `32e2551` + bit-identical depth-camera optimization `d92d850`)
- **Branches merged:**
  1. **Stream A** (`feat/gz-upgrade-stream-a-realism-perf @ 3354f447`): 36 files in `plugins/`, `policy/`, `cpp/`, `ros2_ws/src/gazebo_sim_bridge/{src,include,test,scripts,CMakeLists.txt}`, `models/{common,tb3_*,lifter_amr}`, `scripts/checks/check_real_vs_sim_fidelity.py`, `scripts/tests/test_real_vs_sim_fidelity.py`.
  2. **Stream B** (`feat/gz-upgrade-stream-b-modular-cli @ 573997b4`): 29 files in `sim.sh`, `scripts/run_gazebo_sim.sh`, `scripts/lib/`, `scripts/runtime/{sim_launcher.py,sim_gpu_preflight.sh,sensor_switch.py}`, `ros2_ws/src/gazebo_sim_bridge/launch/`, `adapters/agent_drive/scripts/{run_gazebo_robot.sh,gazebo_robot_helpers.sh,print_manual_hint.py,lib/}`, and CLI/manual tests.
  3. **Stream C** (`feat/gz-upgrade-stream-c-multirobot @ 1c773bbc`): 14 files in `scripts/runtime/{fleet_allocator.py,fleet_ctl.py,fleet_seed.py,virtual_io_board.py,virtual_io_lib/}`, `adapters/agent_drive/scripts/{run_gazebo_multi_robots.sh,run_gazebo_fleet.sh,fleet_runner.py}`, and fleet/multi-binary tests.
- **File overlap check:** Verified `comm -12` across sorted diff lists: `A&B = 0`, `A&C = 0`, `B&C = 0` (zero file conflicts).

## Cross-Stream Interface & Behavior Preservation Audit

1. **Stream A <-> Stream B (Launch + GPU sensors + `sensor_switch.py`):**
   - Stream B's modular `launch_lib/sensor_nodes.py` launches `gpu_lidar_swept_composer.py` and `D455DepthProcessorNode` (both upgraded in Stream A).
   - **Check:** Stream A kept all CLI flags and ROS 2 parameters backward-compatible (all new grazing/clutter and 2D stereo edge-noise params default to `0.0` so existing behavior is preserved unless opted in via realism profile).
   - **Check:** Stream A's `GazeboSimLinkBridge` split into 6 relay `.cpp` files preserves the exact 9 atomic `unplug_*` ROS 2 parameters consumed by Stream B's `sensor_switch.py`.
   - **Check:** Stream A's `lds_03` preset in `models/common/tb3_lidar_2d.urdf.xacro` is dynamically discovered by Stream B's `launch_lib/model_loader.py` without hardcoded scanner lists.
2. **Stream A <-> Stream C (Multi-robot GPU sensors & `virtual_io_board`):**
   - Stream C's `fleet_allocator.py` allocates per-robot namespaced GPU LiDAR topics and `gpu_lidar_swept_composer` ports; Stream A's `gpu_lidar_swept_composer.py` binds the `--port` passed on CLI with zero hardcoded singleton port.
   - Stream C's `virtual_io_board.py` split into `virtual_io_lib/` re-exports all public symbols and CLI flags identically.
3. **Stream B <-> Stream C (Unified CLI & Fleet Launchers):**
   - Stream B's `sim.sh` and `scripts/run_gazebo_sim.sh` (split under `scripts/lib/`) keep every existing CLI flag (`--headless`, `--gpu`, `--gpu-runtime`, `--lidar-backend`, `--fleet`, `--ready-file`, `--container-log`, `--run-meta-file`) consumed by Stream C's `run_gazebo_multi_robots.sh`, `run_gazebo_fleet.sh`, and `fleet_runner.py`.
   - **Action to verify:** Check that `./sim.sh` also exposes or cleanly documents multi-robot fleet launch if helpful, and run BOTH Stream B's and Stream C's full test suites together after merging!
4. **Threads, Locks, Pause/Stop/Restart, Boundary & Frozen-Tag Safety:**
   - No new blocking I/O or lock acquisitions introduced by the merge (Streams A, B, and C each documented their lock/thread/teardown invariants in `IMPACT_stream{A,B,C}.md`).
   - Module boundary invariant (`test_module_boundaries.py`: zero client-adapter leaks outside `adapters/`) will be re-verified on the combined tree.
   - Frozen rolltainer tags (`rovifylab/gazebo_sim:8c2a1a3-rscale-bleed`, `8c2a1a3-rscale-bleed-depthopt`, `:latest`) and `main` are NEVER touched; combined dev image uses separate tag `rovifylab/gazebo_sim:upgrade-1216-dev` built ONLY on `office-desktop-rtx4060` (never `jun-msi-ubuntu` or `jun-ubuntu-desktop`).

## Verification Plan (Proves Zero Regression After Merge)
1. **Offline combined test suite on merged tree:** `bash -n` all scripts, `test_module_boundaries.py`, `check_gazebo_sim_meshes.py`, `check_real_vs_sim_fidelity.py` (20/20), and EVERY Python unittest suite across `scripts/tests/` and `adapters/agent_drive/tests/`.
2. **Combined Docker image build (`rovifylab/gazebo_sim:upgrade-1216-dev`) on `office-desktop-rtx4060`:** All C++ plugin/policy `ctest`s (22/22) + ROS 2 `gazebo_sim_bridge` `colcon test` gtests (23/23) + in-container Python test suite.
3. **Combined live GPU E2E proofs on `office-desktop-rtx4060`:**
   - `./sim.sh doctor` (official `--gpus all` + OGRE2 `--headless-rendering`)
   - `./sim.sh manual` 2-terminal manual `agent_drive` workflow with official Gazebo OGRE2 `gpu_lidar` + live IMU/wheels/LiDAR + `./sim.sh sensor` unplug/replug + spotless teardown
   - Multi-robot mixed fleet (`ulamr_a600_vesc` + `smart_cart`) with 2 separate `agent_drive_web_live` binaries in ONE shared GPU world with `--lidar-backend gpu_lidar`, independent `/api/status` READY, mutual LiDAR visibility, and spotless teardown!
