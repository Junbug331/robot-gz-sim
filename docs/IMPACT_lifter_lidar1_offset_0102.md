# Impact Analysis: Mend `lidar_1_mount_offset` in `lifter_rig_0102`

## 1. Scope & Motivation
- **Change:** Update `lidar_1_mount_offset_x_m` (`"0.0067"` -> `"0.0135"`) and `lidar_1_mount_offset_y_m` (`"-0.0067"` -> `"0.0041"`) **exclusively** inside the opt-in `lifter_rig_0102` preset (`robot_overrides.lifter_amr`) in `ros2_ws/src/gazebo_sim_bridge/config/realism_presets.yaml`, and update the paired unit test in `scripts/tests/test_ff_and_hw_fidelity_0102.py`.
- **Untouched baselines:** `ideal`/`nominal`, `realistic`/`standard`, `harsh`/`field`/`high`, `lifter_rig_1224`, `lifter_tim571_edge_1225`, `lifter_rig_1229`, `lifter_rig_1230`, `lifter_rig_1231`, `smart_cart_1230`, `smart_cart_1231`, `smart_cart_0102`, `tb3_lds01_loss_1225`, `tb3_lds01_0102`, and every URDF/xacro default remain byte-for-byte identical.
- **Empirical sign & magnitude proof:**
  - Across two real lifter logs (`n = 866` `verdict=mount` still windows), the pooled median dual-LiDAR still disagreement in `base_link` is `split = +14.25 mm`, `fwd = -13.50 mm`, `left = -4.10 mm` (consistent in sign across all four heading quadrants while the world-frame projection flips sign with heading, confirming a `base_link`-fixed offset).
  - Shifting physical `lidar_1_link` in `models/lifter_amr/lifter_amr.urdf.xacro` by `delta_b = (l1_ox, l1_oy)` while the navigation stack projects returns with its unshifted `b_T_l1` moves reconstructed wall returns by `-delta_b`.
  - Live hardware-mode verification in Gazebo (`lifter_amr` + dual-LiDAR localization on a clean 2D wall map, `still = 60` frames, `se = 0.2..0.3 mm`):
    - `(0.0, 0.0)` -> `verdict=agree`, `split=+0.6mm`, `offset=fwd+0.3mm/left+0.6mm`
    - old `(+0.0067, -0.0067)` -> `verdict=mount`, `split=+9.9mm`, `offset=fwd-6.8mm/left+7.2mm` (wrong `left` sign, half `fwd` magnitude)
    - **`(+0.0135, +0.0041)` -> `verdict=mount`, `split=+14.4mm`, `offset=fwd-14.0mm/left-3.6mm`** (matches real `-13.5 / -4.1 mm`)
    - `(-0.0135, -0.0041)` -> `verdict=mount`, `split=+14.4mm`, `offset=fwd+13.8mm/left+4.0mm` (opposite sign on both axes)

## 2. Recursive Call Tree
- **Modified files:**
  - `ros2_ws/src/gazebo_sim_bridge/config/realism_presets.yaml` (`presets.lifter_rig_0102.robot_overrides.lifter_amr` only)
  - `scripts/tests/test_ff_and_hw_fidelity_0102.py` (`HardwareFidelityPresetsAndXacroTests.test_opt_in_0102_presets_and_untouched_baseline_parity`)
- **Downstream consumers (in):**
  - `ros2_ws/src/gazebo_sim_bridge/launch/launch_lib/realism_presets.py::resolve_realism_overrides("lifter_rig_0102", "lifter_amr")`
  - `ros2_ws/src/gazebo_sim_bridge/launch/launch_lib/xacro_spawn.py` (`OPTIONAL_XACRO_ARGS` forwards `lidar_1_mount_offset_x_m`, `lidar_1_mount_offset_y_m`, `lidar_1_mount_offset_yaw_rad` to `xacro` when not explicitly overridden on CLI)
  - `models/lifter_amr/lifter_amr.urdf.xacro` (`l1_x_eff = float(l1_x) + l1_ox`, `l1_y_eff = float(l1_y) + l1_oy`, applied to fixed joint `lidar_1_joint` connecting `base_link` -> `lidar_1_link`)
  - `plugins/swept_lidar/SweptLidarPlugin.cpp` (reads `gz::sim::worldPose(sensor_link_, ecm)` for `lidar_1_link`; no C++ code modified)
- **Callers / entrypoints:**
  - `scripts/run_gazebo_sim.sh --realism lifter_rig_0102`
  - `adapters/agent_drive/scripts/run_gazebo_robot.sh --realism lifter_rig_0102`
  - `adapters/agent_drive/scripts/run_gazebo_fleet.sh --realism lifter_rig_0102`
  - `ros2_ws/src/gazebo_sim_bridge/launch/generic_diff_drive_sim.launch.py` & `ros2_standard_sim.launch.py`
- **Build / binary impact:**
  - Zero C++ or plugin changes; YAML config and Python unit test only.
- **Not read / out of scope:**
  - `smart_cart_*`, `tb3_*`, `lifter_rig_1230`, `lifter_rig_1231`, `standard`, `ideal`, `high` presets; `agent_drive` repository; Docker image publishing (deferred until next scheduled image).

## 3. Threads, Locks & Runtime Safety
- **Locks / blocking I/O:** None added or altered. `realism_presets.yaml` is parsed once at launch before Gazebo starts; `lidar_1_joint` is a static `<joint type="fixed">` baked into the robot SDF at spawn time.
- **Pause, stop, restart, missing/old data, concurrent callers:**
  - Pause/stop/restart: unchanged (static fixed-joint geometry).
  - Explicit CLI override (`lidar_1_mount_offset_x_m:=...`): still takes precedence over preset values in `xacro_spawn.py`.
  - Concurrent multi-slot runs: each launch resolves YAML read-only into its own `robot_description` string; no shared mutable state.
  - Geometry clearance check: `l1_x_eff = 0.589487 + 0.0135 = 0.602987 m`, `l1_y_eff = -0.290578 + 0.0041 = -0.286478 m` (+13.5 mm outward in X, +4.1 mm inward in Y; verified live in Gazebo with zero self-occlusion regressions and `SIM_RUN_HEALTH: OK`).

## 4. What Could Break & Verification Tests
- **Risk 1:** Accidental drift in `lifter_rig_1230`, `lifter_rig_1231`, `smart_cart_0102`, or `standard` presets.
  - **Proof:** `scripts/tests/test_ff_and_hw_fidelity_0102.py`, `scripts/tests/test_wave2_realism_1230.py`, `scripts/tests/test_lifter_rig_1230.py`, and `scripts/tests/test_realism_presets.py` plus SHA-256 preset-map & URDF parity comparison against `7637a90` inside the simulator container.
- **Risk 2:** `test_ff_and_hw_fidelity_0102.py` asserts strict key-by-key equality between `lifter_rig_1231` and `lifter_rig_0102` for all shared keys.
  - **Proof:** Explicitly allowlist `lidar_1_mount_offset_x_m` and `lidar_1_mount_offset_y_m` in that comparison loop, assert `lifter_rig_1231` still holds `("0.0067", "-0.0067")`, and assert `lifter_rig_0102` holds `("0.0135", "0.0041", "0.0")`.
- **Risk 3:** Self-occlusion or wrong sign in live dual-LiDAR localization.
  - **Proof:** Live 4-case hardware-mode verification against `agent_drive_web_live` (`verdict=mount`, `split=+14.4mm`, `offset=fwd-14.0mm/left-3.6mm`, `SIM_RUN_HEALTH: OK`).
