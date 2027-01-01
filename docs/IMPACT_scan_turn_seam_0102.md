# Recursive Impact Analysis — Opt-In STL-27L Scan-Turn Seam & `smart_cart_0102` Device-Zero Alignment (2027-01-02)

Follow-up to Lead messages `0102_025024_lead_954906.md` (03:08) and `msg_ff255a033cbd` (04:20) on `robot-gz-sim main @ 9c37dbc`.

## 1. Goals & Measured "Before" Baselines

| Subject | Measured "Before" (`9c37dbc`) | Real Hardware (Measured) | Fix & Acceptance Gate |
|---|---|---|---|
| **Smart-Cart STL-27L (`trolley_cart`, `cut_left_deg=24.0`, `upside_down=true`, `min_range_m=0.15`)** | `trolley_cart.urdf.xacro` sets `<fov_min_deg>-180.0</fov_min_deg>`, `<fov_max_deg>180.0</fov_max_deg>`, `<sweep_direction>-1</sweep_direction>`, so `SweptLidarPlugin` sets `angle_min_rad_ = +180.0 deg` (`device_deg(0) = 180.0 deg`). The shrouded rear (`-180..0 deg`) is swept first (`0..50 ms`) and the front view (`+2.8..+156 deg`) second (`50.8..93.3 ms`). Under `type: gazebo`, newest kept return (`+156 deg`) is **`6.7 ms`** before stamp (`oldest +2.8 deg` = `49.2 ms`) — **50 ms kinder than real image 448/452**. Under `gazebo_serial_bridge`, `SweepAssembler(0.0)` wraps mid-burst at `0 deg`, splicing the previous scan's `[0..180 deg]` with the current `[180..360 deg]`. | Real cart (`sensor_recording_20261231T064423Z`, image 448/452, `seam=0.0 deg`): newest kept return (`@155.8 deg`) **`57.31 ms`** (`p95 58.25 ms`), oldest (`@2.8 deg`) **`100.16 ms`**, callback lag `0.13 ms`. With `agent_drive` `feat/scan-turn-from-view-end-0102` (`seam = 180 - 24 + 20*360/2160 = 159.333 deg`): newest **`~0.8 ms`** (`+cb <= 4.5 ms`), oldest **`~43.7 ms`**. | 1. Add optional `<scan_start_device_deg>` (`[0, 360)`) to `SweptLidarPlugin` (and `RollingShutterLidarComposer` for `gpu_lidar`), omitted by default -> **0-byte URDF & scan parity** for default / `smart_cart_1231` / `lifter_rig_*` / `tb3_*`.<br>2. Set `lidar_0_turn_seam_deg: "0.0"` in `smart_cart_0102` ONLY (no new preset name), matching real 448/452 (`57 ± 3 ms`).<br>3. Add opt-in `--lidar-turn-seam <default\|device_zero\|view_end\|<deg>>` (`view_end` = `159.35 deg`, rounded up past `0.01 deg` STL-27L wire quantization so `GazeboStl27lWireEncoder`'s trailing placeholder at `deviceDeg(0)` immediately closes `SweepAssembler(159.333)` on the same turn).<br>4. Record active seam in launch log, `SweptLidarPlugin` boot log, and `run_meta_file`.<br>**Gate:** `agent_drive` driver callback newest-return age = `57 ± 3 ms` (`seam=0.0`) and `< 10 ms` (`view_end`), on **BOTH** `type: gazebo` AND `gazebo_serial_bridge`. |
| **Lifter TiM571 (`lifter_amr`, front & back) & TB3 TiM571 (`tb3_pi_tim571_so101`)** | `-45..+225 deg`, `811` beams, `15.0 Hz`, CCW `+1`, `cut=0`: active sweep `50.00 ms`, newest `0.0 ms` before stamp (`~1 ms` at callback), oldest `50.00 ms` (`~51 ms` at callback). | Real lifter (`20261230T063759Z`, `20261231T091027Z`): newest `0.43–0.44 ms` (`p95 0.69–0.78 ms`, `@225 deg`), oldest `50.42–50.43 ms` (`p95 50.68–50.78 ms`, `@-45 deg`). | Audit table only (already matches; no code change). |
| **TB3 LDS-01 (`tb3_pi_omx`, `tb3_pi_so101`)** | `-180..+180 deg`, `360` beams, `5.0 Hz`, CCW `+1`, `cut=0`: span `199.44 ms`, newest `0.0 ms` before stamp (`~1 ms` at callback), oldest `199.44 ms` (`~200.5 ms` at callback). | Real TB3 (`tb3_waffle_pi/20261221T065459Z`, `070127Z`): `360` beams, `4.98 Hz`, CW `-1 deg/beam` (`-1..0 deg`), newest `0.09–0.11 ms` (`p95 7.87–9.54 ms`), oldest `200.07–200.15 ms` (`p95 200.36–200.50 ms`). | Audit table only (ages match; sweep direction noted; no code change). |

## 2. Recursive CALL TREE

- **Down (what we edit):**
  1. `policy/include/gazebo_sim_policy/SweptLidarSignalDropout.h` (`evaluateBeamBearingBiasRad`): wrap `dev_deg` into `(-180, +180]` ONLY when `dev_deg < -180.0 || dev_deg > 180.0` before interpolating `beam_bearing_bias_knots` (0 change for unwrapped default angles in `[-180, 180]`).
  2. `plugins/swept_lidar/SweptLidarPlugin.h` & `SweptLidarPlugin.cpp`:
     - Parse optional `<scan_start_device_deg>` (`double` in `[0.0, 360.0)`).
     - When present and `full_circle_ && sweep_direction_ < 0`, set `angle_min_rad_` to `wrapPi(-scan_start_device_deg_)` (normalized `(-180, +180]`, `+0.0` for `0.0`).
     - Log `scan_start_device_deg` once in `Configure()` (zero per-tick logging).
  3. `ros2_ws/src/gazebo_sim_bridge/scripts/gpu_lidar_composer_util.py`, `gpu_lidar_swept_composer.py`, `gpu_lidar_composer_node.py`, `gpu_lidar_realism.py`:
     - Optional `scan_start_device_deg: Optional[float] = None` in `ComposerConfig` and CLI `--scan-start-device-deg`; identical `angle_min_rad` and bearing-bias knot wrap.
  4. `models/trolley_cart/trolley_cart.urdf.xacro`:
     - Add `<xacro:arg name="lidar_0_turn_seam_deg" default=""/>`; emit `<scan_start_device_deg>` inside `SweptLidarPlugin` ONLY when non-empty (0-byte URDF diff when empty).
  5. `ros2_ws/src/gazebo_sim_bridge/config/realism_presets.yaml`:
     - Add `lidar_0_turn_seam_deg: "0.0"` in `smart_cart_0102` (`robot_overrides.trolley_cart`) ONLY.
  6. `ros2_ws/src/gazebo_sim_bridge/launch/launch_lib/xacro_spawn.py`, `transport_nodes.py`, `sensor_nodes.py`, `ros2_standard_sim.launch.py`, `fleet_sim.launch.py`:
     - Add `resolve_lidar_turn_seam_deg()` helper supporting `default` / `device_zero` / `view_end` / finite float in `[0, 360)`, plus optional `lidar_cut_left_deg` / `lidar_cut_right_deg` (defaulting to `24.0` / `0.0` for `trolley_cart`).
     - Forward resolved `lidar_0_turn_seam_deg` to `trolley_cart.urdf.xacro` and `--scan-start-device-deg` to `gpu_lidar_composer_node.py`.
     - Emit explicit startup settings log `[gazebo_sim_launch] lidar_0_turn_seam=...`.
  7. `scripts/lib/args.sh`, `scripts/lib/docker_run.sh`, `scripts/lib/lifecycle.sh`:
     - Add CLI flags `--lidar-turn-seam <default|device_zero|view_end|<deg>>`, `--lidar-cut-left-deg <deg>`, `--lidar-cut-right-deg <deg>`, validated fail-closed.
     - Forward to launch args and write `lidar_turn_seam=...` and `realism=...` to `RUN_META_FILE`.
- **Out (downstream consumers — verified safe):**
  - `SweptLidarRaycaster`: `beam_cos[i]`, `beam_sin[i]` use `cos`/`sin` of `phys_bearing` (2π-periodic); `beamInsideSimView` uses `fmod(..., 360.0)`.
  - `applyTiltedFloorPlanePass` (`SweptLidarNoiseModel.h:920-925`): already wraps `dev_rad` into `[-π, +π)` via `std::fmod` before comparing against `floor_min_bearing_deg`/`floor_max_bearing_deg`.
  - `findNearestBeamForDeviceBearing` (`SweptLidarGhostModel.h:435-445`): already wraps `delta` modulo `2π`.
  - `buildSweptLaserScanMsg` & `buildSweptLidarWirePacketInto` (`SweptLidarRaycaster.cpp`): carry exact `angle_min_rad_` and `sweep_direction_ = -1` unchanged into `GZS1`.
  - `agent_drive` `GazeboLidarDriver::scanDataFromMessage` (UNMODIFIED): `clockwise_revolution` is true (`signed_step < 0 && 2160 * step == 2π`), wraps every `out.angles_rad[i]` via `std::remainder(..., 2*M_PI)` into `(-π, +π]` and sets `angle_min_rad`/`angle_max_rad` via `std::minmax_element`, so `MountCorrectedLidarDriver` and `cutScan` keep the exact same view `[2.8°, 156°]` while `pointTimeUs(scan, i)` reflects the exact shifted scan order!
  - `agent_drive` `GazeboStl27lWireEncoder::encodeTurn` (UNMODIFIED): encodes `deviceDeg(i) = (-dev_bearing(i)) mod 360` from `i = skip..2159` and appends trailing placeholder(s) at `deviceDeg(0) = scan_start_device_deg`. At `0.0°` (exact `0.00°`) and `159.35°` (wire `159.34°–159.35° > 159.3333°`), the trailing placeholder immediately triggers `SweepAssembler`'s wrap on the exact same turn!
- **In (callers / tests):**
  - `plugins/tests/test_swept_lidar_cache.cpp`, `plugins/tests/test_sensor_fidelity_upgrades.cpp`, `scripts/tests/test_ff_and_hw_fidelity_0102.py`, `scripts/tests/test_trolley_stl27l_occlusion.py`, `scripts/tests/test_smart_cart_1230.py`, `scripts/tests/test_realism_presets.py`, new `scripts/tests/test_stl27l_turn_seam_0102.py`.
- **Build:** C++ rebuild of `libSweptLidarPlugin.so` + policy tests + Docker image `ghcr.io/junbug331/gazebo_sim:<sha>`.
- **Not read / out of scope:** `agent_drive/*` (read-only), `lifter_amr.urdf.xacro` / `tb3_*.urdf.xacro` (untouched).

## 3. Threading, Locks & Runtime Safety
- `scan_start_device_deg_` is parsed ONCE in `SweptLidarPlugin::Configure()` before simulation stepping starts. Zero mutexes, zero heap allocations, zero I/O in `PostUpdate()`.
- `Reset()` leaves `angle_min_rad_` and precomputed `beam_cos`/`beam_sin` unchanged.
- Pause/stop/restart/fast-forward clock (`1×`/`2×`/`3×`): scan duration, `offsets_us_buf_`, and `scan_end_sim_ns` stamping follow the exact same `SweptLidarPlugin` timing loop.

## 4. Edge Cases & Failure Modes
1. **Wire hundredth-degree quantization at `159.3333°`:** `GazeboStl27lWireEncoder` rounds `159.3333°` DOWN to `159.33° < 159.3333°`, which would fail to wrap `SweepAssembler(159.3333°)` until the next turn (+100 ms!). Rounding `view_end` UP to `ceil(raw * 100)/100 + 0.01 = 159.35°` keeps even a `-0.01°` frame-fit tweak (`159.34°`) strictly past `159.3333°` while beam `2159` (`159.18°`) stays strictly before `159.3333°`.
2. **Small cuts (e.g. `cut_left = 2°`, `cut_right = 0°`):** `min(3.333°, 0.5 * 2°) = 1.0°` -> `raw_seam = 179.0°`, wire-safe `179.01°` stays strictly inside the `[178°, 180°]` blind arc.
3. **Zero cut (`cut_left = 0, cut_right = 0`) or full-360° cut (`>= 360°`):** `view_end` resolves cleanly to `0.0°` (matching `blindArc` returning empty -> `seamDeg = 0.0`).
4. **Non-360° or CCW scanners (TiM571, LDS-01):** `SweptLidarPlugin` ignores `<scan_start_device_deg>` unless `full_circle_ && sweep_direction_ < 0`; `trolley_cart.urdf.xacro` is the only model declaring `lidar_0_turn_seam_deg`.
5. **Invalid CLI / launch inputs:** `args.sh`, `xacro_spawn.py`, and `fleet_sim.launch.py` fail closed on non-finite, `< 0`, `>= 360`, or unknown strings.
6. **Untouched presets parity:** `standard`, `realistic`, `smart_cart_1230`, `smart_cart_1231`, `lifter_rig_1230`, `lifter_rig_1231`, `lifter_rig_0102`, `tb3_pi_so101` URDFs remain **0-byte identical** to `9c37dbc`.

## 5. Verified Proof Results (Measured Before Land on `jun-laptop`)

- **C++ & ROS 2 tests (inside Docker build):** 43/43 C++ `ctest` targets PASS (including `SweptLidarSharedCache.ScanStartDeviceDegShiftsTurnSeamAndBeamAges`), all `colcon test` + `gzs1_wire.py` golden frame checks PASS.
- **Python unit tests (inside container with `xacro`):** 30/30 PASS (`test_stl27l_turn_seam_0102`, `test_ff_and_hw_fidelity_0102`, `test_smart_cart_1230`, `test_trolley_stl27l_occlusion`, `test_realism_presets`, `test_module_boundaries`).
- **Zero-bind-mount 0-byte URDF parity vs `ghcr.io/junbug331/gazebo_sim:9c37dbc`:** 6/6 PASS (`lifter_amr/lifter_rig_1230`, `lifter_rig_1231`, `lifter_rig_0102`, `trolley_cart/smart_cart_1231`, `trolley_cart/standard`, `tb3_pi_so101/standard`).
- **Live E2E `agent_drive` C++ driver callback proof (`a111c36ba7 [feat/scan-turn-from-view-end-0102]` — real `GazeboLidarDriver`, `GazeboSerialDeviceBridge` PTY + `STL27LDriver`, `MountCorrectedLidarDriver`, `cutScan(24°, 0°)`, `r >= 0.15 m`, all `SIM_RUN_HEALTH: OK`):**

| Mode / Transport | Newest Kept Age at Callback `p50 / p95 / max` (ms) | Oldest Kept Age `p50 / p95` (ms) | Callback Lag `p50` (ms) | Gate / Real Reference |
|---|---:|---:|---:|---|
| Real Smart-Cart (`sensor_recording_20261231T064423Z`, image 448/452, `seam=0.0`) | `57.31 / 58.25 / 60.4` (`@155.8°`) | `100.16 / 101.00` (`@2.8°`) | `0.13` | Reference (`seam=0.0`) |
| Sim `trolley_cart/standard` (`default`, `180°`, `type: gazebo`) | `7.88 / 8.57 / 8.68` (`@155.8°`) | `50.01 / 51.00` (`@7.2°`) | `1.07` | Default unchanged (0-byte URDF parity) |
| Sim `trolley_cart/smart_cart_0102` (`seam=0.0`, `type: gazebo`) | **`58.96 / 59.95 / 60.72`** (`@155.8°`) | `101.14 / 102.66` (`@7.2°`) | `1.07` | **PASS** (`57 ± 3 ms`) |
| Sim `trolley_cart/smart_cart_0102` (`seam=0.0`, `gazebo_serial_bridge`) | **`57.99 / 58.69 / 59.22`** (`@155.8°`) | `100.15 / 101.39` (`@7.2°`) | `0.08` | **PASS** (`57 ± 3 ms`) |
| Sim `trolley_cart/smart_cart_0102` + `--lidar-turn-seam view_end` (`159.35°`, `type: gazebo`) | **`2.09 / 2.64 / 3.56`** (`@155.8°`) | `44.41 / 45.31` (`@7.2°`) | `1.15` | **PASS** (`< 10 ms`) |
| Sim `trolley_cart/smart_cart_0102` + `--lidar-turn-seam view_end` (`159.35°`, `gazebo_serial_bridge`) | **`1.05 / 1.15 / 1.18`** (`@155.9°`) | `43.28 / 43.95` (`@7.2°`) | `0.11` | **PASS** (`< 10 ms`) |

- **Lifter & TB3 Scan-Age Audit (Real Recordings vs Live `type: gazebo` Callback, No Code Change):**

| Robot / Scanner | Real Recording Newest / Oldest `p50` (ms) | Sim Callback Newest / Oldest `p50` (ms) | Notes |
|---|---:|---:|---|
| Lifter TiM571 `lidar0` (`lifter_rig_0102`, `15 Hz`, `811` beams, `[-45..225°]`) | `0.44 / 50.43` (`20261230T063759Z`, `20261231T091027Z`) | `1.38 / 52.41` (`cb_lag 1.38`, `@225° / @-45°`) | Matches within ~1–2 ms |
| Lifter TiM571 `lidar1` (`lifter_rig_0102`, `15 Hz`, `811` beams, `[-45..225°]`) | `0.43 / 50.42` (`20261230T063759Z`, `20261231T091027Z`) | `1.13 / 52.16` (`cb_lag 1.10`, `@225° / @-45°`) | Matches within ~0.7–1.7 ms |
| TB3 TiM571 (`tb3_pi_tim571_so101`, `15 Hz`, `811` beams, `[-45..225°]`) | No TB3 TiM571 recording on disk (same TiM571 sweep: `0.43 / 50.43`) | `1.86 / 52.92` (`cb_lag 1.86`, `@225° / @-45°`) | Matches TiM571 sweep |
| TB3 LDS-01 (`tb3_pi_so101`, `5 Hz`, `360` beams, `[-180..179°]`) | `0.09–0.11 / 200.07–200.15` (`tb3_waffle_pi/20261221T065459Z`, `070127Z`, CW `-1°` step, `@0° / @-1°`, no arm pedestal) | `12.07 / 190.69` (`cb_lag 1.43`, `@160° / @-160°`, CCW `+1°` step, `318/360` kept) | Sim sweeps CCW from `-180°` across the SO-ARM101 rear pedestal occlusion (`±160..180°`), shifting newest kept to `12 ms` and oldest to `191 ms`; real LDS-01 sweeps CW ending at `0°` forward (`0.1 / 200.1 ms`) |
