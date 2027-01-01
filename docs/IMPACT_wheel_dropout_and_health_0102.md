# Impact Note: Zero Synthetic Wheel Dropouts in `smart_cart_0102` and `SIM_RUN_HEALTH` Wheel Silence VOID

**Date:** 2027-01-02  
**Branch / Base:** `feat/wheel-dropout-and-health-0102` off `robot-gz-sim main @ 9d16253`  
**Authorization:** Lead GO (`msg_197ddf3184b8`, confirmed after provenance check in `msg_22002b2a2ca4`).

---

## 1. Goal & Gate

1. **Zero synthetic wheel dropouts in `smart_cart_0102`:** `c9a0490` planted `wheel_dropout_rate_hz: "0.015"`, `wheel_dropout_min_s: "0.17"`, `wheel_dropout_max_s: "0.40"` in `smart_cart_1230` (later copied to `smart_cart_1231` and `smart_cart_0102`). Re-checking raw recordings confirmed zero CAN or active-drive wheel dropouts `> 100 ms` across 40 recordings (`5,761.5 s`); the 6 observed recorder pauses (`173–396 ms`) all occurred on drive release (`live -> coasting (idle)`) while CAN frames continued every `<= 52.5 ms`.
   - Set `wheel_dropout_rate_hz: "0.0"`, `wheel_dropout_min_s: "0.0"`, `wheel_dropout_max_s: "0.0"` in `smart_cart_0102` ONLY.
   - Keep `smart_cart_1230` and `smart_cart_1231` parameter values bit-for-bit unchanged for historical comparability, adding the ordered warning line in their comments:
     `"artificial IMU and wheel holes, seen on no real cart: not for a judgement on SLAM or a planner"`.
   - Keep explicit fault-injection launch/CLI switches (`wheel_dropout_rate_hz`, `wheel_dropout_min_s`, `wheel_dropout_max_s`, `imu_dropout_*`, `unplug_wheels`, `unplug_imu`) working unchanged.
2. **`SIM_RUN_HEALTH` wheel silence `VOID` (`> 0.10 s` outside startup warmup, beside IMU):**
   - Extend `SimRunHealthTracker` (`policy/include/gazebo_sim_policy/SimRunHealth.h`) and `GazeboSimLinkBridge::onGzWheelState` (`ros2_ws/src/gazebo_sim_bridge/src/ActuatorRelay.cpp`) to mirror the IMU silence rule (`max_wheel_gap_s = 0.10`, `expect_wheels` defaulting to `embed_imu_`, pause-safe, startup-warmup-exempt `stall_warmup_sim_s = 2.0 s`, trailing-silence detection, shutdown `freeze()`, formatted as `wheel_drop=%llu wheel_max_gap_s=%.3f`, reason `wheel_dropped`).
   - Drive release (`coasting (idle)`) does not stop `DiffDriveFidelityPlugin`'s 50 Hz `GZ_WHEEL_STATE` stream, so `SIM_RUN_HEALTH` never false-VOIDs on drive release.
3. **Verification gates (including the judge's three proofs):**
   - `20 / 20` dual-sim 1x drives on `smart_cart_0102` (`10` pairs: `5` concurrent + `5` staggered, seeds `42..61`, P-core slot pinning) with BOTH IMU AND wheel streams `< 30 ms` max gap, `0` seq drops, `SIM_RUN_HEALTH: OK imu_drop=0 wheel_drop=0`.
   - Live `SIM_RUN_HEALTH: VOID` proofs for `wheel_dropout_rate_hz:=0.25 0.17..0.30` (`reasons=wheel_dropped`), mid-run `unplug_wheels:=true` (`reasons=wheel_dropped`), and `imu_dropout` (`reasons=imu_dropped`).
   - `smart_cart_0102` STL-27L turn-seam check (`lidar_0_turn_seam_deg=0.0`): newest kept return `~57 ms` old, oldest `~100 ms` old at scan stamp.
   - All corridor/hall world SDF files byte-for-byte identical (SHA-256) to `cde3422`.
   - All 16 other presets and all 4 URDFs byte-for-byte identical to `9d16253` (and `cde3422` for unchanged presets/models).
   - `FF2x` + `--wait-for-unpause` regression proof (`SIM_RUN_HEALTH: OK imu_drop=0 wheel_drop=0`).

---

## 2. Recursive Call Tree

### 2.1 Files & Callers Touched (Down / Out / In / Build / Not Read)

- **Down (modified):**
  - `policy/include/gazebo_sim_policy/SimRunHealth.h`:
    - `SimRunHealthConfig`: add `max_wheel_gap_s = 0.10`, `expect_wheels = false`.
    - `SimRunHealthReport`: add `startup_max_wheel_gap_s`, `steady_max_wheel_gap_s`, `wheel_dropped_gaps`; format `wheel_drop=%llu wheel_max_gap_s=%.3f` (bump stack buffer `640 -> 768` bytes).
    - `SimRunHealthTracker`: add `onWheelSample(int64_t stamp_ns, int64_t recv_clock_ns)`; update `reset()`, `onPaused()`, `onClockTick()`, `evaluate()` (reason `"wheel_dropped"`).
  - `ros2_ws/src/gazebo_sim_bridge/src/GazeboSimLinkBridge.cpp`:
    - Constructor: `hcfg.expect_wheels = declare_parameter<bool>("expect_wheels", embed_imu_);` under `health_mtx_`.
  - `ros2_ws/src/gazebo_sim_bridge/src/ActuatorRelay.cpp`:
    - `GazeboSimLinkBridge::onGzWheelState()`: after releasing `wheel_pub_mtx_`, lock `health_mtx_` and call `run_health_.onWheelSample(recorded_stamp_ns, eff_recv_ns)` when a frame was transmitted.
  - `ros2_ws/src/gazebo_sim_bridge/config/realism_presets.yaml`:
    - `smart_cart_0102.robot_overrides.trolley_cart`: set `wheel_dropout_rate_hz`, `wheel_dropout_min_s`, `wheel_dropout_max_s` to `"0.0"`.
    - `smart_cart_1230` & `smart_cart_1231`: add ordered warning comment line only; zero value changes.
  - `plugins/tests/test_sim_run_health.cpp`: add wheel-silence GTests (clean wall/FF2x + pause + freeze, mid-run `> 0.10 s` VOID, startup warmup exemption, trailing silence, dead after unpause, `expect_wheels` never starts, combined IMU + wheel VOID).
  - `scripts/tests/test_ff_and_hw_fidelity_0102.py`: assert `smart_cart_0102` zeroes `wheel_dropout_*` while `smart_cart_1230`/`1231` keep `0.015/0.17/0.40` and carry the warning comment.
  - `README.md`: update `SIM_RUN_HEALTH` summary line to mention wheel silence `> 0.10 s` beside IMU.
- **In (callers of modified interfaces):**
  - `GazeboSimLinkBridge::onGzWheelState` <- `gz_node_->Subscribe(scoped("/gazebo_sim", "/wheel_state"), ...)` (Gazebo Transport subscriber thread, fed by `DiffDriveFidelityPlugin::publishWheelState` at 50–100 Hz across all 10 robot models: `trolley_cart` 50 Hz, `tb3_*` 50 Hz, `lifter_amr` 100 Hz, `generic_diff_drive` / `dual_lidar_amr` / `arm_amr` / `compact_amr_*` / `straddle_trolley_amr` 100 Hz).
  - `SimRunHealthTracker::onClockTick` / `onPaused` / `freeze` / `evaluate` <- `GazeboSimLinkBridge` (`onClock`, `publishSimClock`, `freezeRunHealth` in `main.cpp`, destructor) and `plugins/tests/test_sim_run_health.cpp`.
  - `SIM_RUN_HEALTH:` log consumers <- `scripts/lib/lifecycle.sh` (matches `'SIM_RUN_HEALTH:'`), `scripts/tests/test_lifecycle_health_shutdown.py` (matches `'SIM_RUN_HEALTH: OK'`), `plugins/tests/test_sim_run_health.cpp` (matches `SIM_RUN_HEALTH: OK `, `VOID `, `imu_drop=0/1 `). Existing tokens remain intact; `wheel_drop=` and `wheel_max_gap_s=` are appended as key=value tokens.
  - `realism_presets.yaml` <- `scripts/lib/realism_presets.py`, `ros2_ws/src/gazebo_sim_bridge/launch/launch_lib/sensor_nodes.py`, `launch_lib/transport_nodes.py`, `fleet_sim.launch.py`.
- **Out (dependencies called by modified code):**
  - `SimRunHealthTracker` is header-only pure C++17 (`<algorithm>`, `<cmath>`, `<cstdint>`, `<cstdio>`, `<string>`), zero heap allocation on hot path (`onWheelSample`, `onClockTick`, `onPaused`).
  - `ActuatorRelay.cpp` calls `wheel_forwarder_.forwardInto(...)`, `zmq_send(..., ZMQ_DONTWAIT)`, `steadyNowNs()`, `run_health_.onWheelSample(...)`.
- **Build targets affected:**
  - Standalone CMake tests (`test_sim_run_health` and full `ctest`), ROS 2 `colcon build` / `colcon test` (`gazebo_sim_bridge`), Python unit tests (`scripts/tests/test_ff_and_hw_fidelity_0102.py`, `test_wave2_realism_1230.py`, `test_smart_cart_1230.py`, `test_stl27l_turn_seam_0102.py`, `test_lifecycle_health_shutdown.py`).
- **Not read / untouched:**
  - `agent_drive` repo (never edited), `DiffDriveFidelityPlugin` C++ logic (wheel dropout model & CLI switches untouched), `worlds/` SDF files (untouched), all URDF/xacro models (untouched), `:latest` (`ec46357`), `:cde3422`, and `:9d16253` Docker tags.

---

## 3. Concurrency, Locks & Edge-Case Analysis

- **Threads & locks:**
  - `onGzWheelState` runs on the Gazebo Transport callback thread. It acquires `wheel_pub_mtx_` to format and `zmq_send(..., ZMQ_DONTWAIT)` the frame, then **releases `wheel_pub_mtx_`** before acquiring `health_mtx_` for the O(1) non-blocking `run_health_.onWheelSample(...)` update. No two mutexes are ever held simultaneously, eliminating any lock-ordering cycle with `onClock` (`clock_pub_mtx_` -> release -> `health_mtx_`), `handleImuSample` (`imu_pub_mtx_` -> release -> `health_mtx_`), or `~GazeboSimLinkBridge()`.
  - Nothing slow or blocking (no I/O, no waits, no calls into other modules, no heap allocation) occurs while holding `wheel_pub_mtx_` or `health_mtx_`.
- **Pause / resume (`--wait-for-unpause`, lockstep, mid-run pause):**
  - `onPaused()` commits any pre-existing `wheel_silent_tail_`, sets `paused_since_last_wheel_ = true` and `reset_wheel_stamp_after_pause_ = true`.
  - On the first advancing `/clock` tick after pause, `onClockTick()` re-anchors `last_wheel_recv_ns_` to current sim/wall clock and clears `paused_since_last_wheel_`, so a long pause never causes a false `wheel_dropped` VOID while a wheel stream that died during pause IS caught after `0.10 s` of unpaused runtime.
  - On the first sample after resume, `dt_stamp_s` is suppressed via `reset_wheel_stamp_after_pause_` so wall-clock mode does not flag the pause duration between monotonic stamps.
- **Startup warmup (`stall_warmup_sim_s = 2.0 s`):**
  - Gaps before `rel_sim_s >= 2.0 s` update `startup_max_wheel_gap_s_` only and do not VOID.
- **Shutdown teardown (`freezeRunHealth()`):**
  - `main.cpp` calls `bridge->freezeRunHealth()` on `SIGINT`/`SIGTERM` before destroying Gazebo/nodes, so teardown order cannot create false trailing wheel silence.
- **Missing or old data / `unplug_wheels` / first-sample ordering:**
  - In `use_sim_time_clock_`, if `raw.sim_ns > 0` arrives before `/clock` sets `latest_sim_ns_`, `eff_recv_ns` falls back to `recorded_stamp_ns` (always `> 0`).
  - If `unplug_wheels_` is asserted mid-run, `onGzWheelState` returns early before recording, and `onClockTick` catches trailing silence `> 0.10 s` via `wheel_silent_tail_`.
  - If `expect_wheels` is `true` and zero wheel samples ever arrive past `2.0 + 0.10 = 2.10 s` sim span, `evaluate()` flags `wheel_dropped`.
  - Unit tests instantiating `GazeboSimLinkBridge` without a wheel publisher keep `embed_imu = false` -> `expect_wheels = false`, so they do not false-VOID.
- **What could break that worked before, and the tests that prove it did not:**
  - Any robot with `wheel_state_rate_hz < 10 Hz` would false-VOID: verified all 10 models in `models/*/*.urdf.xacro` publish wheel state at `50 Hz` (`20 ms`) or `100 Hz` (`10 ms`), `>= 5x` faster than the `100 ms` threshold.
  - Existing `smart_cart_1230` / `smart_cart_1231` tests (`test_wave2_realism_1230.py`, `test_smart_cart_1230.py`) expect `0.015 / 0.17 / 0.40` unchanged: verified by running full Python test suite + 16-preset parity check.
  - Existing `SIM_RUN_HEALTH` parsers/tests: verified by `ctest` (`test_sim_run_health`), `colcon test` (`test_transport_and_timing`), `test_lifecycle_health_shutdown.py`, `FF2x` + `--wait-for-unpause` live run, and 20 dual-sim 1x drives.

---

## 4. Measured Verification Results

Verified on `jun-laptop` inside the built release image (`BUILD_TESTS=ON`):

- **C++ & ROS 2 unit tests:** `43 / 43` standalone C++ `ctest` targets PASS (including all new `SimRunHealthTest.*` wheel-silence and combined IMU+wheel tests); `4 / 4` ROS 2 `colcon test` suites (`44` tests) PASS.
- **Python & `xacro` tests (inside built container):** `6 / 6` test suites PASS (`test_ff_and_hw_fidelity_0102`, `test_wave2_realism_1230`, `test_smart_cart_1230`, `test_stl27l_turn_seam_0102`, `test_lifecycle_health_shutdown`, `test_realism_presets`).
- **Preset, URDF & hall-world parity:**
  - `16 / 16` non-`smart_cart_0102` presets bit-for-bit identical in parsed YAML values to `9d16253` (including `smart_cart_1230` and `smart_cart_1231` keeping `0.025`/`0.015` dropouts with the ordered warning comment added).
  - `4 / 4` URDFs (`trolley_cart/standard`, `trolley_cart/smart_cart_1231`, `lifter_amr/lifter_rig_0102`, `tb3_pi_so101/tb3_lds01_0102`) 0-byte identical to `9d16253`.
  - All 4 corridor/hall world SDF files SHA-256 byte-for-byte identical to `cde3422`.
- **STL-27L scan-turn age proof (`smart_cart_0102`, `seam=0.0`, `n=25` scans):**
  - `stamp_newest_p50 = 57.78 ms`, `stamp_oldest_p50 = 99.98 ms`; host callback `cb_newest_p50 = 58.59 ms`, `cb_oldest_p50 = 100.78 ms` (`cb_lag_p50 = 0.78 ms`); `SIM_RUN_HEALTH: OK imu_drop=0 wheel_drop=0`.
- **Live `SIM_RUN_HEALTH: VOID` proofs (`3 / 3` PASS):**
  - Explicit wheel-dropout override (`wheel_dropout_rate_hz:=0.40 0.18..0.32`): `SIM_RUN_HEALTH: VOID ... imu_drop=0 wheel_drop=4 wheel_max_gap_s=0.320 ... reasons=wheel_dropped`.
  - Mid-run `sensor_switch.py unplug wheels`: `SIM_RUN_HEALTH: VOID ... imu_drop=0 wheel_drop=1 wheel_max_gap_s=4.996 ... reasons=wheel_dropped`.
  - Combined explicit IMU + wheel dropout overrides (`0.45 Hz 0.18..0.28 s` each): `SIM_RUN_HEALTH: VOID ... imu_drop=3 imu_max_gap_s=0.293 wheel_drop=4 wheel_max_gap_s=0.300 ... reasons=imu_dropped,wheel_dropped`.
- **`FF2x` + `--wait-for-unpause` regression proof:**
  - Held paused `3.0 s`, unpaused via `GZST_OP_UNPAUSE=4`, ran `12.21 s` sim time -> `SIM_RUN_HEALTH: OK target_rtf=2.00 achieved_rtf=2.000 sim_span_s=12.21 steady_stall_s=0.001 clk_back=0 sensor_back=0 lidar_drop=0 imu_drop=0 imu_max_gap_s=0.013 wheel_drop=0 wheel_max_gap_s=0.020`.
- **`20 / 20` dual-sim 1x drives (`10` pairs: `5` concurrent + `5` staggered, seeds `42..61`, P-core slot isolation `0-7` / `8-15`):**
  - Host TCP IMU (`26570`/`26670`): `37,969` samples, `0` seq drops, worst gap **`14.38 ms`** (`12.69..14.38 ms`, `< 30 ms` gate).
  - Host TCP wheel state (`26550`/`26650`): `17,880` samples, `0` seq drops, worst gap **`21.09 ms`** (`20.46..21.09 ms`, `< 100 ms` VOID rule).
  - `SIM_RUN_HEALTH`: **`20 / 20 OK`**, `achieved_rtf = 1.000` on every drive, `lidar_drop = 0`, `imu_drop = 0` (`imu_max_gap_s = 0.013..0.014 s`), `wheel_drop = 0` (`wheel_max_gap_s = 0.020..0.022 s`).
