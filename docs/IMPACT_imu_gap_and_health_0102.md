# Impact Analysis — Simulated IMU Holes Cure & `SIM_RUN_HEALTH` IMU Silence Gate (2027-01-02)

## 1. Root Cause at the Source (with Station-by-Station Timestamps)

- **Symptom (Lead 2027-01-02 06:55, `sublead_slam/imu_gap_0102/PAGE.md`):**
  In SURGE's 1× dual-simulator Gazebo drives (`9c37dbc` / `cde3422`, `realism=smart_cart_0102`), IMU samples went silent for `0.2–0.3 s` in `128 / 206` drives (`62.1%`, `p90 = 203 ms`, worst `304 ms`; real Smart-Cart across 42 logs 12-27..12-31 / 51,716 running scans: `0` mid-drive holes `> 20 ms`, only 1 of `20 ms`). In `back3_pair_s42_on_PKZkfy` (`sim_seed=42`), a `216 ms` hole during an `0.8 rad/s` left turn caused SLAM to double-count the turn (+5..8 deg) and end `39.5 cm` off node.
- **Survey of all 209 SURGE drives (`ready_0102/kit/sim/runs/*`, `1,392` five-second `GazeboIMU` windows):**
  - `233 / 1,392` windows had `arrival_gap_max_ms` in `[150, 310] ms`; **`0` windows in `[30, 150) ms`**; **`0` windows `> 310 ms`**.
  - All `1,159` non-dropout windows had `p50 = 13.10 ms`, `p95 = 14.41 ms`, `p99 = 15.53 ms`, **`max = 17.51 ms`**.
  - All `SIM_RUN_HEALTH` lines showed `steady_stall_s <= 0.006 s`, `achieved_rtf = 0.995..0.999`, `lidar_drop = 0`, `clk_back = 0`.
  - Paired seed-42 runs already on disk (`p01_pair_s42`, `p01_today_s42`, `p10_wrong_s42`): `standard` (`dropout=0`) max 5 s IMU gap `10.9–13.5 ms` vs `smart_cart_0102` (`dropout=0.025 Hz, 0.15..0.27 s`) `208.9–274.5 ms`.
- **Root Cause #1 (Source of the IMU holes):**
  Commit `c9a0490` (2026-12-30) added synthetic Poisson IMU dropouts (`imu_dropout_rate_hz: "0.025"`, `imu_dropout_min_s: "0.15"`, `imu_dropout_max_s: "0.27"`) to `smart_cart_1230`, which was copied into `smart_cart_1231` and `smart_cart_0102` (`ros2_ws/src/gazebo_sim_bridge/config/realism_presets.yaml:1834-1836`). `ImuNoiseDelayNode::processRawImuSample()` (`ros2_ws/src/gazebo_sim_bridge/src/ImuNoiseDelayNode.cpp:427`) evaluates `sporadic_dropout_.stepDt(dt_s)` with `seed = noise_seed ^ 0x49445250` (`3415988654 ^ 0x49445250` for `sim_seed=42`) and returns early (`silenced = true`) before `TimedReleaseQueue`, dropping 19–28 consecutive samples (`0.15–0.27 s` + 1–2 sample periods = `0.16–0.30 s`) at mean arrival interval `40 s` (`1 - exp(-1) = 63.2%` of 40 s drives vs `128 / 206 = 62.1%`).
- **Measured 4-Station Trace of Hole #2 on Unmodified `ghcr.io/junbug331/gazebo_sim:cde3422` (`trolley_cart`, `smart_cart_0102`, `sim_seed=42`, `noise_seed=3415988654`):**
  - **Station 1 — Gazebo `Imu` sensor plugin (`/imu/raw`, `106.21 Hz`):** `1,666` raw samples, **`0` gaps `> 50 ms`**. Across the hole (`sim 12.1930..12.4100 s`, `mono 225303.705420..225303.922016 s`), Gazebo emitted all 22 intermediate raw samples `S1[1289..1310]` steadily every `8.59–10.20 ms` (`dt_sim = 9.0..10.0 ms`).
  - **Station 2 — `ImuNoiseDelayNode` (`/gazebo_sim/imu`, after `SporadicDropoutModel` + `TimedReleaseQueue`):** Dropped all 22 samples `S1[1289..1310]` (`S2[1261]` `stamp=225303.705198s`, `mono=225303.718363s` -> `S2[1262]` `stamp=225303.921777s`, `mono=225303.934082s`, **`dt_stamp = 216.58 ms`, `dt_mono = 215.72 ms`**). Exact same 3 deterministic holes at `idx = 481 (272.74 ms)`, `1262 (216.58 ms)`, `1524 (207.21 ms)` matching `back3_pair_s42_on_PKZkfy/web.log` (`gyro_in = 480, 1261, 1523`: `271.4 ms`, `216.3 ms`, `208.8 ms`).
  - **Station 3 — `GazeboSimLinkBridge` ZMQ PUB (`tcp://127.0.0.1:26570` inside container):** Forwarded `seq=1262` (`mono=225303.717657s`) -> **`seq=1263`** (`mono=225303.933438s`, **`dt_mono = 215.78 ms`, `dt_stamp = 216.58 ms`**) with **contiguous sequence numbers** (0 bridge/ZMQ drops).
  - **Station 4 — `tcp_uds_relay.py` + `agent_drive` `GazeboIMU` (`back3_pair_s42_on_PKZkfy/web.log`):** `dropped_frames=0` (same contiguous `seq`), `arrival_gap_max_ms=216.308 ms`, `stamp_gap_max_ms=209.291 ms`, `re-anchor 2` at `21:36:46.373` (`19` samples lost).
- **Root Cause #2 (Why `SIM_RUN_HEALTH` passed it):**
  `policy/include/gazebo_sim_policy/SimRunHealth.h` tracks clock jumps, wall stalls, LiDAR scan drops, and late camera/depth frames, but has **no IMU silence check**, and `GazeboSimLinkBridge::handleImuSample()` (`SensorRelay.cpp:458`) never calls `run_health_`. Thus unmodified `cde3422` printed `SIM_RUN_HEALTH: OK ... steady_stall_s=0.002 lidar_drop=0` despite three `> 200 ms` IMU holes.

## 2. Minimal Change & Call Tree

| File | Change |
|---|---|
| `ros2_ws/src/gazebo_sim_bridge/config/realism_presets.yaml` | In `smart_cart_0102.robot_overrides.trolley_cart`, set `imu_dropout_rate_hz: "0.0"`, `imu_dropout_min_s: "0.0"`, `imu_dropout_max_s: "0.0"` with provenance note. Leave `standard`, `realistic`, `ideal`, `high`, `smart_cart_1230`, `smart_cart_1231`, `lifter_rig_*`, `tb3_*` byte-identical. Keep opt-in CLI/launch `imu_dropout_*` args intact. |
| `policy/include/gazebo_sim_policy/SimRunHealth.h` | Add `max_imu_gap_s = 0.10`, `expect_imu = false`, `startup_max_imu_gap_s`, `steady_max_imu_gap_s`, `imu_dropped_gaps`, `freeze()`, `onImuSample(stamp_ns, recv_clock_ns)`, trailing silence tracking in `onClockTick`/`evaluate`, pause-safe reset in `onPaused`/`onClockTick`, reason `"imu_dropped"`, and `imu_drop=<N> imu_max_gap_s=<S>` in `formatLine()`. |
| `ros2_ws/src/gazebo_sim_bridge/include/gazebo_sim_bridge/GazeboSimLinkBridge.h` | Declare `void freezeRunHealth();`. |
| `ros2_ws/src/gazebo_sim_bridge/src/GazeboSimLinkBridge.cpp` | Set `hcfg.expect_imu = declare_parameter<bool>("expect_imu", embed_imu_);`; implement `freezeRunHealth()` acquiring `health_mtx_` and calling `run_health_.freeze()`. |
| `ros2_ws/src/gazebo_sim_bridge/src/SensorRelay.cpp` | In `handleImuSample()`, record `(recorded_stamp_ns, eff_imu_recv_ns)` into `run_health_.onImuSample(...)` under `health_mtx_` **after** releasing `imu_pub_mtx_`. |
| `ros2_ws/src/gazebo_sim_bridge/src/gazebo_sim_link_bridge_main.cpp` | Call `bridge->freezeRunHealth();` right after `executor.spin()` returns, before tearing down `imu_node`, eliminating any shutdown-order trailing-silence race. |
| `plugins/tests/test_sim_run_health.cpp` | Add unit tests for clean 1×/2× IMU, mid-run `> 0.1 s` hole `VOID`, startup warmup exemption, pause/unpause handling, trailing silence `VOID`, post-unpause dead IMU `VOID`, `freeze()`, and `expect_imu` never-starts `VOID`. |
| `scripts/tests/test_ff_and_hw_fidelity_0102.py` | Update `smart_cart_0102` vs `smart_cart_1231` parity test to assert `imu_dropout_rate_hz/min_s/max_s == "0.0"` on `smart_cart_0102` while `smart_cart_1231` stays untouched. |
| `README.md` | Note IMU silence `> 0.10 s` in the `SIM_RUN_HEALTH` summary bullet. |

### Call Tree
- **Down:** `GazeboSimLinkBridge::handleImuSample` -> `SimRunHealthTracker::onImuSample` (O(1) arithmetic, no I/O, no heap alloc); `GazeboSimLinkBridge::onGzClock` -> `SimRunHealthTracker::onClockTick`; `GazeboSimLinkBridge::runClockSyncLoop` -> `SimRunHealthTracker::onPaused`; `GazeboSimLinkBridge::~GazeboSimLinkBridge` -> `SimRunHealthTracker::evaluate` -> `formatLine`.
- **Out:** `SIM_RUN_HEALTH: OK|VOID ...` log line parsed by `gz_kit.py` (`startswith("SIM_RUN_HEALTH: OK")`), `scripts/lib/lifecycle.sh`, `test_lifecycle_health_shutdown.py`, `test_sim_run_health.cpp`. Prefix and existing keys unchanged; new fields `imu_drop=` and `imu_max_gap_s=` added after `lidar_drop=`.
- **In:** `ImuNoiseDelayNode` (`onDirectImu` via `TimedReleaseQueue` or `SimTimedReleaseQueue` worker/clock thread; `onRosImu` via `imu_cb_group_`), Gazebo `/clock` thread (`onGzClock`), `clock_sync_thread_` (`onPaused`), main thread (`freezeRunHealth`, destructor).
- **Build:** `gazebo_sim_policy` (header-only), `test_sim_run_health` (plugins GTest), `gazebo_sim_bridge` (`colcon build`), Python unittest suite (`test_ff_and_hw_fidelity_0102.py`, `test_wave2_realism_1230.py`, `test_smart_cart_1230.py`, `test_stl27l_turn_seam_0102.py`, `test_tb3_lds01_0102.py`).
- **Not read / untouched:** `agent_drive` (never modified), `wheel_dropout_rate_hz` (flagged separately to Lead, not silently altered), `smart_cart_1230`/`1231`/`standard`/`realistic`/`lifter_rig_*`/`tb3_*` presets, `:latest` (`ec46357`) and `:cde3422` tags.

## 3. Threading, Locks, and Edge-Case Matrix

| Condition | Behaviour |
|---|---|
| **Threads & Locks** | `handleImuSample` releases `imu_pub_mtx_` BEFORE acquiring `health_mtx_`; never holds two mutexes simultaneously. `health_mtx_` only guards O(1) scalar updates (`< 50 ns`, zero I/O, zero waits, zero callbacks). |
| **Pause / Unpause (`--wait-for-unpause`, lockstep `Pause`)** | `onPaused()` promotes any already-detected unpaused trailing silence, then sets `paused_since_last_imu_ = true` and `reset_imu_stamp_after_pause_ = true`. Paused wall time never triggers `imu_dropped`. On the first advancing `onClockTick` after unpause, `last_imu_recv_ns_` re-anchors to unpause time so an IMU that fails to resume after unpause IS caught within `0.10 s`. |
| **Startup (`rel_sim_s < stall_warmup_sim_s = 2.0 s`)** | Gaps during Ogre2 frame-1 shader compilation (`0.11–0.90 s` at `sim_t ~ 0.05 s`) are recorded in `startup_max_imu_gap_s_` only and do NOT trigger `VOID`. |
| **Stop / Shutdown (`SIGINT`)** | `gazebo_sim_link_bridge_main.cpp` calls `bridge->freezeRunHealth()` immediately after `executor.spin()` exits and BEFORE `imu_node.reset()`, preventing post-SIGINT teardown order from causing a false trailing silence. |
| **Missing / Dead-from-boot / Trailing silence** | If IMU stops mid-run and never sends another sample, `onClockTick` detects `trail_s > 0.10 s` and marks `imu_silent_tail_ = true` -> `VOID reasons=imu_dropped`. If `expect_imu=true` (all `embed_imu=true` single-robot and GZS1 runs) and zero IMU samples arrive past `stall_warmup_sim_s + max_imu_gap_s` (`2.10 s`), `evaluate()` marks `VOID reasons=imu_dropped`. Unit tests with `expect_imu=false` and no IMU stay `OK`. |
| **Clock Rewind / Backward Stamp** | `stamp_ns < last_imu_stamp_ns_` increments `backward_sensor_stamps_` (`VOID reasons=backward_sensor`). |
| **Fast-Forward (`2×` / `3×` / lockstep)** | `sim_clock_mode == true` measures both `stamp_ns` and `recv_clock_ns` in simulated time (`sim_ns`), immune to fast/slow wall execution while catching any `> 0.10 s` sim-time IMU hole. |
| **Two callers at once** | `onGzClock`, `handleImuSample`, `onPaused`, `freezeRunHealth`, and `evaluate` serialize cleanly on `health_mtx_`. |

## 4. Verification Results (`jun-laptop`, `e0744f9` -> final release SHA)

1. **Unit & Parity Tests:**
   - C++ plugins & policy `ctest`: **`43/43` PASS** (`Test #38: test_sim_run_health` PASS including all 4 new IMU silence suites).
   - ROS 2 `gazebo_sim_bridge` `colcon test`: **`4/4` PASS**.
   - Python + `xacro` suite inside built container (`test_ff_and_hw_fidelity_0102.py`, `test_wave2_realism_1230.py`, `test_smart_cart_1230.py`, `test_stl27l_turn_seam_0102.py`, `test_lifecycle_health_shutdown.py`): **`25/25` PASS**.
   - URDF 0-byte parity vs `fb6d2cc`: **`4/4` identical** (`trolley_cart`, `lifter_amr`, `tb3_pi_omx`, `tb3_pi_tim571_so101`).
   - Realism presets parity vs `fb6d2cc`: **`16/16` other presets 100% identical**; `smart_cart_0102` changed ONLY `imu_dropout_rate_hz`, `imu_dropout_min_s`, `imu_dropout_max_s` -> `"0.0"`.
2. **Live `SIM_RUN_HEALTH: VOID` Proofs (IMU silent `> 0.1 s` outside startup):**
   - **1A (explicit `imu_dropout_rate_hz:=0.25 0.15..0.25 s`):** `SIM_RUN_HEALTH: VOID target_rtf=1.00 achieved_rtf=1.000 sim_span_s=9.11 steady_stall_s=0.002 startup_stall_s=0.082 clk_back=0 sensor_back=0 lidar_drop=0 imu_drop=1 imu_max_gap_s=0.254 late_cam=0 late_depth=0 reasons=imu_dropped`.
   - **1B (mid-run `unplug_imu:=true` trailing silence):** `SIM_RUN_HEALTH: VOID target_rtf=1.00 achieved_rtf=0.981 sim_span_s=4.09 steady_stall_s=0.001 startup_stall_s=0.100 clk_back=0 sensor_back=0 lidar_drop=0 imu_drop=1 imu_max_gap_s=1.347 late_cam=0 late_depth=0 reasons=imu_dropped`.
   - **1C (legacy `smart_cart_1231`, `seed=42`):** `SIM_RUN_HEALTH: VOID target_rtf=1.00 achieved_rtf=1.000 sim_span_s=11.11 steady_stall_s=0.002 startup_stall_s=0.111 clk_back=0 sensor_back=0 lidar_drop=0 imu_drop=1 imu_max_gap_s=0.273 late_cam=0 late_depth=0 reasons=imu_dropped`.
3. **Live 20-Drive Dual-Simulator 1× Proof (`jun-laptop`, `trolley_cart`, `smart_cart_0102`, `kumkang_2f_20261210_demo_glare_corridor.sdf`, `--cpuset-cpus 0-7` / `8-15`, seeds `42..61`, 5 concurrent-start pairs + 5 staggered mid-drive cold-boot pairs, measured on host TCP `26570`/`26670` through `tcp_uds_relay.py`):**
   - **`20 / 20` PASS** (`44,207` total IMU samples, **`0` seq drops**).
   - Host arrival gap after 2 s warmup: `p50 = 9.39–9.45 ms`, `p99 = 11.93–12.28 ms`, **`max = 12.78–13.72 ms`** (`<< 30.0 ms`).
   - Capture stamp gap: **`max = 10.33–11.16 ms`**.
   - Bridge `SIM_RUN_HEALTH`: **`20 / 20 OK`**, `achieved_rtf = 1.000` on all 20 drives, `steady_stall_s = 0.001–0.002 s`, `lidar_drop = 0`, **`imu_drop = 0`**, **`imu_max_gap_s = 0.013–0.014 s`**.
   - Unpinned hybrid-CPU observation (i9-14900HX without `--cpuset-cpus`): 10/10 concurrent-start drives stayed `12.98–13.58 ms`; 5/5 slot-1 staggered drives stayed `12.71–13.72 ms`; 1 of 5 unpinned slot-0 staggered-boot drives briefly touched `31.03 ms` (`0` dropped samples, `1,061` raw == `1,061` out, physics bounced onto E-cores during slot-1 cold boot). With real pool `--cpuset-cpus` pinning, all 5 staggered-boot slot-0 drives stayed `12.87–13.49 ms`.
4. **Live Fast-Forward 2× + `--wait-for-unpause` Regression Proof:**
   - Held paused `3.0 s`, unpaused via `GZST_OP_UNPAUSE`, ran `11.89 s` sim time -> `SIM_RUN_HEALTH: OK target_rtf=2.00 achieved_rtf=2.000 sim_span_s=11.89 steady_stall_s=0.001 startup_stall_s=0.002 clk_back=0 sensor_back=0 lidar_drop=0 imu_drop=0 imu_max_gap_s=0.013 late_cam=0 late_depth=0`.
