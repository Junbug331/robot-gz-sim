# Impact Analysis & Design Note — KumKang 2F Glass Specular LiDAR Reflection, 2026-12-31 `camera_0` Intrinsics, and Standing-Person Hallway Variant

Date: 2026-12-31  
Repo: `robot-gz-sim` (base `main @ 2663667`)  
Target: Opt-in hardware-fidelity additions motivated by independent analysis of the 2026-12-31 Smart-Cart KumKang 2F SURGE Sequential recordings (`063642Z` vision_only, `064154Z` lidar_only, `064423Z` lidar_plus_vision + `full_20261231_0636_0648.log.gz`, 156,342 unobstructed STL-27L glass rays).

---

## 1. Exact Scope of Changes (Minimal, Opt-In, Default Bit-Identical)

1. **Opt-in glass-pane specular LiDAR reflection (`SweptLidarPlugin` + `gazebo_sim_policy`):**
   - **Physics law (pure scalar per-scan specular stretch around the glass normal, moving with the robot; fit on `064154Z`, validated on hold-outs `063642Z` and `064423Z`, and verified against SURGE's `s30_runs.py` stretch metrics):**
     For any ray hitting a static `glass_pane` / `lidar_transparent` collider at range `r_glass` nearer than the nearest opaque hit (or when no opaque hit exists), with broad-face incidence angle `theta = acos(|cos_inc|)` from the glass plane normal:
     - `log_S(r, theta) = 2 * ln(R0 / r) - 0.5 * (theta / sigma_rad)^2`
     - Reflected iff `log_S(r, theta) >= log_thresh_scan`, where `log_thresh_scan` is ONE slowly varying scalar per scan (`AR(1)` over robot translation/rotation `rho_t = 0.98 * exp(-(ds/0.60 + dth/0.30))`, stationary std `threshold_std`). No per-beam ripple or per-beam Bernoulli draw — every reflecting scan produces ONE solid contiguous specular stretch centered on the normal (`solidity = 1.000`) that slides 1-to-1 with the cart!
     - Outside the specular cone (`log_S < log_thresh_scan`), a fraction `thru_dropout` produces no echo (`0.0` / inf, specular bounce away from receiver) and `1 - thru_dropout` passes through to behind-glass walls/furniture.
     - Default `R0 = 0.0` (disabled; zero extra raycasts, zero RNG draws, 100% bit-identical to `2663667`).
     - Real STL-27L KumKang 2F measured parameters (`064154Z` FIT): `R0 = 1.30 m`, `sigma = 17.0 deg`, `threshold_std = 0.20`, `thru_dropout = 0.80`, `peak_intensity = 185.0`.
     - **Stretch-level validation (`s30_runs.py` exact definition, FIT `064154Z` trips 11–12 = 177 scans / all 5 trips = 446 scans, and both unseen hold-outs):**
       - FIT 177 scans (`trips 11,12`): real `126` single-run, `w_deg=19.2°`, `sol=1.000`, `ret=115`, `hit=30.4%`, `beh=4.7%`, `shift=0.063/0.071`, `>15cm=0.0%` vs model `123` single-run, `w_deg=22.5°`, `sol=1.000`, `ret=135`, `hit=30.1%`, `beh=4.5%`, `shift=0.067/0.068`, `>15cm=0.0%` (real's 25 two-run scans are 1° aluminum mullions every 1.02 m).
       - FIT all 446 scans (`trips 11–15`): real `w_deg=24.4°`, `ret=146`, `sol=1.000`, `hit=35.0%`, `beh=4.2%`, `>15cm=0.0%` vs model `w_deg=24.0°`, `ret=144`, `sol=1.000`, `hit=32.8%`, `beh=4.2%`, `>15cm=0.0%`.
       - HOLDOUT 1 (`063642Z`, 755 scans): real `w_deg=21.8°`, `ret=131`, `sol=1.000`, `hit=32.8%`, `beh=4.8%` vs model `w_deg=21.8°`, `ret=131`, `sol=1.000`, `hit=34.2%`, `beh=4.1%`.
       - HOLDOUT 2 (`064423Z`, 708 scans): real `w_deg=15.6°`, `ret=94`, `sol=1.000`, `hit=28.9%`, `beh=5.9%` vs model `w_deg=21.9°`, `ret=132`, `sol=1.000`, `hit=33.0%`, `beh=4.0%`.
   - **Opt-in preset:** New opt-in preset `smart_cart_1231` in `realism_presets.yaml` (inherits `smart_cart_1230` + adds the 5 scalar glass specular params + `camera_0_clip_near_m: "0.25"` + real `063642Z`-measured `camera_0` IR params `bg_gain=0.06, coaxial_led=0.8, glare_bloom=0.15` + measured `cmd_delay_s: "0.055"`, `effective_wheelbase_scale: "1.058"`). Existing presets (`ideal`, `realistic`, `standard`, `harsh`, `smart_cart_1230`) stay **100% untouched**.
2. **Opt-in `camera_0` lens intrinsics & near-clip override (`camera_0_fx/fy/cx/cy/k1/k2`, `camera_0_clip_near_m`):**
   - `trolley_cart.urdf.xacro` declares optional args `camera_0_fx`, `camera_0_fy`, `camera_0_cx`, `camera_0_cy`, `camera_0_k1`, `camera_0_k2`, and `camera_0_clip_near_m` defaulting to exact current hardcoded values (`1355.851630`, `1357.700469`, `1015.200457`, `563.307101`, `-0.417129`, `0.144704`, `0.05`) — zero URDF change when unset.
   - `camera_0_clip_near_m = 0.25` (opt-in in `smart_cart_1231`, strictly below `agent_drive`'s `min_z = 0.30 m`) prevents cart body mesh self-occlusion (`camera_module.stl`, `front_pod_bezel.stl`, `lidar_shroud.stl` sit at `z_cam = 0.051..0.110 m`, blocking rows `v=329..1099`!) when a real `Vis2Robot` mount shifts `camera_0` along its optical axis to `(0.328, 0.061, 0.092)`.
   - `transport_nodes.py`, `model_loader.py`, `xacro_spawn.py` validate & forward non-empty values identically to `camera_0_mount_xyz` / `camera_0_mount_rpy`.
   - `stage_robot_profile.extract_sim_mount_launch_args(...)` extracts `camera_0_fx..k2` from `camera0_calibration.json` when `camera_0_fx` is declared in xacro and `lens.model == "standard"`, closing the 28.6 px / 12.8 px (`~31 px`) mismatch with the 2026-12-31T06:17 `camera0_calibration.json` on `agent_drive main`.
3. **Additive KumKang 2F corridor replay worlds (`kumkang_2f_20261210_demo_glare_corridor.sdf` and `kumkang_2f_20261210_demo_glare_person.sdf`):**
   - Leaves `kumkang_2f_20261210.sdf` and `kumkang_2f_20261210_demo_glare.sdf` **100% untouched** (zero impact on `test_pcd_to_gazebo_world.py`).
   - Keeps ALL 1,513 visuals intact while pruning ONLY overhead (`z_min >= 0.49 m`) and unreachable-room static `<collision>` boxes invisible to all 360° 25 m LiDAR rays from the corridor `[-1.2..0.5] x [2.5..16.5]` (`1,055 -> 181/185` static DART colliders, restoring RTF from `0.485` VOID to `>= 1.0x` `SIM_RUN_HEALTH: OK`), adds the 2 missing real corridor ceiling markers `#51` & `#58`, and (in `_person.sdf`) places `standing_person_hall` at `(-0.31, 10.79)`.

---

## 2. Recursive CALL TREE (Down, Out, In, Build, Not Read)

### Down (callees touched / added)
- `policy/include/gazebo_sim_policy/SweptLidarTiming.h`:
  - `SweptLidarNoiseConfig` struct: add 6 validated `glass_specular_*` fields (default `glass_specular_r0_m = 0.0`).
  - `SweptLidarNoiseConfig::validate(...)`: finite & range checks for all 6 new fields.
  - Add `kLidarGlassSpecularSeedSalt` next to `kLidarShortEchoSeedSalt` / `kLidarRotorJitterSeedSalt` (verify where salts are defined — check `SensorSeeds.h` or `SweptLidarPlugin.h`).
- `policy/include/gazebo_sim_policy/SweptLidarNoiseModel.h`:
  - `GlassSpecularDecision` enum (`PassThrough`, `Reflect`, `Drop`), `GlassSpecularResult`, `GlassSpecularState` (`log_thresh_beam`, `initialized`, `reset()`).
  - `stepGlassSpecularField(cfg, num_beams, state, rng, linear_speed_mps, angular_speed_radps, dt_s)` — no-op and zero RNG draws when `glass_specular_r0_m <= 0.0`.
  - `evaluateGlassSpecularHit(cfg, range_m, cos_incidence, beam_log_thresh, u01_draw)` — pure deterministic math, unit-tested directly against real 2D `(r, theta)` fit & holdout tables.
- `plugins/swept_lidar/SweptLidarWorldCache.{h,cpp}`:
  - `SweptWorldSnapshot`: add `std::shared_ptr<const std::vector<RayCollider>> static_glass_colliders`.
  - `SharedWorldCache`: add `static_glass_colliders`; populated in `rebuildStaticAndDynamicTopology(...)` ONLY inside the existing `if (isLidarTransparentCollisionName(full_name))` branch for static owners (`static_cols`, `static_grid`, `static_names`, `dynamic_*` stay 100% unchanged).
- `plugins/swept_lidar/SweptLidarRaycaster.{h,cpp}`:
  - `SweptLidarRaycaster`: add `glass_colliders_scratch_` (cleared in `reset()`, Z-band populated in `prepareSliceColliders(...)` ONLY when `cfg_.noise_cfg.glass_specular_r0_m > 0.0`).
  - `castSlice(...)`: optional pointer args `const std::vector<float> *glass_log_thresh_beam = nullptr`, `std::mt19937 *glass_rng = nullptr`; ONLY entered when `cfg_.noise_cfg.glass_specular_r0_m > 0.0 && !glass_colliders_scratch_.empty()`.
  - `parseSweptLidarNoiseFromSdf(...)`: parse 6 optional `<glass_specular_*>` SDF elements with clamps.
- `plugins/swept_lidar/SweptLidarPlugin.{h,cpp}`:
  - Member `glass_rng_` (seeded via `deriveSensorSeed(noise_seed_, kLidarGlassSpecularSeedSalt)`) and `glass_specular_state_`, both reset in `resetState()`.
  - At revolution start (`next_slice_idx_ == 0u`, ONLY when `noise_cfg_.glass_specular_r0_m > 0.0`): call `stepGlassSpecularField(...)`.
  - Pass `&glass_specular_state_.log_thresh_beam` and `&glass_rng_` into `raycaster_.castSlice(...)`.

### Out (launch / URDF / profile / world wiring)
- `models/trolley_cart/trolley_cart.urdf.xacro`:
  - 6 optional `lidar_glass_specular_*` xacro args (default `0.0` for `r0_m`) forwarded to `<plugin filename="libSweptLidarPlugin.so">`.
  - 6 optional `camera_0_fx/fy/cx/cy/k1/k2` xacro args (defaulting to exact current constants) forwarded to `xacro:fisheye_camera name="camera_0"`.
- `ros2_ws/src/gazebo_sim_bridge/launch/launch_lib/{transport_nodes.py,model_loader.py,xacro_spawn.py}`:
  - Declare, validate, and forward `lidar_glass_specular_*` and `camera_0_{fx,fy,cx,cy,k1,k2}` when non-empty.
- `ros2_ws/src/gazebo_sim_bridge/config/realism_presets.yaml`:
  - Add opt-in preset `smart_cart_1231` (leaves `smart_cart_1230` and `realistic` untouched).
- `adapters/agent_drive/scripts/stage_robot_profile.py`:
  - In `extract_sim_mount_launch_args(...)`, extract `camera_0_{fx,fy,cx,cy,k1,k2}` from `camera0_calibration.json` ONLY when `camera_0_fx` is declared in `<robot>.urdf.xacro` and `lens.model == "standard"`.
- `worlds/real_sites/kumkang_2f_20261210_demo_glare_person.sdf` (new additive file).

### In (every caller of changed interfaces)
- `acquireSweptWorldSnapshot(...)`: called ONLY by `SweptLidarPlugin::PostUpdate(...)` (`plugins/swept_lidar/SweptLidarPlugin.cpp:587`) and `plugins/tests/test_swept_lidar_world_cache.cpp` (check all struct aggregate initializations — `SweptWorldSnapshot` uses designated/default member initializers or positional return in `SweptLidarWorldCache.cpp:425`).
- `SweptLidarRaycaster::castSlice(...)`: called ONLY by `SweptLidarPlugin::PostUpdate(...)` (`SweptLidarPlugin.cpp:601`). Default nullptr trailing args keep all callers source-compatible.
- `extract_sim_mount_launch_args(...)`: called ONLY by `adapters/agent_drive/scripts/lib/staging.sh:552`, `run_kumkang_surge_drive.py`, and `adapters/agent_drive/scripts/tests/test_stage_robot_profile.py` (check and update/extend test!).
- `isLidarTransparentCollisionName(...)`: called ONLY by `SweptLidarWorldCache.cpp:191` and unit tests (`plugins/tests/test_swept_lidar_noise_model.cpp` or `test_glass_lidar.cpp`). Its behavior is UNCHANGED.

### Build & Tests
- C++ CMake targets in `plugins/` & `policy/`: `gazebo_sim_policy`, `SweptLidarPlugin`, plus new CTest `test_glass_specular_model` (added in `plugins/tests/CMakeLists.txt`).
- ROS 2 / Python tests: `pytest` on `ros2_ws/src/gazebo_sim_bridge/test/` + `test_stage_robot_profile.py` + `test_pcd_to_gazebo_world.py`.
- Full Docker image build (`ghcr.io/junbug331/gazebo_sim:<new_sha>`) + 5/5 robot (6/6 LiDAR) byte-for-byte parity check vs `2663667` + live KumKang 2F AFTER drives vs BEFORE baseline.

### Not Read / Out of Scope
- `gpu_lidar` backend (`gpu_lidar_swept_composer.py`): `trolley_cart` uses `swept` backend by default; `gpu_lidar` is untouched.
- `agent_drive` repo: NEVER edited.
- Existing worlds `kumkang_2f_20261210.sdf`, `kumkang_2f_20261210_demo_glare.sdf`, and existing presets `realistic`, `standard`, `smart_cart_1230`: untouched.

---

## 3. Threads, Locks, Edge Cases, and Failure Modes

- **Threads & Locks:**
  - `SharedWorldCache::mutex` in `SweptLidarWorldCache.cpp` is held ONLY during topology rebuild (same single `ecm.Each` loop as today, adding ~21 tiny `RayCollider` structs to `static_glass_cols`, zero I/O, zero allocations on steady-state ticks).
  - `SweptLidarRaycaster::prepareSliceColliders` and `castSlice`, plus `stepGlassSpecularField`, execute strictly on the Gazebo `PostUpdate` thread with ZERO new locks and ZERO disk/network I/O.
  - `ghost_log_mutex_` and `fault_mutex_` are untouched.
- **Pause, Stop, Restart, Reset:**
  - Pause: `PostUpdate` skips slice casting while paused (`_info.paused`), so `glass_specular_state_` and `glass_rng_` do not advance while paused.
  - Reset (`onResetMessage` -> `resetState()`): `glass_rng_` re-seeds deterministically from `noise_seed_`, `glass_specular_state_.reset()` clears AR(1) state, `raycaster_.reset()` clears `glass_colliders_scratch_`, ensuring identical replay after reset.
- **Missing / Old / Degenerate Data:**
  - World with zero `glass_pane` colliders: `static_glass_colliders` is empty -> `glass_colliders_scratch_` is empty -> `castSlice` skips glass raycasting completely.
  - `cos_incidence <= 0` or `r_glass <= 0` or `NaN`: `evaluateGlassSpecularHit` returns `PassThrough` safely (no `log(0)` or `acos` NaN).
  - Missing `lens` block or non-`standard` `lens.model` in `camera0_calibration.json`: `stage_robot_profile.py` emits no `camera_0_fx..k2` args, falling back to URDF defaults safely.
- **What Could Break That Worked Before & Proof Test:**
  1. Default RNG sequence shift on any untouched robot/preset -> **Proof:** 5/5 robot (6/6 LiDAR) byte-for-byte scan parity check vs `2663667` (`smart_cart_1230`, `realistic`, `lifter_rig_1230`, `lifter_rig_1231`, `tb3_pi_tim571_so101`, `tb3_pi_omx`).
  2. `test_stage_robot_profile.py` asserting exact launch arg list for `extract_sim_mount_launch_args` -> **Proof:** run `test_stage_robot_profile.py` locally inside container and inspect assertions before landing.
  3. Glass collider blocking `generate_world_map.py` static map export -> **Proof:** `generate_world_map.py` is untouched and skips `glass_pane`, verified by `test_pcd_to_gazebo_world.py`.
  4. Glass returns appearing even at `r > 2 m` or steep angle `> 35 deg` (acting like an opaque wall, violating Lead's ask #2) -> **Proof:** CTest `test_glass_specular_model` verifies exact 2D `(r, theta)` rates (`>90%` at `0.8 m / 10 deg`, `<5%` at `1.5 m / 15 deg`, `0%` at `40 deg`) and spatial beam coherence `>= 92%`.
