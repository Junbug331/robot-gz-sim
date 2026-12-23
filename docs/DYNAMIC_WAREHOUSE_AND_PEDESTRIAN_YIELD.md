# Dynamic Pedestrian Yielding & Challenging Warehouse World

## 1. Opt-In Pedestrian Yield, Detour & Step-Out (`WalkingPersonPlugin`)

`WalkingPersonPlugin` (`libWalkingPersonPlugin.so`) and its pure C++17 policy header
`policy/include/gazebo_sim_policy/WalkingPersonTrajectory.h` support opt-in reactive
obstacle yielding, lateral detouring, path rejoin, and proximity step-out triggers.

Default behavior (`<yield_enabled>false</yield_enabled>`, `<trigger_robot_within_m>0.0</trigger_robot_within_m>`)
is bit-identical to the deterministic fixed-schedule trajectory so all existing pinned
worlds remain unchanged.

### SDF Parameters

| Tag | Type | Default | Meaning |
|---|---|---|---|
| `<yield_enabled>` | bool | `false` | Enables reactive yield, stop, detour, and path rejoin around tracked robots |
| `<stop_on_robot_ahead>` | bool | `false` | Pure stop-and-wait rule: stops on the person's walking line when any robot's true Gazebo collision body stands within `<stop_ahead_distance_m>` ahead (no detouring), waits, and resumes when clear. Uses live ECM collision primitives (not robot config) for any robot model; defaults `<publish_truth>` to `true` and writes `yield_state` (`"waiting"` / `"nominal"`) and `waiting_for_robot` into `person_truth` and `ground_truth.people[]` |
| `<stop_ahead_distance_m>` | double | `0.40` | Surface-to-surface stop clearance (m) ahead along the person's walking line when `<stop_on_robot_ahead>` is `true` |
| `<stop_release_hysteresis_m>` | double | `0.05` | Extra clearance margin (m) beyond `<stop_ahead_distance_m>` before resuming after stopping |
| `<yield_robot_models>` | string (CSV) | auto-detect common robot models | Comma-separated robot model names (or `<name>_<suffix>` fleet instances); defaults include `lifter_amr`, `trolley_cart`, `moons`, `leadshine1`, `generic_diff_drive`, and sibling profiles |
| `<yield_stop_radius_m>` | double | `1.15` | Forward lookahead distance (m) ahead of robot OBB where deceleration begins |
| `<yield_detour_offset_m>` | double | `0.95` | Minimum lateral offset (m) from nominal path when stepping around a stationary robot |
| `<yield_robot_half_length_m>` | double | `0.68` | Half-length (m) of the tracked robot OBB (`1.36 m` lifter footprint) |
| `<yield_robot_half_width_m>` | double | `0.36` | Half-width (m) of the tracked robot OBB (`0.72 m` lifter footprint) |
| `<yield_wait_before_detour_s>` | double | `1.5` | Stationary wait time (s) before initiating lateral detour |
| `<yield_corridor_half_width_m>` | double | `0.0` | Optional lateral corridor clamp (m); `0.0` disables clamp. When neither side fits, the pedestrian stays safely stopped until the robot clears |
| `<yield_person_radius_m>` | double | `0.32` | Mover body envelope radius (m); covers humanoid torso, arms, and swinging leg reach (`0.307 m`) |
| `<trigger_robot_within_m>` | double | `0.0` | Optional proximity trigger radius (m); holds worker at waypoint 0 until a tracked robot enters this radius |
| `<trigger_robot_model>` | string (CSV) | empty (any tracked robot) | Optional robot model name filter (e.g. `trolley_cart`, `lifter_amr`) restricting which robot can fire the start trigger |
| `<trigger_distance_m>` | double | `0.0` | Optional distance threshold (m) from the triggering robot's true `(x, y)` to `<trigger_point_xy>` or `<trigger_line_xy>`; `0.0` = OFF (legacy timed start unchanged). Evaluated at 1 ms physics rate while waiting so first-step spread stays `<= 0.03 m`. Logs `first_step_distance_m` into the simulator log and `person_truth` JSON |
| `<trigger_point_xy>` | `x y` (m) | unset | World 2D point `(x, y)` used with `<trigger_distance_m>` (mutually exclusive with `<trigger_line_xy>`) |
| `<trigger_line_xy>` | `x1 y1 x2 y2` (m) | unset | World 2D line `(x1, y1)-(x2, y2)` used with `<trigger_distance_m>` (mutually exclusive with `<trigger_point_xy>`) |
| `<trigger_line_is_segment>` | bool | `false` | When `false`, distance is perpendicular distance to the infinite line through `(x1, y1)-(x2, y2)`; when `true`, distance is to the finite segment |
| `<trigger_robot_min_x_m>` / `<trigger_robot_max_x_m>` | double | `-inf` / `+inf` | Optional world-X gate on the tracked robot's position before latching motion |
| `<trigger_robot_min_y_m>` / `<trigger_robot_max_y_m>` | double | `-inf` / `+inf` | Optional world-Y gate on the tracked robot's position before latching motion |
| `<trigger_robot_min_abs_yaw_rate_rad_s>` | double | `0.0` | Optional minimum `|wz|` (rad/s) gate so passers can trigger during an active robot turn (`E9`) |
| `<trigger_robot_max_speed_mps>` | double | `0.0` | Optional maximum robot linear speed gate (m/s) |
| `<trigger_hold_s>` | double | `0.0` | Continuous duration (s) the trigger condition must hold before latching |
| `<corner_radius_m>` | double | `0.0` | Opt-in C1 circular-arc corner fillet radius (m, e.g. `0.8-1.0 m`) with continuous tangent body yaw (zero turn-on-the-spot) |
| `<accel_mps2>` / `<decel_mps2>` | double | `0.0` | Opt-in smooth trapezoidal start/stop and speed-transition acceleration/deceleration ramps (m/s²); `0.0` keeps legacy step speed |
| `<turn_180_duration_s>` | double | `0.0` | Opt-in human-time in-place turn duration (s) for a 180° reversal (proportional for smaller angles; e.g. `2.1` s per PMC5088107/PMC5820648); slows to 0 before turning and steps legs round |
| `<actor_bend_anim>` / `<actor_crouch_anim>` | string | empty | Optional actor animation names (`bend`, `crouch`, 1.0 s clips generated by `generate_human_actors.py`) synchronized with `<waypoint>` posture tokens (`x y yaw dwell_s speed bend\|crouch [transition_s]`) and physical torso/leg/arm poses |
| `<publish_body_clearance>` | bool | `true` | Publishes 50 Hz exact 2D signed distance (`clearance_{trunk,legs,arms,min}_m`, negative = horizontal overlap) from the tracked robot's true body to each person's trunk, legs, and arms in `person_truth` and `ground_truth.people[]` |
| `<actor_nominal_walk_speed_mps>` | double | `1.20` | Nominal ground speed (m/s) of `walk.dae` (`1.30 m / 1.0833 s`); scales animation playback rate by `speed_mps / nominal` to eliminate foot sliding across `0.8-1.8+ m/s` (`0.0` = legacy `1.0x`) |

### Render-Tick Truth, Exact Sim-Clock Sync & Diverse Human Actors
- `WalkingPersonPlugin` locks non-reactive scheduled trajectories directly to Gazebo's `info.simTime` clock (`resolveWalkingPersonSimTimeSec`) and forces a fresh `PreUpdate` evaluation whenever `PostUpdate` truth is due (`shouldRunWalkingPersonPreUpdate`), eliminating startup clock offsets and truth-tick staleness so physical pose, 3D `<actor>` pose, and `/gazebo_sim/person_truth` `sim_time_ns` match on the exact same 1 ms tick.
- `WalkingPersonPlugin` publishes `/gazebo_sim/person_truth` in `PostUpdate` (after Gazebo's `Actor` system updates `WorldPose` from `TrajectoryPose`), carrying `actor_render_sim_time_ns` and post-step `actor_world_{x,y,z,yaw}` (also forwarded into `GZ_GROUND_TRUTH.people[]`).
- Six diverse offline human actor models live under `models/` (generated by `scripts/generators/generate_human_actors.py`, leaving `human_actor` and `human_actor_bystander` untouched): `human_actor_worker_hivis` (`1.76 m`, high-vis reflective vest), `human_actor_worker_blue` (`1.72 m`), `human_actor_worker_slate` (`1.84 m`, E7 similar-clothes pair with `worker_blue`), `human_actor_worker_olive` (`1.63 m`), and `human_actor_uniform_a` (`1.74 m`) / `human_actor_uniform_b` (`1.82 m`, broader build, E7 same-uniform non-twin pair).
- **Smart-Cart realistic worker-follow worlds (`scripts/generators/worker_follow_realistic_scenes.py`):** 21 worlds (`F1-F4`, `S2`, `S2post`, `S3`, `E1turn`, `E8`, `E1`, `E2`, `E6`, `E7` similar+uniform, `E9`, `S6`, `E10` right, `E11` offset/center, `E12` 5s/10s), leaving all 6 stock baseline worlds byte-identical.
- **SURGE-ESV D1 crossing worlds (`scripts/generators/d1_crossing_scenes_gen.py`):** 5 worlds on the exact shared `worker_follow` static SLAM map shell (`d1_crossing_a_stop_resume`, `d1_crossing_b_enter_turn_sweep`, `d1_crossing_c_rear_blind_pause`, `d1_crossing_d_two_people`, `d1_crossing_e_wall_pause`), plus `--start-delay-s`, `--pause-s`, `--walk-speed-mps`, and `--use-3d-actor` CLI overrides for sweeps without XML hand-edits.

### Verification
- `plugins/tests/test_walking_person_yield.cpp` (`test_walking_person_yield`):
  - `DisabledYieldIsBitIdenticalToLegacySample`
  - `StopsWaitsDetoursAndRejoinsAroundStationaryLifterRobot`
  - `ReturnLapExactD3GeometryNeverOverlapsStationaryRobotDeck`
  - `ProximityStepOutTriggerHoldsBehindRackUntilRobotEntersRadius`
  - `HandlesNanMissingRobotPauseResetCorridorClampAndMultiRobot`
  - `MultiRobotStaggeredCorridorKeepsPositiveClearanceFromAllRobots`

---

## 2. Challenging Dynamic Warehouse (`worlds/warehouse/warehouse_challenging_dynamic.sdf`)

Generated deterministically by `scripts/generators/generate_challenging_warehouse_v2.py` and verified by
`scripts/tests/test_challenging_warehouse_v2.py`.

| ID | Feature | Gazebo Source | Status | Scope |
|---|---|---|---|---|
| W-CHAL-1 | Dense selective racking (`9` rack blocks), narrow shelving aisles, and tight blind T-intersection (`X = 11.5 m`) | `scripts/generators/generate_challenging_warehouse_v2.py` (`RACK_BLOCKS`), primitive-only `<box>`/`<cylinder>` collisions | INTENDED — synthetic challenging warehouse passing `check_world_primitives.py` | GENERIC |
| W-CHAL-2 | Cluttered rolltainer pickup bay (`rolltainer_0` `real_rack` + neighbor cage + stacked pallets + stray boxes + bollards + `movable_dark_rubber_bumper_obstacle`) | `generate_challenging_warehouse_v2.py` (`WORLD_T_ROLLTAINER0`, `FLOOR_CLUTTER_BOXES`, `BAY_BOLLARDS_XY`), addresses uncluttered bay gap (`A-CART-2`); all movable floor props carry `DEFAULT_MOVABLE_KEYWORDS` so static 2D/3D PCD maps include only walls, columns, and fixed racking | INTENDED — realistic bay distractors and low-remission rear bumper clear of the `>= 2.4 m` long-side approach lane, excluded from static maps | GENERIC |
| W-CHAL-3 | Three yielding/detouring workers (`worker_crossing_aisle`, `worker_return_corridor`, `worker_blind_stepout` with `<trigger_robot_within_m>6.50</trigger_robot_within_m>`) and dynamic `motorized_pallet_jack_1` | `WalkingPersonPlugin` (`<yield_enabled>true</yield_enabled>`), articulated visual+collision links synced with physics | INTENDED — zero penetration around stationary robots (`GZ-WALKING-PERSON-YIELD-1217`), excluded from static maps | GENERIC |
| W-CHAL-4 | 3D SLAM ceiling slab and `2 cm` retro-reflective ceiling blobs (`z = 3.85 m`, `seed = 20261217`) | `ceiling_blobs_lib.py` (`warehouse_ceiling`, `warehouse_ceiling_blobs`), verified via `generate_world_map.py --out-3d-pcd` | SAME physical `2 cm` sticker geometry & sparse Poisson distribution as sibling warehouse worlds | GENERIC |
