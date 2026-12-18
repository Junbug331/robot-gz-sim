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
| `<yield_robot_models>` | string (CSV) | auto-detect common robot models | Comma-separated robot model names (or `<name>_<suffix>` fleet instances); defaults include `lifter_amr`, `trolley_cart`, `moons`, `leadshine1`, `generic_diff_drive`, and sibling profiles |
| `<yield_stop_radius_m>` | double | `1.15` | Forward lookahead distance (m) ahead of robot OBB where deceleration begins |
| `<yield_detour_offset_m>` | double | `0.95` | Minimum lateral offset (m) from nominal path when stepping around a stationary robot |
| `<yield_robot_half_length_m>` | double | `0.68` | Half-length (m) of the tracked robot OBB (`1.36 m` lifter footprint) |
| `<yield_robot_half_width_m>` | double | `0.36` | Half-width (m) of the tracked robot OBB (`0.72 m` lifter footprint) |
| `<yield_wait_before_detour_s>` | double | `1.5` | Stationary wait time (s) before initiating lateral detour |
| `<yield_corridor_half_width_m>` | double | `0.0` | Optional lateral corridor clamp (m); `0.0` disables clamp. When neither side fits, the pedestrian stays safely stopped until the robot clears |
| `<yield_person_radius_m>` | double | `0.32` | Mover body envelope radius (m); covers humanoid torso, arms, and swinging leg reach (`0.307 m`) |
| `<trigger_robot_within_m>` | double | `0.0` | Optional proximity trigger radius (m); holds worker at waypoint 0 until a tracked robot enters this radius |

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
