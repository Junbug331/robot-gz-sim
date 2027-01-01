# Recursive Impact Analysis — KumKang 2F Sub-Cell Wall Surface Fitting & Lifter Real Rolltainer Turning Inertia (2027-01-02)

Follow-up to Lead review `msg_dc175796ebc3` on `robot-gz-sim main @ 9575cc4`.

## 1. Goals & Measured "Before" Baselines

| Item | Problem & Measured "Before" (`9575cc4`) | Root Cause in Source | Minimal Fix & "After" Gate |
|---|---|---|---|
| **Item 2 (FIRST): KumKang 2F SLAM `9.7 cm` offset** | Hardware-mode `agent_drive_web_live` (`d46a89cf23`, `smart_cart_0102`) in `kumkang_2f_20261210_demo_glare_corridor.sdf` gave raw SLAM error **`9.79 cm` (p50) / `12.97 cm` (p95)** at 1× (`dx = -9.03 ± 1.15 cm`, `dy = +3.00 ± 2.63 cm`) and `9.92 / 13.29 cm` at 2×. Mean-subtracted residual is already **`2.11 / 5.40 cm`** (1×) and `1.53 / 5.14 cm` (2×) — matching real cart `2 / 5 cm`. Direct raycast of SDF vs `20261210-kumkang-2f_2d.pcd` at `z = 0.135 m` shows **no rigid map shift**: instead, BOTH corridor walls bulge inward into free space by **`+4.0..+8.7 cm`** (left) and **`-6.0..-7.8 cm`** (right), narrowing the `2.35 m` hall by **`15.2 cm`** (and triggering SURGE `NARROW_CORRIDORS` warnings). | `scripts/generators/pcd_to_gazebo_world_gen.py` (`reconstruct_multiheight_boxes()` / `_rect_to_world_box()`) quantizes walls onto a `0.10 m` voxel grid (`cell_m = 0.10`) and emits full `[x0, x1] × [y0, y1]` cell bounds. When a straight wall sits `0.5–1.5 cm` inside a grid cell boundary, filling the full `10 cm` cell pushes the wall `8.5–9.5 cm` into empty corridor air. Because the right side (`y = 7..14.5 m`) is open lobby/glass, SLAM aligns against the `+8.7 cm`-bulged left wall (`dx ≈ -9.0 cm`). | Add sub-cell surface-face trimming in `reconstruct_multiheight_boxes()` (`subcell_trim: bool = True`, `--no-subcell-trim` CLI opt-out): trim every box face bordering free space directly to the median (`p50`) of the real 3D points in its boundary strip (using LiDAR-band points `pm_lidar` for floor-anchored tiers), keeping occupied-neighbor faces flush (zero corner gaps) and thickness `>= 0.030 m`. Regenerate KumKang 2F SDFs (`kumkang_2f_20261210`, `_demo_glare`, `_demo_glare_corridor`, `_demo_glare_person`). **Gate:** left/right corridor wall errors `< 1.5 cm`; `test_pcd_to_gazebo_world.py` + thin-wall accuracy test PASS; live 1× KumKang 2F raw SLAM error `<= 3.5 cm` (p50) / `<= 6.5 cm` (p95). |
| **Item 1: Lifter loaded pure-turn inertia (`lifter_rig_0102`)** | `lifter_rig_0102` at `9575cc4` (`max_brake_torque_nm=1.75`, `payload_mass_kg=80.0`): empty straight `0.517` (real FIT `0.522`), empty turn `0.762` (real FIT `0.760`), loaded straight `0.348` (real HOLDOUT `0.333`), **loaded pure turn `0.623` vs real `0.470 rad/s²`**. Lift-height-grounded audit across all 23 real lifter recordings (`can2` ORGO `0x587` lift height `8387–8398 pulses = 69.9–70.0 mm`) found a **second real loaded holdout recording (`sensor_recording_20261229T110333Z`, lift `69.9 mm`)** giving **`0.482 rad/s²`** (`coast = 22.17 deg`, `w0 = 0.617 rad/s`); combined strict pure turns across both holdout recordings (`20261218T072346Z` n=9 + `20261229T110333Z` n=1): `p10 = 0.368, p50 = 0.506, p90 = 0.552 rad/s²`. | `models/lifter_amr/lifter_amr.urdf.xacro:389-391` hardcodes `payload_link` as a tiny `0.70 × 0.50 × 0.40 m` box (`I_zz(80 kg) = 4.93 kg·m²`), only ~1/3 of the real narrow divider-rack rolltainer's yaw inertia (`DEFAULT_REAL_RACK` in `models/lifter_amr/rig_params.py`: `0.600 × 1.400 × 0.900 m` wheel-span/bay footprint -> `I_zz(80 kg) = 15.47 kg·m²`, or `1.860 × 0.600 m` frame -> `15.11 kg·m²` empty at `45 kg`). | Wire opt-in xacro args `payload_length_m` (`0.70`), `payload_width_m` (`0.50`), `payload_height_m` (`0.40`) on `lifter_amr.urdf.xacro` (forwarded via `transport_nodes.py`, `xacro_spawn.py`, `ros2_standard_sim.launch.py`, positive finite validation `(0, 5.0]`). Set `payload_length_m: "0.600"`, `payload_width_m: "1.400"`, `payload_height_m: "0.900"` (directly `frame_wid_m × length_nom_m × headboard_h_m` from `rig_params.py:DEFAULT_REAL_RACK`, long-side carry orientation) in opt-in **`lifter_rig_0102` ONLY**, keeping `max_brake_torque_nm: "1.75"` UNCHANGED (no fitted brake!). **Gate:** live Gazebo loaded pure turn `0.45–0.51 rad/s²` with `payload_mass_kg=80.0`, empty/straight rows unchanged; ALSO verify physical lifted `rolltainer_0` on the deck pads live (zero pad slip, physical turning deceleration measured). |
| **Item 3: Depth camera (`camera` + analytic depth) 2× promotion proof** | `9575cc4` proved `DepthRelay` sim-clock stamping & standalone depth/camera probes, not yet a paired 1×/2× whole `agent_drive_web_live` drive. | No code changes required beyond verifying end-to-end 1× vs 2× paired hardware-mode drives. | Run paired 1× vs 2× complete hardware-mode `agent_drive_web_live` drives on `lifter_amr` (`lifter_rig_0102`, `--enable-depth`) in BOTH rendered GPU depth and `--depth-mode analytic`. **Gate:** identical navigation verdict, matching SLAM pose error, `SIM_CLOCK_TRACE` tracking, `SIM_RUN_HEALTH: OK`. Report to Lead for `modes.json` promotion decision (we do NOT edit `agent_drive`). |

## 2. Recursive CALL TREE

### A. Sub-cell wall surface fitting (`scripts/generators/pcd_to_gazebo_world_gen.py`)
- **Down (what we edit / helpers called):**
  - `reconstruct_multiheight_boxes()` in `scripts/generators/pcd_to_gazebo_world_gen.py`:
    - New optional keyword arguments `subcell_trim: bool = True`, `min_box_thick_m: float = 0.030`, `floor_observed: np.ndarray | None = None`, `floor_meta: tuple[float, float, float, float, float] | None = None` (all defaulted so existing callers passing positional/old kwargs stay 100% compatible).
    - New pure helper `_trim_rect_bounds_subcell(...)` that computes exact `(u_lo, u_hi, v_lo, v_hi)` for each emitted `(x0, x1, y0, y1)` rectangle using pre-indexed per-cell point arrays (vectorized `np.argsort` + `np.searchsorted` on cell index `iv * w_grid + iu`, `O(N log N)` once across the cloud -> `< 1 s` on 9.8M points!).
    - Updated `_rect_to_world_box()` to accept optional pre-trimmed `(u_lo, u_hi, v_lo, v_hi)` while preserving identical signature/behavior when omitted.
    - `build_world_from_pcd()` forwards `subcell_trim`, `floor_observed=floor_obs`, `floor_meta=floor_meta` into `reconstruct_multiheight_boxes()` and records `"subcell_trim": bool(subcell_trim)` in companion `meta.json`.
    - `main()` adds `--no-subcell-trim` opt-out flag (default `subcell_trim=True`).
- **Out (downstream data consumers of `boxes` / regenerated KumKang 2F SDFs):**
  - `tag_low_remission_boxes()` (lines 1185–1265): maps `b.cx, b.cy, b.sx, b.sy` back into `(u, v)` grid cells `(x0..x1, y0..y1)` via `floor/ceil` -> works identically on sub-cell trimmed boxes because trimmed bounds lie within `[x0, x1] × [y0, y1]` (or extend at most `min_thick_m` into an adjacent occupied cell, clamped to `[0, w_grid]`).
  - `detect_glass_panes()` (lines 1288–1590): Pass 1 inspects `upper_header` boxes (uses `round((bu - 0.5*sx - u0)/cell_m)`); Pass 2 operates on `m_full`, `bright_clean`, `bg_clean` masks (unchanged!). Must verify Pass 1 still detects `>= 15` glass panes and `>= 8` partitions on KumKang 2F!
  - `detect_ceiling_glare_panels()` (lines 1600–1910): operates strictly on `grid_info["m_full_or_upp"]` and `markers` (unchanged!).
  - `evaluate_lidar_slice_fidelity()` (lines 1945–2040): compares exact box perimeters + solid interior against real 3D PCD LiDAR slice -> recall, precision, and Chamfer will be verified directly on regenerated KumKang 2F (`recall_10cm >= 0.995`, `precision_10cm >= 0.90`, `symmetric_chamfer_m <= 0.04`).
  - `find_verified_free_space_spawns_and_lights()` (lines 2060–2215): verifies `_min_clearance_to_boxes() >= 0.65 m` against the trimmed boxes (trimming walls OUT of free space strictly INCREASES clearance!).
  - `render_world_sdf()` (lines 2560–2720): emits primitive `<box>` colliders/visuals (zero new geometry types, `check_world_primitives.py` passes identically).
  - Regenerated world artifacts:
    - `worlds/real_sites/kumkang_2f_20261210.sdf` & `kumkang_2f_20261210_meta.json`
    - `worlds/real_sites/kumkang_2f_20261210_demo_glare.sdf` & `kumkang_2f_20261210_demo_glare_meta.json`
    - `worlds/real_sites/kumkang_2f_20261210_demo_glare_corridor.sdf` (re-derived from regenerated `_demo_glare.sdf` with exact collider pruning + `ceiling_blob_m51`/`m58` preserved!)
    - `worlds/real_sites/kumkang_2f_20261210_demo_glare_person.sdf` (re-derived from regenerated `_demo_glare_corridor.sdf` + `standing_person_hall` preserved!)
- **In (callers / tests):**
  - `scripts/tests/test_pcd_to_gazebo_world.py`: calls `build_world_from_pcd()`, `reconstruct_multiheight_boxes()`, validates `kumkang_2f_20261210.sdf` and `kumkang_2f_20261210_demo_glare.sdf` (`total_markers=67`, `occluded_ceiling_blobs=0`, `glass_panes >= 15`, `dark_cols >= 50`, `glare >= 10`, `recall_10cm >= 0.995`, `precision_10cm >= 0.90`, `chamfer <= 0.04`).
  - `scripts/checks/check_world_primitives.py` & `scripts/checks/generate_world_map.py`.
- **Build:** Pure Python (`scripts/generators/pcd_to_gazebo_world_gen.py`) + static `.sdf` / `.json` world files copied into Docker image. No C++ compilation required.
- **Not read / out of scope:** `worlds/warehouse/*`, `worlds/rolltainer/*`, `worlds/tb3/*`, `agent_drive/*` (untouched).

### B. Lifter real rolltainer turning inertia (`models/lifter_amr/lifter_amr.urdf.xacro` & `lifter_rig_0102`)
- **Down (what we edit):**
  - `models/lifter_amr/lifter_amr.urdf.xacro`:
    - Add `<xacro:arg name="payload_length_m" default="0.70"/>`, `<xacro:arg name="payload_width_m" default="0.50"/>`, `<xacro:arg name="payload_height_m" default="0.40"/>`.
    - Add `<xacro:property>` clamping each to `max(0.05, float('$(arg ...)'))` (`payload_len_m`, `payload_wid_m`, `payload_h_m`).
    - Use `payload_len_m`, `payload_wid_m`, `payload_h_m` inside `payload_link`'s box inertia tensor (`ixx = payload_kg * (payload_wid_m^2 + payload_h_m^2) / 12.0`, `iyy = payload_kg * (payload_len_m^2 + payload_h_m^2) / 12.0`, `izz = payload_kg * (payload_len_m^2 + payload_wid_m^2) / 12.0`) strictly inside `<xacro:if value="${payload_kg > 1e-6}">`.
  - `ros2_ws/src/gazebo_sim_bridge/launch/launch_lib/transport_nodes.py`: declare `payload_length_m`, `payload_width_m`, `payload_height_m` (default `""`).
  - `ros2_ws/src/gazebo_sim_bridge/launch/launch_lib/xacro_spawn.py`: add `payload_length_m`, `payload_width_m`, `payload_height_m` to `_OPTIONAL_XACRO_ARGS` with fail-closed validation (finite float in `(0.05, 5.0]`).
  - `ros2_ws/src/gazebo_sim_bridge/launch/ros2_standard_sim.launch.py`: declare & forward `payload_length_m`, `payload_width_m`, `payload_height_m` (default `""`).
  - `ros2_ws/src/gazebo_sim_bridge/config/realism_presets.yaml`: in **`lifter_rig_0102`** (`robot_overrides.lifter_amr`) ONLY, add:
    - `payload_length_m: "0.600"` (`DEFAULT_REAL_RACK.frame_wid_m`, along robot X for long-side entry)
    - `payload_width_m: "1.400"` (`DEFAULT_REAL_RACK.length_nom_m`, wheel-span / loaded divider bays along robot Y)
    - `payload_height_m: "0.900"` (`DEFAULT_REAL_RACK.headboard_h_m`)
- **Out (downstream consumers):**
  - `lifter_amr.urdf.xacro` -> `xacro` -> `robot_state_publisher` -> `ros_gz_sim create` -> DART physics rigid body inertia on `base_link` (via fixed `payload_joint` when `payload_mass_kg > 0`).
  - `models/trolley_cart/trolley_cart.urdf.xacro`: UNTOUCHED (`xacro_declares_arg()` skips forwarding these args to `trolley_cart`, `tb3_*`, etc.).
- **In (callers / tests):**
  - `scripts/tests/test_wave2_realism_1230.py:450`: static XML `eval()` of `payload_link` inertia expressions — MUST be updated to bind `payload_len_m`, `payload_wid_m`, `payload_h_m` from `<xacro:arg>` defaults when declared on the model (verifying default `0.70 × 0.50 × 0.40 m` stays exact!).
  - `scripts/tests/test_ff_and_hw_fidelity_0102.py`: update `HardwareFidelityPresetsAndXacroTests` to assert `lifter_rig_0102` carries `payload_length_m=0.600`, `payload_width_m=1.400`, `payload_height_m=0.900` (`I_zz(80 kg) = 15.47 kg·m²`), `lifter_rig_1230` & `lifter_rig_1231` omit them, and `xacro` emits exact tensor & bit-identical default URDF.
  - `scripts/tests/test_lifter_rig_1230.py`, `scripts/tests/test_realism_presets.py`, `scripts/tests/test_module_boundaries.py`.
- **Build:** Docker image rebuild (`ros2_ws` Python launch files + `config/realism_presets.yaml` + `models/lifter_amr/lifter_amr.urdf.xacro` + `worlds/real_sites/*`). No C++ source edits.

## 3. Threading, Locks & Runtime Safety
- **No C++ / runtime thread or mutex changes.**
- `pcd_to_gazebo_world_gen.py` is an offline single-threaded world generator; all generated `<box>` primitives remain `<static>true</static>` with minimum dimension `>= 0.030 m` (DART contact-safe, SweptLidar raycast-safe).
- `payload_link` is fixed to `base_link` only when `payload_mass_kg > 1e-6`, with strictly positive diagonal inertia satisfying the triangle inequality (`ixx + iyy > izz`, etc.) for all validated box dimensions in `(0.05, 5.0]` m.

## 4. Edge Cases & Failure Modes
1. **Thin single-sided corridor wall straddling a `0.10 m` cell boundary:**
   - Trimming `+U` (or `-U`) to `p50` of points in the boundary strip may leave `u_hi - u_lo < 0.030 m`. If the opposite face borders an occupied neighbor (`m_neighbor`) or unobserved void (`~on_floor`), extend the opposite (non-corridor) face inward/away from free space so thickness is `>= 0.030 m` while the corridor-facing surface stays at exact `p50`!
2. **Thin free-standing interior partition seen from BOTH sides (`on_floor` on both sides, 1 cell thick):**
   - If `p85 - p15 >= 0.030 m`, use `[p15, p85]`. If thinner (`< 0.030 m`), center a `0.030 m` slab on `p50` (`[p50 - 0.015, p50 + 0.015]`) so both sides are within `<= 1.5 cm` of the real surface!
3. **T-junctions / corners along long walls:**
   - Never trim a face where `m_neighbor` occupies cells immediately outside it (`not np.any(adj_mask)`), so zero hairline gaps ever open at corners or T-junctions. For a long wall touching a single cross-wall on its corridor side (`0 < adj_frac < 0.25`), check on real KumKang 2F whether strict `adj_frac == 0` already covers all corridor walls cleanly without needing T-junction splitting!
4. **Empty boundary strip in `pm_lidar` (e.g., upper headers or low-density segments):**
   - Fall back smoothly from `pm_lidar` -> tier's full point mask (`pm_tier`) -> un-trimmed cell edge (never NaN, never crashes, never zero-sized box).
5. **Pause / stop / restart / invalid payload dimensions:**
   - `xacro_spawn.py` fails closed on non-finite, `<= 0.05`, or `> 5.0` values for `payload_length_m`/`width`/`height`; `lifter_amr.urdf.xacro` clamps `max(0.05, ...)` as defense in depth.
6. **Untouched presets parity:**
   - `lifter_rig_1230`, `lifter_rig_1231`, `smart_cart_1231`, `tb3_pi_so101` URDFs MUST remain 0-byte diff against `9575cc4` (`683151d`).

## 5. Verified Live Results (Pre-Land Proofs)
- **Item 2 (KumKang 2F sub-cell wall surface fitting):**
  - Corridor wall face error vs `20261210-kumkang-2f_2d.pcd`: left median `+8.7 cm -> +1.40 cm`, right median `-6.5 cm -> -1.45 cm`; full-world `lidar_rec10=0.998`, `prec10=0.964`, `symmetric_chamfer=1.82 cm`, `blobs=67 (occl=0)`, `glass=22`, `dark_cols=205`, `glare=29`.
  - Live hardware-mode `agent_drive_web_live` (`d46a89cf23`, `smart_cart_0102`, Node 1 -> Node 2, 1×, seed 42): raw SLAM XY error dropped **`9.79 / 12.97 cm` -> `2.42 / 6.98 cm`** (`dx -9.03 -> -0.72 cm`, `dy +3.00 -> -1.87 cm`, mean-subtracted `2.22 / 4.98 cm`, yaw `p95=0.28 deg`), arrived `2.5 cm` from Node 2 (`RTF=0.978`, `0` contacts, `SIM_RUN_HEALTH: OK`).
- **Item 1 (Lifter loaded pure-turn inertia):**
  - Real holdouts (`can2` ORGO `0x587` lift height `69.9–70.0 mm`): `20261218T072346Z` (`n=9`) + newly found `20261229T110333Z` (`w0=0.617 rad/s`, `alpha=0.482 rad/s²`, coast `22.17°`); combined `p10/p50/p90 = 0.368 / 0.506 / 0.552 rad/s²`.
  - Live `lifter_rig_0102` (`payload_mass_kg=80.0`, real `DEFAULT_REAL_RACK` `0.600×1.400×0.900 m`, `max_brake_torque_nm=1.75` unchanged): straight `0.339 m/s²` (real `0.333`); pure turn `0.487` (`6.24°` at `0.31 rad/s`), `0.517` (`22.02°` at `0.62 rad/s`, real `22.17°`), `0.537 rad/s²` (`38.96°` at `0.85 rad/s`, real `39.86°`).
  - Live physical `rolltainer_0` (`45 kg`, `I_zz=15.11 kg·m²`) on lifted deck pads (`rolltainer_loaded_turn.sdf`): **zero pad slip** (`0.2 mm` X, `0.05 mm` Y, `0.0001°` yaw), pure turn `0.502 / 0.528 / 0.548 rad/s²` (`6.09° / 21.53° / 38.01°`).
- **Item 3 (Paired 1× vs 2× whole `agent_drive_web_live` lifter + D455 depth drives):**
  - Both GPU D455 (`RTF 1.001 vs 1.885`, `depth_0 29.93 vs 29.82 Hz`, `0` degraded, `arrived=true`, `dist 2.33 vs 2.32 cm`, SLAM `p50/p95 0.38/2.10 vs 0.49/2.01 cm`) and analytic CPU depth (`RTF 0.998 vs 1.952`, `depth_0 29.98 vs 29.98 Hz`, `0` degraded, `arrived=true`, `dist 2.34 vs 2.38 cm`, SLAM `p50/p95 0.38/2.42 vs 0.45/2.53 cm`) passed with `SIM_CLOCK_TRACE worst_error=2.0 ms, broken_off=0`, `SIM_RUN_HEALTH: OK`.
- **Regression & Parity:** 41/41 Python unit tests PASS; 19/19 container xacro/adapter tests PASS; 4/4 untouched preset URDFs 0-byte identical to `9575cc4`.
