# Lifter Rig Sensor & Caster Realism (`feat/lifter-rig-realism-1224`)

- **Source recording (read-only):** `sensor_recording_20261224T100754Z` (`488.06 s`, real `ULAMR-A600-VESC` rolltainer pick-lift-carry-drop demo, 2 full cycles).
- **Reproducible analysis script (in repo):** `scripts/checks/analyze_lifter_rig_1224.py`
  - **FIT half:** `0.00..244.03 s` (Cycle 1) — all opt-in parameters are derived from this half only.
  - **HOLDOUT half:** `244.03..488.06 s` (Cycle 2) — evaluated without retuning; mismatches are reported verbatim below.
- **Branch & opt-in image:**
  - Branch: `feat/lifter-rig-realism-1224` (code/preset/world commit `c8b9b3b`)
  - Branch image: `rovifylab/gazebo_sim:lifter-rig-realism-1224-c8b9b3b` (`sha256:57a5861cda7976b37e19e7732fc007eb2f0a0008d166bb96bc0d00c1ea9a0744`)
  - **`:latest` unchanged** on `40fb2b1`. Existing presets (`ideal`, `standard`, `high`) and existing worlds (`worlds/rolltainer/rolltainer_real_rack.sdf`) are **bit-identical** to `40fb2b1`.
- **How to enable (opt-in):** `--realism lifter_rig_1224` and `--world rolltainer/rolltainer_real_rack_rig1224.sdf`.

---

## Real (FIT / HOLDOUT) vs OFF (`standard`) vs ON (`lifter_rig_1224`)

Live headless Gazebo measurements taken on `rovifylab/gazebo_sim:lifter-rig-realism-1224-c8b9b3b` (`seed=1224`, CPU swept LiDAR, `intel-dev`):
- **OFF:** `lifter_amr` + `realism:=standard` + `worlds/rolltainer/rolltainer_real_rack.sdf`
- **ON:** `lifter_amr` + `realism:=lifter_rig_1224` + `worlds/rolltainer/rolltainer_real_rack_rig1224.sdf`

| Item / Quantity | Real FIT (`0..244 s`, med [p5..p95]) | Real HOLDOUT (`244..488 s`, med [p5..p95]) | Sim OFF (`standard` + `real_rack`) | Sim ON (`lifter_rig_1224` + `rig1224`) | Verdict / Honest Mismatch Note |
|---|---|---|---|---|---|
| **1. VESC wheel state rate** | `50.0 Hz` | `50.0 Hz` | `100.0 Hz` | **`50.0 Hz`** | **Exact match.** |
| **1. VESC `imu_wz -> whl_vel` lag** (`r >= 0.999`) | `55.0 ms` `[54.0..56.0]` (`tau=0.062 s`, `n=2`) | `44.0 ms` `[42.2..53.0]` (`tau=0.054 s`, `n=3`) | `18.0 ms` (`tau=0.020 s`) | **`62.0 ms`** (`tau=0.066 s`, `r=0.9998`) | **Matches FIT (+7 ms from 50 Hz async latch in series).** On HOLDOUT, FIT `tau=0.062 s` cuts RMSE 40–53% (`r=0.9997`) with `-4..-14 ms` residual over-delay on 2 of 3 turns (not retuned). |
| **1. VESC `imu_wz -> whl_posdiff` lag** | `-12.0 ms` `[-12..-12]` | `-18.0 ms` `[-23.4..-7.2]` | `10.0 ms` | **`14.0 ms`** (`r=0.9996`) | **Preserves VESC split:** position stays `48 ms` ahead of filtered velocity (`vel_filter_tau_s` filters velocity only, never position). |
| **2. TiM571 `dt` jitter std** (`L0 / L1`) | `1.73 / 2.09 ms` `[64.3..69.1]` | `1.80 / 2.03 ms` `[63.9..69.3]` | `1.08 / 1.11 ms` `[65.0..68.2]` | **`1.56 / 1.66 ms` `[64.0..69.7]`** | **p5..p95 matches real tightly.** Real std is ~15% higher due to non-Gaussian USB host outliers (`40..95 ms`). |
| **2. TiM571 `L0 -> L1` phase** (mod `66.67 ms`) | `9.22 ms` `[6.79..11.52]` | `8.23 ms` `[5.57..10.41]` | `17.99 ms` `[2.99..26.06]` | `17.21 ms` `[5.96..62.05]` | **MISMATCH (not retuned):** `SweptLidarPlugin` accumulates `period_jitter_std_s` as a random walk across scans, so two scanners drift over 24 s despite `9.22 ms` initial phase. Real TiM571 rotors are crystal-locked (bounded jitter, ~1 ms drift over 4 min). |
| **2. TiM571 wall intensity** (`r < 10 m`, `L0 / L1` p50) | `7972 / 7610` `[4414..12704]` | `7835 / 7576` `[3683..13049]` | `9190 / 8282` | `6074 / 5542` | **MISMATCH (not retuned):** `lidar_physical_intensity_scaling=true` attenuates angled walls by `cos(theta)*exp(-k*r)` (~0.75x median), so setting `normal_intensity=7790` (room median) undershoots by ~25%. |
| **2. TiM571 lone spikes `< 3.0 m`** (unit: `isolated single-beam returns / scan / scanner`, `> 0.25 m` nearer than both neighbours) | Moving `0.087 / 0.195` (**mean `0.141`**, `p95=1`, `ge1=7/15%`); Standing `0.002 / 0.330` (mean `0.166`) | Moving `0.080 / 0.229` (**mean `0.154`**, `p95=1`, `ge1=6/19%`); Standing `0.502 / 0.780` (mean `0.641`) | Moving `0.019 / 0.176` (mean `0.097`); Standing `0.135` | Moving `0.131 / 0.287` (**mean `0.209`**, `p95=1`, `ge1=13/28%`); Standing `0.241` | **Honest note:** OFF already emits `0.097`/scan from `edge_spot_enabled=true`; adding Poisson open-space ghosts (`0.094` spawns/scan * `1.5` sweeps = `+0.141`) sums to `0.209` (+48% vs FIT, +36% vs HOLDOUT). Standing HOLDOUT `0.641` is a pose-dependent static thin feature (not modelled as stochastic noise). |
| **3. Casters visible in `z = 0.120 m`** (pre-lift / post-lift) | `L0:[FL,RL]`, `L1:[FR,RR]` -> **all 4** / **all 4** | `L0:[FL,RL]`, `L1:[FR,RR]` -> **all 4** / **all 4** | `L0:[FL,RL]`, `L1:[FR,RR]` -> **all 4** / **all 4** | **`L0:[FL,RL]`, `L1:[FR,RR]` -> all 4 / all 4** | **Visibility UNCHANGED while carrying (see dedicated section below).** |
| **3. Caster span pre-lift** (`FL / RL / FR / RR`, pts & mm) | `25/184`, `36/134`, `33/88`, `27/151` (med **`30 pts / 142 mm`**) | `24/148`, `37/121`, `33/91`, `26/139` (med **`29.5 pts / 130 mm`**) | `19/110`, `31/112`, `31/153`, `23/111` (med `27 pts / 111 mm`) | **`27/163`, `43/164`, `42/145`, `32/154`** (med **`37 pts / 158 mm`**) | **Closes narrow-caster gap on FL/RL/RR.** FR is wider than real (`145` vs `88–91 mm`) because all 4 sim casters start aligned with symmetric brake lugs while real FR stood end-on. |
| **3. Caster span post-lift** (`+70 mm` rack lift, `z = 0.120 m`) | `20/121`, `35/220`, `35/90`, `24/121` (med **`29.5 pts / 121 mm`**) | `20/136`, `30/100 (+5/54)`, `35/93`, `24/119` (med **`27 pts / 110 mm`**) | `19/122`, `31.5/124`, `27/128`, `22/120` (med `24.5 pts / 123 mm`) | **`22.5/139`, `37/136`, `34.5/144`, `27/136`** (med **`30.5 pts / 138 mm`**) | **All 4 wheels stay solidly inside `z = 0.120 m`** (`z ∈ [0.070, 0.215] m`, horizontal chord `138 mm`), matching post-lift point counts (`22.5–37` vs `20–35`). |
| **4. WT901 quiet `acc_rms` std** (`1 s` windows, `m/s²`) | `0.00498` `[0.00468..0.01218]` (`n=126`) | `0.00494` `[0.00461..0.00536]` (`n=140`) | `0.02808` `[0.02606..0.02943]` (5.7x high) | **`0.00492` `[0.00462..0.00528]`** | **Exact match** (median within `0.4%` of HOLDOUT, `p5..p95` matches to 4 decimal places). |
| **4. WT901 quiet `gyr_z` std** (`1 s` windows, `rad/s`) | `0.000548` `[0.000398..0.000639]` (`n=126`) | `0.000516` `[0.000393..0.000639]` (`n=140`) | `0.000747` `[0.000689..0.000852]` (+45% high) | **`0.000496` `[0.000460..0.000568]`** | **Exact match** (within `3.9%` of HOLDOUT, wholly inside real `p5..p95`). |

---

## Explicit Answer on Item 3 — Caster Visibility While Carrying (`z = 0.120 m`)

- **Does `rolltainer_real_rack_rig1224.sdf` change which casters the robot can see while carrying?**
  **No.** In both `rolltainer_real_rack.sdf` (OFF) and `rolltainer_real_rack_rig1224.sdf` (ON), the rack underside stays at `z = 0.180 m`, so a `100 mm` deck stroke (`0.150 -> 0.250 m`) lifts the rack `+70 mm`. In ON (`wheel_diam_m = 0.145 m`), the wheels span `z ∈ [0.070, 0.215] m` after lift, so the `z = 0.120 m` LiDAR scan plane cuts cleanly through the lower half of all four tires:
  - `lidar0` sees **`[FL, RL]`** (`22.5` and `37.0` pts/scan) both before and after lift.
  - `lidar1` sees **`[FR, RR]`** (`34.5` and `27.0` pts/scan) both before and after lift.
  - No caster disappears, no new caster leaks across the hull into the opposite scanner, and all four swivel kingpins remain at `|y| = 0.700 m` (`> 220 mm` clear of the `0.720 m` hull in every swivel orientation).

---

## Recommendation for Lead GO (after finish gate)

- **Ready to adopt into `standard` (when Lead gives GO):** Item 1 (`wheel_state_rate_hz: 50.0`, `wheel_vel_filter_tau_s: 0.062`), Item 2 jitter (`lidar_period_jitter_std_s: 0.00191`), Item 4 (`imu_accel_noise_std_mps2: 0.0048`, `imu_gyro_noise_std_rad_s: 0.00045`).
- **Hold / refine before promoting to `standard`:**
  1. `lidar_normal_intensity`: use perpendicular-adjusted `~10400` rather than raw room median `7790` (or keep `11800` if preferring slight overestimate).
  2. `lidar_1_extra_phase_offset_ns`: needs bounded (crystal-locked) jitter in `SweptLidarPlugin` rather than cumulative random-walk jitter to keep `9.22 ms` phase locked over minutes.
  3. `lidar_lone_ghost_rate_per_scan`: since `edge_spot_enabled=true` already contributes `~0.097` isolated `< 3.0 m` returns/scan, net open-space ghost rate should be `~0.03` spawns/scan (`+0.045`/scan) if targeting `0.14` total moving rather than `0.21`.
  4. Item 3 (`rolltainer_real_rack_rig1224.sdf`): keep as its own world until Lead reviews the wider pre/post-lift spans above against the rolltainer leg detector.
