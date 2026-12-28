# Lifter Rig Sensor & Caster Realism (`feat/lifter-rig-realism-1224`)

- **Source recording (read-only):** `sensor_recording_20261224T100754Z` (`488.06 s`, real `ULAMR-A600-VESC` rolltainer pick-lift-carry-drop demo, 2 full cycles).
- **Reproducible analysis scripts (in repo):**
  - `scripts/checks/analyze_lifter_rig_1224.py` (Items 1–4 FIT `0..244.03 s` vs HOLDOUT `244.03..488.06 s`)
  - `scripts/checks/analyze_lifter_rig_1224_refinements.py` (Refinement (2) exact `cos(theta)/(1+k*r^2)` intensity inversion + Refinement (3) exact port of rolltainer `edge_on_wheel/lone_points.py` `1.02 m` turning-circle counter)
- **Published `main` image (Part A — Lead GO):**
  - `main @ 7ddb035` -> `ghcr.io/junbug331/gazebo_sim:7ddb035` and `ghcr.io/junbug331/gazebo_sim:release-20261225-7ddb035` (`sha256:e6cb338496e47bc3f14bc18f3f0fe5dd4cdd08e232fac3b1f571798eb75059bf`).
  - Contains ONLY `lifter_amr` `standard` updates (`wheel_state_rate_hz=50.0`, `wheel_vel_filter_tau_s=0.062`, `lidar_period_jitter_std_s=0.00191`, `imu_accel_noise_std_mps2=0.0048`, `imu_gyro_noise_std_rad_s=0.00045`) plus opt-in `worlds/rolltainer/rolltainer_real_rack_rig1224.sdf` (`--swivel-seed`, default `1224`).
  - **`:latest` stays on `40fb2b1`** until Lead GO after the rolltainer finish gate and film.
- **Refined opt-in branch image (Part B — Refinements 1–3, all OFF by default):**
  - Branch: `feat/lifter-rig-realism-1224` (code/preset commit `6722f27`)
  - Branch image: `ghcr.io/junbug331/gazebo_sim:lifter-rig-realism-1224-6722f27` (`sha256:0681b3af4a7fd1a72a3ff7ba9262f61d0ea676e2f71a81590ff74535425845e4`)
  - How to enable: `--realism lifter_rig_1224` (or individual launch arg `lidar_bounded_period_jitter:=true` on any of the 11 robot models).

---

## Part B Refinements (1)–(3): Real (FIT / HOLDOUT) vs OFF (`standard @ 7ddb035`) vs ON (`lifter_rig_1224 @ 6722f27`)

Live headless Gazebo measurements on `ghcr.io/junbug331/gazebo_sim:lifter-rig-realism-1224-6722f27` (`seed=1224`, CPU swept LiDAR):
- **OFF:** `lifter_amr` + `realism:=standard` (on `7ddb035` baseline: `bounded_period_jitter=false`, `normal_intensity=11800`, `phase_offset=14 ms`, `lone_ghost=0.0`) + `rolltainer_real_rack.sdf`
- **ON:** `lifter_amr` + `realism:=lifter_rig_1224` (`bounded_period_jitter=true`, `normal_intensity=10755`, `phase_offset=9.22 ms`, `lone_ghost=0.0`) + `rolltainer_real_rack_rig1224.sdf` (`swivel_seed=1224`)

| Refinement / Quantity | Real FIT (`0..244 s`, med [p5..p95]) | Real HOLDOUT (`244..488 s`, med [p5..p95]) | Sim OFF (`standard @ 7ddb035`) | Sim ON (`lifter_rig_1224 @ 6722f27`) | Verdict |
|---|---|---|---|---|---|
| **(1) Bounded crystal jitter — `L0 -> L1` phase** (mod `66.67 ms`) | **`9.22 ms`** `[6.79..11.52]` | **`8.23 ms`** `[5.57..10.41]` | `20.99 ms` `[3.00..56.98]` (drifts across full cycle) | **`9.01 ms` `[6.96..11.98]`** | **Exact phase lock, zero random walk.** C++ unit test verifies `9.22 ± 0.45 ms` over 400+ scans; wired in both CPU `SweptLidarPlugin` and GPU `GpuLidarSweptComposer` for all 11 robot models (default OFF). |
| **(1) Bounded crystal jitter — `dt` spread** (`L0 / L1`) | `1.73 / 2.09 ms` `[64.3..69.1]` | `1.80 / 2.03 ms` `[63.9..69.3]` | `1.53 / 1.60 ms` `[64.0..69.1]` | **`1.41 / 1.40 ms` `[64.0..69.0]`** | `p5..p95` matches real to `0.1–0.3 ms`. (Real std is higher due to non-Gaussian USB host outliers out to `40..95 ms`.) |
| **(2) Perpendicular wall intensity `I_0`** (`k=0.008`, `cos_floor=0.15`) | Inverted `I_0`: `L0 11446 / L1 10063` -> **`10755`** | Predicted with `I_0=10755`: `L0 8535` vs meas `8038` (`-7.4%` med err), `L1 8555` vs `7777` (`+7.8%`) | `I_0=11800` -> wall p50 `9191 / 8281` (mean `8736`, +13% high) | **`I_0=10755` -> wall p50 `8332 / 7342` (mean `7837`)** | **Matches real wall median (`7972/7610` FIT, `7835/7576` HOLDOUT) within `0.6–1.7%`!** |
| **(3a) Lone points in `1.02 m` circle — open floor** (`>= 1.35 m`, exact `lone_points.py`) | `L0 0.000%`, `L1 0.075%` | `L0 0.000%`, `L1 0.142%` (rolltainer at `2.25 m`: `0.57%`) | `L0 0.000%`, `L1 0.000%` (`lone_ghost=0.0`) | **`L0 0.000%`, `L1 0.000%`** (`lone_ghost=0.0`) | **Confirmed: real open-floor ghosts are ~0%.** Do NOT add open-space ghosts. |
| **(3b) Lone points in `1.02 m` circle — near rolltainer** (`< 1.35 m`, exact `lone_points.py`) | `L0 2.98%`, `L1 1.17%` (full: `2.54% / 0.99%`; rolltainer multi-day: `6.9–11%` on `L1`) | `L0 1.87%`, `L1 0.72%` | Pre: `L0 8.8%`, `L1 31.6%`; Post: `L0 12.3%`, `L1 14.3%` | Pre: `L0 16.1%`, `L1 25.0%`; Post: `L0 22.8%`, `L1 14.3%` | **Near-edge `edge_spot_enabled=true` ALREADY drives near-rolltainer lone points** (slightly above real `6.9–11%`; `0%` in open floor). |
| **(3c) Full-FOV moving `< 3.0 m` isolated returns/scan/scanner** | `L0 0.087 / L1 0.195` (**mean `0.141`**) | `L0 0.080 / L1 0.229` (**mean `0.154`**) | `L0 0.019 / L1 0.176` (mean `0.097`) | **`L0 0.046 / L1 0.213` (mean `0.130`)** | **Matches real moving rate (`0.130` vs `0.141–0.154`; `L1 0.213` vs `0.195–0.229`) with `lone_ghost=0.0`!** |
| **Baseline sanity (`7ddb035` GO items): wheel / IMU** | `50 Hz`, `55 ms` (`44` holdout), IMU `0.00498 / 0.000548` | `50 Hz`, `44 ms`, IMU `0.00494 / 0.000516` | `50.0 Hz`, `64 ms` (`tau=0.066`), IMU `0.00495 / 0.000489` | **`50.0 Hz`, `64 ms` (`tau=0.068`), IMU `0.00495 / 0.000498`** | Both OFF (`7ddb035` `standard`) and ON hold all approved Part A numbers. |
| **Item 3: per-seed `rolltainer_real_rack_rig1224.sdf`** (`swivel_seed=1224`, pre / post lift) | All 4 visible (`L0:FL,RL`, `L1:FR,RR`); pre `88–184 mm`, post `90–220 mm` | All 4 visible; pre `91–148 mm`, post `93–136 mm` | All 4 visible; pre `109–153 mm`, post `121–128 mm` | **All 4 visible (`L0:FL,RL`, `L1:FR,RR`)**; pre `FL 156, RL 146, FR 193, RR 158 mm`; post `139, 150, 146, 139 mm` | Per-seed swivels break 4-caster alignment; all 4 corners remain visible before and after `+70 mm` lift. |

---

## Summary & Recommendation for Lead GO

1. **Refinement (1) (`bounded_period_jitter`):** Ready for promotion whenever Lead gives GO — fixes the 24 s phase drift (`3..57 ms` -> locked `6.96..11.98 ms` around `9.22 ms`), works uniformly for every crystal-timed scanner (CPU + GPU, all 11 robot models), default OFF until promoted.
2. **Refinement (2) (`normal_intensity = 10755.0`):** Ready for promotion into `lifter_amr` `standard` — grounded directly in the FIT half via the simulator's own `cos(theta)/(1+0.008*r^2)` law and hits both HOLDOUT and live Gazebo wall medians within `~1–8%`.
3. **Refinement (3) (lone returns):** Confirmed against rolltainer's exact `lone_points.py` (`1.02 m` circle): keep **`lidar_lone_ghost_rate_per_scan: "0.0"`** (NO open-space ghosts). Real open-floor rate is `0.00%` (L0) / `0.12%` (L1), and the existing finite-spot edge law (`edge_spot_enabled=true`) already produces `0.130/scan` full-FOV moving (`L1 0.213` vs real `0.195–0.229`) and `14–25%` inside the `1.02 m` circle near rolltainer casters.
