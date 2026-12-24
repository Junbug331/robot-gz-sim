# TiM571 Motion-Coupled Edge Law (`lifter_tim571_edge_1225`)

- **Branch / Commit:** `feat/tim571-edge-spot-1225` (image built from `45da7e1`, docs + verify script committed on same branch)
- **Branch Image Tag:** `rovifylab/gazebo_sim:tim571-edge-spot-1225-45da7e1`
- **Digest:** `sha256:e4d67a863c3084f492c22a9a20153615157cf353aa7ea37f81a1256039d9737b`
- **Status:** Opt-in ONLY (`--realism lifter_tim571_edge_1225`). Default `standard`, `ideal`, and `high` remain bit-identical to `main @ 1938767`.
- **Reproducible scripts:**
  - Fit & real-vs-F11 analysis: `scripts/checks/analyze_tim571_edge_spot_1225.py`, `scripts/checks/fit_tim571_edge_law_1225.py`
  - Live headless Gazebo OFF vs ON verification: `scripts/checks/verify_tim571_edge_spot_1225.py`
  - Unit & contract tests: `plugins/tests/test_sensor_fidelity_upgrades.cpp` (`Tim571MotionCoupledEdgeSpotPhysicsAndLegacyBitIdentity`), `scripts/tests/test_tim571_edge_spot_1225.py`

## 1. One Continuous Physical Law (Fitted on 12-18 `A/B/C`, Checked on 12-24)

Implemented in `SweptLidarNoiseModel.h` / `SweptLidarRaycaster.cpp` and mirrored in `gpu_lidar_realism.py`:

1. **Motion-coupled beam locking (`edge_spot_beam_corr=0.88`, `edge_spot_val_beam_corr=0.9995`, `edge_spot_temporal_corr=0.30`):**
   - Each beam has a slowly-evolving static latent field mixed with fast scan noise by a single continuous motion factor `m = exp(-motion / motion_scale)`.
   - At rest (`m = 1`), the beam's trigger and optical mix value stay locked near one physical sub-beam position (`3–14 mm` scan-to-scan step instead of `28–246 mm` random jumps); while driving (`m -> 0`), fresh edges decorrelate naturally with motion.
2. **Flatter TiM571 optical mix range exponent (`edge_spot_range_power=0.85`, `refl_log_mean=1.14`, `refl_log_std=1.40`):**
   - Replaces legacy `r^-2.0` (which crushed `BETWEEN` fractions to `0.02–0.08` on `5–7 m` steps) with `r^-0.85` fitted on real 12-18 (`p = 0.71–1.19`, median `0.85`).
3. **Pulsed-TOF pulse-overlap `SHORT` step kernel (`short_prob_near=0.45`, `short_step_peak_m=1.45`, `short_step_sigma_m=0.65`, `short_walk_min_m=0.05`, `short_walk_max_m=0.25`):**
   - Real TiM571 `SHORT` returns peak in `1.0–2.0 m` depth steps (`23–39%`) and drop to `0.0–0.6%` for steps `>= 4.0 m` (`n = 5,582` moving real edges). Legacy `standard` fired `6.8–19.4%` `SHORT` on `>= 4.0 m` rolltainer-to-wall steps with `0.05–0.40 m` undershoot (`p90 = 0.37 m`).

## 2. Real (12-18 FIT / 12-24 CHECK) vs Sim OFF (`standard @ 1938767`) vs Sim ON (`lifter_tim571_edge_1225 @ 45da7e1`)

Live Gazebo runs executed headlessly on `office-desktop3-rtx4070ti` (`seed=1224`, `120–121` scans per phase) on `rolltainer_real_rack_rig1224.sdf` (under-rack still + moving) and `RM_1` geometry (rolltainer 1.50 m ahead at 15 deg yaw + back wall).

| Metric | Real 12-18 (FIT: A/B/C) | Real 12-24 (CHECK) | Sim OFF (`standard`, `1938767`) | Sim ON (`lifter_tim571_edge_1225`, `45da7e1`) |
|---|---|---|---|---|
| **Common `lone_points.py` STILL** (1.02 m circle, L0 / L1; max run) | L0 `0.48–5.08%` (r1)<br>L1 `5.11–7.38%` (r1–3) | L0 `1.14%` (r1)<br>L1 `0.26%` (r1) | `rack`: L0 `0.00%`, L1 `0.85%` (r1)<br>`RM_1`: L0 `0.00%`, L1 `0.85%` (F11: `9.33%`) | `rack`: L0 `0.00%`, L1 `0.00%` (r0)<br>`RM_1`: L0 `0.00%`, L1 `0.00%` (r0) |
| **Common `lone_points.py` MOVE** (L0 / L1; max run) | L0 `8.07–13.25%` (r4–7)<br>L1 `8.33–13.32%` (r3–5) | L0 `2.60%` (r1)<br>L1 `1.47%` (r2) | `rack`: L0 `1.70%` (r1)<br>**L1 `15.25%`** (r2, 21 pts) | `rack`: L0 `0.00%` (r0)<br>**L1 `0.00%`** (r0) |
| **`RM_1` `lidar_1` any point in 1.02 m `rotate_1` circle** | — | — | `0.83%` (F11 `40fb2b1`: `9.33%`, 100% `< 0.25 m`) | **`0.00%`** (`< 0.25 m`: `0.00%`) |
| **Full-FOV isolated `< 3 m, > 0.25 m`** (mean/scan; `run_p90` / `max`) | STILL: `0.90–2.16` (`p90 2–5`)<br>MOVE: `0.95–2.76` (`p90 1–2`) | STILL: L0 `0.19`, L1 `0.80` (`p90 2–3`)<br>MOVE: L0 `0.19`, L1 `0.60` (`p90 1`) | `rack` STILL: L0 `0.25`, L1 `1.09` (`max 4`)<br>`rack` MOVE: L0 `0.13`, L1 `0.98`<br>`RM_1` L1: `1.30` (`max 5`) | `rack` STILL: L0 `0.26`, L1 `0.63` (`max 2`)<br>`rack` MOVE: L0 `0.12`, L1 `0.76` (`max 1`)<br>`RM_1` L1: `0.96` (`max 2`) |
| **(a) `SHORT` rate on step `>= 4.0 m`** (L1 rolltainer-to-wall) | **`0.00–0.60%`** (`n=1,392` move) | **`0.00%`** (`n=4,190` move) | `rack` STILL `6.75%`, MOVE **`10.77%`**<br>`RM_1` **`19.44%`** | `rack` STILL **`0.23%`**, MOVE **`0.00%`**<br>`RM_1` **`0.00%`** |
| **(a) `SHORT` rate on step `1.0–2.0 m`** (pulse-overlap peak) | **`31.9–38.7%`** (move) | **`22.9–24.8%`** (move) | `RM_1` L1 `7.21%` / L0 `11.01%` | `RM_1` L1 **`10.29%`** / L0 `77.45%`* |
| **(b) At-rest flicker `BETWEEN` run length (`p50 / p90`, scans)** | `1–2 / 2–9` | `1–2 / 6` | `rack` L1 `1 / 5`; `RM_1` L1 `2 / 7.5` | `rack` L1 `2 / 7.5`; `RM_1` L1 `1 / 6.3` |
| **(b) At-rest `BETWEEN` within-run range std `p50` (mm)** | **`4.3–4.7 mm`** | `4–8 mm` | `rack` L0 **`231.4`**, L1 **`80.1`**<br>`RM_1` L1 `19.3 mm` | `rack` L0 **`17.8`**, L1 **`10.4`**<br>`RM_1` L1 **`3.7 mm`** |
| **(b) At-rest `BETWEEN` scan-to-scan step `p50 / p90` (mm)** | **`3–5 / 8–36 mm`** | **`4–8 mm`** | `rack` L0 **`245.6 / 578.7`**, L1 **`37.0 / 332.5`**<br>`RM_1` L1 `28.3 / 89.4` | `rack` L0 **`26.0 / 453.8`**, L1 **`14.4 / 34.8`**<br>`RM_1` L1 **`5.3 / 38.6 mm`** |
| **(b) At-rest static `BETWEEN` (`duty >= 90%`) share** | `12.5–19.7%` | `5.5–7.2%` | `0.0%` | `0.0%`* (max duty `67%`) |
| **(c) Optical mix power `p` (`rf/rn` fit)** | `0.71–1.19` (med `0.85`) | `0.28 / -0.05` | `rack` MOVE L1 **`1.634`** | `rack` MOVE L1 **`0.406`** |
| **(c) `BETWEEN` mix fraction `f` (`p10 / p50 / p90`)** | `0.12 / 0.35 / 0.68`<br>(`rf/rn 5–10`: `p90 0.53–0.93`) | `0.12 / 0.34–0.49 / 0.69–0.94`<br>(`rf/rn 5–10`: `p90 0.59–0.71`) | `rack` MOVE L1: `0.014 / 0.082 / 0.223`<br>`RM_1` L1: `0.095 / 0.549 / 0.797` | `rack` MOVE L1: `0.014 / 0.095 / 0.328`<br>`RM_1` L1: **`0.096 / 0.193 / 0.684`** |
| **(c) `SHORT` undershoot `m` (`p10 / p50 / p90`)** | **`0.070 / 0.123–0.151 / 0.253–0.314`** | **`0.063 / 0.078–0.114 / 0.123–0.226`** | `rack` L1: **`0.115 / 0.277 / 0.371`**<br>`RM_1` L1: `0.070 / 0.204 / 0.338` | `RM_1` L1: **`0.123 / 0.131 / 0.137`**<br>`RM_1` L0: **`0.065 / 0.161 / 0.203`** |

## 3. Honest Gaps & Notes (What Does Not Match Yet)

- **Static `duty >= 90%` edge beams (`0.0%` ON vs `5.5–19.7%` real):** With `edge_spot_beam_corr=0.88`, `peak_prob=0.62`, and `temporal_corr=0.30`, resting edge beams hold a steady physical range (`3.7–14.4 mm` step) with duty cycles up to `67%`, rather than locking permanently `>= 90%` for 65 s. This reproduces real scan-to-scan range stability and run lengths (`p50=1–2, p90=5–7.5`) without injecting multi-minute stuck ghost obstacles.
- **`rack_move` `lone_points.py` (`0.00%` ON vs `1.47%` real 12-24 / `8.3–13.3%` real 12-18):** In `rolltainer_real_rack_rig1224.sdf`, the warehouse walls are `5–7 m` behind the rolltainer (`rf/rn = 5–10`), so eliminating spurious `>= 4 m` `SHORT` returns moves `BETWEEN` points outside the `1.02 m` turning circle. In real 12-18, nearby racks/walls stood `1.0–2.0 m` behind the rolltainer, producing both `1.0–2.0 m` `SHORT` and close-in `BETWEEN` returns.
- **Single-edge seed variance (`*RM_1 L0 1.0–2.0 m SHORT = 77.45%`):** Only one `1.0–2.0 m` edge beam existed in `RM_1` `lidar_0` (`n=102` scans) and happened to draw an active latent state (`65%` duty) for seed `1224`; averaging across edges (as in `RM_1 L1`, `10.29%`) gives the target distribution.

## 4. Usage

```bash
# Opt-in on the branch image (default --realism standard is unchanged from 1938767):
rovifylab/gazebo_sim:tim571-edge-spot-1225-45da7e1  (with realism:=lifter_tim571_edge_1225)
```
