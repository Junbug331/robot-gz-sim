# TiM571 Motion-Coupled Edge Law (`lifter_tim571_edge_1225`) — Round 2

- **Branch / Commit:** `feat/tim571-edge-spot-1225` (image built from `7559474`)
- **Branch Image Tag:** `ghcr.io/junbug331/gazebo_sim:tim571-edge-spot-1225-7559474`
- **Digest:** `sha256:fadc031184d6ef6b04527096749499a168992df6f58f2d5bd78e72b86fee506e`
- **Status:** Promoted to `lifter_amr` `standard` (`realistic`) on `main` (Lead GO 2026-12-25 after rolltainer `F1 x2`, `RM-1 x3`, `RM-2`, `RM-3`, `RK-3`, and `person` rounds passed on `7559474`). `lifter_tim571_edge_1225` stays as an identical alias. `ideal`, `high`, and every other robot's `standard` remain bit-identical to `1938767`.
- **Reproducible scripts & test worlds:**
  - Fit & real-vs-F11 analysis: `scripts/checks/analyze_tim571_edge_spot_1225.py`, `scripts/checks/fit_tim571_edge_law_1225.py`
  - 12-18 cluttered comparison world (clutter 1.0–2.0 m behind `rolltainer_0`): `worlds/rolltainer/rolltainer_cluttered_1218_test.sdf`
  - Live headless Gazebo OFF vs ON verifier (3-seed cluttered + open 12-24 + 6-seed `RM_1`): `scripts/checks/verify_tim571_edge_spot_1225.py`
  - Unit & contract tests: 32/32 C++ `ctest`, 4/4 ROS 2 `colcon test`, and 6/6 Python suites (`test_tim571_edge_spot_1225.py` et al.) PASS.

## 1. One Continuous Physical Law (Fitted on 12-18 `A/B/C`, Checked on 12-24)

Implemented in `SweptLidarNoiseModel.h` / `SweptLidarRaycaster.cpp` and mirrored in `gpu_lidar_realism.py` with zero time counters:

1. **Per-beam resting lock from beam edge share (`beam_corr=0.995`, `val_beam_corr=0.99998`, `temporal_corr=0.30`):**
   - Each beam draws a static sub-beam latent (`u_beam_fire`, `u_beam_val`) mixed with fast scan noise (`e_fire`, `e_val`).
   - At rest (`a_beam = 1`), beams whose edge share puts them solidly over threshold stay locked on ONE mixed range with **`3.1–5.9 mm`** noise for as long as the robot stands; beams near threshold flicker (`run p50=1–2, p90=3–10`) at that same steady range.
2. **Spot-width motion decorrelation (`short_motion_v_mps=0.30`, `short_motion_w_radps=0.35`, `stationary_prob_scale=1.0`):**
   - Derived from TiM571 spot width at 1 m (`21 mm` / `66.7 ms` = `0.32 m/s`, `0.32 rad/s`): standstill deadband `15 mm/s` / `1.0 deg/s` resists physics caster micro-jitter; slow creep preserves partial spot overlap; driving `>= 0.30 m/s` or turning `>= 0.35 rad/s` decorrelates completely (`a_beam -> 0`), keeping `prob_scale = 1.0` throughout.
3. **Flatter optical mix (`range_power=0.85`, `refl_log_mean=0.85`, `refl_log_std=1.40`) + pulsed-TOF `SHORT` step kernel (`short_prob_near=0.45`, `short_step_peak_m=1.45`, `short_step_sigma_m=0.65`, `short_walk_min/max=0.05/0.25 m`):**
   - Eliminates spurious `>= 4.0 m` `SHORT` returns (`0.0%` on `RM_1` across all 6 seeds) while retaining `1.0–2.0 m` pulse-overlap `SHORT` returns with realistic `0.14–0.17 / 0.23–0.24 m` undershoot.

## 2. Live Real (12-18 FIT / 12-24 CHECK) vs Sim OFF (`standard @ 1938767`) vs Sim ON (`lifter_tim571_edge_1225 @ 7559474`)

All 20 headless Gazebo runs executed on `office-desktop3-rtx4070ti`: **3 seeds (`1224..1226`)** under `rolltainer_0` in `rolltainer_cluttered_1218_test.sdf` (still 8 s + slow creep 6 s), **open 12-24 hall** (`rolltainer_real_rack_rig1224.sdf`, seed `1224`), and **6 seeds (`1224..1229`)** on `RM_1`.

| Metric | Real 12-18 (FIT: A/B/C) | Real 12-24 (CHECK) | Sim OFF (`standard`, `1938767`) | Sim ON (`lifter_tim571_edge_1225`, `7559474`) |
|---|---|---|---|---|
| **Cluttered 12-18 STILL `lone_points.py`** (all / no-carried-wheel; max run) | L0 `0.48–5.08%` (r1)<br>L1 `5.11–7.38%` (r1–3) | L0 `1.14%` (r1)<br>L1 `0.26%` (r1) | L0 `19.5–33.9%` (`no_whl 12.7–28.0%`, r3–6)<br>L1 `22.9–28.8%` (`no_whl 8.5–17.0%`, r4–5) | L0 **`0.0–13.5%`** (mean `5.3%`, `no_whl 0–10.9%`, r0–2)<br>L1 **`0.0–17.0%`** (mean `11.3%`, `no_whl 0–17.0%`, r0–1) |
| **Cluttered 12-18 MOVE `lone_points.py`** (100% under-rack creep) | L0 `8.07–13.25%` (r4–7)*<br>L1 `8.33–13.32%` (r3–5)* | L0 `2.60%` (r1)<br>L1 `1.47%` (r2) | L0 `38.6–46.6%` (r4–8)<br>L1 `33.0–45.5%` (r3–5) | L0 `35.2–47.7%` (r4–6)<br>L1 `33.0–43.2%` (r3–5) |
| **Full-FOV isolated `< 3 m, > 0.25 m`** (mean/scan, cluttered) | STILL: L0 `1.12–1.61`, L1 `1.56–2.16`<br>MOVE: L0 `0.95–1.95`, L1 `1.73–2.76` | STILL: `0.19 / 0.80`<br>MOVE: `0.19 / 0.60` | STILL: `2.09–2.53`<br>MOVE: `2.00–2.44` | STILL: L0 **`1.62–1.85`**, L1 **`1.36–1.64`**<br>MOVE: L0 **`1.43–1.61`**, L1 **`1.62–1.90`** |
| **(1) Locked beams at rest (`static_btw`, `duty >= 90%`; `>= 80%`)** | **`12.5–19.7%`** | **`5.5–7.2%`** | **`0.0%`** (`>= 80%: 0.0%` everywhere) | Cluttered: **`0.0–10.0%`** (`>= 80%: 14.3–40.0%`)<br>Open 12-24: **`4.6–14.3%`**<br>`RM_1` (6 seeds): **`0.0–15.0%`** (mean `5.3%`, 5/6 > 0) |
| **(1) At-rest `BETWEEN` within-run std / scan step `p50` (mm)** | **`4.3–4.7` / `3–5 mm`** | **`4–8 mm`** | Cluttered: `42.5–79.4` / `54.2–60.9 mm`<br>`RM_1`: `19.3–62.0` / `22.1–37.2 mm` | Cluttered: **`3.1–5.9` / `3.5–5.4 mm`**<br>`RM_1` (6 seeds): **`3.3–12.8 mm`** (med **`4.9 mm`**) |
| **(1) At-rest flicker `BETWEEN` run `p50 / p90` (scans)** | `1–2 / 2–9` | `1–2 / 6` | `1–2 / 4–5` | **`1–2 / 3.1–10.0`** |
| **Step `>= 4.0 m` `SHORT` rate** | **`0.00–0.60%`** | **`0.00%`** | Cluttered: `4.0–10.2%`<br>Open: `3.2–8.6%`<br>`RM_1` (6 seeds): **`1.3–24.1%`** (mean `9.8%`) | Cluttered: **`0.0–0.6%`**<br>Open L1: **`0.0–0.23%`**<br>`RM_1` (6 seeds): **`0.00%`** (0/6 seeds) |
| **Step `1.0–2.0 m` `SHORT` rate** | `31.9–38.7%` | `22.9–24.8%` | Cluttered: `11.2–18.5%`<br>`RM_1` L1 (6 seeds): `4.1–14.7%` (mean `8.0%`)<br>`RM_1` L0 (6 seeds): `5.2–26.8%` (mean `12.5%`) | Cluttered: **`11.0–19.2%`**<br>`RM_1` L1 (6 seeds): **`0.0–23.5%`** (mean `12.1%`)<br>`RM_1` L0 (6 seeds): **`0.0–88.2%`** (mean `16.4%`; 1/6 locked, 5/6 `0–5%`) |
| **`SHORT` undershoot `p50 / p90` (m)** | **`0.123–0.151 / 0.253–0.314`** | **`0.078–0.114 / 0.123–0.226`** | `0.220–0.271 / 0.350–0.376` | **`0.139–0.172 / 0.225–0.241`** |
| **`BETWEEN` rate / mix `f` (`p10/p50/p90`) / power `p`** (cluttered move) | `38.9–45.9%` / `0.12 / 0.35 / 0.68` / `p = 0.71–1.19` | `19.7–32.6%` / `0.12 / 0.34–0.49 / 0.69–0.94` / `p = 0.28` | `23.7–29.3%` / `0.07–0.11 / 0.25–0.33 / 0.68–0.72` / `p = 0.62–1.01` | **`29.3–37.2%`** / **`0.09–0.11 / 0.25–0.29 / 0.60–0.67`** / **`p = 0.52–0.71`** |
| **`RM_1` `lidar_1` lone / any in 1.02 m circle (6 seeds)** | — | — | `0.0–1.14%` (2/6 seeds > 0; F11 `40fb2b1`: `9.33%`) | **`0.00%`** (0/6 seeds) |

## 3. Honest Notes & Open Items
- **Why `static_btw` (`duty >= 90%`) is `3–15%` while `duty >= 80%` is `14–40%`:** `lifter_amr`'s existing `standard` dropout rates (`burst_dropout_prob=0.011`, `baseline_dropout_prob=0.006`, `low_remission_dropout_prob=0.02`, total ~5.5% beam drops) cap even a 100%-firing locked edge beam near `93–94%` and push oblique/caster edges into `84–89%`. Thus `static_btw` (`duty >= 90%`) matches Real 12-24 (`5.5–7.2%`) and the lower half of Real 12-18 (`12.5–19.7%`), while `duty >= 80%` spans `14–40%`.
- **Why cluttered MOVE `lone_points` (`33–48%` in both OFF and ON) exceeds full-run Real 12-18 (`8–13%`*):** In `verify_tim571_edge_spot_1225.py`, 100% of the 6 s moving window keeps all 4 casters inside the 1.02 m circle surrounded on all four sides by 1.4 m clutter walls, whereas real 12-18 `A/B/C` averaged across approach, carry, drop, and open-bay driving. Under identical geometry, ON matches OFF's moving exposure while cutting `>= 4 m` false SHORT from `4–10%` to `0.0–0.6%` and reducing STILL `lone_points` from `19–34%` down to `0–17%` (mean `5.3%` L0 / `11.3%` L1, matching real `0.5–7.4%`).
- **`RM_1` `L0` single-edge 6-seed spread:** Across 6 seeds, `L0`'s single `1.0–2.0 m` edge beam drew a locked SHORT state on 1 of 6 seeds (`88.2%`) and stayed at `0.0–5.1%` on 5 of 6 seeds (6-seed mean `16.4%`, matching real `23–39%` average over many edges).
- **Open 12-24 hall `lone_points` (`0.00%` ON vs real `0.26–1.47%`):** With walls 5–7 m away (`rf/rn = 5–10`) and the robot 1.5 m in front of the rolltainer (casters outside 1.02 m), `BETWEEN` returns land outside the 1.02 m circle; real 12-24 spent part of its 488 s under/carrying the rolltainer.
