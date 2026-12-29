#!/usr/bin/env python3
"""Live headless Gazebo Jetty DART physics verification for rolltainer swivel casters.

Designed to run locally inside `ghcr.io/junbug331/gazebo_sim:e140ad2` (CPU headless, `--network=none`)
with zero external Python dependencies (stdlib + `gz` CLI).

Proves on `worlds/rolltainer/rolltainer_real_rack.sdf` and `worlds/rolltainer/rolltainer_pick.sdf`:
  1. Pure rolling: wheel angular displacement * r_wheel matches linear travel (< 5% slip).
  2. 180-deg reversal: pushing opposite to initial trail swivels all 4 casters ~180 deg around
     their vertical kingpin Z axes and orbits all 4 wheel links ~90 mm behind their kingpins.
  3. 90-deg lateral alignment (both guided pure-lateral and unconstrained free-lateral):
     all 4 casters self-align to trail behind motion without flat-cylinder edge-lock.
  4. Mixed starting angles: all 4 casters independently converge to their corner velocity vectors.
  5. Static contact-patch hold: gentle 10 N lateral nudge does not cause drift or jitter.
  6. Floor stability & kinematic integrity: max |dz| < 3.0 mm and exact 45 mm kingpin-to-axle lead.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time

SCRIPT_DIR = Path(__file__).resolve().parent
MODULE_ROOT = SCRIPT_DIR.parents[1]
GENERATORS_DIR = MODULE_ROOT / "scripts" / "generators"
WORLDS_DIR = MODULE_ROOT / "worlds" / "rolltainer"
if str(GENERATORS_DIR) not in sys.path:
    sys.path.insert(0, str(GENERATORS_DIR))

import rolltainer_real_rack_sdf as rr  # noqa: E402
import rolltainer_world_gen as rwg  # noqa: E402

WHEEL_RADIUS_M = 0.0625
SWIVEL_OFFSET_M = 0.0450


def _wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _angle_diff_deg(a_rad: float, b_rad: float) -> float:
    return math.degrees(_wrap_pi(a_rad - b_rad))


def _extract_time_s(block: str) -> float:
    sec = re.search(r"\bsec:\s*(\d+)", block)
    nsec = re.search(r"\bnsec:\s*(\d+)", block)
    return (int(sec.group(1)) if sec else 0) + (int(nsec.group(1)) if nsec else 0) * 1e-9


def _parse_joint_states(text: str) -> list[tuple[float, dict[str, float]]]:
    samples: list[tuple[float, dict[str, float]]] = []
    for msg in text.split("header {")[1:]:
        t = _extract_time_s(msg)
        joints: dict[str, float] = {}
        for jb in msg.split("joint {")[1:]:
            jn = re.search(r'name:\s*"([^"]+)"', jb)
            jp = re.search(r"\bposition:\s*([-+0-9.eE]+)", jb)
            if jn and jp:
                joints[jn.group(1)] = float(jp.group(1))
        if joints:
            samples.append((t, joints))
    return samples


def _parse_pose_frames(text: str) -> list[tuple[float, dict[str, tuple[float, float, float, float]]]]:
    frames: list[tuple[float, dict[str, tuple[float, float, float, float]]]] = []
    for msg in text.split("header {")[1:]:
        t = _extract_time_s(msg)
        poses: dict[str, tuple[float, float, float, float]] = {}
        for pb in msg.split("pose {")[1:]:
            pn = re.search(r'name:\s*"([^"]+)"', pb)
            if not pn:
                continue
            pos = re.search(r"position\s*\{([^}]*)\}", pb)
            ori = re.search(r"orientation\s*\{([^}]*)\}", pb)

            def _ax(blk: str, key: str, default: float = 0.0) -> float:
                mm = re.search(rf"\b{key}:\s*([-+0-9.eE]+)", blk)
                return float(mm.group(1)) if mm else default

            p_blk = pos.group(1) if pos else ""
            o_blk = ori.group(1) if ori else ""
            qx = _ax(o_blk, "x")
            qy = _ax(o_blk, "y")
            qz = _ax(o_blk, "z")
            qw = _ax(o_blk, "w", 1.0)
            yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            poses[pn.group(1)] = (_ax(p_blk, "x"), _ax(p_blk, "y"), _ax(p_blk, "z"), yaw)
        if poses:
            frames.append((t, poses))
    return frames


def _nearest_joint_sample(
    jsamples: list[tuple[float, dict[str, float]]],
    target_t: float,
) -> tuple[float, dict[str, float]]:
    return min(jsamples, key=lambda item: abs(item[0] - target_t))


def _inject_test_harness(
    sdf_text: str,
    force_xyz: tuple[float, float, float],
    torque_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
    guided_world_x: bool = False,
) -> str:
    fx, fy, fz = force_xyz
    tx, ty, tz = torque_xyz
    plugin_world = (
        '    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench">\n'
        "      <persistent>\n"
        "        <entity_name>rolltainer_0::rack_frame_link</entity_name>\n"
        "        <entity_type>link</entity_type>\n"
        f"        <force>{fx:.3f} {fy:.3f} {fz:.3f}</force>\n"
        f"        <torque>{tx:.3f} {ty:.3f} {tz:.3f}</torque>\n"
        "      </persistent>\n"
        "    </plugin>"
    )
    plugin_model = (
        '      <plugin filename="gz-sim-joint-state-publisher-system" '
        'name="gz::sim::systems::JointStatePublisher"/>'
    )
    if guided_world_x:
        # Drive rack_frame_link strictly along cart -Y (== world +X, exact 90 deg to initial trail)
        # while all 4 caster swivel + wheel joints remain 100% free DART rigid bodies on the floor.
        plugin_vel = (
            '      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">\n'
            "        <initial_linear>0.0 -0.45 0.0</initial_linear>\n"
            "        <initial_angular>0.0 0.0 0.0</initial_angular>\n"
            "      </plugin>"
        )
        idx_m = sdf_text.rfind("</model>")
        if idx_m < 0:
            raise ValueError("rolltainer_0 </model> tag not found")
        return sdf_text[:idx_m] + plugin_vel + "\n" + plugin_model + "\n    " + sdf_text[idx_m:]
    idx_m = sdf_text.rfind("</model>")
    if idx_m < 0:
        raise ValueError("rolltainer_0 </model> tag not found")
    sdf_mod = sdf_text[:idx_m] + plugin_model + "\n    " + sdf_text[idx_m:]
    return sdf_mod.replace("</world>", plugin_world + "\n  </world>", 1)


def _run_gz_trial(
    label: str,
    sdf_text: str,
    force_xyz: tuple[float, float, float],
    torque_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
    iters: int = 2500,
    guided_world_x: bool = False,
) -> dict:
    with tempfile.TemporaryDirectory(prefix=f"gz_swivel_{label}_") as td:
        env = os.environ.copy()
        env["HOME"] = os.path.join(td, "home")
        env["XDG_RUNTIME_DIR"] = os.path.join(td, "xdg")
        os.makedirs(env["HOME"], mode=0o700, exist_ok=True)
        os.makedirs(env["XDG_RUNTIME_DIR"], mode=0o700, exist_ok=True)

        wpath = Path(td) / f"{label}.sdf"
        wpath.write_text(
            _inject_test_harness(sdf_text, force_xyz, torque_xyz, guided_world_x=guided_world_x),
            encoding="utf-8",
        )
        js_path = Path(td) / "joint_state.txt"
        pose_path = Path(td) / "dynamic_pose.txt"
        log_path = Path(td) / "gz.log"

        with open(js_path, "w", encoding="utf-8") as fj, open(pose_path, "w", encoding="utf-8") as fp, open(
            log_path, "w", encoding="utf-8"
        ) as fl:
            sub_js = subprocess.Popen(
                ["gz", "topic", "-e", "-t", "/world/rolltainer_pick/model/rolltainer_0/joint_state"],
                stdout=fj,
                stderr=subprocess.DEVNULL,
                env=env,
            )
            sub_pose = subprocess.Popen(
                ["gz", "topic", "-e", "-t", "/world/rolltainer_pick/dynamic_pose/info"],
                stdout=fp,
                stderr=subprocess.DEVNULL,
                env=env,
            )
            try:
                time.sleep(0.30)
                subprocess.run(
                    ["gz", "sim", "-s", "-r", "--iterations", str(iters), str(wpath)],
                    env=env,
                    stdout=fl,
                    stderr=subprocess.STDOUT,
                    check=True,
                    timeout=90,
                )
                time.sleep(0.15)
            finally:
                for p in (sub_js, sub_pose):
                    p.terminate()
                for p in (sub_js, sub_pose):
                    try:
                        p.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        p.kill()

        jsamples = _parse_joint_states(js_path.read_text(encoding="utf-8"))
        pframes = _parse_pose_frames(pose_path.read_text(encoding="utf-8"))
        if len(jsamples) < 10 or len(pframes) < 5:
            raise RuntimeError(
                f"{label}: insufficient telemetry (joint_samples={len(jsamples)}, pose_frames={len(pframes)})\n"
                + log_path.read_text(encoding="utf-8")[-800:]
            )

        rframes = [(t, pf) for t, pf in pframes if "rolltainer_0" in pf and "caster_0_swivel" in pf]
        t0, pf0 = rframes[0]
        t1, pf1 = rframes[-1]
        t_prev, pf_prev = rframes[-2]
        _, j0 = _nearest_joint_sample(jsamples, t0)
        _, j1 = _nearest_joint_sample(jsamples, t1)

        # Verify all joint values are finite (zero solver NaN/explosion).
        for jd in (j0, j1):
            for k, v in jd.items():
                if not math.isfinite(v):
                    raise AssertionError(f"{label}: non-finite joint value {k}={v}")

        m0 = pf0["rolltainer_0"]
        m1 = pf1["rolltainer_0"]
        mp = pf_prev["rolltainer_0"]
        dt_end = max(1e-6, t1 - t_prev)
        vx_w = (m1[0] - mp[0]) / dt_end
        vy_w = (m1[1] - mp[1]) / dt_end
        omega_z = _wrap_pi(m1[3] - mp[3]) / dt_end
        dist_m = math.hypot(m1[0] - m0[0], m1[1] - m0[1])
        max_abs_dz_mm = max(abs(pf["rolltainer_0"][2] - m0[2]) for _, pf in rframes) * 1000.0

        # Transform world linear velocity into cart body frame + compute exact corner velocities v_i = v_cm + w x r_i.
        cy, sy = math.cos(m1[3]), math.sin(m1[3])
        vx_c = cy * vx_w + sy * vy_w
        vy_c = -sy * vx_w + cy * vy_w

        swivel_yaws_deg: list[float] = []
        swivel_joint_delta_deg: list[float] = []
        swivel_align_err_deg: list[float] = []
        wheel_roll_m: list[float] = []
        wheel_lead_m: list[float] = []
        wheel_orbit_disp_m: list[float] = []

        for idx in range(4):
            sw0 = pf0[f"caster_{idx}_swivel"]
            sw1 = pf1[f"caster_{idx}_swivel"]
            wh0 = pf0[f"caster_{idx}_wheel"]
            wh1 = pf1[f"caster_{idx}_wheel"]

            # Local corner velocity in cart frame: v_corner = (vx_c - omega_z * r_y, vy_c + omega_z * r_x)
            vc_x = vx_c - omega_z * sw1[1]
            vc_y = vy_c + omega_z * sw1[0]
            corner_heading = math.atan2(vc_y, vc_x) if math.hypot(vc_x, vc_y) > 1e-4 else 0.0

            swivel_yaws_deg.append(round(math.degrees(_wrap_pi(sw1[3])), 2))
            swivel_joint_delta_deg.append(
                round(math.degrees(_wrap_pi(j1[f"caster_{idx}_swivel_joint"] - j0[f"caster_{idx}_swivel_joint"])), 2)
            )
            swivel_align_err_deg.append(round(_angle_diff_deg(sw1[3], corner_heading), 2))
            wheel_roll_m.append(
                round(abs(j1[f"caster_{idx}_wheel_joint"] - j0[f"caster_{idx}_wheel_joint"]) * WHEEL_RADIUS_M, 4)
            )
            wheel_lead_m.append(round(math.hypot(wh1[0] - sw1[0], wh1[1] - sw1[1]), 4))
            wheel_orbit_disp_m.append(round(math.hypot(wh1[0] - wh0[0], wh1[1] - wh0[1]), 4))

        return {
            "label": label,
            "sim_span_s": round(t1 - t0, 3),
            "travel_m": round(dist_m, 4),
            "cart_dyaw_deg": round(_angle_diff_deg(m1[3], m0[3]), 2),
            "max_abs_dz_mm": round(max_abs_dz_mm, 3),
            "swivel_link_yaw_deg": swivel_yaws_deg,
            "swivel_joint_delta_deg": swivel_joint_delta_deg,
            "swivel_align_err_deg": swivel_align_err_deg,
            "wheel_roll_m": wheel_roll_m,
            "wheel_roll_ratio": [round(w / max(dist_m, 1e-6), 4) for w in wheel_roll_m],
            "wheel_lead_m": wheel_lead_m,
            "wheel_orbit_disp_m": wheel_orbit_disp_m,
        }


def run_all_physics_checks() -> tuple[dict[str, dict], list[str]]:
    results: dict[str, dict] = {}
    failures: list[str] = []

    sdf_real_rack = (WORLDS_DIR / "rolltainer_real_rack.sdf").read_text(encoding="utf-8")
    sdf_pick = (WORLDS_DIR / "rolltainer_pick.sdf").read_text(encoding="utf-8")

    # 1. Forward aligned rolling on rolltainer_real_rack.sdf (+Y_world == +X_cart)
    r_fwd = _run_gz_trial("real_rack_forward_roll", sdf_real_rack, (0.0, 35.0, 0.0), iters=2200)
    results[r_fwd["label"]] = r_fwd
    if r_fwd["travel_m"] < 1.0:
        failures.append(f"forward_roll: travel {r_fwd['travel_m']} m < 1.0 m")
    for idx, ratio in enumerate(r_fwd["wheel_roll_ratio"]):
        if not (0.95 <= ratio <= 1.05):
            failures.append(f"forward_roll: wheel {idx} roll ratio {ratio} outside [0.95, 1.05]")
    if any(abs(a) > 3.0 for a in r_fwd["swivel_link_yaw_deg"]):
        failures.append(f"forward_roll: unexpected swivel drift {r_fwd['swivel_link_yaw_deg']}")

    # 2. 180-deg reversal push opposite to initial trail direction (-Y_world == -X_cart)
    sdf_rev = rr.render_real_rack_world_sdf(
        "rev_180",
        "180-deg reversal verification",
        1.500,
        0.000,
        math.pi / 2.0,
        swivel_yaws_rad=(0.08, -0.08, 0.08, -0.08),
    )
    r_rev = _run_gz_trial("real_rack_reverse_180", sdf_rev, (0.0, -40.0, 0.0), iters=2500)
    results[r_rev["label"]] = r_rev
    if r_rev["travel_m"] < 0.8:
        failures.append(f"reverse_180: travel {r_rev['travel_m']} m < 0.8 m")
    for idx, yaw_deg in enumerate(r_rev["swivel_link_yaw_deg"]):
        if abs(abs(yaw_deg) - 180.0) > 10.0:
            failures.append(f"reverse_180: caster {idx} swivel={yaw_deg} deg not within 10 deg of 180")
    for idx, orbit_m in enumerate(r_rev["wheel_orbit_disp_m"]):
        if orbit_m < 0.080:
            failures.append(f"reverse_180: caster {idx} wheel orbit {orbit_m} m < 0.080 m (expected ~0.090 m)")

    # 3. Guided pure 90-deg lateral push (+X_world == -Y_cart, all 4 casters unconstrained on floor)
    r_lat_g = _run_gz_trial("real_rack_lateral_90_guided", sdf_real_rack, (50.0, 0.0, 0.0), iters=2200, guided_world_x=True)
    results[r_lat_g["label"]] = r_lat_g
    if r_lat_g["travel_m"] < 0.8:
        failures.append(f"lateral_90_guided: travel {r_lat_g['travel_m']} m < 0.8 m")
    for idx, yaw_deg in enumerate(r_lat_g["swivel_link_yaw_deg"]):
        if abs(yaw_deg - (-90.0)) > 8.0:
            failures.append(f"lateral_90_guided: caster {idx} swivel={yaw_deg} deg not within 8 deg of -90")

    # 4. Unconstrained free 90-deg lateral push (no guide joint; proves zero flat-cylinder spin-lock)
    r_lat_f = _run_gz_trial("real_rack_lateral_free", sdf_real_rack, (40.0, 0.0, 0.0), iters=2500)
    results[r_lat_f["label"]] = r_lat_f
    if r_lat_f["travel_m"] < 0.8:
        failures.append(f"lateral_free: travel {r_lat_f['travel_m']} m < 0.8 m (possible edge-lock)")
    for idx, err_deg in enumerate(r_lat_f["swivel_align_err_deg"]):
        if abs(err_deg) > 10.0:
            failures.append(f"lateral_free: caster {idx} align_err={err_deg} deg > 10 deg")

    # 5. Mixed initial swivel angles pushed straight forward
    sdf_mix = rr.render_real_rack_world_sdf(
        "mixed_align",
        "mixed swivel self-alignment",
        1.500,
        0.000,
        math.pi / 2.0,
        swivel_pattern="mixed",
    )
    r_mix = _run_gz_trial("real_rack_mixed_swivel", sdf_mix, (0.0, 40.0, 0.0), iters=2500)
    results[r_mix["label"]] = r_mix
    if r_mix["travel_m"] < 0.8:
        failures.append(f"mixed_swivel: travel {r_mix['travel_m']} m < 0.8 m")
    for idx, err_deg in enumerate(r_mix["swivel_align_err_deg"]):
        if abs(err_deg) > 10.0:
            failures.append(f"mixed_swivel: caster {idx} align_err={err_deg} deg > 10 deg")

    # 6. Static contact-patch hold under gentle 10 N nudge (below ~17 N Hertzian patch breakout)
    r_hold = _run_gz_trial("real_rack_static_hold", sdf_real_rack, (10.0, 0.0, 0.0), iters=1200)
    results[r_hold["label"]] = r_hold
    if r_hold["travel_m"] > 0.02:
        failures.append(f"static_hold: drifted {r_hold['travel_m']} m > 0.02 m under 10 N")

    # 7. Checked-in rolltainer_pick.sdf (reference preset, cart_yaw=0, initial trail -X_world):
    #    push laterally (+Y_world, 45 N) directly on the shipped file -> proves dynamic swivel + rolling.
    r_pick_lat = _run_gz_trial("rolltainer_pick_lateral", sdf_pick, (0.0, 45.0, 0.0), iters=2500)
    results[r_pick_lat["label"]] = r_pick_lat
    if r_pick_lat["travel_m"] < 0.8:
        failures.append(f"rolltainer_pick_lateral: travel {r_pick_lat['travel_m']} m < 0.8 m")
    for idx, err_deg in enumerate(r_pick_lat["swivel_align_err_deg"]):
        if abs(err_deg) > 10.0:
            failures.append(f"rolltainer_pick_lateral: caster {idx} align_err={err_deg} deg > 10 deg")
    if any(abs(yaw_deg) < 35.0 for yaw_deg in r_pick_lat["swivel_link_yaw_deg"]):
        failures.append(f"rolltainer_pick_lateral: casters did not swivel significantly {r_pick_lat['swivel_link_yaw_deg']}")

    # 8. Reference preset 180-deg reversal (cart_yaw=0, slight 0.08 rad offset off dead-center saddle)
    sdf_pick_rev = rwg.render_rolltainer_world_sdf(
        rwg.get_cart_preset("reference"),
        swivel_yaws_rad=(0.08, -0.08, 0.08, -0.08),
    )
    r_pick_rev = _run_gz_trial("rolltainer_pick_reverse_180", sdf_pick_rev, (-40.0, 0.0, 0.0), iters=2500)
    results[r_pick_rev["label"]] = r_pick_rev
    if r_pick_rev["travel_m"] < 0.8:
        failures.append(f"rolltainer_pick_reverse_180: travel {r_pick_rev['travel_m']} m < 0.8 m")
    for idx, yaw_deg in enumerate(r_pick_rev["swivel_link_yaw_deg"]):
        if abs(abs(yaw_deg) - 180.0) > 10.0:
            failures.append(f"rolltainer_pick_reverse_180: caster {idx} swivel={yaw_deg} deg did not flip ~180")
    for idx, orbit_m in enumerate(r_pick_rev["wheel_orbit_disp_m"]):
        if orbit_m < 0.080:
            failures.append(f"rolltainer_pick_reverse_180: caster {idx} wheel orbit {orbit_m} m < 0.080 m")

    # Common stability & kinematic invariants across every single trial
    for label, rec in results.items():
        if rec["max_abs_dz_mm"] >= 3.0:
            failures.append(f"{label}: max_abs_dz={rec['max_abs_dz_mm']} mm >= 3.0 mm")
        for idx, lead in enumerate(rec["wheel_lead_m"]):
            if abs(lead - SWIVEL_OFFSET_M) > 0.002:
                failures.append(f"{label}: caster {idx} lead {lead} m drifted from {SWIVEL_OFFSET_M} m")

    # 9. Hanging-caster turning on default fitted_uniform (1cb7cee 0.018/0.040 baseline) and opt-in loose_spread_est.
    r_hang_def = _run_hanging_turn_trial(
        "real_rack_hanging_turn_fitted_uniform",
        rr.render_real_rack_world_sdf(
            "hang_turn_default",
            "hanging caster turn baseline (fitted_uniform)",
            0.0,
            0.0,
            math.pi / 2.0,
            swivel_pattern="mixed",
            caster_swivel_profile="fitted_uniform",
        ),
    )
    results[r_hang_def["label"]] = r_hang_def
    if max(r_hang_def["swivel_range_deg"]) > 200.0:
        failures.append(f"hanging_turn_default: runaway spin {r_hang_def['swivel_range_deg']} > 200 deg")

    r_hang = _run_hanging_turn_trial(
        "real_rack_hanging_turn_loose_spread_est",
        rr.render_real_rack_world_sdf(
            "hang_turn_loose",
            "hanging caster turn opt-in verification (loose_spread_est)",
            0.0,
            0.0,
            math.pi / 2.0,
            swivel_pattern="mixed",
            caster_swivel_profile="loose_spread_est",
        ),
    )
    results[r_hang["label"]] = r_hang
    if max(r_hang["swivel_range_deg"]) < 25.0:
        failures.append(f"hanging_turn_loose: casters frozen, max swivel range {r_hang['swivel_range_deg']} < 25 deg")
    if max(r_hang["swivel_range_deg"]) > 200.0:
        failures.append(f"hanging_turn_loose: max swivel range {r_hang['swivel_range_deg']} > 200 deg")
    if max(r_hang["p99_speed_degps"]) > 95.0:
        failures.append(f"hanging_turn_loose: max p99 swivel speed {r_hang['p99_speed_degps']} > 95 deg/s")

    # 10. Opt-in fitted_c_1229 (per-corner C fit: 2 free canted casters + 2 stiff casters):
    #     verify both hanging turn swing (free corners swing dynamically while stiff corners stay quiet)
    #     and floor-trailing stability under the 0.61-0.80 deg kingpin cant.
    sdf_fc_hang = rr.render_real_rack_world_sdf(
        "hang_turn_fitted_c",
        "hanging caster turn opt-in verification (fitted_c_1229)",
        0.0,
        0.0,
        math.pi / 2.0,
        swivel_yaws_rad=(1.57, -1.57, 0.0, 0.0),
        caster_swivel_profile="fitted_c_1229",
    )
    r_hang_fc = _run_hanging_turn_trial("real_rack_hanging_turn_fitted_c_1229", sdf_fc_hang)
    results[r_hang_fc["label"]] = r_hang_fc
    if min(r_hang_fc["swivel_range_deg"][:2]) < 30.0:
        failures.append(f"hanging_turn_fitted_c: free casters did not both swing {r_hang_fc['swivel_range_deg']}")
    if max(r_hang_fc["swivel_range_deg"][2:]) > 5.0:
        failures.append(f"hanging_turn_fitted_c: stiff casters moved too much {r_hang_fc['swivel_range_deg']}")
    if max(r_hang_fc["p99_speed_degps"]) > 220.0:
        failures.append(f"hanging_turn_fitted_c: runaway speed {r_hang_fc['p99_speed_degps']}")

    sdf_fc_floor = rr.render_real_rack_world_sdf(
        "lat_free_fitted_c",
        "floor trailing check under fitted_c_1229 kingpin cant",
        1.500,
        0.000,
        math.pi / 2.0,
        caster_swivel_profile="fitted_c_1229",
    )
    r_lat_fc = _run_gz_trial("real_rack_lateral_free_fitted_c_1229", sdf_fc_floor, (45.0, 0.0, 0.0), iters=2500)
    results[r_lat_fc["label"]] = r_lat_fc
    if r_lat_fc["travel_m"] < 0.8:
        failures.append(f"lateral_free_fitted_c: travel {r_lat_fc['travel_m']} m < 0.8 m")
    if r_lat_fc["max_abs_dz_mm"] >= 3.0:
        failures.append(f"lateral_free_fitted_c: max_abs_dz={r_lat_fc['max_abs_dz_mm']} mm >= 3.0 mm")
    for idx, err_deg in enumerate(r_lat_fc["swivel_align_err_deg"]):
        if abs(err_deg) > 10.0:
            failures.append(f"lateral_free_fitted_c: caster {idx} align_err={err_deg} deg > 10 deg")

    return results, failures


def _run_hanging_turn_trial(label: str, sdf_text: str) -> dict:
    """Spin lifted rolltainer_0 in air (+/-1.0 rad/s) and verify hanging casters do not spin freely."""
    sdf_air = re.sub(r'<model name="ground_plane">.*?</model>', "", sdf_text, flags=re.S)
    sdf_air = re.sub(
        r'(<model name="rolltainer_0">\s*<pose>)0\.000 0\.000 0\.000',
        r"\g<1>0.000 0.000 0.500",
        sdf_air,
        count=1,
    )
    plugin_model = (
        '      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">\n'
        "        <topic>/hang/cmd_vel</topic>\n"
        "        <initial_linear>0.0 0.0 0.0</initial_linear>\n"
        "        <initial_angular>0.0 0.0 0.0</initial_angular>\n"
        "      </plugin>\n"
        '      <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>\n'
    )
    idx_m = sdf_air.rfind("</model>")
    if idx_m < 0:
        raise ValueError("rolltainer_0 </model> tag not found")
    sdf_air = sdf_air[:idx_m] + plugin_model + "    " + sdf_air[idx_m:]

    with tempfile.TemporaryDirectory(prefix=f"gz_swivel_{label}_") as td:
        env = os.environ.copy()
        env["HOME"] = os.path.join(td, "home")
        env["XDG_RUNTIME_DIR"] = os.path.join(td, "xdg")
        os.makedirs(env["HOME"], mode=0o700, exist_ok=True)
        os.makedirs(env["XDG_RUNTIME_DIR"], mode=0o700, exist_ok=True)

        wpath = Path(td) / f"{label}.sdf"
        wpath.write_text(sdf_air, encoding="utf-8")
        js_path = Path(td) / "joint_state.txt"
        log_path = Path(td) / "gz.log"

        with open(js_path, "w", encoding="utf-8") as fj, open(log_path, "w", encoding="utf-8") as fl:
            sub_js = subprocess.Popen(
                ["gz", "topic", "-e", "-t", "/world/rolltainer_pick/model/rolltainer_0/joint_state"],
                stdout=fj,
                stderr=subprocess.DEVNULL,
                env=env,
            )
            gz_proc = subprocess.Popen(
                ["gz", "sim", "-s", "-r", str(wpath)],
                stdout=fl,
                stderr=subprocess.STDOUT,
                env=env,
            )
            try:
                time.sleep(1.0)
                schedule = [
                    (0.4, 0.5), (2.2, 1.0), (0.4, 0.5), (0.6, 0.0),
                    (0.4, -0.5), (2.2, -1.0), (0.4, -0.5), (0.6, 0.0),
                ]
                for dur, wz in schedule:
                    subprocess.run(
                        [
                            "gz", "topic", "-t", "/hang/cmd_vel", "-m", "gz.msgs.Twist", "-p",
                            f"linear: {{x: 0.0, y: 0.0, z: 0.0}}, angular: {{x: 0.0, y: 0.0, z: {wz:.3f}}}",
                        ],
                        env=env,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        check=False,
                    )
                    time.sleep(dur)
            finally:
                gz_proc.terminate()
                sub_js.terminate()
                for p in (gz_proc, sub_js):
                    try:
                        p.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        p.kill()

        jsamples = _parse_joint_states(js_path.read_text(encoding="utf-8"))
        if len(jsamples) < 10:
            raise RuntimeError(f"{label}: insufficient joint samples ({len(jsamples)})")
        ranges_deg = []
        p99_degps = []
        for idx in range(4):
            jn = f"caster_{idx}_swivel_joint"
            vals = [s[1][jn] for s in jsamples if jn in s[1]]
            tvals = [s[0] for s in jsamples if jn in s[1]]
            ranges_deg.append(round(math.degrees(max(vals) - min(vals)), 1))
            spds = sorted(
                abs(math.degrees(vals[k] - vals[k - 1])) / max(tvals[k] - tvals[k - 1], 1e-3)
                for k in range(1, len(vals))
                if (tvals[k] - tvals[k - 1]) > 1e-4
            )
            p99 = spds[min(len(spds) - 1, int(0.99 * len(spds)))] if spds else 0.0
            p99_degps.append(round(p99, 1))
        return {
            "label": label,
            "sim_span_s": round(jsamples[-1][0] - jsamples[0][0], 2),
            "travel_m": 0.0,
            "max_abs_dz_mm": 0.0,
            "swivel_link_yaw_deg": [0.0] * 4,
            "swivel_align_err_deg": [0.0] * 4,
            "wheel_roll_ratio": [0.0] * 4,
            "wheel_orbit_disp_m": [0.0] * 4,
            "swivel_range_deg": ranges_deg,
            "p99_speed_degps": p99_degps,
        }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--json", type=Path, default=None, help="Optional output path for JSON measurement receipt")
    args = ap.parse_args(argv)

    results, failures = run_all_physics_checks()
    for label, rec in results.items():
        print(
            f"[{label}] dist={rec['travel_m']:.3f}m dz={rec['max_abs_dz_mm']:.3f}mm "
            f"swivel_deg={rec['swivel_link_yaw_deg']} align_err_deg={rec['swivel_align_err_deg']} "
            f"roll_ratio={rec['wheel_roll_ratio']} orbit_m={rec['wheel_orbit_disp_m']}",
            flush=True,
        )
    summary = {"pass": len(failures) == 0, "trials": results, "failures": failures}
    if args.json is not None:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    if failures:
        for f in failures:
            print(f"FAIL: {f}", file=sys.stderr)
        print("ROLLTAINER_CASTER_SWIVEL_PHYSICS: FAIL", flush=True)
        return 1
    print(f"ROLLTAINER_CASTER_SWIVEL_PHYSICS: PASS ({len(results)}/{len(results)} trials)", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
