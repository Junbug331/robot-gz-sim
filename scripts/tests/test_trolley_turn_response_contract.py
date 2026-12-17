#!/usr/bin/env python3
"""Offline contract & math unit tests for trolley_cart body turn-response fidelity.

Runs without Docker or Gazebo. Verifies:
  1. trolley_cart.urdf.xacro pins calibrated torque-PI gains (wheel_kp=20.0, wheel_ki=45.0),
     reflected hub-motor drive-wheel inertia (ixx=iyy=0.014, izz=0.025) satisfying rigid-body
     triangle inequalities and 1 ms explicit discrete-time stability even for an unloaded wheel,
     balanced mixed-sign init_swivel_rad, and unchanged forward tau_motor_s=0.045 / decel=59.064.
  2. smart_cart/FIDELITY.md records A-DYN-4 with valid register status vocabulary.
  3. verify_trolley_turn_response.py math helpers and Gate 0 evaluator:
     - RED: reject the prior slow-turn response (wn=3.5, +31.9% overshoot, 46 deg sine lag).
     - GREEN: pass the calibrated fast-turn response (wn=10, zeta=0.4, 14 deg sine lag, tau=0.045).
     - EDGE: reject NaN/empty/non-finite inputs cleanly without crashing.
  4. Generic simulator files carry zero consumer/rig-specific tokens.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

MODULE_ROOT = Path(__file__).resolve().parents[2]
TROLLEY_XACRO = MODULE_ROOT / "models" / "trolley_cart" / "trolley_cart.urdf.xacro"
SMART_CART_FIDELITY = MODULE_ROOT / "adapters" / "agent_drive" / "robots" / "smart_cart" / "FIDELITY.md"
GATE_SCRIPT = MODULE_ROOT / "scripts" / "checks" / "verify_trolley_turn_response.py"
XACRO_NS = "http://www.ros.org/wiki/xacro"

sys.path.insert(0, str(MODULE_ROOT / "scripts" / "checks"))
import verify_trolley_turn_response as turn_gate  # noqa: E402


def _simulate_2nd_order(u_seq: list[float], wn: float, zeta: float, gain: float, delay_ticks: int, dt_s: float = 0.02) -> list[float]:
    x = 0.0
    xd = 0.0
    sub = 20
    h = dt_s / float(sub)
    out: list[float] = []
    for i in range(len(u_seq)):
        u = u_seq[i - delay_ticks] if i >= delay_ticks else 0.0
        for _ in range(sub):
            xdd = wn * wn * (gain * u - x) - 2.0 * zeta * wn * xd
            xd += xdd * h
            x += xd * h
        out.append(x)
    return out


class TrolleyTurnResponseContractTests(unittest.TestCase):
    def test_trolley_xacro_torque_pi_inertia_stability_and_balanced_casters(self) -> None:
        root = ET.parse(TROLLEY_XACRO).getroot()
        args = {el.attrib["name"]: el.attrib.get("default", "") for el in root.findall(f"{{{XACRO_NS}}}arg")}
        kp = float(args["wheel_kp"])
        ki = float(args["wheel_ki"])
        self.assertAlmostEqual(kp, 20.0, places=4)
        self.assertAlmostEqual(ki, 45.0, places=4)
        self.assertEqual(args["use_torque_control"], "true")

        # Forward dynamics and watchdog-stop invariants must stay untouched.
        plugin = next(p for p in root.findall(".//plugin") if p.attrib.get("name") == "gazebo_sim::DiffDriveFidelityPlugin")
        self.assertAlmostEqual(float(plugin.findtext("tau_motor_s", "0")), 0.045, places=6)
        self.assertAlmostEqual(float(plugin.findtext("accel_limit_rad_s2", "0")), 59.064, places=4)
        self.assertAlmostEqual(float(plugin.findtext("decel_limit_rad_s2", "0")), 59.064, places=4)
        self.assertAlmostEqual(float(plugin.findtext("max_wheel_speed_rad_s", "0")), 37.638, places=4)

        # Drive-wheel inertial tensor: positive definite, triangle inequality, 1 ms explicit PI stability.
        dw_macro = next(
            m for m in root.findall(f"{{{XACRO_NS}}}macro") if m.attrib.get("name") == "drive_wheel"
        )
        inertia = dw_macro.find(".//link/inertial/inertia")
        self.assertIsNotNone(inertia)
        ixx = float(inertia.attrib["ixx"])
        iyy = float(inertia.attrib["iyy"])
        izz = float(inertia.attrib["izz"])
        self.assertGreater(ixx, 0.0)
        self.assertGreater(iyy, 0.0)
        self.assertGreater(izz, 0.0)
        self.assertGreater(ixx + iyy, izz, "drive_wheel inertia violates ixx + iyy > izz")
        self.assertGreater(ixx + izz, iyy, "drive_wheel inertia violates ixx + izz > iyy")
        self.assertGreater(iyy + izz, ixx, "drive_wheel inertia violates iyy + izz > ixx")

        # 1 ms explicit DART stability on a completely unloaded/slipping wheel (no ground inertia).
        dt_s = 0.001
        stab_ratio = kp * dt_s / izz
        self.assertLessEqual(stab_ratio, 0.85, f"kp*dt/izz={stab_ratio:.3f} exceeds 0.85 monotone margin")
        # Characteristic polynomial of [[1 - kp*dt/izz, dt/izz], [-ki*dt, 1]]:
        trace = (1.0 - kp * dt_s / izz) + 1.0
        det = (1.0 - kp * dt_s / izz) + (ki * dt_s * dt_s / izz)
        disc = trace * trace - 4.0 * det
        self.assertGreaterEqual(disc, 0.0, "unloaded 1 ms wheel poles must stay real non-oscillatory")
        eig1 = 0.5 * (trace - math.sqrt(disc))
        eig2 = 0.5 * (trace + math.sqrt(disc))
        self.assertGreater(eig1, 0.10, f"fastest unloaded 1 ms pole {eig1:.4f} too close to 0")
        self.assertLess(eig2, 1.0, f"slowest unloaded 1 ms pole {eig2:.4f} >= 1.0")

        # Balanced mixed-sign initial caster swivel angles (zero net startup bias).
        casters = {el.attrib["prefix"]: el.attrib["init_swivel_rad"] for el in root.findall(f"{{{XACRO_NS}}}swivel_caster")}
        self.assertEqual(set(casters.keys()), {"front_left", "front_right", "rear_left", "rear_right"})
        inits = {}
        for k, expr in casters.items():
            val_str = expr.split("if")[0].strip().lstrip("${").strip()
            inits[k] = float(val_str)
        self.assertTrue(any(v > 0.0 for v in inits.values()) and any(v < 0.0 for v in inits.values()))
        self.assertAlmostEqual(sum(inits.values()), 0.0, places=6)

    def test_smart_cart_fidelity_register_records_a_dyn_4(self) -> None:
        text = SMART_CART_FIDELITY.read_text(encoding="utf-8")
        line = next((ln for ln in text.splitlines() if ln.startswith("| A-DYN-4 |")), None)
        self.assertIsNotNone(line, "smart_cart/FIDELITY.md missing A-DYN-4 row")
        cols = [c.strip() for c in line.strip().strip("|").split("|")]
        self.assertEqual(len(cols), 8)
        status_first = cols[6].split()[0]
        self.assertIn(status_first, ("SAME", "GAP", "INTENDED", "UNKNOWN"))
        self.assertEqual(cols[7].split()[0], "ROBOT")

    def test_turn_gate_rejects_slow_before_plant_and_passes_calibrated_plant(self) -> None:
        dt_s = 0.02
        u_step = [0.0] * 15 + [-0.52] * 110 + [0.0] * 50
        t_step = [i * dt_s for i in range(len(u_step))]
        omega = 2.7
        amp = 0.15
        period_s = 2.0 * math.pi / omega
        t_sine = [i * dt_s for i in range(int(round(5.0 * period_s / dt_s)))]
        u_sine = [amp * math.sin(omega * t) for t in t_sine]

        # RED case: prior slow simulated cart (wn=3.5, zeta=0.35, delay=0.06s, sine lag ~45 deg).
        y_step_red = _simulate_2nd_order(u_step, wn=3.5, zeta=0.35, gain=1.0, delay_ticks=3, dt_s=dt_s)
        y_sine_red = [1.27 * amp * math.sin(omega * t - math.radians(46.0)) for t in t_sine]
        fit_red = turn_gate.fit_second_order_turn(u_step, y_step_red, dt_s=dt_s)
        step_red = turn_gate.measure_step_metrics(t_step, y_step_red, -0.52, 0.30, 2.50, 3.45)
        sine_red = turn_gate.measure_sine_response(t_sine, y_sine_red, omega, amp, period_s, 4.0 * period_s)
        ok_red, fails_red = turn_gate.evaluate_turn_gate(fit_red, step_red, sine_red, fwd_tau_s=0.045)
        self.assertFalse(ok_red, "Gate 0 MUST fail on slow wn=3.5 / 46 deg BEFORE plant")
        self.assertGreaterEqual(len(fails_red), 3)

        # GREEN case: calibrated plant (wn=10.0, zeta=0.55, delay=0.02s, sine lag=14.4 deg, fwd tau=0.045s).
        y_step_grn = _simulate_2nd_order(u_step, wn=10.0, zeta=0.55, gain=1.0, delay_ticks=1, dt_s=dt_s)
        y_sine_grn = [1.04 * amp * math.sin(omega * t - math.radians(14.4)) for t in t_sine]
        fit_grn = turn_gate.fit_second_order_turn(u_step, y_step_grn, dt_s=dt_s)
        step_grn = turn_gate.measure_step_metrics(t_step, y_step_grn, -0.52, 0.30, 2.50, 3.45)
        sine_grn = turn_gate.measure_sine_response(t_sine, y_sine_grn, omega, amp, period_s, 4.0 * period_s)
        ok_grn, fails_grn = turn_gate.evaluate_turn_gate(fit_grn, step_grn, sine_grn, fwd_tau_s=0.045)
        self.assertTrue(ok_grn, f"Gate 0 failed on calibrated GREEN plant: {fails_grn}")
        self.assertAlmostEqual(sine_grn.phase_lag_deg, 14.4, delta=0.3)
        self.assertAlmostEqual(sine_grn.gain, 1.04, delta=0.02)

        # Forward 1st-order fitter check (0.045 s lag + 1 tick delay).
        u_fwd = [0.0] * 10 + [0.60] * 60 + [0.0] * 40
        y_fwd: list[float] = []
        v_cur = 0.0
        alpha = 1.0 - math.exp(-dt_s / 0.045)
        for i in range(len(u_fwd)):
            u_in = u_fwd[i - 1] if i >= 1 else 0.0
            v_cur += alpha * (u_in - v_cur)
            y_fwd.append(v_cur)
        fwd_rms, fwd_delay, fwd_tau = turn_gate.fit_first_order_forward(u_fwd, y_fwd, dt_s=dt_s)
        self.assertLess(fwd_rms, 1e-4)
        self.assertAlmostEqual(fwd_delay, 0.02, places=4)
        self.assertAlmostEqual(fwd_tau, 0.045, places=4)

    def test_turn_gate_handles_nan_and_empty_inputs_safely(self) -> None:
        bad_fit = turn_gate.fit_second_order_turn([0.0, float("nan")], [0.0, 0.0])
        bad_step = turn_gate.measure_step_metrics([], [], -0.52, 0.3, 2.5, 3.4)
        bad_sine = turn_gate.measure_sine_response([0.0], [float("nan")], 2.7, 0.15, 1.0, 4.0)
        ok, fails = turn_gate.evaluate_turn_gate(bad_fit, bad_step, bad_sine, fwd_tau_s=float("nan"))
        self.assertFalse(ok)
        self.assertGreaterEqual(len(fails), 4)

    def test_generic_simulator_files_remain_neutral(self) -> None:
        forbidden = ("agent" + "_drive", "ulamr" + "_a600", "kt" + "_powerbrains", "192.168." + "0.93", "192.168." + "0.85")
        for path in (TROLLEY_XACRO, GATE_SCRIPT):
            text_lc = path.read_text(encoding="utf-8").lower()
            for tok in forbidden:
                self.assertNotIn(tok, text_lc, f"forbidden token {tok!r} leaked into {path}")


if __name__ == "__main__":
    unittest.main()
