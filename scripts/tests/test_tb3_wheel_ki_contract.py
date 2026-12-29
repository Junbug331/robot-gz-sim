#!/usr/bin/env python3
"""Contract test for TurtleBot3 Waffle Pi calibrated wheel PI integral gain.

Pins the real-recording-calibrated ``wheel_ki`` default (3.7 N*m/rad, with
``wheel_kp=0.20``) on both TurtleBot3 Waffle Pi models (``tb3_pi_omx`` and
``tb3_pi_so101``) while verifying that ``tb3_burger_omx`` (unmeasured XL430
hardware) stays untouched.
"""

from __future__ import annotations

import pathlib
import re
import unittest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
_ARG_RE = re.compile(r'<xacro:arg\s+name="([^"]+)"\s+default="([^"]*)"\s*/>')


def _parse_xacro_args(path: pathlib.Path) -> dict[str, str]:
    return dict(_ARG_RE.findall(path.read_text(encoding="utf-8")))


class Tb3WheelKiContractTest(unittest.TestCase):
    def test_waffle_pi_models_pin_calibrated_wheel_ki(self) -> None:
        for model in ("tb3_pi_omx", "tb3_pi_so101"):
            xacro = REPO_ROOT / "models" / model / f"{model}.urdf.xacro"
            args = _parse_xacro_args(xacro)
            self.assertAlmostEqual(float(args["wheel_kp"]), 0.20, places=6, msg=model)
            self.assertAlmostEqual(float(args["wheel_ki"]), 3.7, places=6, msg=model)
            # Integrator unwind time constant kp / ki <= 60 ms (matches real Waffle Pi stops).
            tau_s = float(args["wheel_kp"]) / float(args["wheel_ki"])
            self.assertLessEqual(tau_s, 0.060, msg=f"{model} kp/ki={tau_s:.3f}s")

    def test_burger_model_pins_calibrated_wheel_ki(self) -> None:
        # Commit 63baf95 calibrated tb3_burger_omx wheel_ki to 3.7 (documented in models/MANIPULATOR_FIDELITY.md).
        xacro = REPO_ROOT / "models" / "tb3_burger_omx" / "tb3_burger_omx.urdf.xacro"
        args = _parse_xacro_args(xacro)
        self.assertAlmostEqual(float(args["wheel_kp"]), 0.15, places=6)
        self.assertAlmostEqual(float(args["wheel_ki"]), 3.7, places=6)

    def test_waffle_pi_fidelity_registers_record_stop_calibration(self) -> None:
        robot_dirs = [p for p in sorted((REPO_ROOT / "adapters").glob("*/robots")) if p.is_dir()]
        self.assertTrue(robot_dirs, "no adapter robots directory found under adapters/")
        for model in ("tb3_pi_omx", "tb3_pi_so101"):
            fidelity = (robot_dirs[0] / model / "FIDELITY.md").read_text(encoding="utf-8")
            self.assertIn("C-M2", fidelity, msg=model)
            self.assertIn("wheel_ki=3.7", fidelity, msg=model)


if __name__ == "__main__":
    unittest.main()
