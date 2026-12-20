#!/usr/bin/env python3
"""Unit and mutation-falsification tests for check_adapter_profile_parity.py."""

from __future__ import annotations

import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

import yaml

SIM_ROOT = Path(__file__).resolve().parents[3]
SCRIPTS_DIR = SIM_ROOT / "adapters" / "agent_drive" / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import check_adapter_profile_parity as parity  # noqa: E402


def _clone_minimal_sim_tree(dst: Path) -> None:
    """Copy adapters/agent_drive/{config,robots} and models/*/{model.yaml,model.stl} into dst."""
    ad_src = SIM_ROOT / "adapters" / "agent_drive"
    ad_dst = dst / "adapters" / "agent_drive"
    shutil.copytree(ad_src / "config", ad_dst / "config")
    shutil.copytree(ad_src / "robots", ad_dst / "robots")
    for my in (SIM_ROOT / "models").glob("*/model.yaml"):
        rel_dir = my.parent.relative_to(SIM_ROOT)
        (dst / rel_dir).mkdir(parents=True, exist_ok=True)
        shutil.copy2(my, dst / rel_dir / "model.yaml")
        stl = my.parent / "model.stl"
        if stl.is_file():
            shutil.copy2(stl, dst / rel_dir / "model.stl")


class AdapterProfileParityTests(unittest.TestCase):
    def test_live_repository_passes_all_profiles(self) -> None:
        report = parity.audit_adapter_profiles(SIM_ROOT)
        self.assertTrue(report["ok"], f"unexpected parity findings: {report['findings']}")
        self.assertEqual(report["profiles_checked"], len(parity.PROFILE_TO_ROBOT))
        self.assertEqual(report["findings"], [])

        proc = subprocess.run(
            [sys.executable, str(SCRIPTS_DIR / "check_adapter_profile_parity.py"), "--json"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        parsed = json.loads(proc.stdout)
        self.assertTrue(parsed["ok"])

    def test_mutations_fail_closed_for_every_drift_class(self) -> None:
        with tempfile.TemporaryDirectory(prefix="parity_mut_") as tmp:
            root = Path(tmp) / "sim"
            _clone_minimal_sim_tree(root)
            cfg_root = root / "adapters" / "agent_drive" / "config"

            # 1. Wheel base drift + missing stl27l r2r fields + non-loopback IP
            sc_main_p = cfg_root / "smart_cart" / "main.yaml"
            sc_main = yaml.safe_load(sc_main_p.read_text(encoding="utf-8"))
            sc_main["wheel_base"] = 0.350
            sc_main.pop("surge_r2r_obstacles", None)
            sc_main["lidar"]["lidar_0"]["lidar_ip"] = "192.168.0.85"
            sc_main_p.write_text(yaml.safe_dump(sc_main), encoding="utf-8")

            # 2. Stale model.stl on lifter + rotated b_T_l0
            lf_dir = cfg_root / "ulamr_a600_vesc"
            (lf_dir / "model.stl").write_bytes(b"corrupted-stl")
            lf_main_p = lf_dir / "main.yaml"
            lf_main = yaml.safe_load(lf_main_p.read_text(encoding="utf-8"))
            lf_main["sensor_extrinsics"]["b_T_l0"][3] += 0.05
            lf_main_p.write_text(yaml.safe_dump(lf_main), encoding="utf-8")

            # 3. Sibling filter_mode drift
            sc2_main_p = cfg_root / "smart_cart2" / "main.yaml"
            sc2_main = yaml.safe_load(sc2_main_p.read_text(encoding="utf-8"))
            sc2_main["filter_mode"] = "fir"
            sc2_main_p.write_text(yaml.safe_dump(sc2_main), encoding="utf-8")

            # 4. Unmapped orphan profile dir
            (cfg_root / "unregistered_robot").mkdir()

            report = parity.audit_adapter_profiles(root)
            self.assertFalse(report["ok"])
            codes = {f["code"] for f in report["findings"]}
            for expected in (
                "WHEEL_BASE_DRIFT",
                "MISSING_STL27L_R2R_FIELDS",
                "NON_LOOPBACK_IP",
                "MODEL_STL_DRIFT",
                "B_T_L0_XYZ_DRIFT",
                "SIBLING_PARITY_DRIFT",
                "UNMAPPED_PROFILE",
            ):
                self.assertIn(expected, codes, f"missing expected drift code {expected}; got {codes}")

    def test_optional_agent_drive_root_detects_source_profile_filter_drift(self) -> None:
        with tempfile.TemporaryDirectory(prefix="parity_src_") as tmp:
            root = Path(tmp) / "sim"
            ad_fake = Path(tmp) / "fake_ad"
            _clone_minimal_sim_tree(root)
            src_cart = ad_fake / "config" / "Smart-Cart"
            src_cart.mkdir(parents=True)
            (src_cart / "main.yaml").write_text(
                yaml.safe_dump({"wheel_base": 0.288, "wheel_radius": 0.0855, "filter_mode": "fir"}),
                encoding="utf-8",
            )
            report = parity.audit_adapter_profiles(root, agent_drive_root=ad_fake)
            self.assertFalse(report["ok"])
            self.assertTrue(
                any(f["profile"] == "smart_cart" and f["code"] == "SOURCE_PROFILE_DRIFT" for f in report["findings"]),
                report["findings"],
            )


if __name__ == "__main__":
    unittest.main()
