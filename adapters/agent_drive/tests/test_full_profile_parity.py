#!/usr/bin/env python3
"""Full-key parity contract: every simulated robot profile must be generated from its
real robot profile in agent_drive/config/<Robot>/ plus ONLY the documented simulator
overlay in adapters/agent_drive/profile_overlays.yaml.

Fails by exact file::dotted.key name on any missing, different, or undocumented extra key
across main.yaml, motor.yaml, surge_planner_2d_pointcloud.yaml, and collision_prevention.json.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

import yaml

TEST_DIR = Path(__file__).resolve().parent
ADAPTER_DIR = TEST_DIR.parent
SIM_ROOT = ADAPTER_DIR.parents[1]
SCRIPTS_DIR = ADAPTER_DIR / "scripts"

sys.path.insert(0, str(SCRIPTS_DIR))
import generate_sim_profile as gsp  # noqa: E402
import stage_robot_profile as stager  # noqa: E402


def _find_agent_drive_root() -> Path | None:
    env = os.environ.get("AGENT_DRIVE_ROOT", "").strip()
    candidates = [Path(env)] if env else []
    candidates.extend([
        SIM_ROOT.parent / "agent_drive",
        Path("/home/rovi/agent_drive_ws/agent_drive"),
        Path("/root/workspace/agent_drive"),
    ])
    for cand in candidates:
        if cand and (cand / "config" / "Smart-Cart" / "main.yaml").is_file():
            return cand.resolve()
    return None


class TestFullProfileParity(unittest.TestCase):
    def test_overlay_registry_schema_and_safety_invariants(self) -> None:
        registry = gsp.load_overlay_registry(ADAPTER_DIR)
        profiles = registry["profiles"]
        self.assertGreaterEqual(len(profiles), 15)
        for pname in profiles:
            spec = gsp.resolve_profile_overlay(registry, pname)
            # Every non-slam_only motor overlay must enforce false wheel polarity in Gazebo.
            if not spec["omit_motor_yaml"]:
                mset = spec["motor_yaml"]["set"]
                self.assertIs(mset["calibration.invert_left"]["value"], False, pname)
                self.assertIs(mset["calibration.invert_right"]["value"], False, pname)
            # No overlay may set any *_listen key to 'all'.
            for k, entry in spec["main_yaml"]["set"].items():
                leaf = k.rsplit(".", 1)[-1]
                if leaf.endswith("_listen") or leaf == "listen":
                    self.assertNotEqual(str(entry["value"]).strip().lower(), "all", f"{pname}:{k}")

    def test_all_checked_in_profiles_match_real_plus_overlay_every_key(self) -> None:
        ad_root = _find_agent_drive_root()
        if ad_root is None:
            self.skipTest("agent_drive checkout not present (set AGENT_DRIVE_ROOT)")
        registry = gsp.load_overlay_registry(ADAPTER_DIR)
        checked_in = [p for p, s in registry["profiles"].items() if bool(s.get("checked_in", False))]
        self.assertGreaterEqual(len(checked_in), 13)
        for pname in checked_in:
            with self.subTest(profile=pname):
                violations = gsp.compare_profile_against_real(
                    ADAPTER_DIR, ad_root, pname, ADAPTER_DIR / "config" / pname
                )
                self.assertEqual(
                    violations,
                    [],
                    msg=f"Profile '{pname}' drifted from real profile + overlay:\n  " + "\n  ".join(violations),
                )

    def test_stage_robot_profile_generates_dynamically_from_agent_drive_and_propagates_new_keys(self) -> None:
        ad_root = _find_agent_drive_root()
        if ad_root is None:
            self.skipTest("agent_drive checkout not present (set AGENT_DRIVE_ROOT)")
        with tempfile.TemporaryDirectory(prefix="dyn_profile_cure_") as tmp:
            tmp_path = Path(tmp)
            # 1. Stage-only robots (leadshine2, leadshine3, kt_cart) generate cleanly from real profiles.
            for pname in ("leadshine2", "leadshine3", "kt_cart"):
                with self.subTest(staged_profile=pname):
                    out_dir = tmp_path / f"staged_{pname}"
                    stager.stage_profile(
                        ADAPTER_DIR, SIM_ROOT, pname, pname, out_dir, agent_drive_root=ad_root
                    )
                    meta = json.loads((out_dir / "staged_meta.json").read_text(encoding="utf-8"))
                    self.assertTrue(meta["generated_from_agent_drive"])
                    violations = gsp.compare_profile_against_real(ADAPTER_DIR, ad_root, pname, out_dir)
                    self.assertEqual(violations, [], msg="\n".join(violations))

            # 2. A brand-new key added to the real Smart-Cart profile arrives automatically without editing robot-gz-sim.
            fake_ad = tmp_path / "fake_ad"
            shutil.copytree(ad_root / "config" / "Smart-Cart", fake_ad / "config" / "Smart-Cart")
            real_main_path = fake_ad / "config" / "Smart-Cart" / "main.yaml"
            real_main_doc = yaml.safe_load(real_main_path.read_text(encoding="utf-8"))
            real_main_doc["brand_new_real_key_from_future_pr"] = {"threshold_m": 0.042, "enabled": True}
            real_main_path.write_text(yaml.safe_dump(real_main_doc, sort_keys=False), encoding="utf-8")

            out_sc = tmp_path / "staged_smart_cart_new_key"
            stager.stage_profile(
                ADAPTER_DIR, SIM_ROOT, "smart_cart", "smart_cart", out_sc, agent_drive_root=fake_ad
            )
            staged_main = yaml.safe_load((out_sc / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(
                staged_main["brand_new_real_key_from_future_pr"],
                {"threshold_m": 0.042, "enabled": True},
            )
            self.assertEqual(gsp.compare_profile_against_real(ADAPTER_DIR, fake_ad, "smart_cart", out_sc), [])

    def test_parity_fails_by_exact_key_name_on_missing_diff_extra_or_open_listen(self) -> None:
        ad_root = _find_agent_drive_root()
        if ad_root is None:
            self.skipTest("agent_drive checkout not present (set AGENT_DRIVE_ROOT)")
        with tempfile.TemporaryDirectory(prefix="mut_parity_") as tmp:
            sim_copy = Path(tmp) / "smart_cart"
            shutil.copytree(ADAPTER_DIR / "config" / "smart_cart", sim_copy)

            # Mutate main.yaml: delete min_pts_far_dist + settle_rgr_pos_thresh, add undocumented extra key, open listen.
            main_p = sim_copy / "main.yaml"
            mdoc = yaml.safe_load(main_p.read_text(encoding="utf-8"))
            mdoc.pop("min_pts_far_dist", None)
            mdoc["nav_params"]["docking"].pop("settle_rgr_pos_thresh", None)
            mdoc["undocumented_sim_knob"] = 999
            mdoc["rgr_action_link_listen"] = "all"
            main_p.write_text(yaml.safe_dump(mdoc, sort_keys=False), encoding="utf-8")

            # Mutate motor.yaml: change follow.distance_m back to stale 1.15.
            mot_p = sim_copy / "motor.yaml"
            motdoc = yaml.safe_load(mot_p.read_text(encoding="utf-8"))
            motdoc["follow"]["distance_m"] = 1.15
            mot_p.write_text(yaml.safe_dump(motdoc, sort_keys=False), encoding="utf-8")

            violations = gsp.compare_profile_against_real(ADAPTER_DIR, ad_root, "smart_cart", sim_copy)
            joined = "\n".join(violations)
            self.assertIn("smart_cart/main.yaml::min_pts_far_dist: MISSING", joined)
            self.assertIn("smart_cart/main.yaml::nav_params.docking.settle_rgr_pos_thresh: MISSING", joined)
            self.assertIn("smart_cart/main.yaml::undocumented_sim_knob: EXTRA", joined)
            self.assertIn("network-opening listen key 'rgr_action_link_listen='all''", joined)
            self.assertIn("smart_cart/motor.yaml::follow.distance_m: DIFFERS", joined)


if __name__ == "__main__":
    unittest.main()
