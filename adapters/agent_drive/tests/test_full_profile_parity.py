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
        *(p / "agent_drive" for p in SIM_ROOT.parents[:4]),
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
        simulated_sources = {str(pspec["source_profile"]) for pspec in profiles.values()}
        unsimulated = registry.get("unsimulated_profiles") or {}
        self.assertIsInstance(unsimulated, dict)
        for src, meta in unsimulated.items():
            self.assertIsInstance(meta, dict, f"unsimulated_profiles.{src} must be a mapping")
            self.assertTrue(str(meta.get("reason", "")).strip(), f"unsimulated_profiles.{src} needs a non-empty reason")
            self.assertNotIn(
                src,
                simulated_sources,
                f"unsimulated_profiles.{src} must not duplicate a simulated profile in profiles",
            )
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

            # Mutate motor.yaml: change follow.distance_m away from real Smart-Cart value.
            mot_p = sim_copy / "motor.yaml"
            motdoc = yaml.safe_load(mot_p.read_text(encoding="utf-8"))
            motdoc["follow"]["distance_m"] = 0.99
            mot_p.write_text(yaml.safe_dump(motdoc, sort_keys=False), encoding="utf-8")

            violations = gsp.compare_profile_against_real(ADAPTER_DIR, ad_root, "smart_cart", sim_copy)
            joined = "\n".join(violations)
            self.assertIn("smart_cart/main.yaml::min_pts_far_dist: MISSING", joined)
            self.assertIn("smart_cart/main.yaml::nav_params.docking.settle_rgr_pos_thresh: MISSING", joined)
            self.assertIn("smart_cart/main.yaml::undocumented_sim_knob: EXTRA", joined)
            self.assertIn("network-opening listen key 'rgr_action_link_listen='all''", joined)
            self.assertIn("smart_cart/motor.yaml::follow.distance_m: DIFFERS", joined)

    def test_every_shipped_real_tool_config_covered_and_matches_staged_arm_copy(self) -> None:
        ad_root = _find_agent_drive_root()
        if ad_root is None:
            self.skipTest("agent_drive checkout not present (set AGENT_DRIVE_ROOT)")
        registry = gsp.load_overlay_registry(ADAPTER_DIR)
        source_to_profiles: dict[str, list[str]] = {}
        for pname, pspec in registry["profiles"].items():
            source_to_profiles.setdefault(str(pspec["source_profile"]), []).append(pname)

        # Every real agent_drive/config/<Robot>/tools/*/config.yaml must be covered by at least one overlay profile,
        # unless explicitly declared under unsimulated_profiles with a non-empty reason.
        unsimulated = registry.get("unsimulated_profiles") or {}
        for src in sorted(unsimulated):
            self.assertTrue(
                (ad_root / src).is_dir(),
                msg=f"unsimulated_profiles entry '{src}' does not exist in {ad_root}",
            )

        real_tool_cfgs = sorted((ad_root / "config").glob("*/tools/*/config.yaml"))
        self.assertGreaterEqual(len(real_tool_cfgs), 10)
        all_real_tool_sources = sorted({f"config/{p.parents[2].name}" for p in real_tool_cfgs})
        covered_sources = []
        for src in all_real_tool_sources:
            if src in unsimulated:
                continue
            self.assertIn(
                src,
                source_to_profiles,
                msg=f"Real arm/tool profile '{src}' has tools/*/config.yaml but no entry in profile_overlays.yaml (neither profiles nor unsimulated_profiles)",
            )
            covered_sources.append(src)

        # Verify generated + staged (--enable-arm --enable-gripper) copies match real tools/*/config.yaml + overlay.
        with tempfile.TemporaryDirectory(prefix="tools_parity_") as tmp:
            tmp_path = Path(tmp)
            for src in covered_sources:
                for pname in source_to_profiles[src]:
                    with self.subTest(profile=pname, source=src):
                        spec = gsp.resolve_profile_overlay(registry, pname)
                        # 1. Generator output (covers tb3_burger_so101 and smart_cart_b601 even without checked-in config/)
                        gen_dir = tmp_path / f"gen_{pname}"
                        gsp.generate_profile(ADAPTER_DIR, SIM_ROOT, ad_root, pname, gen_dir)
                        gen_viols = gsp.compare_profile_against_real(ADAPTER_DIR, ad_root, pname, gen_dir)
                        self.assertEqual(gen_viols, [], msg=f"generated {pname}:\n  " + "\n  ".join(gen_viols))

                        # 2. Staged copy with --enable-arm --enable-gripper for every profile with a robot descriptor
                        if (ADAPTER_DIR / "robots" / f"{spec['robot_stem']}.robot.yaml").is_file():
                            out_dir = tmp_path / f"staged_{pname}"
                            stager.stage_profile(
                                ADAPTER_DIR,
                                SIM_ROOT,
                                pname,
                                spec["robot_stem"],
                                out_dir,
                                enable_arm=True,
                                enable_gripper=True,
                                agent_drive_root=ad_root,
                            )
                            staged_viols = gsp.compare_profile_against_real(ADAPTER_DIR, ad_root, pname, out_dir)
                            tool_viols = [v for v in staged_viols if "/tools/" in v]
                            self.assertEqual(
                                tool_viols,
                                [],
                                msg=f"staged {pname} (--enable-arm --enable-gripper) drifted:\n  "
                                + "\n  ".join(tool_viols),
                            )

    def test_stage_auto_resolves_agent_drive_tree_without_flag_for_carts_and_lifter(self) -> None:
        ad_root = _find_agent_drive_root()
        if ad_root is None:
            self.skipTest("agent_drive checkout not present (set AGENT_DRIVE_ROOT)")
        with tempfile.TemporaryDirectory(prefix="auto_resolve_ad_") as tmp:
            tmp_path = Path(tmp)
            # Build a fake agent_drive worktree with a mutated footprint, planner x_min, and CP marker.
            fake_ad = tmp_path / "ad_worktree"
            (fake_ad / "app").mkdir(parents=True)
            (fake_ad / "CMakeLists.txt").write_text("# synthetic test root\n", encoding="utf-8")
            shutil.copytree(ad_root / "config" / "Smart-Cart", fake_ad / "config" / "Smart-Cart")
            shutil.copytree(ad_root / "config" / "ULAMR-A600-VESC", fake_ad / "config" / "ULAMR-A600-VESC")
            shutil.copytree(ad_root / "config" / "TurtleBot3-SO101", fake_ad / "config" / "TurtleBot3-SO101")

            sc_main_p = fake_ad / "config" / "Smart-Cart" / "main.yaml"
            sc_main = yaml.safe_load(sc_main_p.read_text(encoding="utf-8"))
            sc_main["robot_footprint"] = {
                "vertices": [[0.38, 0.23], [-0.375, 0.23], [-0.375, -0.23], [0.38, -0.23], [0.43, -0.09], [0.43, 0.09]],
                "source": "live-auto-resolve-test",
            }
            sc_main["surge_nodes_gates"] = {"max_gap_m": 0.42}
            sc_main_p.write_text(yaml.safe_dump(sc_main, sort_keys=False), encoding="utf-8")

            sc_planner_p = fake_ad / "config" / "Smart-Cart" / "surge_planner_2d_pointcloud.yaml"
            sc_planner = yaml.safe_load(sc_planner_p.read_text(encoding="utf-8"))
            sc_planner.setdefault("navigator", {}).setdefault("narrow", {})["x_min"] = -0.375
            sc_planner_p.write_text(yaml.safe_dump(sc_planner, sort_keys=False), encoding="utf-8")

            # Run from inside fake_ad WITHOUT --agent-drive-root and WITHOUT AGENT_DRIVE_ROOT env!
            prev_cwd = Path.cwd()
            prev_env = os.environ.pop("AGENT_DRIVE_ROOT", None)
            try:
                os.chdir(fake_ad)
                for pname, rstem in (
                    ("smart_cart", "smart_cart"),
                    ("smart_cart2", "smart_cart"),
                    ("ulamr_a600_vesc", "ulamr_a600_vesc"),
                    ("tb3_pi_so101", "tb3_pi_so101"),
                ):
                    with self.subTest(profile=pname):
                        out_dir = tmp_path / f"out_{pname}"
                        stager.stage_profile(ADAPTER_DIR, SIM_ROOT, pname, rstem, out_dir)
                        meta = json.loads((out_dir / "staged_meta.json").read_text(encoding="utf-8"))
                        self.assertTrue(meta["generated_from_agent_drive"])
                        self.assertEqual(Path(meta["agent_drive_root"]).resolve(), fake_ad.resolve())
                        if pname.startswith("smart_cart"):
                            staged_main = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
                            self.assertEqual(staged_main["robot_footprint"]["source"], "live-auto-resolve-test")
                            self.assertEqual(len(staged_main["robot_footprint"]["vertices"]), 6)
                            self.assertEqual(staged_main["surge_nodes_gates"], {"max_gap_m": 0.42})
                            staged_planner = yaml.safe_load(
                                (out_dir / "surge_planner_2d_pointcloud.yaml").read_text(encoding="utf-8")
                            )
                            self.assertAlmostEqual(staged_planner["navigator"]["narrow"]["x_min"], -0.375)
                        viols = gsp.compare_profile_against_real(ADAPTER_DIR, fake_ad, pname, out_dir)
                        if pname == "ulamr_a600_vesc":
                            # Without --enable-depth, stage_profile intentionally prunes depth sensors from CP.
                            viols = [v for v in viols if "collision_prevention.json" not in v]
                            out_depth = tmp_path / f"out_{pname}_depth"
                            stager.stage_profile(
                                ADAPTER_DIR, SIM_ROOT, pname, rstem, out_depth, enable_depth=True
                            )
                            self.assertEqual(
                                json.loads((out_depth / "collision_prevention.json").read_text(encoding="utf-8")),
                                json.loads(
                                    (fake_ad / "config" / "ULAMR-A600-VESC" / "collision_prevention.json").read_text(
                                        encoding="utf-8"
                                    )
                                ),
                            )
                        self.assertEqual(viols, [])
            finally:
                os.chdir(prev_cwd)
                if prev_env is not None:
                    os.environ["AGENT_DRIVE_ROOT"] = prev_env

    def test_stage_refuses_real_backed_profile_without_agent_drive_unless_static_fallback(self) -> None:
        with tempfile.TemporaryDirectory(prefix="no_ad_refuse_") as tmp:
            tmp_path = Path(tmp)
            fake_sim = tmp_path / "isolated_sim"
            shutil.copytree(ADAPTER_DIR, fake_sim / "adapters" / "agent_drive")
            prev_cwd = Path.cwd()
            prev_env = os.environ.pop("AGENT_DRIVE_ROOT", None)
            try:
                os.chdir(tmp_path)
                orig_is_tree = stager._is_agent_drive_tree
                stager._is_agent_drive_tree = lambda p: False
                try:
                    with self.assertRaises(SystemExit) as ctx:
                        stager.stage_profile(
                            fake_sim / "adapters" / "agent_drive",
                            fake_sim,
                            "smart_cart",
                            "smart_cart",
                            tmp_path / "out_refuse",
                        )
                    self.assertIn("REFUSED", str(ctx.exception))
                    # Explicit --allow-static-fallback succeeds
                    stager.stage_profile(
                        fake_sim / "adapters" / "agent_drive",
                        fake_sim,
                        "smart_cart",
                        "smart_cart",
                        tmp_path / "out_fallback",
                        allow_static_fallback=True,
                    )
                    self.assertTrue((tmp_path / "out_fallback" / "main.yaml").is_file())
                finally:
                    stager._is_agent_drive_tree = orig_is_tree
            finally:
                os.chdir(prev_cwd)
                if prev_env is not None:
                    os.environ["AGENT_DRIVE_ROOT"] = prev_env

    def test_check_boot_footprint_matches_and_refuses_with_both_lines(self) -> None:
        import check_boot_footprint as cbf

        ad_root = _find_agent_drive_root()
        if ad_root is None:
            self.skipTest("agent_drive checkout not present (set AGENT_DRIVE_ROOT)")
        with tempfile.TemporaryDirectory(prefix="boot_fp_check_") as tmp:
            tmp_path = Path(tmp)
            for pname, rstem in (
                ("smart_cart", "smart_cart"),
                ("smart_cart2", "smart_cart"),
                ("ulamr_a600_vesc", "ulamr_a600_vesc"),
                ("tb3_pi_so101", "tb3_pi_so101"),
            ):
                out_dir = tmp_path / f"p_{pname}"
                stager.stage_profile(ADAPTER_DIR, SIM_ROOT, pname, rstem, out_dir, agent_drive_root=ad_root)
                main_yaml = out_dir / "main.yaml"
                _pres, _desc, exp_line = cbf.format_expected_boot_line(main_yaml)
                # Simulate container path inside web_live.log
                log_p = tmp_path / f"web_{pname}.log"
                log_line = exp_line.replace(str(main_yaml), "/run/case/profile/main.yaml")
                log_p.write_text(f"[2026-12-28 23:30:00] [info] {log_line}\n", encoding="utf-8")
                ok, msg = cbf.verify_boot_footprint(log_p, main_yaml, source_main_yaml=cbf._resolve_source_from_staged_meta(main_yaml))
                self.assertTrue(ok, msg)

            # Stale 4-corner Smart-Cart boot line against 6-corner profile MUST refuse with BOTH lines
            sc_main = tmp_path / "p_smart_cart" / "main.yaml"
            bad_log = tmp_path / "web_stale.log"
            stale_line = (
                "[Boot] robot_footprint of /run/case/profile/main.yaml: "
                "4 vertices, x -0.300..0.300 m, y -0.230..0.230 m, stated, "
                "source: user 2026-10-19: the cart is 600 x 460 mm; base_link assumed at its centre"
            )
            bad_log.write_text(f"[2026-12-28 23:30:00] [info] {stale_line}\n", encoding="utf-8")
            ok, msg = cbf.verify_boot_footprint(bad_log, sc_main)
            self.assertFalse(ok)
            self.assertIn("REFUSED", msg)
            self.assertIn("6 vertices, x -0.375..0.430 m", msg)
            self.assertIn("4 vertices, x -0.300..0.300 m", msg)

    def test_worktree_never_falls_back_silently_and_revision_mismatch_refused(self) -> None:
        import check_boot_footprint as cbf

        ad_root = _find_agent_drive_root()
        if ad_root is None:
            self.skipTest("agent_drive checkout not present (set AGENT_DRIVE_ROOT)")

        with tempfile.TemporaryDirectory(prefix="wt_rev_guard_") as tmp:
            tmp_path = Path(tmp)
            # 1. A non-sim git worktree ('.git' file) without agent_drive files MUST refuse instead of falling back.
            fake_wt = tmp_path / "worktrees" / "some_other_wt"
            fake_wt.mkdir(parents=True)
            (fake_wt / ".git").write_text("gitdir: /tmp/nonexistent/.git/worktrees/other\n", encoding="utf-8")
            prev_cwd = Path.cwd()
            prev_env = os.environ.pop("AGENT_DRIVE_ROOT", None)
            try:
                os.chdir(fake_wt)
                with self.assertRaises(SystemExit) as ctx:
                    stager.stage_profile(ADAPTER_DIR, SIM_ROOT, "smart_cart", "smart_cart", tmp_path / "out_wt_refuse")
                self.assertIn("REFUSED", str(ctx.exception))
                self.assertIn("worktree", str(ctx.exception))
            finally:
                os.chdir(prev_cwd)
                if prev_env is not None:
                    os.environ["AGENT_DRIVE_ROOT"] = prev_env

            # 2. Staged metadata records real git rev; matching [Build]/[BOOT] rev passes (including +dirty),
            #    while a different program rev is REFUSED printing both staged and program lines.
            out_dir = tmp_path / "staged_real"
            stager.stage_profile(ADAPTER_DIR, SIM_ROOT, "smart_cart", "smart_cart", out_dir, agent_drive_root=ad_root)
            meta = json.loads((out_dir / "staged_meta.json").read_text(encoding="utf-8"))
            staged_rev = meta["agent_drive_git_rev"]
            self.assertTrue(len(staged_rev) >= 7, f"expected real git rev in staged_meta.json, got {meta!r}")
            self.assertEqual(meta["agent_drive_resolution"], "explicit")

            main_yaml = out_dir / "main.yaml"
            _pres, _desc, exp_fp_line = cbf.format_expected_boot_line(main_yaml)
            fp_in_log = exp_fp_line.replace(str(main_yaml), "/run/case/profile/main.yaml")

            # 2a. Matching revision (+dirty suffix on same base commit) -> OK
            ok_log = tmp_path / "web_rev_ok.log"
            ok_log.write_text(
                f"[2026-12-28 23:55:00] [info] [Build] agent_drive_web_live build-id=aaaa1111 source={staged_rev}+dirty\n"
                f"[2026-12-28 23:55:00] [info] [BOOT] agent_drive_web_live rev={staged_rev[:9]}-dirty engine=e8fb53c\n"
                f"[2026-12-28 23:55:00] [info] {fp_in_log}\n",
                encoding="utf-8",
            )
            ok, msg = cbf.verify_boot_footprint(ok_log, main_yaml)
            self.assertTrue(ok, msg)
            self.assertIn("matched staged=", msg)

            # 2b. Different revision in [Build]/[BOOT] -> REFUSED printing BOTH staged and program lines
            other_rev = ("deadbeef" * 5) if not staged_rev.startswith("deadbeef") else ("cafebabe" * 5)
            bad_log = tmp_path / "web_rev_bad.log"
            bad_log.write_text(
                f"[2026-12-28 23:55:00] [info] [Build] agent_drive_web_live build-id=bbbb2222 source={other_rev}\n"
                f"[2026-12-28 23:55:00] [info] [BOOT] agent_drive_web_live rev={other_rev[:9]} engine=e8fb53c\n"
                f"[2026-12-28 23:55:00] [info] {fp_in_log}\n",
                encoding="utf-8",
            )
            ok, msg = cbf.verify_boot_footprint(bad_log, main_yaml)
            self.assertFalse(ok)
            self.assertIn("REFUSED", msg)
            self.assertIn(staged_rev[:10], msg)
            self.assertIn(other_rev[:9], msg)


if __name__ == "__main__":
    unittest.main()
