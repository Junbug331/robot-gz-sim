#!/usr/bin/env python3
"""Unit tests for general sensor-ID pruning in stage_robot_profile.py collision_prevention.json."""
from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

ADAPTER_DIR = Path(__file__).resolve().parents[1]
SIM_DIR = ADAPTER_DIR.parents[1]
sys.path.insert(0, str(ADAPTER_DIR / "scripts"))

import stage_robot_profile as stager  # noqa: E402


def _all_string_lists(obj: object) -> list[list[str]]:
    found: list[list[str]] = []
    if isinstance(obj, dict):
        for v in obj.values():
            found.extend(_all_string_lists(v))
    elif isinstance(obj, list):
        if all(isinstance(x, str) for x in obj):
            found.append(obj)
        for item in obj:
            if isinstance(item, (dict, list)):
                found.extend(_all_string_lists(item))
    return found


class CollisionSensorPruningTests(unittest.TestCase):
    def test_general_pruning_removes_sensor_ids_from_all_nested_lists(self) -> None:
        doc = {
            "sensors": [
                {"id": "lidar_0", "kind": "lidar2d"},
                {"id": "custom_depth_a", "kind": "depth"},
                {"id": "custom_depth_b", "kind": "depth"},
            ],
            "cart_dock": {
                "enabled": True,
                "not_judged_while_held": ["custom_depth_a", "custom_depth_b"],
            },
            "ignore_zones": [
                {"id": "z1", "sensors": ["lidar_0", "custom_depth_a"]},
                {"id": "z2", "sensors": ["custom_depth_b"]},
            ],
            "future_section": {
                "nested": [
                    {"refs": ["custom_depth_a", "lidar_0"]},
                    "custom_depth_b",
                ]
            },
            "polygons": [[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]],
        }
        removed = stager.remove_collision_sensors_by_kind(doc, "depth")
        self.assertEqual(removed, {"custom_depth_a", "custom_depth_b"})
        self.assertEqual([s["id"] for s in doc["sensors"]], ["lidar_0"])
        self.assertEqual(doc["cart_dock"]["not_judged_while_held"], [])
        self.assertEqual(doc["ignore_zones"][0]["sensors"], ["lidar_0"])
        self.assertEqual(doc["ignore_zones"][1]["sensors"], [])
        self.assertEqual(doc["future_section"]["nested"], [{"refs": ["lidar_0"]}])
        self.assertEqual(doc["polygons"], [[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]])

    def test_staged_lifter_smart_cart_and_tb3_never_leave_dangling_sensor_refs(self) -> None:
        for robot in ("ulamr_a600_vesc", "smart_cart", "tb3_pi_omx"):
            for enable_depth in (False, True):
                with self.subTest(robot=robot, enable_depth=enable_depth):
                    with tempfile.TemporaryDirectory(prefix=f"cp_prune_{robot}_") as td:
                        out = Path(td)
                        stager.stage_profile(
                            ADAPTER_DIR,
                            SIM_DIR,
                            robot,
                            robot,
                            out,
                            enable_depth=enable_depth,
                        )
                        cp_path = out / "collision_prevention.json"
                        self.assertTrue(cp_path.is_file(), f"missing collision_prevention.json for {robot}")
                        cp = json.loads(cp_path.read_text(encoding="utf-8"))
                        sensor_ids = {s["id"] for s in cp.get("sensors", []) if isinstance(s, dict) and "id" in s}
                        if not enable_depth:
                            self.assertFalse(
                                any(s.get("kind") == "depth" for s in cp.get("sensors", [])),
                                f"depth sensor remained in {robot} without --enable-depth",
                            )
                            for s_list in _all_string_lists(cp):
                                for ref in ("front_depth", "back_depth"):
                                    self.assertNotIn(
                                        ref,
                                        s_list,
                                        f"dangling removed sensor ref {ref!r} in {robot}: {s_list}",
                                    )
                        if robot == "ulamr_a600_vesc":
                            nj = cp["cart_dock"]["not_judged_while_held"]
                            if enable_depth:
                                self.assertEqual(nj, ["front_depth", "back_depth"])
                                self.assertTrue({"front_depth", "back_depth"}.issubset(sensor_ids))
                            else:
                                self.assertEqual(nj, [])
                                self.assertFalse({"front_depth", "back_depth"} & sensor_ids)


if __name__ == "__main__":
    unittest.main()
