#!/usr/bin/env python3
"""Generate Smart-Cart 2026-12-30 hardware-gap worker-following worlds under worlds/human_interaction/.

Scenes generated (matching 2026-12-30 Smart-Cart issues; Lead msg_04e444fae073):
  1. smart_cart_1230_close_pass_reentry    [ORDINARY PASS SCENE]
     Worker walks straight at 1.2 m/s, executes a close pass (~0.45 m <= 0.50 m lateral clearance),
     exits camera FOV for 2.5 s behind a partition corner, and re-enters at 1.0 m (cropped in fisheye).
  2. smart_cart_1230_demo_crowd_dark       [INFORMATIVE — NOT A PASS MARK]
     6 bystanders in dark similar clothing (4 standing behind/beside in camera view, 2 crossing behind worker).
  3. smart_cart_1230_fast_runner_straight  [INFORMATIVE / ASSUMED]
     Worker sprints straight ahead from rest to 3.5 m/s in 1.0 s (accel 3.5 m/s^2).
  4. smart_cart_1230_fast_runner_diag45    [INFORMATIVE / ASSUMED]
     Worker sprints at 45 deg diagonal to 3.5 m/s in 1.0 s with 3 standing bystanders.
  5. smart_cart_1230_fast_runner_sideways  [INFORMATIVE / ASSUMED]
     Worker sprints sideways (90 deg across FOV) to 3.5 m/s in 1.0 s with 3 standing bystanders.

All worlds are primitive-only DART colliders with realistic lit industrial ceiling + sparse IR blobs
and 100 Hz WalkingPersonPlugin + GZ_GROUND_TRUTH people[].
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

import worker_follow_realistic_scenes as rwf  # noqa: E402
import worker_follow_world_gen as base  # noqa: E402

OUT_DIR_DEFAULT = Path(__file__).resolve().parents[2] / "worlds" / "human_interaction"


def _standing_person_xml(name: str, x: float, y: float, yaw: float, actor_dir: str, truth_id: str) -> str:
    # Two near-identical waypoints with long dwell keep the standing actor locked cleanly in place.
    return rwf._render_realistic_person_xml(
        name,
        (x, y, 0.0, yaw),
        ((x, y, yaw, 900.0, 0.5), (x + 0.05 * math.cos(yaw), y + 0.05 * math.sin(yaw), yaw, 900.0, 0.5)),
        actor_model_dir=actor_dir,
        speed_mps=0.5,
        truth_id=truth_id,
        truth_role="bystander",
        accel_mps2=1.0,
        decel_mps2=1.0,
    )


def _partition_box_xml(name: str, cx: float, cy: float, sx: float, sy: float, sz: float = 2.4) -> str:
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} {0.5 * sz:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="col"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name="vis">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>0.46 0.49 0.53 1</ambient><diffuse>0.46 0.49 0.53 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def build_close_pass_reentry() -> tuple[str, dict]:
    """ORDINARY: close pass <=0.5 m, 2.5 s exit behind partition, 1.0 m cropped re-entry."""
    bounds = (-4.0, 20.0, -5.0, 5.0)
    walls = rwf._polygon_walls_xml("hall_walls", rwf._rect_verts(*bounds))
    # Partition on left side (y=+1.35..+3.15, x=6.8..7.3) creating a clean 2.5 s visual occlusion pocket
    partition = _partition_box_xml("aisle_partition", 7.05, 2.25, 0.50, 1.80, 2.40)
    # Worker starts 1.5 m ahead of cart at (0, 0), walks out to x=5.0, passes back close to cart at y=+0.68
    # (~0.45 m clear of 0.225 m cart half-width), steps behind partition at x=7.6, y=2.45 (out of FOV 2.5 s),
    # then re-enters 1.0 m ahead-left of partition corner and walks straight to x=15.0.
    worker_wps = (
        (1.50, 0.00, 0.0, rwf.LOCK_DWELL_S, 1.20),
        (4.80, 0.00, 0.0, 0.0, 1.20),
        (4.80, 0.72, math.pi, 0.0, 1.15),
        (0.20, 0.72, math.pi, 0.4, 1.15),      # Close pass beside cart (~0.45 m lateral clearance)
        (4.20, 0.72, 0.0, 0.0, 1.20),
        (6.20, 2.45, 0.0, 0.0, 1.20),
        (7.70, 2.45, 0.0, 2.5, 1.20),          # Out of camera FOV for 2.5 s behind partition
        (7.90, 0.95, 0.0, 0.0, 1.10),          # Re-entry ~1.0 m from corner (cropped in fisheye)
        (14.50, 0.00, 0.0, rwf.FINAL_DWELL_S, 1.20),
    )
    worker = rwf._render_realistic_person_xml(
        "tracked_worker",
        (1.50, 0.00, 0.0, 0.0),
        worker_wps,
        actor_model_dir="human_actor_worker_hivis",
        speed_mps=1.20,
        truth_id="worker",
        truth_role="target",
        corner_radius_m=0.65,
        accel_mps2=2.0,
        decel_mps2=2.0,
    )
    sdf, n_blobs = rwf._wrap_realistic_world(
        "smart_cart_1230_close_pass_reentry",
        "-4 0 5 0 0.4 0",
        bounds,
        blob_seed=12301,
        light_xy=((0.0, 0.0), (8.0, 0.0), (16.0, 0.0)),
        body_blocks=[walls, partition, worker],
    )
    route = {
        "world": "smart_cart_1230_close_pass_reentry",
        "category": "ordinary_pass_mark",
        "pass_mark": True,
        "provenance": "MEASURED 2026-12-30 Smart-Cart close-pass (<=0.5 m), 2.5 s exit, 1.0 m cropped re-entry",
        "spawn": {"x": 0.0, "y": 0.0, "z": 0.02, "yaw": 0.0},
        "worker_start_xy": [1.5, 0.0],
        "ceiling_blobs": n_blobs,
        "truth_note": rwf.TRUTH_NOTE,
    }
    return sdf, route


def build_demo_crowd_dark() -> tuple[str, dict]:
    """INFORMATIVE (NOT A PASS MARK): 6 dark alike-clothed bystanders (4 standing behind, 2 crossing)."""
    bounds = (-4.0, 22.0, -5.5, 5.5)
    walls = rwf._polygon_walls_xml("hall_walls", rwf._rect_verts(*bounds))
    worker_wps = (
        (1.50, 0.00, 0.0, rwf.LOCK_DWELL_S, 1.15),
        (16.00, 0.00, 0.0, rwf.FINAL_DWELL_S, 1.15),
    )
    worker = rwf._render_realistic_person_xml(
        "tracked_worker",
        (1.50, 0.00, 0.0, 0.0),
        worker_wps,
        actor_model_dir="human_actor_worker_dark_gray",
        speed_mps=1.15,
        truth_id="worker",
        truth_role="target",
        corner_radius_m=0.80,
        accel_mps2=2.0,
        decel_mps2=2.0,
    )
    # 4 standing bystanders in dark/similar clothes visible behind/beside worker
    dark_standers = [
        ("crowd_dark_1", 4.2, 1.35, -1.2, "human_actor_worker_slate"),
        ("crowd_dark_2", 6.0, -1.40, 1.4, "human_actor_uniform_a"),
        ("crowd_dark_3", 8.8, 1.25, -1.5, "human_actor_uniform_b"),
        ("crowd_dark_4", 11.4, -1.30, 1.6, "human_actor_worker_dark_gray"),
    ]
    blocks = [walls, worker]
    for name, x, y, yaw, adir in dark_standers:
        blocks.append(_standing_person_xml(name, x, y, yaw, adir, name))

    # 2 crossing bystanders in dark clothes walking across aisle behind worker (triggered by cart progress)
    cross1 = rwf._render_realistic_person_xml(
        "crowd_cross_1",
        (5.2, -3.2, 0.0, math.pi / 2),
        ((5.2, -3.2, math.pi / 2, 0.0, 1.1), (5.2, 3.2, math.pi / 2, 600.0, 1.1)),
        actor_model_dir="human_actor_worker_slate",
        speed_mps=1.1,
        truth_id="crowd_cross_1",
        truth_role="bystander",
        trigger_config={"trigger_robot_min_x_m": 4.2},
    )
    cross2 = rwf._render_realistic_person_xml(
        "crowd_cross_2",
        (10.0, 3.2, 0.0, -math.pi / 2),
        ((10.0, 3.2, -math.pi / 2, 0.0, 1.15), (10.0, -3.2, -math.pi / 2, 600.0, 1.15)),
        actor_model_dir="human_actor_uniform_a",
        speed_mps=1.15,
        truth_id="crowd_cross_2",
        truth_role="bystander",
        trigger_config={"trigger_robot_min_x_m": 9.0},
    )
    blocks.extend([cross1, cross2])

    sdf, n_blobs = rwf._wrap_realistic_world(
        "smart_cart_1230_demo_crowd_dark",
        "-4 0 5 0 0.4 0",
        bounds,
        blob_seed=12302,
        light_xy=((0.0, 0.0), (8.0, 0.0), (16.0, 0.0)),
        body_blocks=blocks,
    )
    route = {
        "world": "smart_cart_1230_demo_crowd_dark",
        "category": "informative_not_pass_mark",
        "pass_mark": False,
        "provenance": "2026-12-30 Smart-Cart demo crowd (6 dark alike-clothed bystanders; informative per User 12-27 & Lead msg_04e444fae073)",
        "spawn": {"x": 0.0, "y": 0.0, "z": 0.02, "yaw": 0.0},
        "worker_start_xy": [1.5, 0.0],
        "bystander_count": 6,
        "ceiling_blobs": n_blobs,
        "truth_note": rwf.TRUTH_NOTE,
    }
    return sdf, route


def build_fast_runner(mode: str) -> tuple[str, dict]:
    """INFORMATIVE / ASSUMED: 3.5 m/s sprint reached in 1.0 s (straight / diag45 / sideways)."""
    bounds = (-4.0, 26.0, -10.0, 10.0)
    walls = rwf._polygon_walls_xml("hall_walls", rwf._rect_verts(*bounds))
    sprint_v = 3.50
    sprint_a = 3.50  # 0 -> 3.5 m/s in exactly 1.0 s

    if mode == "straight":
        wps = (
            (1.50, 0.00, 0.0, rwf.LOCK_DWELL_S, sprint_v),
            (20.00, 0.00, 0.0, rwf.FINAL_DWELL_S, sprint_v),
        )
        bystanders = []
        seed = 12303
    elif mode == "diag45":
        wps = (
            (1.50, 0.00, 0.0, rwf.LOCK_DWELL_S, sprint_v),
            (3.00, 0.00, 0.0, 0.0, 1.20),
            (11.50, 8.50, math.pi / 4.0, rwf.FINAL_DWELL_S, sprint_v),
        )
        bystanders = [
            ("bystander_1", 4.5, -1.8, 1.5, "human_actor_worker_blue"),
            ("bystander_2", 7.2, 2.0, -1.4, "human_actor_worker_slate"),
            ("bystander_3", 9.5, 5.2, -1.6, "human_actor_uniform_a"),
        ]
        seed = 12304
    elif mode == "sideways":
        wps = (
            (1.50, 0.00, 0.0, rwf.LOCK_DWELL_S, 1.20),
            (2.80, 0.00, 0.0, 0.0, 1.20),
            (2.80, 8.20, math.pi / 2.0, rwf.FINAL_DWELL_S, sprint_v),
        )
        bystanders = [
            ("bystander_1", 4.2, -1.6, 1.5, "human_actor_worker_blue"),
            ("bystander_2", 5.2, 2.2, -1.5, "human_actor_worker_slate"),
            ("bystander_3", 4.8, 5.5, -1.7, "human_actor_uniform_b"),
        ]
        seed = 12305
    else:
        raise ValueError(f"unknown fast_runner mode: {mode}")

    worker = rwf._render_realistic_person_xml(
        "tracked_worker",
        (1.50, 0.00, 0.0, 0.0),
        wps,
        actor_model_dir="human_actor_worker_hivis",
        speed_mps=sprint_v,
        truth_id="worker",
        truth_role="target",
        corner_radius_m=0.60,
        accel_mps2=sprint_a,
        decel_mps2=4.0,
    )
    blocks = [walls, worker]
    for name, x, y, yaw, adir in bystanders:
        blocks.append(_standing_person_xml(name, x, y, yaw, adir, name))

    wname = f"smart_cart_1230_fast_runner_{mode}"
    sdf, n_blobs = rwf._wrap_realistic_world(
        wname,
        "-4 0 6 0 0.4 0",
        bounds,
        blob_seed=seed,
        light_xy=((0.0, 0.0), (10.0, 0.0), (20.0, 0.0)),
        body_blocks=blocks,
    )
    route = {
        "world": wname,
        "category": "informative_not_pass_mark",
        "pass_mark": False,
        "provenance": "ASSUMED fast runner speed (3.5 m/s reached in 1.0 s; no real runner recording yet; informative per User 12-27 & Lead msg_04e444fae073)",
        "spawn": {"x": 0.0, "y": 0.0, "z": 0.02, "yaw": 0.0},
        "worker_start_xy": [1.5, 0.0],
        "sprint_speed_mps": sprint_v,
        "sprint_accel_mps2": sprint_a,
        "bystander_count": len(bystanders),
        "ceiling_blobs": n_blobs,
        "truth_note": rwf.TRUTH_NOTE,
    }
    return sdf, route


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out-dir", type=Path, default=OUT_DIR_DEFAULT)
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    builders = [
        ("smart_cart_1230_close_pass_reentry", build_close_pass_reentry),
        ("smart_cart_1230_demo_crowd_dark", build_demo_crowd_dark),
        ("smart_cart_1230_fast_runner_straight", lambda: build_fast_runner("straight")),
        ("smart_cart_1230_fast_runner_diag45", lambda: build_fast_runner("diag45")),
        ("smart_cart_1230_fast_runner_sideways", lambda: build_fast_runner("sideways")),
    ]
    for stem, fn in builders:
        sdf, route = fn()
        (args.out_dir / f"{stem}.sdf").write_text(sdf, encoding="utf-8")
        (args.out_dir / f"{stem}_route.json").write_text(json.dumps(route, indent=2) + "\n", encoding="utf-8")
    print(f"[smart_cart_1230_scenes_gen] generated {len(builders)} worlds in {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
