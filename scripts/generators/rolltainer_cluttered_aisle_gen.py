#!/usr/bin/env python3
"""Generate worlds/rolltainer/rolltainer_cluttered_aisle.sdf (primitive-only warehouse clutter).

Builds a realistic cluttered warehouse picking aisle around the real-measured
1.35 x 0.49 m rolltainer (2.20 x 0.60 m outer body, brake lugs on casters 0 & 2):
  - Flanking steel pallet-rack uprights & pallet stacks along y = +2.85 m and y = -2.85 m
  - Staged shipping cartons and dark rubber tire-stop bumper (exercises low-remission LiDAR)
  - Rear rack bay set 1.15 m behind the cart's far wheel side (clear of 0.757 m entry margin)
  - Safety bollards and stray aisle cardboard box clear of the direct approach lane
Every collision is a pure <box> or <cylinder> so SweptLidarPlugin raycasts every surface.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys

_GEN_DIR = Path(__file__).resolve().parent
if str(_GEN_DIR) not in sys.path:
    sys.path.insert(0, str(_GEN_DIR))

from rolltainer_real_rack_sdf import (  # noqa: E402
    REAL_MEASURED_1350X490_RACK,
    render_real_rack_world_sdf,
)


def _box_model(name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, rgba: str, yaw: float = 0.0) -> str:
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <collision name="col"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name="vis"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>
      </link>
    </model>"""


def _cyl_model(name: str, cx: float, cy: float, cz: float, r: float, length: float, rgba: str) -> str:
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="col"><geometry><cylinder><radius>{r:.3f}</radius><length>{length:.3f}</length></cylinder></geometry></collision>
        <visual name="vis"><geometry><cylinder><radius>{r:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>
      </link>
    </model>"""


def render_cluttered_aisle_extras() -> str:
    steel_blue = "0.12 0.28 0.56 1"
    kraft = "0.68 0.54 0.36 1"
    pallet_wood = "0.56 0.42 0.26 1"
    dark_rubber = "0.10 0.11 0.12 1"
    bollard_yellow = "0.94 0.74 0.08 1"
    tote_blue = "0.14 0.32 0.62 1"

    parts: list[str] = []
    # Flanking pallet-rack uprights (steel posts crossing z=0.12 m LiDAR scan plane) along both aisle sides.
    for side_tag, y_base in (("north", 2.90), ("south", -2.90)):
        for idx, rx in enumerate((-1.80, 0.40, 2.60, 4.80)):
            parts.append(_box_model(f"rack_{side_tag}_post_{idx}", rx, y_base, 1.20, 0.09, 0.09, 2.40, steel_blue))
        # Loaded wooden pallets & cartons inside rack bays (clear of central picking lane |y| <= 2.15 m).
        for idx, px in enumerate((-0.70, 1.50, 3.70)):
            py = y_base + (0.48 if y_base > 0 else -0.48)
            parts.append(_box_model(f"pallet_{side_tag}_{idx}", px, py, 0.075, 1.15, 0.90, 0.15, pallet_wood))
            parts.append(_box_model(f"carton_{side_tag}_{idx}", px, py, 0.55, 0.95, 0.78, 0.80, kraft, yaw=0.05 * (idx - 1)))

    # Rear warehouse bay behind the cart (cart far wheel side at x=1.745 m; front of rear bay at x=3.15 m -> 1.40 m clear).
    parts.append(_box_model("rear_rack_post_n", 3.20, 1.25, 1.20, 0.09, 0.09, 2.40, steel_blue))
    parts.append(_box_model("rear_rack_post_s", 3.20, -1.25, 1.20, 0.09, 0.09, 2.40, steel_blue))
    parts.append(_box_model("rear_staged_pallet", 3.70, 0.00, 0.45, 0.90, 1.40, 0.90, kraft))
    # Dark rubber wheel-stop curb in front of rear pallet (named 'dark_rubber_bumper' to exercise low-remission LiDAR).
    parts.append(_box_model("dark_rubber_bumper", 3.08, 0.00, 0.09, 0.14, 1.60, 0.18, dark_rubber))

    # Aisle clutter well clear of the straight approach/exit lane (cart body y in [-1.10, 1.10], robot y in [-0.36, 0.36]).
    parts.append(_box_model("aisle_stray_carton_n", -0.95, 1.95, 0.24, 0.48, 0.42, 0.48, kraft, yaw=0.28))
    parts.append(_box_model("aisle_tote_stack_s", -1.45, -1.85, 0.30, 0.56, 0.40, 0.60, tote_blue, yaw=-0.18))
    parts.append(_cyl_model("aisle_bollard_nw", -2.10, 2.35, 0.44, 0.075, 0.88, bollard_yellow))
    parts.append(_cyl_model("aisle_bollard_sw", -2.10, -2.35, 0.44, 0.075, 0.88, bollard_yellow))
    return "\n".join(parts)


def render_cluttered_aisle_sdf() -> str:
    return render_real_rack_world_sdf(
        "cluttered_aisle",
        "Cluttered warehouse aisle with real-measured 1.35 x 0.49 m rolltainer, flanking racks, pallets, dark rubber bumper, and caster brake lugs",
        cart_x_m=1.500,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        cart_params=REAL_MEASURED_1350X490_RACK,
        swivel_pattern="mixed",
        check_meshes=False,
        extra_models_xml=render_cluttered_aisle_extras(),
        world_name="rolltainer_cluttered_aisle",
        brake_lug_casters=(0, 2),
    )


def main() -> int:
    default_out = Path(__file__).resolve().parents[2] / "worlds" / "rolltainer" / "rolltainer_cluttered_aisle.sdf"
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out-sdf", type=Path, default=default_out)
    args = ap.parse_args()
    args.out_sdf.parent.mkdir(parents=True, exist_ok=True)
    args.out_sdf.write_text(render_cluttered_aisle_sdf(), encoding="utf-8")
    print(f"Wrote {args.out_sdf}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
