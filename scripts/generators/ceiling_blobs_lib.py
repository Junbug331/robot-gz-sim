#!/usr/bin/env python3
"""Reusable warehouse ceiling slab & retro-reflective ceiling blob sticker generator.

Zero external dependencies (Python stdlib only).

Real-robot optical fidelity evidence (hardware measurement 2026-12-14 & 2026-12-15):
- Physical retro-reflective ceiling stickers are 2.0 cm (`diameter_m = 0.020 m`,
  `radius = 0.010 m`) circular discs mounted flush on the ceiling underside.
- Live 1920x1080 IR camera measurements on `kt-cart-85` (`kumkang-2f`, 2.70 m
  ceiling, 100 frames, 2026-12-15): background luma median 4/255 (p95=19, p99=23);
  the 2 cm stickers bloom under coaxial IR LED lighting into crisp round bright
  spots peaking at 238..255 spanning 16x15 px (194 px^2 full-res / ~48 px^2 at
  960x540 half-scale) closest down to 8x7 px (41 px^2 / ~10 px^2 half-scale)
  farthest.
- Because Gazebo OGRE2 has no IR lens-flare bloom shader by default,
  `render_ceiling_blobs_xml` adds optional concentric visual-only bloom discs
  (`ceiling_blob_NNN_bloom` at 4.8 cm and `ceiling_blob_NNN_glow` at 6.8 cm)
  behind the 2.0 cm saturated core (`ceiling_blob_NNN`). At 3.85 m warehouse
  ceiling height this projects to ~12-16 full-res px (~30-50 half-scale px^2,
  peak 255), matching real IR camera observations while the 3D point-cloud
  exporter parses only `ceiling_blob_NNN` so 3D marker extraction preserves exact
  marker centroids.
"""

from __future__ import annotations

import math
import random
from typing import Iterable, Sequence

DEFAULT_BLOB_DIAMETER_M = 0.020
DEFAULT_BLOB_THICKNESS_M = 0.004
DEFAULT_BLOOM_DIAMETER_M = 0.048
DEFAULT_OUTER_GLOW_DIAMETER_M = 0.068
DEFAULT_BLOOM_EMISSIVE = 0.90
DEFAULT_OUTER_GLOW_EMISSIVE = 0.45

# Legacy dark ceiling material (preserves byte-for-byte parity on existing worlds).
LEGACY_DARK_CEILING_AMBIENT = "0.07 0.07 0.08 1"
LEGACY_DARK_CEILING_DIFFUSE = "0.09 0.09 0.10 1"

# Realistic lit industrial ceiling material for color worker-follow camera fidelity:
# renders ~145-160/255 light grey in camera_4 color fisheye (matching real indoor warehouse
# ceilings in kt_fisheye_cam_rec) while staying below camera_0's 175/255 IR highlight knee
# so ir_background_gain=0.06 maps it to ~9/255 (real kt-cart-85 IR median 4, p95 19).
REALISTIC_LIT_CEILING_AMBIENT = "0.52 0.54 0.57 1"
REALISTIC_LIT_CEILING_DIFFUSE = "0.60 0.62 0.65 1"


def generate_sparse_ceiling_blobs(
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
    ceiling_z_m: float,
    *,
    seed: int,
    min_dist_m: float = 0.95,
    margin_m: float = 0.75,
    fill_ratio: float = 0.35,
    exclude_boxes: Sequence[tuple[float, float, float, float]] = (),
) -> list[tuple[float, float, float]]:
    """Deterministic seeded sparse hard-core spatial-Poisson 2D sampler for irregular ceiling blobs.

    Returns sorted `(x, y, ceiling_z_m)` coordinates (rounded to 0.1 mm) with:
    - Truly sparse, genuinely irregular random constellations (`fill_ratio=0.35` of tight packing,
      ~0.20-0.25 blobs/m^2 at `min_dist_m=0.95`, nearest-neighbor CV ~0.25-0.30 matching real
      `kumkang2f_full` / `kt_demo_practice` ceiling maps) — avoiding quasi-uniform lattice look
      so 4-point canonical quads remain unique for vision place recognition.
    - Strict pairwise separation `>= min_dist_m`.
    - Strict wall margin `margin_m` inside `[x_min, x_max] x [y_min, y_max]`.
    - Exclusion of any `(bx_min, bx_max, by_min, by_max)` regions in `exclude_boxes`.
    """
    if min_dist_m <= 0.0 or not math.isfinite(min_dist_m):
        raise ValueError(f"min_dist_m must be finite and > 0 (got {min_dist_m})")
    if margin_m < 0.0 or not math.isfinite(margin_m):
        raise ValueError(f"margin_m must be finite and >= 0 (got {margin_m})")
    if not (0.0 < fill_ratio <= 1.0) or not math.isfinite(fill_ratio):
        raise ValueError(f"fill_ratio must be in (0, 1] (got {fill_ratio})")
    if not math.isfinite(ceiling_z_m):
        raise ValueError(f"ceiling_z_m must be finite (got {ceiling_z_m})")

    lo_x = float(x_min) + float(margin_m)
    hi_x = float(x_max) - float(margin_m)
    lo_y = float(y_min) + float(margin_m)
    hi_y = float(y_max) - float(margin_m)
    if hi_x <= lo_x or hi_y <= lo_y:
        return []

    rng = random.Random(int(seed))
    # Small 2 mm pad guarantees pairwise distance stays >= min_dist_m after 0.1 mm rounding.
    eff_r = float(min_dist_m) + 0.002
    eff_r_sq = eff_r * eff_r
    cell_size = eff_r / math.sqrt(2.0)

    grid: dict[tuple[int, int], tuple[float, float]] = {}
    pts: list[tuple[float, float]] = []

    norm_excludes = [
        (min(float(b[0]), float(b[1])), max(float(b[0]), float(b[1])), min(float(b[2]), float(b[3])), max(float(b[2]), float(b[3])))
        for b in exclude_boxes
    ]

    def _is_excluded(x: float, y: float) -> bool:
        for bx0, bx1, by0, by1 in norm_excludes:
            if bx0 <= x <= bx1 and by0 <= y <= by1:
                return True
        return False

    def _fits(x: float, y: float) -> bool:
        if x < lo_x or x > hi_x or y < lo_y or y > hi_y:
            return False
        if _is_excluded(x, y):
            return False
        gx = int(math.floor((x - lo_x) / cell_size))
        gy = int(math.floor((y - lo_y) / cell_size))
        for dx in (-2, -1, 0, 1, 2):
            for dy in (-2, -1, 0, 1, 2):
                other = grid.get((gx + dx, gy + dy))
                if other is not None:
                    ddx = x - other[0]
                    ddy = y - other[1]
                    if ddx * ddx + ddy * ddy < eff_r_sq:
                        return False
        return True

    def _add_point(x: float, y: float) -> None:
        rx = round(x, 4)
        ry = round(y, 4)
        gx = int(math.floor((rx - lo_x) / cell_size))
        gy = int(math.floor((ry - lo_y) / cell_size))
        grid[(gx, gy)] = (rx, ry)
        pts.append((rx, ry))

    ex_area = sum(
        max(0.0, min(hi_x, bx1) - max(lo_x, bx0)) * max(0.0, min(hi_y, by1) - max(lo_y, by0))
        for bx0, bx1, by0, by1 in norm_excludes
    )
    usable_area = max(0.0, (hi_x - lo_x) * (hi_y - lo_y) - ex_area)
    if usable_area <= 0.0:
        return []

    # Tight Poisson-disk packing achieves ~0.68 / min_dist^2; scaling by fill_ratio via independent
    # uniform dart-throwing yields a genuinely random, sparse hard-core Poisson constellation.
    target_n = max(4, int(round(float(fill_ratio) * 0.68 * usable_area / (eff_r * eff_r))))
    max_attempts = max(400, target_n * 80)
    for _ in range(max_attempts):
        if len(pts) >= target_n:
            break
        cx = rng.uniform(lo_x, hi_x)
        cy = rng.uniform(lo_y, hi_y)
        if _fits(cx, cy):
            _add_point(cx, cy)

    z_r = round(float(ceiling_z_m), 4)
    pts.sort(key=lambda p: (p[0], p[1]))
    return [(x, y, z_r) for x, y in pts]


def render_warehouse_ceiling_xml(
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
    ceiling_z_m: float,
    *,
    thickness_m: float = 0.12,
    model_name: str = "warehouse_ceiling",
    include_collision: bool = True,
    ambient_rgba: str = LEGACY_DARK_CEILING_AMBIENT,
    diffuse_rgba: str = LEGACY_DARK_CEILING_DIFFUSE,
) -> str:
    """Render a standalone static warehouse ceiling slab model with underside at `ceiling_z_m`.

    Emits a separate `<model>` (never merged into wall models) with primitive `<box>`
    geometry. Defaults to legacy dark matte material for byte-identical existing worlds;
    pass `REALISTIC_LIT_CEILING_AMBIENT` / `REALISTIC_LIT_CEILING_DIFFUSE` for realistic
    color-camera indoor ceilings that stay below camera_0's 850 nm IR highlight knee.
    """
    lx = float(x_max) - float(x_min)
    ly = float(y_max) - float(y_min)
    lz = float(thickness_m)
    if lx <= 0.0 or ly <= 0.0 or lz <= 0.0:
        raise ValueError(f"ceiling dimensions must be positive (got {lx} x {ly} x {lz})")
    cx = 0.5 * (float(x_min) + float(x_max))
    cy = 0.5 * (float(y_min) + float(y_max))
    cz = float(ceiling_z_m) + 0.5 * lz

    col_xml = (
        f'        <collision name="ceiling_slab_col">\n'
        f"          <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>\n"
        f"          <geometry><box><size>{lx:.3f} {ly:.3f} {lz:.3f}</size></box></geometry>\n"
        f"        </collision>\n"
        if include_collision
        else ""
    )
    return (
        f'    <model name="{model_name}">\n'
        f"      <static>true</static>\n"
        f'      <link name="ceiling">\n'
        f"{col_xml}"
        f'        <visual name="ceiling_slab_vis">\n'
        f"          <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>\n"
        f"          <geometry><box><size>{lx:.3f} {ly:.3f} {lz:.3f}</size></box></geometry>\n"
        f"          <material>"
        f"<ambient>{ambient_rgba}</ambient>"
        f"<diffuse>{diffuse_rgba}</diffuse>"
        f"<specular>0.01 0.01 0.01 1</specular>"
        f"</material>\n"
        f"        </visual>\n"
        f"      </link>\n"
        f"    </model>"
    )


def render_ceiling_blobs_xml(
    blobs: Iterable[tuple[float, float, float]],
    *,
    diameter_m: float = DEFAULT_BLOB_DIAMETER_M,
    thickness_m: float = DEFAULT_BLOB_THICKNESS_M,
    bloom_diameter_m: float = DEFAULT_BLOOM_DIAMETER_M,
    outer_glow_diameter_m: float = DEFAULT_OUTER_GLOW_DIAMETER_M,
    bloom_emissive: float = DEFAULT_BLOOM_EMISSIVE,
    outer_glow_emissive: float = DEFAULT_OUTER_GLOW_EMISSIVE,
    ir_chromatic_key: bool = False,
    model_name: str = "warehouse_ceiling_blobs",
) -> str:
    """Render standalone static visual-only retro-reflective ceiling stickers + IR bloom halos.

    When `ir_chromatic_key=True`, materials use zero ambient/diffuse/specular reflection and a
    pure-magenta 850 nm IR chromatic emissive key (`(e, 0, e)`). This keeps ceiling marker
    returns strictly invariant to Gazebo visible sun/ambient illumination and cleanly separable
    from sunlit white/grey walls in `FisheyeCameraRemap`. Setting `ir_chromatic_key=False`
    (default, preserving byte-for-byte compatibility with checked-in SDF worlds) emits legacy
    white emissive materials.
    """
    if diameter_m <= 0.0 or thickness_m <= 0.0:
        raise ValueError(f"diameter_m and thickness_m must be > 0 (got {diameter_m}, {thickness_m})")
    core_r = 0.5 * float(diameter_m)
    core_len = float(thickness_m)
    bloom_r = 0.5 * float(bloom_diameter_m)
    glow_r = 0.5 * float(outer_glow_diameter_m)
    emit_bloom = bloom_diameter_m > diameter_m + 1e-6
    emit_glow = outer_glow_diameter_m > max(diameter_m, bloom_diameter_m) + 1e-6

    def _mat_xml(emissive_val: str) -> str:
        if ir_chromatic_key:
            return (
                "<material>"
                "<ambient>0 0 0 1</ambient>"
                "<diffuse>0 0 0 1</diffuse>"
                "<specular>0 0 0 1</specular>"
                f"<emissive>{emissive_val} 0 {emissive_val} 1</emissive>"
                "</material>"
            )
        return (
            f"<material>"
            f"<ambient>{emissive_val} {emissive_val} {emissive_val} 1</ambient>"
            f"<diffuse>{emissive_val} {emissive_val} {emissive_val} 1</diffuse>"
            f"<emissive>{emissive_val} {emissive_val} {emissive_val} 1</emissive>"
            f"</material>"
        )

    visuals: list[str] = []
    for idx, (bx, by, bz) in enumerate(blobs):
        cx = float(bx)
        cy = float(by)
        cz = float(bz) - 0.5 * core_len
        visuals.append(
            f'        <visual name="ceiling_blob_{idx:03d}">'
            f"<pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>"
            f"<geometry><cylinder><radius>{core_r:.4f}</radius><length>{core_len:.4f}</length></cylinder></geometry>"
            f"{_mat_xml('1')}"
            f"</visual>"
        )
        if emit_bloom:
            bloom_len = min(0.0020, 0.5 * core_len)
            # Bottom face at bz - (bloom_len + 0.0005), strictly behind core bottom (bz - core_len).
            bloom_cz = float(bz) - 0.5 * bloom_len - 0.0005
            be = f"{float(bloom_emissive):.2f}"
            visuals.append(
                f'        <visual name="ceiling_blob_{idx:03d}_bloom">'
                f"<pose>{cx:.4f} {cy:.4f} {bloom_cz:.4f} 0 0 0</pose>"
                f"<geometry><cylinder><radius>{bloom_r:.4f}</radius><length>{bloom_len:.4f}</length></cylinder></geometry>"
                f"{_mat_xml(be)}"
                f"</visual>"
            )
        if emit_glow:
            glow_len = min(0.0010, 0.25 * core_len)
            # Bottom face at bz - glow_len, strictly behind bloom bottom.
            glow_cz = float(bz) - 0.5 * glow_len
            ge = f"{float(outer_glow_emissive):.2f}"
            visuals.append(
                f'        <visual name="ceiling_blob_{idx:03d}_glow">'
                f"<pose>{cx:.4f} {cy:.4f} {glow_cz:.4f} 0 0 0</pose>"
                f"<geometry><cylinder><radius>{glow_r:.4f}</radius><length>{glow_len:.4f}</length></cylinder></geometry>"
                f"{_mat_xml(ge)}"
                f"</visual>"
            )

    body = "\n".join(visuals)
    return (
        f'    <model name="{model_name}">\n'
        f"      <static>true</static>\n"
        f'      <link name="blobs">\n'
        f"{body}\n"
        f"      </link>\n"
        f"    </model>"
    )


def format_markers_txt(blobs: Iterable[tuple[float, float, float]]) -> str:
    """Format ceiling blobs as a standard `# blob map: id x y z (metres, map frame)` markers file."""
    lines = ["# blob map: id x y z (metres, map frame)"]
    for idx, (bx, by, bz) in enumerate(blobs):
        lines.append(f"{idx} {float(bx):.6f} {float(by):.6f} {float(bz):.6f}")
    return "\n".join(lines) + "\n"
