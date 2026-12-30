#!/usr/bin/env python3
"""Reusable primitive-only floor slope and expansion-joint seam SDF generator.

Zero external dependencies (Python stdlib only). Emits strictly `<box>` collision and
visual primitives so `scripts/checks/check_world_primitives.py` passes with zero meshes
and `SweptLidarPlugin` raycasts every surface deterministically.

Naming contract:
- Every generated model, link, and collision uses a `floor_` prefix so
  `ContactMonitorPlugin` (`ContactMonitorCore::isFloorCollisionName`) classifies wheel,
  caster, and load rolling contact as floor rather than obstacle collisions.

Geometry contract:
- Longitudinal ramp slabs match top-face join endpoints to 0.000 mm vertical step.
- Cross-slope twist transitions subdivide roll changes so worst-case edge-to-edge step
  across the full slab width stays strictly `< 1.0 mm` (snag-free for 30 mm / 45 mm
  swivel casters).
- Expansion-joint / metal threshold seams use 3-box beveled profiles (lead-in bevel,
  flat metal crown, lead-out bevel) with 0.000 mm vertical discontinuity at both deck
  base and crown edges and distinct low-friction metal surface properties.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Sequence

DEFAULT_SLAB_THICKNESS_M = 0.060
DEFAULT_CONCRETE_MU = 1.05
DEFAULT_CONCRETE_RGBA = "0.56 0.58 0.61 1"
DEFAULT_RAMP_RGBA = "0.50 0.53 0.57 1"
DEFAULT_CROSS_SLOPE_RGBA = "0.52 0.55 0.59 1"

DEFAULT_SEAM_HEIGHT_M = 0.004
DEFAULT_SEAM_TOTAL_WIDTH_M = 0.060
DEFAULT_SEAM_CROWN_WIDTH_M = 0.024
DEFAULT_SEAM_MU = 0.65
DEFAULT_SEAM_CROWN_RGBA = "0.34 0.37 0.41 1"
DEFAULT_SEAM_BEVEL_RGBA = "0.46 0.49 0.53 1"


@dataclass(frozen=True)
class FloorSlabSpec:
    """Single world-frame `<box>` floor slab (flat, longitudinal ramp, or cross-slope)."""

    name: str
    world_cx_m: float
    world_cy_m: float
    world_cz_m: float
    roll_rad: float
    pitch_rad: float
    yaw_rad: float
    size_x_m: float
    size_y_m: float
    size_z_m: float
    x_min_m: float
    x_max_m: float
    y_min_m: float
    y_max_m: float
    mu: float = DEFAULT_CONCRETE_MU
    mu2: float = DEFAULT_CONCRETE_MU
    rgba: str = DEFAULT_CONCRETE_RGBA
    roughness: float = 0.78

    def __post_init__(self) -> None:
        if not self.name or not self.name.strip():
            raise ValueError("FloorSlabSpec.name must be non-empty")
        for attr in (
            "world_cx_m", "world_cy_m", "world_cz_m",
            "roll_rad", "pitch_rad", "yaw_rad",
            "size_x_m", "size_y_m", "size_z_m",
            "x_min_m", "x_max_m", "y_min_m", "y_max_m",
            "mu", "mu2", "roughness",
        ):
            val = getattr(self, attr)
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                raise ValueError(f"FloorSlabSpec.{attr} must be finite (got {val!r})")
        if self.size_x_m <= 0.0 or self.size_y_m <= 0.0 or self.size_z_m <= 0.0:
            raise ValueError(
                f"FloorSlabSpec box sizes must be > 0 (got {self.size_x_m}, {self.size_y_m}, {self.size_z_m})"
            )
        if self.x_max_m <= self.x_min_m or self.y_max_m <= self.y_min_m:
            raise ValueError("FloorSlabSpec XY footprint bounds must have positive extent")
        if self.mu <= 0.0 or self.mu2 <= 0.0:
            raise ValueError(f"FloorSlabSpec friction mu/mu2 must be > 0 (got {self.mu}, {self.mu2})")


@dataclass(frozen=True)
class ExpansionSeamSpec:
    """Beveled 3-box floor expansion-joint / metal threshold strip resting flush on `base_z_m`."""

    name: str
    world_cx_m: float
    world_cy_m: float
    span_m: float
    base_z_m: float = 0.0
    height_m: float = DEFAULT_SEAM_HEIGHT_M
    total_width_m: float = DEFAULT_SEAM_TOTAL_WIDTH_M
    crown_width_m: float = DEFAULT_SEAM_CROWN_WIDTH_M
    yaw_rad: float = 0.0
    mu: float = DEFAULT_SEAM_MU
    mu2: float = DEFAULT_SEAM_MU
    crown_rgba: str = DEFAULT_SEAM_CROWN_RGBA
    bevel_rgba: str = DEFAULT_SEAM_BEVEL_RGBA

    def __post_init__(self) -> None:
        if not self.name or not self.name.strip():
            raise ValueError("ExpansionSeamSpec.name must be non-empty")
        for attr in (
            "world_cx_m", "world_cy_m", "span_m", "base_z_m",
            "height_m", "total_width_m", "crown_width_m", "yaw_rad", "mu", "mu2",
        ):
            val = getattr(self, attr)
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                raise ValueError(f"ExpansionSeamSpec.{attr} must be finite (got {val!r})")
        if self.span_m <= 0.0:
            raise ValueError(f"ExpansionSeamSpec.span_m must be > 0 (got {self.span_m})")
        if not (0.001 <= self.height_m <= 0.020):
            raise ValueError(f"ExpansionSeamSpec.height_m must be in [0.001, 0.020] m (got {self.height_m})")
        if self.total_width_m <= 0.0 or self.crown_width_m <= 0.0:
            raise ValueError("ExpansionSeamSpec widths must be > 0")
        if self.crown_width_m >= self.total_width_m - 0.004:
            raise ValueError(
                f"ExpansionSeamSpec.crown_width_m ({self.crown_width_m}) must leave >= 2 mm bevel per side "
                f"inside total_width_m ({self.total_width_m})"
            )
        if self.mu <= 0.0 or self.mu2 <= 0.0:
            raise ValueError(f"ExpansionSeamSpec friction must be > 0 (got {self.mu}, {self.mu2})")


def _world_R_box_from_rpy(
    roll_rad: float, pitch_rad: float, yaw_rad: float
) -> tuple[tuple[float, float, float], ...]:
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def evaluate_slab_top_z_and_normal(
    slab: FloorSlabSpec, world_x_m: float, world_y_m: float
) -> tuple[float, tuple[float, float, float]]:
    """Return exact `(top_z_m, world_unit_normal)` on `slab`'s top plane at `(world_x_m, world_y_m)`."""
    rot = _world_R_box_from_rpy(slab.roll_rad, slab.pitch_rad, slab.yaw_rad)
    nx, ny, nz = rot[0][2], rot[1][2], rot[2][2]
    if abs(nz) < 1e-6:
        raise ValueError(f"floor slab {slab.name} is vertical (nz={nz})")
    half_t = 0.5 * slab.size_z_m
    top_cx = slab.world_cx_m + half_t * nx
    top_cy = slab.world_cy_m + half_t * ny
    top_cz = slab.world_cz_m + half_t * nz
    z_m = top_cz - (nx * (world_x_m - top_cx) + ny * (world_y_m - top_cy)) / nz
    return z_m, (nx, ny, nz)


def evaluate_floor_height_and_normal(
    slabs: Sequence[FloorSlabSpec],
    world_x_m: float,
    world_y_m: float,
    *,
    ground_z_m: float = 0.0,
    eps_m: float = 1e-6,
) -> tuple[float, tuple[float, float, float]]:
    """Return highest floor surface `(z_m, normal)` at `(world_x_m, world_y_m)` over `slabs` + ground."""
    best_z = float(ground_z_m)
    best_n: tuple[float, float, float] = (0.0, 0.0, 1.0)
    for slab in slabs:
        if (
            (slab.x_min_m - eps_m) <= world_x_m <= (slab.x_max_m + eps_m)
            and (slab.y_min_m - eps_m) <= world_y_m <= (slab.y_max_m + eps_m)
        ):
            z_m, n_vec = evaluate_slab_top_z_and_normal(slab, world_x_m, world_y_m)
            if z_m > best_z:
                best_z = z_m
                best_n = n_vec
    return best_z, best_n


def make_flat_floor_slab(
    name: str,
    x0_m: float,
    x1_m: float,
    y_center_m: float,
    width_y_m: float,
    z_top_m: float,
    *,
    thickness_m: float = DEFAULT_SLAB_THICKNESS_M,
    mu: float = DEFAULT_CONCRETE_MU,
    mu2: float = DEFAULT_CONCRETE_MU,
    rgba: str = DEFAULT_CONCRETE_RGBA,
    roughness: float = 0.78,
) -> FloorSlabSpec:
    """Create a horizontal `<box>` floor slab whose top surface sits at exact `z_top_m`."""
    xa, xb = min(float(x0_m), float(x1_m)), max(float(x0_m), float(x1_m))
    if xb <= xa or width_y_m <= 0.0 or thickness_m <= 0.0:
        raise ValueError("flat slab dimensions must be positive")
    return FloorSlabSpec(
        name=name,
        world_cx_m=0.5 * (xa + xb),
        world_cy_m=float(y_center_m),
        world_cz_m=float(z_top_m) - 0.5 * float(thickness_m),
        roll_rad=0.0,
        pitch_rad=0.0,
        yaw_rad=0.0,
        size_x_m=xb - xa,
        size_y_m=float(width_y_m),
        size_z_m=float(thickness_m),
        x_min_m=xa,
        x_max_m=xb,
        y_min_m=float(y_center_m) - 0.5 * float(width_y_m),
        y_max_m=float(y_center_m) + 0.5 * float(width_y_m),
        mu=float(mu),
        mu2=float(mu2),
        rgba=rgba,
        roughness=float(roughness),
    )


def make_longitudinal_ramp_slab(
    name: str,
    x0_m: float,
    x1_m: float,
    y_center_m: float,
    width_y_m: float,
    z0_m: float,
    z1_m: float,
    *,
    thickness_m: float = DEFAULT_SLAB_THICKNESS_M,
    mu: float = DEFAULT_CONCRETE_MU,
    mu2: float = DEFAULT_CONCRETE_MU,
    rgba: str = DEFAULT_RAMP_RGBA,
    roughness: float = 0.76,
) -> FloorSlabSpec:
    """Create a longitudinal sloped `<box>` ramp flush with `(x0_m, z0_m)` and `(x1_m, z1_m)`."""
    dx = float(x1_m) - float(x0_m)
    dz = float(z1_m) - float(z0_m)
    if dx <= 0.0:
        raise ValueError(f"ramp requires x1_m > x0_m (got {x0_m} -> {x1_m})")
    if width_y_m <= 0.0 or thickness_m <= 0.0:
        raise ValueError("ramp width_y_m and thickness_m must be > 0")
    slope_len_m = math.hypot(dx, dz)
    # In right-handed world frame (+X forward, +Z up), pitch < 0 raises +X.
    pitch_rad = -math.atan2(dz, dx)
    mx = 0.5 * (float(x0_m) + float(x1_m))
    mz = 0.5 * (float(z0_m) + float(z1_m))
    # Shift box center by -0.5 * thickness along outward top normal (sin(pitch), 0, cos(pitch)).
    world_cx_m = mx - 0.5 * float(thickness_m) * math.sin(pitch_rad)
    world_cz_m = mz - 0.5 * float(thickness_m) * math.cos(pitch_rad)
    return FloorSlabSpec(
        name=name,
        world_cx_m=world_cx_m,
        world_cy_m=float(y_center_m),
        world_cz_m=world_cz_m,
        roll_rad=0.0,
        pitch_rad=pitch_rad,
        yaw_rad=0.0,
        size_x_m=slope_len_m,
        size_y_m=float(width_y_m),
        size_z_m=float(thickness_m),
        x_min_m=float(x0_m),
        x_max_m=float(x1_m),
        y_min_m=float(y_center_m) - 0.5 * float(width_y_m),
        y_max_m=float(y_center_m) + 0.5 * float(width_y_m),
        mu=float(mu),
        mu2=float(mu2),
        rgba=rgba,
        roughness=float(roughness),
    )


def make_cross_slope_slab(
    name: str,
    x0_m: float,
    x1_m: float,
    y_center_m: float,
    width_y_m: float,
    z_center_m: float,
    roll_rad: float,
    *,
    thickness_m: float = DEFAULT_SLAB_THICKNESS_M,
    mu: float = DEFAULT_CONCRETE_MU,
    mu2: float = DEFAULT_CONCRETE_MU,
    rgba: str = DEFAULT_CROSS_SLOPE_RGBA,
    roughness: float = 0.76,
) -> FloorSlabSpec:
    """Create a laterally rolled `<box>` floor slab whose centerline sits at `z_center_m`.

    Positive `roll_rad` tilts `+Y` upward (`z(y) = z_center_m + tan(roll_rad) * (y - y_center_m)`).
    """
    xa, xb = min(float(x0_m), float(x1_m)), max(float(x0_m), float(x1_m))
    if xb <= xa or width_y_m <= 0.0 or thickness_m <= 0.0:
        raise ValueError("cross-slope slab dimensions must be positive")
    if abs(roll_rad) >= math.radians(20.0):
        raise ValueError(f"cross-slope roll_rad={roll_rad} exceeds gentle-slope bound (20 deg)")
    cos_r = math.cos(float(roll_rad))
    sin_r = math.sin(float(roll_rad))
    slope_width_y_m = float(width_y_m) / cos_r
    # Outward top normal is (0, -sin(roll), cos(roll)); shift center by -0.5 * thickness * normal.
    world_cy_m = float(y_center_m) + 0.5 * float(thickness_m) * sin_r
    world_cz_m = float(z_center_m) - 0.5 * float(thickness_m) * cos_r
    return FloorSlabSpec(
        name=name,
        world_cx_m=0.5 * (xa + xb),
        world_cy_m=world_cy_m,
        world_cz_m=world_cz_m,
        roll_rad=float(roll_rad),
        pitch_rad=0.0,
        yaw_rad=0.0,
        size_x_m=xb - xa,
        size_y_m=slope_width_y_m,
        size_z_m=float(thickness_m),
        x_min_m=xa,
        x_max_m=xb,
        y_min_m=float(y_center_m) - 0.5 * float(width_y_m),
        y_max_m=float(y_center_m) + 0.5 * float(width_y_m),
        mu=float(mu),
        mu2=float(mu2),
        rgba=rgba,
        roughness=float(roughness),
    )


def build_cross_slope_transition_slabs(
    name_prefix: str,
    x0_m: float,
    x1_m: float,
    y_center_m: float,
    width_y_m: float,
    z_center_m: float,
    roll_start_rad: float,
    roll_end_rad: float,
    *,
    max_edge_step_m: float = 0.00085,
    thickness_m: float = DEFAULT_SLAB_THICKNESS_M,
    mu: float = DEFAULT_CONCRETE_MU,
    mu2: float = DEFAULT_CONCRETE_MU,
    rgba: str = DEFAULT_CROSS_SLOPE_RGBA,
    roughness: float = 0.76,
) -> list[FloorSlabSpec]:
    """Subdivide a flat-to-cross-slope twist transition into `<box>` strips with `< 1 mm` edge step.

    Midpoint roll sampling guarantees that every strip-to-strip and end-cap vertical step at the
    outer lane edges (`|y - y_center_m| = width_y_m / 2`) is strictly `<= max_edge_step_m`.
    """
    if x1_m <= x0_m:
        raise ValueError(f"transition requires x1_m > x0_m (got {x0_m} -> {x1_m})")
    if max_edge_step_m <= 0.0 or not math.isfinite(max_edge_step_m):
        raise ValueError(f"max_edge_step_m must be finite and > 0 (got {max_edge_step_m})")
    edge_dz_m = 0.5 * float(width_y_m) * abs(math.tan(float(roll_end_rad)) - math.tan(float(roll_start_rad)))
    n_strips = max(1, int(math.ceil(edge_dz_m / float(max_edge_step_m))))
    dx_strip = (float(x1_m) - float(x0_m)) / float(n_strips)
    slabs: list[FloorSlabSpec] = []
    for k in range(n_strips):
        sx0 = float(x0_m) + k * dx_strip
        sx1 = float(x0_m) + (k + 1) * dx_strip
        frac = (k + 0.5) / float(n_strips)
        roll_k = float(roll_start_rad) + frac * (float(roll_end_rad) - float(roll_start_rad))
        slabs.append(
            make_cross_slope_slab(
                f"{name_prefix}_{k + 1:02d}",
                sx0,
                sx1,
                y_center_m,
                width_y_m,
                z_center_m,
                roll_k,
                thickness_m=thickness_m,
                mu=mu,
                mu2=mu2,
                rgba=rgba,
                roughness=roughness,
            )
        )
    return slabs


def _floor_model_name(name: str) -> str:
    low = name.strip().lower()
    if low == "floor" or low.startswith("floor_") or (len(low) > 5 and low.startswith("floor") and low[5].isdigit()):
        return name.strip()
    return f"floor_{name.strip()}"


def render_floor_slabs_xml(
    slabs: Iterable[FloorSlabSpec],
    *,
    model_name: str = "floor_slope_slabs",
) -> str:
    """Render static primitive `<box>` floor slabs under a `floor_`-prefixed model."""
    eff_model = _floor_model_name(model_name)
    parts: list[str] = []
    for idx, s in enumerate(slabs, start=1):
        base_name = _floor_model_name(s.name or f"slab_{idx:02d}")
        pose = (
            f"{s.world_cx_m:.5f} {s.world_cy_m:.5f} {s.world_cz_m:.6f} "
            f"{s.roll_rad:.7f} {s.pitch_rad:.7f} {s.yaw_rad:.7f}"
        )
        size = f"{s.size_x_m:.5f} {s.size_y_m:.5f} {s.size_z_m:.5f}"
        parts.append(
            f'        <collision name="{base_name}_col">\n'
            f"          <pose>{pose}</pose>\n"
            f"          <geometry><box><size>{size}</size></box></geometry>\n"
            f"          <surface><friction><ode><mu>{s.mu:.3f}</mu><mu2>{s.mu2:.3f}</mu2></ode></friction></surface>\n"
            f"        </collision>\n"
            f'        <visual name="{base_name}_vis">\n'
            f"          <pose>{pose}</pose>\n"
            f"          <geometry><box><size>{size}</size></box></geometry>\n"
            f"          <material>"
            f"<ambient>{s.rgba}</ambient><diffuse>{s.rgba}</diffuse>"
            f"<specular>0.08 0.08 0.08 1</specular>"
            f"<pbr><metal><roughness>{s.roughness:.2f}</roughness><metalness>0.02</metalness></metal></pbr>"
            f"</material>\n"
            f"        </visual>"
        )
    return (
        f'    <model name="{eff_model}">\n'
        f"      <static>true</static>\n"
        f'      <link name="floor_slabs_link">\n'
        + "\n".join(parts)
        + "\n      </link>\n"
        f"    </model>"
    )


def render_expansion_seam_xml(
    seams: Iterable[ExpansionSeamSpec],
    *,
    model_name: str = "floor_expansion_seams",
) -> str:
    """Render beveled 3-box expansion-joint / metal threshold strips under a `floor_` model.

    Each seam uses its own `<link>` posed at `(world_cx_m, world_cy_m, base_z_m, 0, 0, yaw_rad)`
    containing 3 `<box>` colliders + visuals (west bevel, flat metal crown, east bevel) whose
    outer edges sit at exact `z_local = 0.000 m` and inner crown edges at `z_local = height_m`.
    """
    eff_model = _floor_model_name(model_name)
    links: list[str] = []
    for idx, seam in enumerate(seams, start=1):
        lname = _floor_model_name(seam.name or f"seam_{idx:02d}")
        bevel_run_m = 0.5 * (seam.total_width_m - seam.crown_width_m)
        bevel_len_m = math.hypot(bevel_run_m, seam.height_m)
        bevel_ang_rad = math.atan2(seam.height_m, bevel_run_m)
        # Bury the bottom of the crown and bevels 4 mm below base_z_m so DART contacts stay solid.
        bevel_thick_m = 0.006
        crown_thick_m = seam.height_m + 0.004
        crown_cz_m = seam.height_m - 0.5 * crown_thick_m

        # West bevel rises from (-0.5*total_width, 0) to (-0.5*crown_width, height_m): pitch = -bevel_ang.
        w_mx = -0.5 * (0.5 * seam.total_width_m + 0.5 * seam.crown_width_m)
        w_mz = 0.5 * seam.height_m
        w_pitch = -bevel_ang_rad
        w_cx = w_mx - 0.5 * bevel_thick_m * math.sin(w_pitch)
        w_cz = w_mz - 0.5 * bevel_thick_m * math.cos(w_pitch)

        # East bevel descends from (+0.5*crown_width, height_m) to (+0.5*total_width, 0): pitch = +bevel_ang.
        e_mx = +0.5 * (0.5 * seam.total_width_m + 0.5 * seam.crown_width_m)
        e_mz = 0.5 * seam.height_m
        e_pitch = +bevel_ang_rad
        e_cx = e_mx - 0.5 * bevel_thick_m * math.sin(e_pitch)
        e_cz = e_mz - 0.5 * bevel_thick_m * math.cos(e_pitch)

        def _part_xml(part_tag: str, cx: float, cz: float, pitch: float, sx: float, sz: float, rgba: str) -> str:
            pose = f"{cx:.6f} 0.000000 {cz:.6f} 0.000000 {pitch:.7f} 0.000000"
            size = f"{sx:.6f} {seam.span_m:.4f} {sz:.6f}"
            return (
                f'        <collision name="{lname}_{part_tag}_col">\n'
                f"          <pose>{pose}</pose>\n"
                f"          <geometry><box><size>{size}</size></box></geometry>\n"
                f"          <surface><friction><ode><mu>{seam.mu:.3f}</mu><mu2>{seam.mu2:.3f}</mu2></ode></friction></surface>\n"
                f"        </collision>\n"
                f'        <visual name="{lname}_{part_tag}_vis">\n'
                f"          <pose>{pose}</pose>\n"
                f"          <geometry><box><size>{size}</size></box></geometry>\n"
                f"          <material>"
                f"<ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>"
                f"<specular>0.42 0.45 0.48 1</specular>"
                f"<pbr><metal><roughness>0.34</roughness><metalness>0.62</metalness></metal></pbr>"
                f"</material>\n"
                f"        </visual>"
            )

        body = "\n".join(
            [
                _part_xml("bevel_w", w_cx, w_cz, w_pitch, bevel_len_m, bevel_thick_m, seam.bevel_rgba),
                _part_xml("crown", 0.0, crown_cz_m, 0.0, seam.crown_width_m, crown_thick_m, seam.crown_rgba),
                _part_xml("bevel_e", e_cx, e_cz, e_pitch, bevel_len_m, bevel_thick_m, seam.bevel_rgba),
            ]
        )
        links.append(
            f'      <link name="{lname}">\n'
            f"        <pose>{seam.world_cx_m:.5f} {seam.world_cy_m:.5f} {seam.base_z_m:.6f} 0 0 {seam.yaw_rad:.7f}</pose>\n"
            f"{body}\n"
            f"      </link>"
        )

    return (
        f'    <model name="{eff_model}">\n'
        f"      <static>true</static>\n"
        + "\n".join(links)
        + "\n    </model>"
    )
