"""Single-source parametric geometry for the lifter AMR and real rack cart.

Every unmeasured dimension is a named parameter marked UNKNOWN with the tape tutorial step
that settles it; updating a value here and re-running generate_rig_cart_meshes.py regenerates
both the visual STLs and the Gazebo SDF worlds with no other edit.
"""

from __future__ import annotations

from dataclasses import dataclass, fields
import math


def _require_positive_finite(name: str, value: float) -> None:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ValueError(f"{name}={value!r} must be a finite positive number")
    if not math.isfinite(float(value)) or float(value) <= 0.0:
        raise ValueError(f"{name}={value!r} must be finite and > 0")


def _require_non_negative_finite(name: str, value: float) -> None:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ValueError(f"{name}={value!r} must be a finite non-negative number")
    if not math.isfinite(float(value)) or float(value) < 0.0:
        raise ValueError(f"{name}={value!r} must be finite and >= 0")


@dataclass(frozen=True)
class RigParams:
    """Geometry of the lifter AMR (metres, kg; +X front/deck, -X rear/box)."""

    # Overall hull dimensions from approximate tape measures (~130 x 70 cm overall,
    # sitting inside the 1.36 x 0.72 m footprint; zero external CAD provenance).
    hull_len_m: float = 1.300           # approximate tape measure (~130 cm overall; exact tolerance UNKNOWN)
    hull_wid_m: float = 0.700           # approximate tape measure (~70 cm overall; exact tolerance UNKNOWN)
    hull_bottom_z_m: float = 0.017      # User 2026-12-22 measurement (~1.7 cm, < 2 cm ground clearance)
    hull_corner_r_m: float = 0.068      # UNKNOWN (visual corner radius unmeasured)

    # Measured on .93 rig (tape steps C, D, E; User 2026-12-17 lowered deck = 15 cm) and ORGO-30-2-100 catalog p. 12.
    deck_len_m: float = 1.000           # Tape step C (100 cm)
    deck_wid_m: float = 0.700           # Tape step D (70 cm)
    deck_down_top_z_m: float = 0.150    # User 2026-12-17 measurement (15.0 cm, lift all the way down / reset position)
    deck_stroke_m: float = 0.100        # ORGO-30-2-100 catalog p. 12 (raised top = 0.250 m)
    deck_plate_thick_m: float = 0.012   # UNKNOWN (aluminum plate thickness visual estimate)
    deck_pad_thick_m: float = 0.003     # UNKNOWN (blue-green anti-slip pad thickness estimate)
    deck_corner_r_m: float = 0.058      # UNKNOWN (visual corner radius from rig top photo)
    deck_box_gap_m: float = 0.005       # hull minus deck and 295 mm enclosure

    # Rear electronics box (-X end; stays outside rolltainer during long-side pick).
    box_top_z_m: float = 0.265          # rear-part-height_265mm.jpg
    lower_panel_height_m: float = 0.090  # lower fascia (17..107 mm), keeps corner cradle at z = 0.107 m
    upper_panel_height_m: float = 0.130  # cabinet including roof
    box_wid_m: float = 0.700            # ASSUMED (photo; visually aligns with deck width, not measured by tape step D)
    box_corner_r_m: float = 0.062       # UNKNOWN (visual rear corner radius)
    box_handle_len_m: float = 0.110     # UNKNOWN (top hatch pull handle span)
    box_handle_h_m: float = 0.032       # UNKNOWN (top hatch pull handle height)

    # Dual diagonal SICK TiM571 mounts (calibrated release-364 XY/yaw; z=0.120 m inside tape step E 0.12-0.13 m).
    lidar_scan_z_m: float = 0.120
    lidar_0_x_m: float = -0.592210      # rear-left corner
    lidar_0_y_m: float = 0.313885
    lidar_0_yaw_rad: float = 0.783978
    lidar_1_x_m: float = 0.589487       # front-right corner
    lidar_1_y_m: float = -0.290578
    lidar_1_yaw_rad: float = -2.362682

    # Drive base kinematics (calibrated release-364) and unmeasured masses.
    wheel_base_m: float = 0.617
    wheel_radius_m: float = 0.050
    chassis_mass_kg: float = 120.0      # UNKNOWN
    deck_mass_kg: float = 18.0          # UNKNOWN
    lift_effort_n: float = 5886.0       # Catalog 2 x 300 kg ORGO-30-2-100 rated thrust

    def __post_init__(self) -> None:
        for f in fields(self):
            val = getattr(self, f.name)
            if f.name in ("lidar_0_x_m", "lidar_0_y_m", "lidar_0_yaw_rad",
                          "lidar_1_x_m", "lidar_1_y_m", "lidar_1_yaw_rad"):
                if not math.isfinite(float(val)):
                    raise ValueError(f"{f.name}={val!r} must be finite")
            else:
                _require_positive_finite(f.name, val)
        if self.hull_top_z_m <= self.hull_bottom_z_m + 0.02:
            raise ValueError("hull_top_z_m must sit at least 0.02 m above hull_bottom_z_m")
        if self.box_len_m <= 0.05:
            raise ValueError(f"box_len_m={self.box_len_m:.4f} must be > 0.05 m")
        if self.box_top_z_m <= self.hull_top_z_m + 0.02:
            raise ValueError("box_top_z_m must exceed hull_top_z_m")

    @property
    def deck_thick_m(self) -> float:
        return self.deck_plate_thick_m + self.deck_pad_thick_m

    @property
    def hull_top_z_m(self) -> float:
        return self.deck_down_top_z_m - self.deck_thick_m

    @property
    def deck_center_x_m(self) -> float:
        return self.hull_len_m * 0.5 - self.deck_len_m * 0.5

    @property
    def box_len_m(self) -> float:
        return self.hull_len_m - self.deck_len_m - self.deck_box_gap_m

    @property
    def box_center_x_m(self) -> float:
        return -self.hull_len_m * 0.5 + self.box_len_m * 0.5


@dataclass(frozen=True)
class RealRackParams:
    """Parametric geometry of the real narrow divider rack rolltainer."""

    # Wheel layout & geometry (wheel rectangle from USER tape 12-08 19:3x approximate; wheel details UNKNOWN).
    underside_z_m: float = 0.180        # UNKNOWN — tape step 1 (lowest underside above floor; > 0.150 m per video)
    length_nom_m: float = 1.400         # approximate (user tape 12-08 19:3x, step 2b: ~140 cm long-side bolt to bolt)
    width_m: float = 0.480              # approximate (user tape 12-08 19:3x, step 3b: ~48 cm across-rolltainer bolt to bolt)
    wheel_diam_m: float = 0.125         # UNKNOWN — tape step 4a (wheel diameter; default.yaml 125 mm)
    wheel_tread_w_m: float = 0.036      # UNKNOWN (yellow tread width; not on tape sheet — step 4b is fork outer width, derived 62 mm here)
    swivel_offset_m: float = 0.045      # UNKNOWN — tape step 4c (axle to swivel bolt line)
    block_len_m: float = 0.115          # UNKNOWN — tape step 4d (wheel unit length at laser height)
    block_wid_m: float = 0.085          # UNKNOWN — tape step 4b (fork outer width)
    all_swivel: bool = True             # UNKNOWN — tape step 5b (all 4 swivel assumed)

    # Outer steel frame, bolster rails, 13 dividers, and headboard (UNKNOWN until taped).
    frame_len_m: float = 1.860          # UNKNOWN — tape step 6a (white steel frame length)
    frame_wid_m: float = 0.600          # UNKNOWN — tape step 6b (white steel frame width)
    frame_rail_h_m: float = 0.035       # UNKNOWN (steel rectangular tube rail height)
    frame_rail_w_m: float = 0.035       # UNKNOWN (steel rectangular tube rail width)
    bolster_h_m: float = 0.068          # UNKNOWN (beige padded longitudinal bolster height)
    bolster_w_m: float = 0.115          # UNKNOWN (each side bolster width)
    divider_count: int = 13             # Counted from rolltainer3.jpg
    divider_thick_m: float = 0.030      # UNKNOWN (padded divider thickness)
    divider_wid_m: float = 0.555        # UNKNOWN (divider width across cart)
    divider_h_m: float = 0.480          # UNKNOWN (divider height above rail)
    headboard_thick_m: float = 0.058    # UNKNOWN (tall dark-grey end panel thickness)
    headboard_h_m: float = 0.900        # UNKNOWN (headboard height above steel frame)
    handle_protrusion_m: float = 0.135  # UNKNOWN (white tubular tow handle outward reach)
    handle_z_above_frame_m: float = 0.800  # UNKNOWN (tow handle height above steel frame)

    # Mass & inertia placeholders (UNKNOWN — weigh real cart).
    frame_mass_kg: float = 41.0         # UNKNOWN
    caster_swivel_mass_kg: float = 0.5  # UNKNOWN
    caster_wheel_mass_kg: float = 0.5   # UNKNOWN

    def __post_init__(self) -> None:
        for f in fields(self):
            val = getattr(self, f.name)
            if f.name == "all_swivel":
                if not isinstance(val, bool):
                    raise ValueError(f"all_swivel={val!r} must be bool")
                continue
            if f.name == "divider_count":
                if not isinstance(val, int) or isinstance(val, bool) or val < 1:
                    raise ValueError(f"divider_count={val!r} must be an integer >= 1")
                continue
            if f.name == "swivel_offset_m":
                _require_non_negative_finite(f.name, val)
                continue
            _require_positive_finite(f.name, val)
        if self.underside_z_m <= self.wheel_diam_m + 0.015:
            raise ValueError(
                f"underside_z_m={self.underside_z_m} must exceed wheel_diam_m + 0.015 ({self.wheel_diam_m + 0.015:.3f})"
            )
        if self.frame_len_m <= self.length_nom_m:
            raise ValueError(f"frame_len_m={self.frame_len_m} must exceed length_nom_m={self.length_nom_m}")
        if self.frame_wid_m <= self.width_m:
            raise ValueError(f"frame_wid_m={self.frame_wid_m} must exceed width_m={self.width_m}")

    @property
    def wheel_radius_m(self) -> float:
        return self.wheel_diam_m * 0.5

    @property
    def total_mass_kg(self) -> float:
        return self.frame_mass_kg + 4.0 * (self.caster_swivel_mass_kg + self.caster_wheel_mass_kg)

    @property
    def top_z_m(self) -> float:
        return self.underside_z_m + self.frame_rail_h_m + self.headboard_h_m


DEFAULT_RIG = RigParams()
DEFAULT_REAL_RACK = RealRackParams()
# Three-view scan-measured wheel-centre rectangle (1.350 x 0.490 m, +-0.02 / +-0.01 m)
# with measured outer body footprint 2.200 x 0.600 m (0.425 m end / 0.055 m side overhangs).
REAL_MEASURED_1350X490_RACK = RealRackParams(
    length_nom_m=1.350,
    width_m=0.490,
    frame_len_m=2.200,
    frame_wid_m=0.600,
)
# Opt-in wider caster silhouette grounded in Cycle 1 (0..244.03 s) of the 2026-12-24 rig recording:
# keeps underside_z_m=0.180 m and frame geometry identical to DEFAULT_REAL_RACK while widening the
# caster tire/fork cross-section at z=0.120 m (pre-lift and +70 mm post-lift).
RIG_1224_REAL_RACK = RealRackParams(
    wheel_diam_m=0.145,
    wheel_tread_w_m=0.050,
    block_len_m=0.145,
    block_wid_m=0.095,
)
