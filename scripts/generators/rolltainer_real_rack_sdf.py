#!/usr/bin/env python3
"""Dynamic Gazebo Jetty SDF builder for the real narrow divider rack cart (real_rack).

Zero external dependencies (Python stdlib only). Every collision primitive is <box> or <cylinder>
so SweptLidarPlugin ray-traces all 4 dynamic caster forks/wheels and check_world_primitives.py passes.
Only the 4 swivel forks and yellow wheels cross the z=0.120..0.130 m 2D LiDAR scan plane.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import random
import re
import sys

_P1 = Path(__file__).resolve().parent.parent
_SIM_ROOT = _P1 if (_P1 / "models").is_dir() else Path(__file__).resolve().parents[2]
_PARAMS_DIR = _SIM_ROOT / "models" / "lifter_amr"
if str(_PARAMS_DIR) not in sys.path:
    sys.path.insert(0, str(_PARAMS_DIR))

from rig_params import (  # noqa: E402
    DEFAULT_REAL_RACK,
    DEFAULT_RIG,
    REAL_MEASURED_1350X490_RACK,
    RIG_1224_REAL_RACK,
    RealRackParams,
)

_POSE_SPEC_RE = re.compile(r"<!--\s*rig_pose_spec:\s*(.*?)\s*-->", re.DOTALL)


def parse_world_pose_spec(world_sdf_text: str) -> dict[str, float] | None:
    """Parse optional <!-- rig_pose_spec: key=val ... --> comment from a generated world SDF."""
    m = _POSE_SPEC_RE.search(world_sdf_text)
    if not m:
        if "rig_pose_spec:" in world_sdf_text:
            raise ValueError("malformed rig_pose_spec comment in world SDF")
        return None
    body = m.group(1).strip()
    if not body:
        raise ValueError("empty rig_pose_spec comment in world SDF")
    out: dict[str, float] = {}
    for tok in body.split():
        k, sep, v = tok.partition("=")
        if not sep:
            raise ValueError(f"invalid rig_pose_spec token '{tok}'")
        fv = float(v)
        if not math.isfinite(fv):
            raise ValueError(f"non-finite rig_pose_spec {k}={v!r}")
        out[k] = fv
    return out

SWIVEL_PATTERNS = ("all-aligned", "all-inward", "all-outward", "mixed")
_CASTER_SIGNS = ((-1, -1), (-1, 1), (1, -1), (1, 1))

# Industrial swivel caster mechanical & contact parameters (see DESIGN_CASTER_SWIVEL_PHYSICS_1214.md
# and scripts/checks/analyze_caster_swivel_1218.py).
# DART ignores SDF <torsional> friction and generates dual rim contacts on flat cylinders, causing
# artificial spin-lock (~150 N on 36 mm width). Splitting the tire into a Hertzian-width crowned
# contact band (caster_i_wheel_col, r=wr) plus a 1 mm recessed full-width carcass shoulder
# (caster_i_tire_shoulder_col, r=wr-1mm) yields realistic PU patch spin resistance natively in DART
# while preserving exact outer radius, full tire width for LiDAR/side hits, and <torsional> metadata.
# Kingpin Coulomb friction (0.018 N*m) and viscous damping (0.040 N*m*s/rad) are the default
# fitted_uniform baseline from 1cb7cee (real 12-18 hanging-carry recordings 071643Z / 072346Z)
# while keeping floor-trailing alignment <= 0.3 deg.
# Opt-in loose_spread_est is an estimated per-caster spread (not yet fitted per corner) selectable
# at launch time via --caster-swivel-profile loose_spread_est without shifting default baselines.
SWIVEL_DAMPING_NMS = 0.040
SWIVEL_FRICTION_NM = 0.018
CASTER_SWIVEL_PROFILE_DEFAULT = "fitted_uniform"
CASTER_SWIVEL_PROFILES: dict[str, tuple[tuple[float, float, float, float], tuple[float, float, float, float]]] = {
    "fitted_uniform": (
        (0.040, 0.040, 0.040, 0.040),
        (0.018, 0.018, 0.018, 0.018),
    ),
    "loose_spread_est": (
        (0.012, 0.020, 0.035, 0.045),
        (0.004, 0.006, 0.012, 0.018),
    ),
    "fitted_c_1229": (
        (0.00975, 0.00975, 0.080, 0.080),
        (0.00458, 0.00458, 0.080, 0.080),
    ),
}
CASTER_SWIVEL_AXIS_CANT_DEG: dict[str, tuple[tuple[float, float], ...]] = {
    "fitted_uniform": ((0.0, 0.0),) * 4,
    "loose_spread_est": ((0.0, 0.0),) * 4,
    "fitted_c_1229": ((0.80, 145.1), (0.61, 56.3), (0.0, 0.0), (0.0, 0.0)),
}
SWIVEL_DAMPING_PER_CASTER_NMS = CASTER_SWIVEL_PROFILES["loose_spread_est"][0]
SWIVEL_FRICTION_PER_CASTER_NM = CASTER_SWIVEL_PROFILES["loose_spread_est"][1]


def caster_swivel_dynamics(idx: int, profile: str = CASTER_SWIVEL_PROFILE_DEFAULT) -> tuple[float, float]:
    """Return per-caster (damping_nms, friction_nm) for swivel caster index idx and profile."""
    if profile not in CASTER_SWIVEL_PROFILES:
        raise ValueError(f"unknown caster_swivel_profile {profile!r}; allowed: {', '.join(CASTER_SWIVEL_PROFILES)}")
    damps, frics = CASTER_SWIVEL_PROFILES[profile]
    n = len(damps)
    return (damps[idx % n], frics[idx % n])


def caster_swivel_axis_xyz(idx: int, profile: str = CASTER_SWIVEL_PROFILE_DEFAULT) -> tuple[float, float, float]:
    """Return unit kingpin <axis><xyz> vector for swivel caster index idx and profile."""
    if profile not in CASTER_SWIVEL_AXIS_CANT_DEG:
        raise ValueError(f"unknown caster_swivel_profile {profile!r}; allowed: {', '.join(CASTER_SWIVEL_AXIS_CANT_DEG)}")
    cants = CASTER_SWIVEL_AXIS_CANT_DEG[profile]
    tilt_deg, dir_deg = cants[idx % len(cants)]
    if tilt_deg <= 0.0:
        return (0.0, 0.0, 1.0)
    b = math.radians(tilt_deg)
    d = math.radians(dir_deg)
    return (
        round(math.sin(b) * math.cos(d), 6),
        round(math.sin(b) * math.sin(d), 6),
        round(math.cos(b), 6),
    )
WHEEL_DAMPING_NMS = 0.01
WHEEL_FRICTION_NM = 0.015
WHEEL_CONTACT_MU = 0.85
WHEEL_TORSIONAL_COEFF = 0.35
WHEEL_CONTACT_KP = 500000.0
WHEEL_CONTACT_KD = 200.0
WHEEL_CONTACT_MIN_DEPTH_M = 0.0002
WHEEL_CONTACT_MAX_VEL_MPS = 0.01
WHEEL_SHOULDER_CLEARANCE_M = 0.0010
WHEEL_HUB_RADIUS_RATIO = 0.70  # Matches _build_rack_wheel_hub r_rim in generate_rig_cart_meshes.py


def caster_crown_width_m(wheel_diam_m: float, wheel_width_m: float) -> float:
    """Equivalent Hertzian contact band width [m] for a crowned polyurethane/nylon caster wheel."""
    return round(min(wheel_width_m * 0.25, max(0.0035, min(0.0060, wheel_diam_m * 0.032))), 4)


def render_caster_wheel_collisions_xml(
    idx: int,
    wheel_radius_m: float,
    wheel_width_m: float,
    indent: str = "        ",
    hub_span_y_m: float | None = None,
    kp: float = WHEEL_CONTACT_KP,
    kd: float = WHEEL_CONTACT_KD,
) -> str:
    """Render crowned contact tread + 1 mm recessed tire-shoulder + inner-fork hub/spacer cylinder collisions."""
    w_crown = caster_crown_width_m(wheel_radius_m * 2.0, wheel_width_m)
    patch_r = round(w_crown * 1.05, 4)
    r_shoulder = wheel_radius_m - WHEEL_SHOULDER_CLEARANCE_M
    hub_xml = ""
    if hub_span_y_m is not None and hub_span_y_m > wheel_width_m:
        r_hub = round(wheel_radius_m * WHEEL_HUB_RADIUS_RATIO, 4)
        hub_xml = (
            f'\n{indent}<collision name="caster_{idx}_hub_col">\n'
            f'{indent}  <pose>0 0 0 1.5707963 0 0</pose>\n'
            f'{indent}  <geometry><cylinder><radius>{r_hub:.4f}</radius><length>{hub_span_y_m:.4f}</length></cylinder></geometry>\n'
            f'{indent}</collision>'
        )
    return (
        f'{indent}<collision name="caster_{idx}_wheel_col">\n'
        f'{indent}  <pose>0 0 0 1.5707963 0 0</pose>\n'
        f'{indent}  <geometry><cylinder><radius>{wheel_radius_m:.4f}</radius><length>{w_crown:.4f}</length></cylinder></geometry>\n'
        f'{indent}  <surface>\n'
        f'{indent}    <friction>\n'
        f'{indent}      <ode><mu>{WHEEL_CONTACT_MU:g}</mu><mu2>{WHEEL_CONTACT_MU:g}</mu2></ode>\n'
        f'{indent}      <torsional><coefficient>{WHEEL_TORSIONAL_COEFF:g}</coefficient>'
        f'<use_patch_radius>true</use_patch_radius><patch_radius>{patch_r:.4f}</patch_radius>'
        f'<surface_radius>{wheel_radius_m:.4f}</surface_radius></torsional>\n'
        f'{indent}    </friction>\n'
        f'{indent}    <contact><ode><kp>{kp:.1f}</kp><kd>{kd:.1f}</kd>'
        f'<min_depth>{WHEEL_CONTACT_MIN_DEPTH_M:.4f}</min_depth><max_vel>{WHEEL_CONTACT_MAX_VEL_MPS:.2f}</max_vel></ode></contact>\n'
        f'{indent}  </surface>\n'
        f'{indent}</collision>\n'
        f'{indent}<collision name="caster_{idx}_tire_shoulder_col">\n'
        f'{indent}  <pose>0 0 0 1.5707963 0 0</pose>\n'
        f'{indent}  <geometry><cylinder><radius>{r_shoulder:.4f}</radius><length>{wheel_width_m:.4f}</length></cylinder></geometry>\n'
        f'{indent}  <surface>\n'
        f'{indent}    <friction><ode><mu>{WHEEL_CONTACT_MU:g}</mu><mu2>{WHEEL_CONTACT_MU:g}</mu2></ode></friction>\n'
        f'{indent}    <contact><ode><kp>{WHEEL_CONTACT_KP:.1f}</kp><kd>{WHEEL_CONTACT_KD:.1f}</kd></ode></contact>\n'
        f'{indent}  </surface>\n'
        f'{indent}</collision>{hub_xml}'
    )


def resolve_swivel_yaws(
    swivel_yaws_rad: tuple[float, float, float, float] | list[float] | None = None,
    swivel_pattern: str | None = None,
    swivel_seed: int | None = None,
    length_nom_m: float = DEFAULT_REAL_RACK.length_nom_m,
    width_m: float = DEFAULT_REAL_RACK.width_m,
) -> tuple[float, float, float, float]:
    """Resolve 4 independent caster swivel yaws [rad] (casters 0..3: (-,-), (-,+), (+,-), (+,+)).

    At yaw=0 the wheel trails toward -X_cart; at yaw=a the wheel trails along (-cos a, -sin a).
    """
    specified = sum(x is not None for x in (swivel_yaws_rad, swivel_pattern, swivel_seed))
    if specified > 1:
        raise ValueError("specify at most one of swivel_yaws_rad, swivel_pattern, or swivel_seed")
    if swivel_yaws_rad is not None:
        vals = tuple(float(v) for v in swivel_yaws_rad)
        if len(vals) != 4 or any(not math.isfinite(v) for v in vals):
            raise ValueError(f"swivel_yaws_rad={swivel_yaws_rad!r} must have 4 finite numbers")
        return vals
    if swivel_seed is not None:
        if not isinstance(swivel_seed, int) or isinstance(swivel_seed, bool):
            raise ValueError(f"swivel_seed={swivel_seed!r} must be an integer")
        rng = random.Random(swivel_seed)
        return tuple(round(rng.uniform(-math.pi, math.pi), 5) for _ in range(4))
    pattern = swivel_pattern or "all-aligned"
    if pattern not in SWIVEL_PATTERNS:
        raise ValueError(f"unknown swivel_pattern '{pattern}' (available: {', '.join(SWIVEL_PATTERNS)})")
    if pattern == "all-aligned":
        return (0.0, 0.0, 0.0, 0.0)
    if pattern == "mixed":
        return (0.35, -1.15, 2.40, -0.55)
    hl, hw = length_nom_m * 0.5, width_m * 0.5
    out: list[float] = []
    for sx, sy in _CASTER_SIGNS:
        # Trail vector is (-cos a, -sin a); inward points toward (0,0) = (-sx*hl, -sy*hw).
        if pattern == "all-inward":
            out.append(round(math.atan2(sy * hw, sx * hl), 5))
        else:
            out.append(round(math.atan2(-sy * hw, -sx * hl), 5))
    return (out[0], out[1], out[2], out[3])

RACK_MESH_ROOT = "file:///opt/gazebo_sim/models/rolltainers/meshes"
REQUIRED_RACK_MESHES = (
    "rack_steel_frame.stl", "rack_bolster_rails.stl", "rack_divider.stl", "rack_headboard.stl",
    "rack_tow_handle.stl", "rack_caster_fork.stl", "rack_caster_wheel_tire.stl", "rack_caster_wheel_hub.stl",
)


def _check_finite(name: str, value: float) -> None:
    if not math.isfinite(float(value)):
        raise ValueError(f"{name}={value!r} must be finite")


def verify_rack_meshes_present(mesh_dir: Path | None = None) -> None:
    """Fail closed if any required generated STL mesh for real_rack is missing or corrupt."""
    root = mesh_dir or (_SIM_ROOT / "models" / "rolltainers" / "meshes")
    missing: list[str] = []
    for name in REQUIRED_RACK_MESHES:
        path = root / name
        if not path.is_file() or path.stat().st_size <= 84 or (path.stat().st_size - 84) % 50 != 0:
            missing.append(str(path))
    if missing:
        raise FileNotFoundError(
            "missing or invalid real_rack STL mesh(es): "
            + ", ".join(missing)
            + " (run python3 models/lifter_amr/generate_rig_cart_meshes.py)"
        )


def _box_inertia(mass: float, sx: float, sy: float, sz: float) -> tuple[float, float, float]:
    ixx = mass * (sy * sy + sz * sz) / 12.0
    iyy = mass * (sx * sx + sz * sz) / 12.0
    izz = mass * (sx * sx + sy * sy) / 12.0
    return (ixx, iyy, izz)


def _cylinder_inertia_y(mass: float, radius: float, length: float) -> tuple[float, float, float]:
    i_axis = 0.5 * mass * radius * radius
    i_perp = mass * (3.0 * radius * radius + length * length) / 12.0
    return (i_perp, i_axis, i_perp)


def _rack_parametric_visuals(cart: RealRackParams) -> str:
    """Render exact-dimension primitive visuals for non-default frame footprints (e.g. 2.200 x 0.600 m).

    Ensures Ogre2 depth cameras and GUI views see the true outer body overhang above z=underside_z_m
    rather than the fixed 1.860 m STL meshes baked for DEFAULT_REAL_RACK.
    """
    length, width = cart.frame_len_m, cart.frame_wid_m
    rw, rh = cart.frame_rail_w_m, cart.frame_rail_h_m
    z = cart.underside_z_m
    bw, bh = cart.bolster_w_m, cart.bolster_h_m
    mat_steel = (
        "<material>"
        "<ambient>0.88 0.89 0.88 1</ambient>"
        "<diffuse>0.92 0.93 0.92 1</diffuse>"
        "<specular>0.25 0.25 0.25 1</specular>"
        "</material>"
    )
    mat_bolster = (
        "<material>"
        "<ambient>0.74 0.70 0.62 1</ambient>"
        "<diffuse>0.78 0.74 0.66 1</diffuse>"
        "<specular>0.06 0.06 0.06 1</specular>"
        "</material>"
    )
    mat_head = (
        "<material>"
        "<ambient>0.22 0.24 0.28 1</ambient>"
        "<diffuse>0.26 0.28 0.33 1</diffuse>"
        "<specular>0.08 0.08 0.10 1</specular>"
        "</material>"
    )
    parts: list[str] = []

    def v_box(name: str, px: float, py: float, pz: float, sx: float, sy: float, sz: float, mat: str) -> None:
        parts.append(
            f'        <visual name="{name}_vis">\n'
            f'          <pose>{px:.5f} {py:.5f} {pz:.5f} 0 0 0</pose>\n'
            f'          <geometry><box><size>{sx:.5f} {sy:.5f} {sz:.5f}</size></box></geometry>\n'
            f'          {mat}\n'
            f'        </visual>'
        )

    for i, sign in enumerate((-1, 1)):
        v_box(f"long_rail_{i}", 0.0, sign * (width - rw) / 2.0, z + rh / 2.0, length, rw, rh, mat_steel)
        v_box(f"end_rail_{i}", sign * (length - rw) / 2.0, 0.0, z + rh / 2.0, rw, width - 2.0 * rw, rh, mat_steel)
        for j, side in enumerate((-1, 1)):
            v_box(f"mount_{i}_{j}", sign * cart.length_nom_m / 2.0, side * cart.width_m / 2.0,
                  z + 0.004, 0.095, 0.080, 0.008, mat_steel)
        v_box(f"bolster_{i}", cart.headboard_thick_m / 2.0, sign * (width - bw) / 2.0,
              z + rh + bh / 2.0, length - cart.headboard_thick_m - 0.030, bw, bh, mat_bolster)
    for i, cx in enumerate((-cart.length_nom_m / 2.0, 0.0, cart.length_nom_m / 2.0)):
        v_box(f"cross_{i}", cx, 0.0, z + rh / 2.0, 0.055, width - 2.0 * rw, rh, mat_steel)
    head_x = -length * 0.5 + cart.headboard_thick_m * 0.5
    head_zc = z + rh + cart.headboard_h_m * 0.5
    v_box("headboard", head_x, 0.0, head_zc, cart.headboard_thick_m, width, cart.headboard_h_m, mat_head)
    return "\n".join(parts)


def _rack_contacts(cart, divider_x, div_z, mu):
    """Static shapes on the dynamic frame link, matching the steel, bolster and divider meshes."""
    shapes = []
    # High-stiffness, damped deck-to-rail contact holds the 41 kg rack cleanly across lift,
    # loaded travel, turning, and emergency braking without spurious slip or chatter.
    contact = (f"<surface><friction><ode><mu>{mu:g}</mu><mu2>{mu:g}</mu2></ode></friction>"
               "<contact><ode><kp>1000000.0</kp><kd>1000.0</kd>"
               "<min_depth>0.0005</min_depth><max_vel>0.01</max_vel></ode></contact></surface>")

    def box(name, x, y, z, length, width, height, surface=""):
        shapes.append(f'        <collision name="{name}_col">\n'
                      f'          <pose>{x:.5f} {y:.5f} {z:.5f} 0 0 0</pose>\n'
                      f'          <geometry><box><size>{length:.5f} {width:.5f} {height:.5f}</size></box></geometry>'
                      f'{surface}\n        </collision>')

    length, width = cart.frame_len_m, cart.frame_wid_m
    rw, rh = cart.frame_rail_w_m, cart.frame_rail_h_m
    z = cart.underside_z_m
    bw, bh = cart.bolster_w_m, cart.bolster_h_m
    for i, sign in enumerate((-1, 1)):
        box(f"long_rail_{i}", 0, sign*(width-rw)/2, z+rh/2, length, rw, rh, contact)
        box(f"end_rail_{i}", sign*(length-rw)/2, 0, z+rh/2, rw, width-2*rw, rh, contact)
        for j, side in enumerate((-1, 1)):
            box(f"mount_{i}_{j}", sign*cart.length_nom_m/2, side*cart.width_m/2,
                z+0.004, 0.095, 0.080, 0.008, contact)
        # Align padded bolsters flush with the 0.600 m steel frame outer edge (y = +-0.300 m)
        # so rear-enclosure clearance matches the steel perimeter without 6 mm overhang interference.
        box(f"bolster_{i}", cart.headboard_thick_m/2, sign*(width-bw)/2,
            z+rh+bh/2, length-cart.headboard_thick_m-0.030, bw, bh)
    for i, x in enumerate((-cart.length_nom_m/2, 0, cart.length_nom_m/2)):
        box(f"cross_{i}", x, 0, z+rh/2, 0.055, width-2*rw, rh, contact)
    for i, x in enumerate(divider_x):
        box(f"divider_{i}", x, 0, div_z+cart.divider_h_m/2,
            cart.divider_thick_m, cart.divider_wid_m, cart.divider_h_m)
    return "\n".join(shapes)


def _validate_brake_lug_casters(brake_lug_casters: tuple[int, ...] | list[int] | None) -> tuple[int, ...]:
    """Validate optional per-caster brake/tail lug indices in {0, 1, 2, 3}."""
    if brake_lug_casters is None:
        return ()
    out: list[int] = []
    for raw in brake_lug_casters:
        if not isinstance(raw, int) or isinstance(raw, bool) or raw < 0 or raw >= len(_CASTER_SIGNS):
            raise ValueError(f"brake_lug_casters contains invalid caster index {raw!r} (expected 0..3)")
        if raw not in out:
            out.append(raw)
    return tuple(out)


def render_real_rack_model_xml(
    cart: RealRackParams = DEFAULT_REAL_RACK,
    cart_x_m: float = 1.500,
    cart_y_m: float = 0.000,
    cart_yaw_rad: float = math.pi / 2.0,
    caster_z_offset_m: float = 0.0,
    swivel_yaws_rad: tuple[float, float, float, float] | list[float] | None = None,
    swivel_pattern: str | None = None,
    swivel_seed: int | None = None,
    check_meshes: bool = True,
    bolster_outer_wid_m: float | None = None,
    frame_contact_mu: float = 1.4,
    brake_lug_casters: tuple[int, ...] | list[int] | None = None,
    caster_profile: str = "legacy",
    caster_swivel_profile: str = CASTER_SWIVEL_PROFILE_DEFAULT,
) -> str:
    """Render the dynamic <model name='rolltainer_0'> XML for the real divider rack cart."""
    for name, val in (
        ("cart_x_m", cart_x_m),
        ("cart_y_m", cart_y_m),
        ("cart_yaw_rad", cart_yaw_rad),
        ("caster_z_offset_m", caster_z_offset_m),
        ("frame_contact_mu", frame_contact_mu),
    ):
        _check_finite(name, val)
    if frame_contact_mu <= 0.0:
        raise ValueError(f"frame_contact_mu={frame_contact_mu} must be > 0")
    if bolster_outer_wid_m is not None:
        _check_finite("bolster_outer_wid_m", bolster_outer_wid_m)
        if bolster_outer_wid_m < cart.frame_wid_m:
            raise ValueError(
                f"bolster_outer_wid_m={bolster_outer_wid_m} must be >= frame_wid_m={cart.frame_wid_m}"
            )
    if caster_z_offset_m < 0.0 or caster_z_offset_m > 0.5:
        raise ValueError(f"caster_z_offset_m={caster_z_offset_m} must lie in [0.0, 0.5]")
    if caster_profile not in ("legacy", "rig_1224"):
        raise ValueError(f"unknown caster_profile '{caster_profile}' (expected 'legacy' or 'rig_1224')")
    if caster_profile == "rig_1224" and brake_lug_casters is None:
        brake_lug_casters = (0, 1, 2, 3)
    brake_lugs = _validate_brake_lug_casters(brake_lug_casters)
    yaws = resolve_swivel_yaws(
        swivel_yaws_rad=swivel_yaws_rad,
        swivel_pattern=swivel_pattern,
        swivel_seed=swivel_seed,
        length_nom_m=cart.length_nom_m,
        width_m=cart.width_m,
    )
    if check_meshes:
        verify_rack_meshes_present()

    hl = cart.length_nom_m * 0.5
    hw = cart.width_m * 0.5
    uz = cart.underside_z_m
    rh = cart.frame_rail_h_m
    wr = cart.wheel_radius_m
    off = cart.swivel_offset_m
    z_off = caster_z_offset_m

    # Frame inertia & primitive collision boxes (all strictly z >= underside_z_m, above 0.12-0.13 m scan plane).
    f_ixx, f_iyy, f_izz = _box_inertia(cart.frame_mass_kg, cart.frame_len_m, cart.frame_wid_m, 0.70)
    frame_base_zc = uz + rh * 0.5
    upper_z0 = uz + rh
    upper_h = cart.bolster_h_m + cart.divider_h_m - 0.02
    upper_zc = upper_z0 + upper_h * 0.5
    use_default_frame_meshes = (
        abs(cart.frame_len_m - DEFAULT_REAL_RACK.frame_len_m) < 1e-6
        and abs(cart.frame_wid_m - DEFAULT_REAL_RACK.frame_wid_m) < 1e-6
    )
    if use_default_frame_meshes:
        head_x = -cart.frame_len_m * 0.5 + cart.headboard_thick_m * 0.5 - 0.025
        head_sx = cart.headboard_thick_m + 0.04
    else:
        head_x = -cart.frame_len_m * 0.5 + cart.headboard_thick_m * 0.5
        head_sx = cart.headboard_thick_m
    head_zc = upper_z0 + cart.headboard_h_m * 0.5

    # Evenly space divider_count dark padded dividers along the bolstered rack bed.
    div_x0 = -cart.frame_len_m * 0.5 + cart.headboard_thick_m + 0.175
    div_x1 = cart.frame_len_m * 0.5 - 0.055
    div_z = uz + rh + cart.bolster_h_m * 0.62
    divider_x = []
    div_visuals: list[str] = []
    for idx in range(cart.divider_count):
        frac = idx / float(max(1, cart.divider_count - 1))
        dx = div_x0 + frac * (div_x1 - div_x0)
        divider_x.append(dx)
        div_visuals.append(
            f"""        <visual name="divider_{idx}_vis">
          <pose>{dx:.4f} 0 {div_z:.4f} 0 0 0</pose>
          <geometry><mesh><uri>{RACK_MESH_ROOT}/rack_divider.stl</uri></mesh></geometry>
          <material>
            <ambient>0.10 0.13 0.18 1</ambient>
            <diffuse>0.11 0.14 0.20 1</diffuse>
            <specular>0.12 0.12 0.14 1</specular>
          </material>
        </visual>"""
        )
    dividers_xml = "\n".join(div_visuals)

    # Multi-primitive caster fork silhouette at z=0.120..0.130 m: swivel bearing, crown, flared stamped-steel
    # side cheeks, solid upper yoke neck web (closing the artificial hollow gap between cheeks), trailing wheel
    # shroud, and optional rear brake/tail lug. Stays within the 0.115 x 0.085 m caster envelope and >105 mm above floor.
    drop = uz - wr
    leg_top_z = -0.024
    leg_bot_z = -drop
    leg_dx = -off
    leg_dz = leg_bot_z - leg_top_z
    leg_len = math.hypot(leg_dx, leg_dz)
    leg_mid_x = leg_dx * 0.5 + 0.004
    leg_mid_z = (leg_top_z + leg_bot_z) * 0.5
    # Box Z axis runs along the leg from top to axle; positive pitch rotates -Z toward -X (trailing).
    leg_pitch = math.atan2(off, abs(leg_dz))
    leg_y = cart.wheel_tread_w_m * 0.5 + 0.0105
    if caster_profile == "rig_1224":
        leg_chord_w = 0.110
        yoke_len_x = 0.090
        shroud_len_x = 0.064
        shroud_h_z = 0.036
        shroud_z = -drop + wr * 0.78
    else:
        leg_chord_w = 0.060
        yoke_len_x = 0.064
        shroud_len_x = 0.044
        shroud_h_z = 0.030
        shroud_z = -drop + wr * 0.92
    leg_thick_y = 0.007
    yoke_top_z = leg_top_z
    yoke_bot_z = -drop + wr * 0.76
    yoke_h = yoke_top_z - yoke_bot_z
    yoke_mid_z = 0.5 * (yoke_top_z + yoke_bot_z)
    yoke_w_y = 2.0 * leg_y - leg_thick_y
    shroud_w_y = cart.wheel_tread_w_m + 0.008
    sw_ixx, sw_iyy, sw_izz = _box_inertia(cart.caster_swivel_mass_kg, 0.090, 0.065, 0.110)
    wh_ixx, wh_iyy, wh_izz = _cylinder_inertia_y(cart.caster_wheel_mass_kg, wr, cart.wheel_tread_w_m)

    caster_xml_parts: list[str] = []
    swivel_type = "revolute" if cart.all_swivel else "fixed"
    for idx, (sx, sy) in enumerate(_CASTER_SIGNS):
        cx = sx * hl
        cy = sy * hw
        syaw = yaws[idx]
        sw_z = uz
        wh_x = cx - off * math.cos(syaw)
        wh_y = cy - off * math.sin(syaw)
        wh_z = wr
        sw_damp, sw_fric = caster_swivel_dynamics(idx, profile=caster_swivel_profile)
        swivel_axis_xml = (
            f"""      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><damping>{sw_damp:g}</damping><friction>{sw_fric:g}</friction></dynamics>
      </axis>"""
            if cart.all_swivel
            else ""
        )
        wheel_cols_xml = render_caster_wheel_collisions_xml(
            idx, wr, cart.wheel_tread_w_m, hub_span_y_m=round(2.0 * (leg_y - leg_thick_y * 0.5), 4)
        )
        brake_lug_xml = (
            f"""
        <collision name="caster_{idx}_brake_lug_col">
          <pose>{-off - 0.048:.4f} 0 {shroud_z:.4f} 0 0 0</pose>
          <geometry><box><size>0.0300 0.0320 0.0280</size></box></geometry>
        </collision>
        <visual name="caster_{idx}_brake_lug_vis">
          <pose>{-off - 0.048:.4f} 0 {shroud_z:.4f} 0 0 0</pose>
          <geometry><box><size>0.0300 0.0320 0.0280</size></box></geometry>
          <material>
            <ambient>0.28 0.30 0.33 1</ambient>
            <diffuse>0.34 0.36 0.40 1</diffuse>
            <specular>0.25 0.25 0.25 1</specular>
          </material>
        </visual>"""
            if idx in brake_lugs
            else ""
        )
        caster_xml_parts.append(
            f"""      <link name="caster_{idx}_swivel">
        <pose>{cx:.4f} {cy:.4f} {sw_z:.4f} 0 0 {syaw:.5f}</pose>
        <inertial>
          <pose>{-off * 0.5:.4f} 0 {-drop * 0.45:.4f} 0 0 0</pose>
          <mass>{cart.caster_swivel_mass_kg:.3f}</mass>
          <inertia>
            <ixx>{sw_ixx:.6f}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{sw_iyy:.6f}</iyy><iyz>0</iyz><izz>{sw_izz:.6f}</izz>
          </inertia>
        </inertial>
        <!-- Swivel bearing cup, crown, flared fork side cheeks, yoke web, and trailing wheel shroud (z=0.12-0.13 m). -->
        <collision name="caster_{idx}_bearing_col">
          <pose>0 0 -0.0130 0 0 0</pose>
          <geometry><cylinder><radius>0.0320</radius><length>0.0220</length></cylinder></geometry>
        </collision>
        <collision name="caster_{idx}_crown_col">
          <pose>{-off * 0.30:.4f} 0 -0.0280 0 0 0</pose>
          <geometry><box><size>0.0560 {leg_y * 2.0 + leg_thick_y:.4f} 0.0140</size></box></geometry>
        </collision>
        <collision name="caster_{idx}_yoke_web_col">
          <pose>-0.0080 0 {yoke_mid_z:.4f} 0 0 0</pose>
          <geometry><box><size>{yoke_len_x:.4f} {yoke_w_y:.4f} {yoke_h:.4f}</size></box></geometry>
        </collision>
        <collision name="caster_{idx}_rear_shroud_col">
          <pose>{-off - 0.016:.4f} 0 {shroud_z:.4f} 0 0 0</pose>
          <geometry><box><size>{shroud_len_x:.4f} {shroud_w_y:.4f} {shroud_h_z:.4f}</size></box></geometry>
        </collision>
        <collision name="caster_{idx}_fork_leg_l_col">
          <pose>{leg_mid_x:.4f} {leg_y:.4f} {leg_mid_z:.4f} 0 {leg_pitch:.5f} 0</pose>
          <geometry><box><size>{leg_chord_w:.4f} {leg_thick_y:.4f} {leg_len:.4f}</size></box></geometry>
        </collision>
        <collision name="caster_{idx}_fork_leg_r_col">
          <pose>{leg_mid_x:.4f} {-leg_y:.4f} {leg_mid_z:.4f} 0 {leg_pitch:.5f} 0</pose>
          <geometry><box><size>{leg_chord_w:.4f} {leg_thick_y:.4f} {leg_len:.4f}</size></box></geometry>
        </collision>{brake_lug_xml}
        <visual name="caster_{idx}_fork_vis">
          <pose>0 0 0 0 0 0</pose>
          <geometry><mesh><uri>{RACK_MESH_ROOT}/rack_caster_fork.stl</uri></mesh></geometry>
          <material>
            <ambient>0.64 0.67 0.70 1</ambient>
            <diffuse>0.70 0.73 0.76 1</diffuse>
            <specular>0.35 0.35 0.35 1</specular>
          </material>
        </visual>
      </link>
      <joint name="caster_{idx}_swivel_joint" type="{swivel_type}">
        <parent>rack_frame_link</parent>
        <child>caster_{idx}_swivel</child>
        <pose>0 0 0 0 0 0</pose>
{swivel_axis_xml}
      </joint>

      <link name="caster_{idx}_wheel">
        <pose>{wh_x:.4f} {wh_y:.4f} {wh_z:.4f} 0 0 {syaw:.5f}</pose>
        <inertial>
          <mass>{cart.caster_wheel_mass_kg:.3f}</mass>
          <inertia>
            <ixx>{wh_ixx:.6f}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{wh_iyy:.6f}</iyy><iyz>0</iyz><izz>{wh_izz:.6f}</izz>
          </inertia>
        </inertial>
{wheel_cols_xml}
        <visual name="caster_{idx}_tire_vis">
          <pose>0 0 0 0 0 0</pose>
          <geometry><mesh><uri>{RACK_MESH_ROOT}/rack_caster_wheel_tire.stl</uri></mesh></geometry>
          <material>
            <ambient>0.84 0.65 0.10 1</ambient>
            <diffuse>0.88 0.69 0.12 1</diffuse>
            <specular>0.20 0.20 0.10 1</specular>
          </material>
        </visual>
        <visual name="caster_{idx}_hub_vis">
          <pose>0 0 0 0 0 0</pose>
          <geometry><mesh><uri>{RACK_MESH_ROOT}/rack_caster_wheel_hub.stl</uri></mesh></geometry>
          <material>
            <ambient>0.26 0.28 0.30 1</ambient>
            <diffuse>0.30 0.32 0.35 1</diffuse>
            <specular>0.25 0.25 0.25 1</specular>
          </material>
        </visual>
      </link>
      <joint name="caster_{idx}_wheel_joint" type="revolute">
        <parent>caster_{idx}_swivel</parent>
        <child>caster_{idx}_wheel</child>
        <pose>0 0 0 0 0 0</pose>
        <axis>
          <xyz>0 1 0</xyz>
          <limit><lower>-1e16</lower><upper>1e16</upper></limit>
          <dynamics><damping>{WHEEL_DAMPING_NMS:g}</damping><friction>{WHEEL_FRICTION_NM:g}</friction></dynamics>
        </axis>
      </joint>"""
        )
    casters_xml = "\n".join(caster_xml_parts)

    extra_rail_cols_xml = ""
    if bolster_outer_wid_m is not None and bolster_outer_wid_m > cart.frame_wid_m + 1e-6:
        rail_strip_w = 0.045
        rail_strip_h = rh + cart.bolster_h_m
        rail_strip_zc = uz + rail_strip_h * 0.5
        rail_strip_y = bolster_outer_wid_m * 0.5 - rail_strip_w * 0.5
        rail_surface = (
            f"<surface>"
            f"<friction><ode><mu>{frame_contact_mu:g}</mu><mu2>{frame_contact_mu:g}</mu2></ode></friction>"
            f"<contact><ode><kp>500000.0</kp><kd>100.0</kd></ode></contact>"
            f"</surface>"
        )
        extra_rail_cols_xml = (
            f'\n        <collision name="near_rail_bolster_col">'
            f'<pose>0 {rail_strip_y:.4f} {rail_strip_zc:.4f} 0 0 0</pose>'
            f'<geometry><box><size>{cart.frame_len_m:.4f} {rail_strip_w:.4f} {rail_strip_h:.4f}</size></box></geometry>'
            f"{rail_surface}"
            f"</collision>"
            f'\n        <collision name="far_rail_bolster_col">'
            f'<pose>0 {-rail_strip_y:.4f} {rail_strip_zc:.4f} 0 0 0</pose>'
            f'<geometry><box><size>{cart.frame_len_m:.4f} {rail_strip_w:.4f} {rail_strip_h:.4f}</size></box></geometry>'
            f"{rail_surface}"
            f"</collision>"
        )

    if bolster_outer_wid_m is None:
        frame_collisions = _rack_contacts(cart, divider_x, div_z, frame_contact_mu)
    else:
        # The widened obstacle fixture has a separate contact contract.
        frame_collisions = f"""        <collision name="frame_base_col">
          <pose>0 0 {frame_base_zc:.4f} 0 0 0</pose>
          <geometry><box><size>{cart.frame_len_m:.4f} {cart.frame_wid_m:.4f} {rh:.4f}</size></box></geometry>
          <surface>
            <friction><ode><mu>{frame_contact_mu:g}</mu><mu2>{frame_contact_mu:g}</mu2></ode></friction>
            <contact><ode><kp>500000.0</kp><kd>100.0</kd></ode></contact>
          </surface>
        </collision>{extra_rail_cols_xml}
        <collision name="upper_rack_col">
          <pose>0.040 0 {upper_zc:.4f} 0 0 0</pose>
          <geometry><box><size>{cart.frame_len_m - 0.10:.4f} {cart.frame_wid_m:.4f} {upper_h:.4f}</size></box></geometry>
        </collision>"""

    if use_default_frame_meshes:
        frame_visuals_xml = f"""        <visual name="steel_frame_vis">
          <pose>0 0 0 0 0 0</pose>
          <geometry><mesh><uri>{RACK_MESH_ROOT}/rack_steel_frame.stl</uri></mesh></geometry>
          <material>
            <ambient>0.88 0.89 0.88 1</ambient>
            <diffuse>0.92 0.93 0.92 1</diffuse>
            <specular>0.25 0.25 0.25 1</specular>
          </material>
        </visual>
        <visual name="bolster_rails_vis">
          <pose>0 0 0 0 0 0</pose>
          <geometry><mesh><uri>{RACK_MESH_ROOT}/rack_bolster_rails.stl</uri></mesh></geometry>
          <material>
            <ambient>0.74 0.70 0.62 1</ambient>
            <diffuse>0.78 0.74 0.66 1</diffuse>
            <specular>0.06 0.06 0.06 1</specular>
          </material>
        </visual>
{dividers_xml}
        <visual name="headboard_vis">
          <pose>0 0 0 0 0 0</pose>
          <geometry><mesh><uri>{RACK_MESH_ROOT}/rack_headboard.stl</uri></mesh></geometry>
          <material>
            <ambient>0.22 0.24 0.28 1</ambient>
            <diffuse>0.26 0.28 0.33 1</diffuse>
            <specular>0.08 0.08 0.10 1</specular>
          </material>
        </visual>
        <visual name="tow_handle_vis">
          <pose>0 0 0 0 0 0</pose>
          <geometry><mesh><uri>{RACK_MESH_ROOT}/rack_tow_handle.stl</uri></mesh></geometry>
          <material>
            <ambient>0.88 0.89 0.88 1</ambient>
            <diffuse>0.92 0.92 0.90 1</diffuse>
            <specular>0.20 0.20 0.20 1</specular>
          </material>
        </visual>"""
    else:
        frame_visuals_xml = f"{_rack_parametric_visuals(cart)}\n{dividers_xml}"

    cant_plugin_xml = ""
    if caster_swivel_profile == "fitted_c_1229" and cart.all_swivel:
        cant_plugin_xml = (
            '\n      <plugin filename="libCasterCantTorquePlugin.so" name="gazebo_sim::CasterCantTorquePlugin">\n'
            '        <caster joint="caster_0_swivel_joint" ml_kgm="0.03375" tilt_deg="0.8" dir_deg="145.1"/>\n'
            '        <caster joint="caster_1_swivel_joint" ml_kgm="0.03375" tilt_deg="0.61" dir_deg="56.3"/>\n'
            "      </plugin>"
        )

    return f"""    <!-- Dynamic real divider rack cart (excluded from static map.pcd; only casters cross z=0.120..0.130 m). -->
    <model name="rolltainer_0">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{cart_x_m:.4f} {cart_y_m:.4f} {z_off:.4f} 0 0 {cart_yaw_rad:.7f}</pose>
      <link name="rack_frame_link">
        <pose>0 0 0 0 0 0</pose>
        <inertial>
          <pose>-0.030 0 {uz + 0.240:.4f} 0 0 0</pose>
          <mass>{cart.frame_mass_kg:.3f}</mass>
          <inertia>
            <ixx>{f_ixx:.4f}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{f_iyy:.4f}</iyy><iyz>0</iyz><izz>{f_izz:.4f}</izz>
          </inertia>
        </inertial>
        <!-- Steel frame underside at z={uz:.3f} m: clears lowered deck ({DEFAULT_RIG.deck_down_top_z_m:.3f} m) and lifts on raised deck ({DEFAULT_RIG.deck_down_top_z_m + DEFAULT_RIG.deck_stroke_m:.3f} m). -->
{frame_collisions}
        <collision name="headboard_col">
          <pose>{head_x:.4f} 0 {head_zc:.4f} 0 0 0</pose>
          <geometry><box><size>{head_sx:.4f} {cart.frame_wid_m:.4f} {cart.headboard_h_m:.4f}</size></box></geometry>
        </collision>
{frame_visuals_xml}
      </link>
{casters_xml}{cant_plugin_xml}
    </model>"""


def render_real_rack_world_sdf(
    preset_name: str, preset_description: str, cart_x_m: float, cart_y_m: float, cart_yaw_rad: float,
    caster_z_offset_m: float = 0.0, cart_params: RealRackParams = DEFAULT_REAL_RACK,
    swivel_yaws_rad: tuple[float, float, float, float] | list[float] | None = None,
    swivel_pattern: str | None = None, swivel_seed: int | None = None, check_meshes: bool = True,
    robot_spawn_xyz: tuple[float, float, float] = (0.0, 0.0, 0.02),
    robot_spawn_yaw_rad: float = 0.0, lift_height_m: float = 0.0,
    extra_models_xml: str = "",
    world_name: str = "rolltainer_pick",
    brake_lug_casters: tuple[int, ...] | list[int] | None = None,
    caster_profile: str = "legacy",
    caster_swivel_profile: str = CASTER_SWIVEL_PROFILE_DEFAULT,
) -> str:
    """Wrap the dynamic real_rack rolltainer model in the asymmetric 12 x 10 m Gazebo Jetty hall."""
    if len(robot_spawn_xyz) != 3 or any(not math.isfinite(float(v)) for v in robot_spawn_xyz):
        raise ValueError(f"robot_spawn_xyz={robot_spawn_xyz!r} must have 3 finite numbers")
    _check_finite("robot_spawn_yaw_rad", robot_spawn_yaw_rad)
    _check_finite("lift_height_m", lift_height_m)
    if lift_height_m < 0.0 or lift_height_m > DEFAULT_RIG.deck_stroke_m + 1e-9:
        raise ValueError(f"lift_height_m={lift_height_m} must lie in [0.0, {DEFAULT_RIG.deck_stroke_m:.3f}]")
    cart_xml = render_real_rack_model_xml(
        cart=cart_params, cart_x_m=cart_x_m, cart_y_m=cart_y_m, cart_yaw_rad=cart_yaw_rad,
        caster_z_offset_m=caster_z_offset_m, swivel_yaws_rad=swivel_yaws_rad,
        swivel_pattern=swivel_pattern, swivel_seed=swivel_seed, check_meshes=check_meshes,
        brake_lug_casters=brake_lug_casters, caster_profile=caster_profile,
        caster_swivel_profile=caster_swivel_profile,
    )
    sx, sy, sz = (float(v) for v in robot_spawn_xyz)
    pose_comment = (
        f"<!-- rig_pose_spec: spawn_x={sx:.4f} spawn_y={sy:.4f} spawn_z={sz:.4f} "
        f"spawn_yaw={robot_spawn_yaw_rad:.6f} lift_height_m={lift_height_m:.4f} -->"
    )
    extra_block = f"\n\n{extra_models_xml}" if extra_models_xml else ""
    return f"""<?xml version="1.0"?>
<!-- Primitive-collision rolltainer pick room (preset={preset_name}: {preset_description}). -->
<sdf version="1.9">
  <world name="{world_name}">
    {pose_comment}
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></gz-gui>
        <engine>ogre2</engine><scene>scene</scene>
        <ambient_light>0.62 0.62 0.62</ambient_light><background_color>0.88 0.90 0.93</background_color>
        <camera_pose>-1.8 -2.6 1.8 0 0.42 0.78</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"/>
      <plugin filename="InteractiveViewControl" name="Interactive view control"/>
      <plugin filename="CameraTracking" name="Camera Tracking"><gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui></plugin>
      <plugin filename="WorldControl" name="World control"><play_pause>true</play_pause><step>true</step></plugin>
      <plugin filename="WorldStats" name="World stats"/>
      <plugin filename="MarkerManager" name="Marker manager"><gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui></plugin>
      <plugin filename="VisualizeLidar" name="Visualize Lidar"><gz-gui><property type="string" key="state">docked</property></gz-gui></plugin>
      <plugin filename="Screenshot" name="Screenshot"><gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui></plugin>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.88 0.88 0.88</diffuse><specular>0.22 0.22 0.22</specular><direction>-0.35 0.25 -0.90</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry><surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry><material><ambient>0.72 0.74 0.76 1</ambient><diffuse>0.74 0.76 0.78 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Asymmetric 12 m x 10 m hall (inner walls x in [-3.90, +7.90], y in [-4.90, +4.90]). -->
    <model name="room_walls">
      <static>true</static>
      <link name="walls">
        <collision name="north_col"><pose>8.0 0 1.25 0 0 0</pose><geometry><box><size>0.2 10.2 2.5</size></box></geometry></collision>
        <visual name="north_vis"><pose>8.0 0 1.25 0 0 0</pose><geometry><box><size>0.2 10.2 2.5</size></box></geometry><material><ambient>0.84 0.84 0.82 1</ambient><diffuse>0.86 0.86 0.84 1</diffuse></material></visual>
        <collision name="south_col"><pose>-4.0 0 1.25 0 0 0</pose><geometry><box><size>0.2 10.2 2.5</size></box></geometry></collision>
        <visual name="south_vis"><pose>-4.0 0 1.25 0 0 0</pose><geometry><box><size>0.2 10.2 2.5</size></box></geometry><material><ambient>0.84 0.84 0.82 1</ambient><diffuse>0.86 0.86 0.84 1</diffuse></material></visual>
        <collision name="east_col"><pose>2.0 5.0 1.25 0 0 0</pose><geometry><box><size>12.2 0.2 2.5</size></box></geometry></collision>
        <visual name="east_vis"><pose>2.0 5.0 1.25 0 0 0</pose><geometry><box><size>12.2 0.2 2.5</size></box></geometry><material><ambient>0.80 0.82 0.85 1</ambient><diffuse>0.82 0.84 0.87 1</diffuse></material></visual>
        <collision name="west_col"><pose>2.0 -5.0 1.25 0 0 0</pose><geometry><box><size>12.2 0.2 2.5</size></box></geometry></collision>
        <visual name="west_vis"><pose>2.0 -5.0 1.25 0 0 0</pose><geometry><box><size>12.2 0.2 2.5</size></box></geometry><material><ambient>0.80 0.82 0.85 1</ambient><diffuse>0.82 0.84 0.87 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Asymmetric SLAM localization pillars well clear of the rolltainer bay. -->
    <model name="ref_pillar_ne"><static>true</static><pose>6.6 3.7 0.8 0 0 0</pose><link name="link"><collision name="col"><geometry><cylinder><radius>0.24</radius><length>1.6</length></cylinder></geometry></collision><visual name="vis"><geometry><cylinder><radius>0.24</radius><length>1.6</length></cylinder></geometry><material><ambient>0.78 0.28 0.22 1</ambient><diffuse>0.78 0.28 0.22 1</diffuse></material></visual></link></model>
    <model name="ref_pillar_se"><static>true</static><pose>5.8 -3.8 0.8 0 0 0</pose><link name="link"><collision name="col"><geometry><box><size>0.45 0.35 1.6</size></box></geometry></collision><visual name="vis"><geometry><box><size>0.45 0.35 1.6</size></box></geometry><material><ambient>0.32 0.48 0.68 1</ambient><diffuse>0.32 0.48 0.68 1</diffuse></material></visual></link></model>
    <model name="ref_pillar_nw"><static>true</static><pose>-2.7 3.4 0.8 0 0 0</pose><link name="link"><collision name="col"><geometry><box><size>0.35 0.55 1.6</size></box></geometry></collision><visual name="vis"><geometry><box><size>0.35 0.55 1.6</size></box></geometry><material><ambient>0.46 0.62 0.44 1</ambient><diffuse>0.46 0.62 0.44 1</diffuse></material></visual></link></model>

{cart_xml}{extra_block}
  </world>
</sdf>
"""


# ---------------------------------------------------------------------------
# Repeatable G2/G3/G4 and real-rig diagnostic rolltainer validation scenes
# ---------------------------------------------------------------------------

# G3 crossing-person scene: rack sits at x=1.800 m (near edge x=1.500 m) leaving an 820 mm corridor
# ahead of the 1.36 m footprint (+0.680 m). A kinematic walker crosses at x=1.090 m (arm span
# [0.815, 1.365] m: >= 165 mm clear of hull, >= 135 mm clear of footprint and rack steel).
CROSSING_CART_X_M = 1.800
CROSSING_PERSON_SPEED_MPS = 0.75
CROSSING_PERSON_WAYPOINTS = (
    (1.0900, 2.8000, 3.00),
    (1.0900, 0.0000, 3.00),
    (1.0900, -2.8000, 0.00),
)

# G4 loaded carry & flank obstacle scene: rack centered on raised deck (x=+0.150 m, lift=0.100 m,
# spawn z_offset=0.090 m settling to 0.070 m floor clearance). Side obstacle box matches the
# documented flank obstacle geometry (0.115 x 0.085 x 0.125 m at (0.120, +0.645, 0.0625) m):
# 5 mm above the 0.120 m LiDAR plane, 125 mm below the raised rack underside (0.250 m),
# 252.5 mm outside the AMR hull, and 134.5 mm ahead of rear-left tire 3 (-0.090, +0.655 m).
LOADED_CART_X_M = DEFAULT_RIG.deck_center_x_m
LOADED_CASTER_Z_OFFSET_M = round(
    (DEFAULT_RIG.deck_down_top_z_m + DEFAULT_RIG.deck_stroke_m - DEFAULT_REAL_RACK.underside_z_m) + 0.020, 4
)
LOADED_LIFT_HEIGHT_M = DEFAULT_RIG.deck_stroke_m
SIDE_OBSTACLE_SIZE_M = (0.115, 0.085, 0.125)
SIDE_OBSTACLE_CENTER_M = (0.120, 0.645, 0.0625)

# Opt-in real-rig front-right caster extra-return diagnostic variant: two 11 x 11 x 200 mm vertical
# posts in the 90-150 mm band from Caster 0 pivot (127.5 mm and 138.8 mm) plus an 11 mm floor tie
# below the 0.120 m scan plane. Relative offsets match the documented rig replay target.
CASTER_RETURN_POST_SIZE_M = (0.011, 0.011, 0.200)
CASTER_RETURN_POST_A_REL_XY_M = (-0.0744, 0.1035)
CASTER_RETURN_POST_B_REL_XY_M = (0.1386, 0.0080)
CASTER_RETURN_TIE_HEIGHT_M = 0.011
CASTER_RETURN_TIE_Z_CENTER_M = 0.006


def _render_crossing_person_xml(
    model_name: str,
    waypoints: tuple[tuple[float, float, float], ...],
    speed_mps: float,
) -> str:
    """Render a kinematic WalkingPersonPlugin pedestrian with primitive-only collisions."""
    x0, y0, _ = waypoints[0]
    x1, y1, _ = waypoints[1]
    yaw0 = math.atan2(y1 - y0, x1 - x0)
    wp_lines = "\n".join(
        f"        <waypoint>{wx:.4f} {wy:.4f} {pause:.2f}</waypoint>" for wx, wy, pause in waypoints
    )
    return f"""    <!-- Kinematic crossing pedestrian (G3 stop-and-resume validation; primitive collisions only). -->
    <model name="{model_name}">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{x0:.4f} {y0:.4f} 0.0000 0 0 {yaw0:.6f}</pose>
      <link name="torso">
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 1.160 0 0 0</pose>
          <mass>40.00</mass>
          <inertia><ixx>1.6000</ixx><iyy>1.6000</iyy><izz>0.6500</izz></inertia>
        </inertial>
        <collision name="torso_col">
          <pose>0 0 1.160 0 0 0</pose>
          <geometry><cylinder><radius>0.170</radius><length>0.600</length></cylinder></geometry>
        </collision>
        <visual name="torso_vis">
          <pose>0 0 1.160 0 0 0</pose>
          <geometry><cylinder><radius>0.170</radius><length>0.600</length></cylinder></geometry>
          <material><ambient>0.85 0.92 0.10 1</ambient><diffuse>0.85 0.92 0.10 1</diffuse></material>
        </visual>
        <visual name="vest_band_vis">
          <pose>0 0 1.200 0 0 0</pose>
          <geometry><cylinder><radius>0.174</radius><length>0.100</length></cylinder></geometry>
          <material><ambient>0.95 0.42 0.05 1</ambient><diffuse>0.95 0.42 0.05 1</diffuse></material>
        </visual>
        <collision name="head_col">
          <pose>0 0 1.590 0 0 0</pose>
          <geometry><sphere><radius>0.110</radius></sphere></geometry>
        </collision>
        <visual name="head_vis">
          <pose>0 0 1.590 0 0 0</pose>
          <geometry><sphere><radius>0.110</radius></sphere></geometry>
          <material><ambient>0.88 0.72 0.58 1</ambient><diffuse>0.88 0.72 0.58 1</diffuse></material>
        </visual>
        <visual name="helmet_vis">
          <pose>0 0 1.640 0 0 0</pose>
          <geometry><cylinder><radius>0.120</radius><length>0.060</length></cylinder></geometry>
          <material><ambient>0.95 0.80 0.08 1</ambient><diffuse>0.95 0.80 0.08 1</diffuse></material>
        </visual>
      </link>
      <link name="left_leg">
        <pose>0.000 0.110 0.860 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 -0.420 0 0 0</pose>
          <mass>11.00</mass>
          <inertia><ixx>0.6584</ixx><iyy>0.6584</iyy><izz>0.0232</izz></inertia>
        </inertial>
        <collision name="left_leg_col">
          <pose>0 0 -0.420 0 0 0</pose>
          <geometry><cylinder><radius>0.065</radius><length>0.840</length></cylinder></geometry>
        </collision>
        <visual name="left_leg_vis">
          <pose>0 0 -0.420 0 0 0</pose>
          <geometry><cylinder><radius>0.065</radius><length>0.840</length></cylinder></geometry>
          <material><ambient>0.16 0.18 0.22 1</ambient><diffuse>0.16 0.18 0.22 1</diffuse></material>
        </visual>
      </link>
      <link name="right_leg">
        <pose>0.000 -0.110 0.860 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 -0.420 0 0 0</pose>
          <mass>11.00</mass>
          <inertia><ixx>0.6584</ixx><iyy>0.6584</iyy><izz>0.0232</izz></inertia>
        </inertial>
        <collision name="right_leg_col">
          <pose>0 0 -0.420 0 0 0</pose>
          <geometry><cylinder><radius>0.065</radius><length>0.840</length></cylinder></geometry>
        </collision>
        <visual name="right_leg_vis">
          <pose>0 0 -0.420 0 0 0</pose>
          <geometry><cylinder><radius>0.065</radius><length>0.840</length></cylinder></geometry>
          <material><ambient>0.16 0.18 0.22 1</ambient><diffuse>0.16 0.18 0.22 1</diffuse></material>
        </visual>
      </link>
      <link name="left_arm">
        <pose>0.000 0.230 1.420 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 -0.290 0 0 0</pose>
          <mass>4.00</mass>
          <inertia><ixx>0.1142</ixx><iyy>0.1142</iyy><izz>0.0040</izz></inertia>
        </inertial>
        <collision name="left_arm_col">
          <pose>0 0 -0.290 0 0 0</pose>
          <geometry><cylinder><radius>0.045</radius><length>0.580</length></cylinder></geometry>
        </collision>
        <visual name="left_arm_vis">
          <pose>0 0 -0.290 0 0 0</pose>
          <geometry><cylinder><radius>0.045</radius><length>0.580</length></cylinder></geometry>
          <material><ambient>0.22 0.26 0.32 1</ambient><diffuse>0.22 0.26 0.32 1</diffuse></material>
        </visual>
      </link>
      <link name="right_arm">
        <pose>0.000 -0.230 1.420 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 -0.290 0 0 0</pose>
          <mass>4.00</mass>
          <inertia><ixx>0.1142</ixx><iyy>0.1142</iyy><izz>0.0040</izz></inertia>
        </inertial>
        <collision name="right_arm_col">
          <pose>0 0 -0.290 0 0 0</pose>
          <geometry><cylinder><radius>0.045</radius><length>0.580</length></cylinder></geometry>
        </collision>
        <visual name="right_arm_vis">
          <pose>0 0 -0.290 0 0 0</pose>
          <geometry><cylinder><radius>0.045</radius><length>0.580</length></cylinder></geometry>
          <material><ambient>0.22 0.26 0.32 1</ambient><diffuse>0.22 0.26 0.32 1</diffuse></material>
        </visual>
      </link>
      <joint name="left_hip_joint" type="revolute">
        <parent>torso</parent>
        <child>left_leg</child>
        <axis>
          <xyz>0 1 0</xyz>
          <limit><lower>-0.700</lower><upper>0.700</upper></limit>
        </axis>
      </joint>
      <joint name="right_hip_joint" type="revolute">
        <parent>torso</parent>
        <child>right_leg</child>
        <axis>
          <xyz>0 1 0</xyz>
          <limit><lower>-0.700</lower><upper>0.700</upper></limit>
        </axis>
      </joint>
      <joint name="left_shoulder_joint" type="revolute">
        <parent>torso</parent>
        <child>left_arm</child>
        <axis>
          <xyz>0 1 0</xyz>
          <limit><lower>-0.700</lower><upper>0.700</upper></limit>
        </axis>
      </joint>
      <joint name="right_shoulder_joint" type="revolute">
        <parent>torso</parent>
        <child>right_arm</child>
        <axis>
          <xyz>0 1 0</xyz>
          <limit><lower>-0.700</lower><upper>0.700</upper></limit>
        </axis>
      </joint>
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>{speed_mps:.2f}</speed_mps>
        <stride_length_m>1.30</stride_length_m>
        <max_leg_swing_rad>0.35</max_leg_swing_rad>
        <max_arm_swing_rad>0.25</max_arm_swing_rad>
        <z_m>0.00</z_m>
        <loop>false</loop>
{wp_lines}
      </plugin>
    </model>"""


def _render_side_obstacle_xml(
    model_name: str = "side_obstacle_box",
    center_xyz_m: tuple[float, float, float] = SIDE_OBSTACLE_CENTER_M,
    size_xyz_m: tuple[float, float, float] = SIDE_OBSTACLE_SIZE_M,
) -> str:
    """Render the static flank obstacle beside the raised cart's left caster path (G4)."""
    cx, cy, cz = center_xyz_m
    sx, sy, sz = size_xyz_m
    return f"""    <!-- Separate static flank obstacle in the raised left caster path (0.115 x 0.085 x 0.125 m). -->
    <model name="{model_name}">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>
      <link name="box_link">
        <collision name="box_col">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        </collision>
        <visual name="box_vis">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material><ambient>0.82 0.24 0.14 1</ambient><diffuse>0.86 0.28 0.16 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def _render_caster_returns_xml(
    cart_x_m: float = 1.500,
    cart_y_m: float = 0.000,
    cart: RealRackParams = DEFAULT_REAL_RACK,
    model_name: str = "front_right_caster_returns",
) -> str:
    """Render opt-in diagnostic posts beside Caster 0 (front-right pivot at cart yaw=+pi/2)."""
    # At cart yaw=+pi/2, Caster 0 (-hl, -hw) sits at (cart_x + hw, cart_y - hl).
    pivot_x = cart_x_m + cart.width_m * 0.5
    pivot_y = cart_y_m - cart.length_nom_m * 0.5
    ax = pivot_x + CASTER_RETURN_POST_A_REL_XY_M[0]
    ay = pivot_y + CASTER_RETURN_POST_A_REL_XY_M[1]
    bx = pivot_x + CASTER_RETURN_POST_B_REL_XY_M[0]
    by = pivot_y + CASTER_RETURN_POST_B_REL_XY_M[1]
    psx, psy, psz = CASTER_RETURN_POST_SIZE_M
    pz = psz * 0.5
    tie_x = 0.5 * (ax + bx)
    tie_y = 0.5 * (ay + by)
    tie_len = math.hypot(bx - ax, by - ay)
    tie_yaw = math.atan2(by - ay, bx - ax)
    return f"""    <!-- Opt-in real-rig diagnostic target: two 11 x 11 x 200 mm posts in the 90-150 mm band from Caster 0. -->
    <model name="{model_name}">
      <static>true</static>
      <pose>0 0 0 0 0 0</pose>
      <link name="posts_link">
        <collision name="post_a_col">
          <pose>{ax:.4f} {ay:.4f} {pz:.4f} 0 0 0</pose>
          <geometry><box><size>{psx:.4f} {psy:.4f} {psz:.4f}</size></box></geometry>
        </collision>
        <visual name="post_a_vis">
          <pose>{ax:.4f} {ay:.4f} {pz:.4f} 0 0 0</pose>
          <geometry><box><size>{psx:.4f} {psy:.4f} {psz:.4f}</size></box></geometry>
          <material><ambient>0.85 0.52 0.12 1</ambient><diffuse>0.88 0.56 0.14 1</diffuse></material>
        </visual>
        <collision name="post_b_col">
          <pose>{bx:.4f} {by:.4f} {pz:.4f} 0 0 0</pose>
          <geometry><box><size>{psx:.4f} {psy:.4f} {psz:.4f}</size></box></geometry>
        </collision>
        <visual name="post_b_vis">
          <pose>{bx:.4f} {by:.4f} {pz:.4f} 0 0 0</pose>
          <geometry><box><size>{psx:.4f} {psy:.4f} {psz:.4f}</size></box></geometry>
          <material><ambient>0.85 0.52 0.12 1</ambient><diffuse>0.88 0.56 0.14 1</diffuse></material>
        </visual>
        <collision name="low_tie_col">
          <pose>{tie_x:.4f} {tie_y:.4f} {CASTER_RETURN_TIE_Z_CENTER_M:.4f} 0 0 {tie_yaw:.5f}</pose>
          <geometry><box><size>{tie_len:.4f} {psy:.4f} {CASTER_RETURN_TIE_HEIGHT_M:.4f}</size></box></geometry>
        </collision>
        <visual name="low_tie_vis">
          <pose>{tie_x:.4f} {tie_y:.4f} {CASTER_RETURN_TIE_Z_CENTER_M:.4f} 0 0 {tie_yaw:.5f}</pose>
          <geometry><box><size>{tie_len:.4f} {psy:.4f} {CASTER_RETURN_TIE_HEIGHT_M:.4f}</size></box></geometry>
          <material><ambient>0.42 0.44 0.48 1</ambient><diffuse>0.46 0.48 0.52 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def build_rolltainer_validation_worlds(
    cart_params: RealRackParams = DEFAULT_REAL_RACK,
    check_meshes: bool = True,
) -> dict[str, str]:
    """Build all five repeatable real-rack rolltainer validation world SDFs."""
    nominal_desc = (
        "Real narrow divider rack rolltainer (0.48 x 1.40 m approximate user tape 12-08, "
        "dynamic swivel casters, long-side entry)"
    )
    nominal_sdf = render_real_rack_world_sdf(
        preset_name="real_rack",
        preset_description=nominal_desc,
        cart_x_m=1.500,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_z_offset_m=0.0,
        cart_params=cart_params,
        check_meshes=check_meshes,
        robot_spawn_xyz=(0.0, 0.0, 0.02),
        robot_spawn_yaw_rad=0.0,
        lift_height_m=0.0,
    )
    crossing_sdf = render_real_rack_world_sdf(
        preset_name="real_rack_crossing_person",
        preset_description="G3 pick room with WalkingPersonPlugin crossing the approach corridor for stop-and-resume",
        cart_x_m=CROSSING_CART_X_M,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_z_offset_m=0.0,
        cart_params=cart_params,
        check_meshes=check_meshes,
        robot_spawn_xyz=(0.0, 0.0, 0.02),
        robot_spawn_yaw_rad=0.0,
        lift_height_m=0.0,
        extra_models_xml=_render_crossing_person_xml(
            "crossing_person", CROSSING_PERSON_WAYPOINTS, CROSSING_PERSON_SPEED_MPS
        ),
        world_name="rolltainer_crossing_person",
    )
    loaded_turn_sdf = render_real_rack_world_sdf(
        preset_name="real_rack",
        preset_description=nominal_desc,
        cart_x_m=LOADED_CART_X_M,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_z_offset_m=LOADED_CASTER_Z_OFFSET_M,
        cart_params=cart_params,
        check_meshes=check_meshes,
        robot_spawn_xyz=(0.0, 0.0, 0.02),
        robot_spawn_yaw_rad=0.0,
        lift_height_m=LOADED_LIFT_HEIGHT_M,
    )
    loaded_side_obstacle_sdf = render_real_rack_world_sdf(
        preset_name="real_rack_loaded_side_obstacle",
        preset_description="G4 raised carry pose with static flank obstacle beside left caster path",
        cart_x_m=LOADED_CART_X_M,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_z_offset_m=LOADED_CASTER_Z_OFFSET_M,
        cart_params=cart_params,
        check_meshes=check_meshes,
        robot_spawn_xyz=(0.0, 0.0, 0.02),
        robot_spawn_yaw_rad=0.0,
        lift_height_m=LOADED_LIFT_HEIGHT_M,
        extra_models_xml=_render_side_obstacle_xml(),
        world_name="rolltainer_loaded_side_obstacle",
    )
    caster_returns_sdf = render_real_rack_world_sdf(
        preset_name="real_rack_caster_returns",
        preset_description="Opt-in real-rig diagnostic scene with front-right caster extra-return posts",
        cart_x_m=1.500,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_z_offset_m=0.0,
        cart_params=cart_params,
        check_meshes=check_meshes,
        robot_spawn_xyz=(0.0, 0.0, 0.02),
        robot_spawn_yaw_rad=0.0,
        lift_height_m=0.0,
        extra_models_xml=_render_caster_returns_xml(cart_x_m=1.500, cart_y_m=0.000, cart=cart_params),
        world_name="rolltainer_caster_returns",
    )
    real_measured_sdf = render_real_rack_world_sdf(
        preset_name="real_measured_1350x490",
        preset_description=(
            "Real-measured narrow divider rack rolltainer (0.49 x 1.35 m 3-view wheel centres, "
            "2.20 x 0.60 m outer body with 0.425/0.055 m overhangs, realistic caster silhouette, long-side entry)"
        ),
        cart_x_m=1.500,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_z_offset_m=0.0,
        cart_params=REAL_MEASURED_1350X490_RACK,
        check_meshes=check_meshes,
        robot_spawn_xyz=(0.0, 0.0, 0.02),
        robot_spawn_yaw_rad=0.0,
        lift_height_m=0.0,
        world_name="rolltainer_real_measured_1350x490",
    )
    return {
        "rolltainer_real_rack": nominal_sdf,
        "rolltainer_real_measured_1350x490": real_measured_sdf,
        "rolltainer_crossing_person": crossing_sdf,
        "rolltainer_loaded_turn": loaded_turn_sdf,
        "rolltainer_loaded_side_obstacle": loaded_side_obstacle_sdf,
        "rolltainer_caster_returns": caster_returns_sdf,
    }


def build_lifter_rig_1224_world(swivel_seed: int = 1224, check_meshes: bool = True) -> str:
    """Build opt-in real-rack variant with wider rig-1224 caster silhouette and per-seed swivel angles."""
    return render_real_rack_world_sdf(
        preset_name="real_rack_rig1224",
        preset_description=(
            "Opt-in real divider rack rolltainer with wider caster silhouette from 2026-12-24 rig "
            f"Cycle 1 recording (0.145 m wheel diam, 0.050 m tread, 0.110 m fork chord, brake lugs, "
            f"swivel_seed={swivel_seed}; underside_z=0.180 m and 4 swivel casters unchanged)"
        ),
        cart_x_m=1.500,
        cart_y_m=0.000,
        cart_yaw_rad=math.pi / 2.0,
        caster_z_offset_m=0.0,
        cart_params=RIG_1224_REAL_RACK,
        swivel_seed=swivel_seed,
        check_meshes=check_meshes,
        robot_spawn_xyz=(0.0, 0.0, 0.02),
        robot_spawn_yaw_rad=0.0,
        lift_height_m=0.0,
        world_name="rolltainer_real_rack_rig1224",
        caster_profile="rig_1224",
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Generate deterministic real-rack rolltainer validation world SDFs."
    )
    default_out = _SIM_ROOT / "worlds" / "rolltainer"
    parser.add_argument("--out-dir", type=Path, default=default_out, help="Output directory for world SDFs")
    parser.add_argument(
        "--scene",
        choices=("all", "rolltainer_real_rack", "rolltainer_real_rack_rig1224",
                 "rolltainer_real_measured_1350x490", "rolltainer_crossing_person",
                 "rolltainer_loaded_turn", "rolltainer_loaded_side_obstacle", "rolltainer_caster_returns"),
        default="all",
        help="Scene stem to write (default: all)",
    )
    parser.add_argument(
        "--swivel-seed",
        type=int,
        default=1224,
        help="Deterministic swivel yaw RNG seed for rolltainer_real_rack_rig1224 (default: 1224)",
    )
    args = parser.parse_args(argv)
    worlds = build_rolltainer_validation_worlds()
    if args.scene == "rolltainer_real_rack_rig1224":
        selected = [("rolltainer_real_rack_rig1224", build_lifter_rig_1224_world(swivel_seed=args.swivel_seed))]
    elif args.scene == "all":
        selected = list(worlds.items()) + [
            ("rolltainer_real_rack_rig1224", build_lifter_rig_1224_world(swivel_seed=args.swivel_seed))
        ]
    else:
        selected = [(args.scene, worlds[args.scene])]
    args.out_dir.mkdir(parents=True, exist_ok=True)
    for stem, sdf_text in selected:
        out_path = args.out_dir / f"{stem}.sdf"
        out_path.write_text(sdf_text, encoding="utf-8")
        print(f"Wrote {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
