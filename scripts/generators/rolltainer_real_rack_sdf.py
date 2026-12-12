#!/usr/bin/env python3
"""Dynamic Gazebo Harmonic SDF builder for the real narrow divider rack cart (real_rack).

Zero external dependencies (Python stdlib only). Every collision primitive is <box> or <cylinder>
so SweptLidarPlugin ray-traces all 4 dynamic caster forks/wheels and check_world_primitives.py passes.
Only the 4 swivel forks and yellow wheels cross the z=0.120..0.130 m 2D LiDAR scan plane.
"""

from __future__ import annotations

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

from rig_params import DEFAULT_REAL_RACK, DEFAULT_RIG, RealRackParams  # noqa: E402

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
            + " (run python3 sim/robot-gz-sim/models/lifter_amr/generate_rig_cart_meshes.py)"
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


def _rack_contacts(cart, divider_x, div_z, mu):
    """Static shapes on the dynamic frame link, matching the steel, bolster and divider meshes."""
    shapes = []
    contact = (f"<surface><friction><ode><mu>{mu:g}</mu><mu2>{mu:g}</mu2></ode></friction>"
               "<contact><ode><kp>500000.0</kp><kd>100.0</kd></ode></contact></surface>")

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
        box(f"bolster_{i}", cart.headboard_thick_m/2, sign*((width-bw)/2+0.006),
            z+rh+bh/2, length-cart.headboard_thick_m-0.030, bw, bh)
    for i, x in enumerate((-cart.length_nom_m/2, 0, cart.length_nom_m/2)):
        box(f"cross_{i}", x, 0, z+rh/2, 0.055, width-2*rw, rh, contact)
    for i, x in enumerate(divider_x):
        box(f"divider_{i}", x, 0, div_z+cart.divider_h_m/2,
            cart.divider_thick_m, cart.divider_wid_m, cart.divider_h_m)
    return "\n".join(shapes)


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
    head_x = -cart.frame_len_m * 0.5 + cart.headboard_thick_m * 0.5 - 0.025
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

    # Multi-primitive caster fork geometry matching wheel1..3.jpg (bearing + crown + two angled fork legs).
    # At z=0.120 m rays intersect the fork legs and upper wheel rim; at z=0.125..0.130 m only the fork remains.
    drop = uz - wr
    leg_top_z = -0.026
    leg_bot_z = -drop
    leg_dx = -off
    leg_dz = leg_bot_z - leg_top_z
    leg_len = math.hypot(leg_dx, leg_dz)
    leg_mid_x = leg_dx * 0.5
    leg_mid_z = (leg_top_z + leg_bot_z) * 0.5
    # Box Z axis runs along the leg from top to axle; positive pitch rotates -Z toward -X (trailing).
    leg_pitch = math.atan2(off, abs(leg_dz))
    leg_y = cart.wheel_tread_w_m * 0.5 + 0.0095
    leg_chord_w = 0.042
    leg_thick_y = 0.007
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
        swivel_axis_xml = (
            """      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><damping>0.08</damping><friction>0.02</friction></dynamics>
      </axis>"""
            if cart.all_swivel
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
        <!-- Swivel bearing cup, crown, and two angled fork legs (no plain box; realistic z=0.12-0.13 m slice). -->
        <collision name="caster_{idx}_bearing_col">
          <pose>0 0 -0.0130 0 0 0</pose>
          <geometry><cylinder><radius>0.0320</radius><length>0.0220</length></cylinder></geometry>
        </collision>
        <collision name="caster_{idx}_crown_col">
          <pose>{-off * 0.30:.4f} 0 -0.0280 0 0 0</pose>
          <geometry><box><size>0.0560 {leg_y * 2.0 + leg_thick_y:.4f} 0.0140</size></box></geometry>
        </collision>
        <collision name="caster_{idx}_fork_leg_l_col">
          <pose>{leg_mid_x:.4f} {leg_y:.4f} {leg_mid_z:.4f} 0 {leg_pitch:.5f} 0</pose>
          <geometry><box><size>{leg_chord_w:.4f} {leg_thick_y:.4f} {leg_len:.4f}</size></box></geometry>
        </collision>
        <collision name="caster_{idx}_fork_leg_r_col">
          <pose>{leg_mid_x:.4f} {-leg_y:.4f} {leg_mid_z:.4f} 0 {leg_pitch:.5f} 0</pose>
          <geometry><box><size>{leg_chord_w:.4f} {leg_thick_y:.4f} {leg_len:.4f}</size></box></geometry>
        </collision>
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
        <collision name="caster_{idx}_wheel_col">
          <pose>0 0 0 1.5707963 0 0</pose>
          <geometry><cylinder><radius>{wr:.4f}</radius><length>{cart.wheel_tread_w_m:.4f}</length></cylinder></geometry>
          <surface>
            <friction><ode><mu>0.85</mu><mu2>0.85</mu2></ode></friction>
            <contact><ode><kp>500000.0</kp><kd>50.0</kd></ode></contact>
          </surface>
        </collision>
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
          <dynamics><damping>0.01</damping><friction>0.01</friction></dynamics>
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
        <!-- Steel frame underside at z={uz:.3f} m: clears lowered deck (0.155 m) and lifts on raised deck (0.255 m). -->
{frame_collisions}
        <collision name="headboard_col">
          <pose>{head_x:.4f} 0 {head_zc:.4f} 0 0 0</pose>
          <geometry><box><size>{cart.headboard_thick_m + 0.04:.4f} {cart.frame_wid_m:.4f} {cart.headboard_h_m:.4f}</size></box></geometry>
        </collision>
        <visual name="steel_frame_vis">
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
        </visual>
      </link>
{casters_xml}
    </model>"""


def render_real_rack_world_sdf(
    preset_name: str, preset_description: str, cart_x_m: float, cart_y_m: float, cart_yaw_rad: float,
    caster_z_offset_m: float = 0.0, cart_params: RealRackParams = DEFAULT_REAL_RACK,
    swivel_yaws_rad: tuple[float, float, float, float] | list[float] | None = None,
    swivel_pattern: str | None = None, swivel_seed: int | None = None, check_meshes: bool = True,
    robot_spawn_xyz: tuple[float, float, float] = (0.0, 0.0, 0.02),
    robot_spawn_yaw_rad: float = 0.0, lift_height_m: float = 0.0,
) -> str:
    """Wrap the dynamic real_rack rolltainer model in the asymmetric 12 x 10 m Gazebo Harmonic hall."""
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
    )
    sx, sy, sz = (float(v) for v in robot_spawn_xyz)
    pose_comment = (
        f"<!-- rig_pose_spec: spawn_x={sx:.4f} spawn_y={sy:.4f} spawn_z={sz:.4f} "
        f"spawn_yaw={robot_spawn_yaw_rad:.6f} lift_height_m={lift_height_m:.4f} -->"
    )
    return f"""<?xml version="1.0"?>
<!-- Primitive-collision rolltainer pick room (preset={preset_name}: {preset_description}). -->
<sdf version="1.9">
  <world name="rolltainer_pick">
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

{cart_xml}
  </world>
</sdf>
"""
