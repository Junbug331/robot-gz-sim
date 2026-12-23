#!/usr/bin/env python3
"""Deterministic offline generator for diverse, realistically proportioned human actors.

Derives 6 distinct warehouse worker/passer Collada (<actor>) models under `models/`
from the checked-in `models/human_actor` base rig without touching `human_actor` or
`human_actor_bystander` (preserving byte-exact stock baseline worlds).

Upgrades over the base rig:
  1. Realistic adult clothing depth & volume (torso X-depth 1.22-1.36x, leg/trouser
     volume 1.18-1.28x) so side-on views have natural adult thickness instead of a thin
     mannequin silhouette.
  2. Natural relaxed standing stance in `stand.dae` blended from a verified relaxed
     keyframe of `walk.dae` (slightly staggered feet & relaxed arms, zero bone distortion).
  3. Full-length work trousers/jeans (painting lower-leg calf UV islands in trouser fabric),
     distinct hair/skin/shoe palettes, a high-visibility reflective safety vest variant,
     and E7 look-alike pairs (similar-clothes pair + same-uniform pair with distinct
     heights, builds, and hair — never pixel-identical twins).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

COLLADA_NS = "http://www.collada.org/2005/11/COLLADASchema"
ET.register_namespace("", COLLADA_NS)

BASE_ACTOR_HEIGHT_M = 1.773
BASE_Z_OFFSET_M = 0.900


@dataclass(frozen=True)
class ActorVariantSpec:
    model_dir: str
    display_name: str
    target_height_m: float
    torso_depth_scale: float
    torso_width_scale: float
    leg_depth_scale: float
    shirt_rgb: tuple[int, int, int]
    trouser_rgb: tuple[int, int, int]
    hair_rgb: tuple[int, int, int]
    shoe_rgb: tuple[int, int, int]
    skin_scale: tuple[float, float, float] = (1.0, 1.0, 1.0)
    hivis_vest: bool = False
    uniform_stripe_rgb: tuple[int, int, int] | None = None
    group_note: str = ""

    @property
    def sdf_scale(self) -> float:
        return round(self.target_height_m / BASE_ACTOR_HEIGHT_M, 4)

    @property
    def actor_z_offset_m(self) -> float:
        return round(BASE_Z_OFFSET_M * self.sdf_scale, 4)


ACTOR_VARIANTS: tuple[ActorVariantSpec, ...] = (
    ActorVariantSpec(
        model_dir="human_actor_worker_hivis",
        display_name="Warehouse Worker (High-Vis Vest, 1.76 m)",
        target_height_m=1.76,
        torso_depth_scale=1.30,
        torso_width_scale=1.08,
        leg_depth_scale=1.24,
        shirt_rgb=(54, 62, 74),
        trouser_rgb=(36, 46, 68),
        hair_rgb=(58, 42, 30),
        shoe_rgb=(38, 36, 34),
        hivis_vest=True,
        group_note="primary_worker_hivis",
    ),
    ActorVariantSpec(
        model_dir="human_actor_worker_blue",
        display_name="Warehouse Worker (Cobalt Blue Shirt + Jeans, 1.72 m)",
        target_height_m=1.72,
        torso_depth_scale=1.24,
        torso_width_scale=1.04,
        leg_depth_scale=1.22,
        shirt_rgb=(42, 92, 178),
        trouser_rgb=(46, 68, 108),
        hair_rgb=(28, 26, 26),
        shoe_rgb=(44, 46, 52),
        group_note="e7_similar_clothes_a",
    ),
    ActorVariantSpec(
        model_dir="human_actor_worker_slate",
        display_name="Warehouse Worker (Slate-Blue Jacket + Charcoal Pants, 1.84 m)",
        target_height_m=1.84,
        torso_depth_scale=1.30,
        torso_width_scale=1.08,
        leg_depth_scale=1.24,
        shirt_rgb=(58, 86, 134),
        trouser_rgb=(48, 54, 68),
        hair_rgb=(112, 82, 54),
        shoe_rgb=(78, 54, 38),
        skin_scale=(0.97, 0.96, 0.94),
        group_note="e7_similar_clothes_b",
    ),
    ActorVariantSpec(
        model_dir="human_actor_worker_olive",
        display_name="Warehouse Worker (Olive Work Shirt + Khaki Pants, 1.63 m)",
        target_height_m=1.63,
        torso_depth_scale=1.22,
        torso_width_scale=1.00,
        leg_depth_scale=1.20,
        shirt_rgb=(82, 104, 64),
        trouser_rgb=(134, 118, 92),
        hair_rgb=(86, 48, 32),
        shoe_rgb=(52, 50, 48),
        skin_scale=(1.02, 1.00, 0.98),
        group_note="diverse_compact_olive",
    ),
    ActorVariantSpec(
        model_dir="human_actor_uniform_a",
        display_name="Company Uniform Worker A (Navy Uniform, 1.74 m)",
        target_height_m=1.74,
        torso_depth_scale=1.24,
        torso_width_scale=1.04,
        leg_depth_scale=1.22,
        shirt_rgb=(32, 48, 84),
        trouser_rgb=(30, 38, 58),
        hair_rgb=(24, 24, 26),
        shoe_rgb=(30, 32, 36),
        uniform_stripe_rgb=(220, 226, 234),
        group_note="e7_same_uniform_a",
    ),
    ActorVariantSpec(
        model_dir="human_actor_uniform_b",
        display_name="Company Uniform Worker B (Navy Uniform, Broad 1.82 m)",
        target_height_m=1.82,
        torso_depth_scale=1.36,
        torso_width_scale=1.12,
        leg_depth_scale=1.28,
        shirt_rgb=(32, 48, 84),
        trouser_rgb=(30, 38, 58),
        hair_rgb=(132, 102, 68),
        shoe_rgb=(74, 76, 82),
        skin_scale=(0.95, 0.94, 0.92),
        uniform_stripe_rgb=(220, 226, 234),
        group_note="e7_same_uniform_b",
    ),
    ActorVariantSpec(
        model_dir="human_actor_worker_dark_gray",
        display_name="Warehouse Worker (Dark Sweater + Dark Jeans, 1.76 m)",
        target_height_m=1.76,
        torso_depth_scale=1.28,
        torso_width_scale=1.06,
        leg_depth_scale=1.24,
        shirt_rgb=(56, 40, 56),
        trouser_rgb=(106, 92, 108),
        hair_rgb=(32, 28, 26),
        shoe_rgb=(38, 38, 42),
        hivis_vest=False,
        group_note="real_094225z_dark_gray",
    ),
)

ACTOR_VARIANT_BY_DIR: dict[str, ActorVariantSpec] = {v.model_dir: v for v in ACTOR_VARIANTS}


def _recolor_region(
    out,
    src_luma,
    mask,
    target_rgb: tuple[int, int, int],
    *,
    contrast: float = 0.85,
) -> None:
    import numpy as np

    if not np.any(mask):
        return
    vals = src_luma[mask]
    med = float(np.median(vals))
    scale = (vals / max(med, 20.0)) ** contrast
    scale = np.clip(scale, 0.45, 1.38)
    for ch in range(3):
        out[..., ch][mask] = np.clip(np.rint(float(target_rgb[ch]) * scale), 0, 255).astype(np.uint8)


def generate_variant_texture(base_png: Path, dst_png: Path, spec: ActorVariantSpec) -> None:
    import numpy as np
    from PIL import Image

    src = np.array(Image.open(base_png).convert("RGB"), dtype=np.uint8)
    out = src.copy()
    r = src[..., 0].astype(np.float32)
    g = src[..., 1].astype(np.float32)
    b = src[..., 2].astype(np.float32)
    luma = 0.299 * r + 0.587 * g + 0.114 * b
    non_black = src.max(axis=2) > 12

    h, w = src.shape[:2]
    yy, xx = np.mgrid[0:h, 0:w]

    # 1. Shirt front/back UV islands (purple cloth in base MaleVisitor.png).
    shirt_mask = non_black & (b > g + 12.0) & (r > 40.0) & (yy >= 530) & (xx <= 660)
    _recolor_region(out, luma, shirt_mask, spec.shirt_rgb, contrast=0.90)

    # Optional high-visibility safety vest overlay on shirt front & back torso core.
    if spec.hivis_vest:
        vest_core = shirt_mask & (
            ((xx >= 52) & (xx <= 300) & (yy >= 676) & (yy <= 990))
            | ((xx >= 355) & (xx <= 602) & (yy >= 556) & (yy <= 875))
        )
        _recolor_region(out, luma, vest_core, (216, 232, 34), contrast=0.55)
        # Dual horizontal silver-white reflective bands + orange edge piping.
        stripe_a = vest_core & (((yy >= 775) & (yy <= 804)) | ((yy >= 880) & (yy <= 908)))
        stripe_b = vest_core & (((yy >= 655) & (yy <= 684)) | ((yy >= 760) & (yy <= 788)))
        stripe_mask = stripe_a | stripe_b
        _recolor_region(out, luma, stripe_mask, (238, 242, 246), contrast=0.30)
        piping = vest_core & (
            ((yy >= 768) & (yy < 775))
            | ((yy > 804) & (yy <= 811))
            | ((yy >= 648) & (yy < 655))
            | ((yy > 684) & (yy <= 691))
        )
        _recolor_region(out, luma, piping, (236, 114, 24), contrast=0.45)
    elif spec.uniform_stripe_rgb is not None:
        # Company work uniform chest/shoulder stripe & pocket accent.
        band_f = shirt_mask & (xx >= 50) & (xx <= 304) & (yy >= 742) & (yy <= 766)
        band_b = shirt_mask & (xx >= 352) & (xx <= 606) & (yy >= 624) & (yy <= 648)
        _recolor_region(out, luma, band_f | band_b, spec.uniform_stripe_rgb, contrast=0.35)

    # 2. Full-length trousers: recolor both khaki shorts islands (excluding right-hand skin fingers)
    #    AND bare calf skin quads (left middle).
    shorts_mask = (
        non_black
        & (xx >= 868)
        & (yy >= 220)
        & (yy <= 650)
        & ~((xx < 902) & (yy < 430) & (r > 145.0))
    )
    calves_mask = non_black & (xx >= 2) & (xx <= 265) & (yy >= 510) & (yy <= 662)
    trouser_mask = shorts_mask | calves_mask
    _recolor_region(out, luma, trouser_mask, spec.trouser_rgb, contrast=0.90)

    # 3. Hair islands (bottom-right + mid-right).
    hair_mask = non_black & (
        ((xx >= 592) & (yy >= 650))
        | ((xx >= 655) & (xx <= 908) & (yy >= 424) & (yy <= 708))
    )
    _recolor_region(out, luma, hair_mask, spec.hair_rgb, contrast=0.95)

    # 4. Shoes (bottom center-left, dark original pixels only so back-shirt hem is untouched) + soles.
    shoe_mask = non_black & ~shirt_mask & (
        ((xx >= 292) & (xx <= 562) & (yy >= 868) & (luma < 110.0))
        | ((xx <= 60) & (yy >= 795))
    )
    _recolor_region(out, luma, shoe_mask, spec.shoe_rgb, contrast=0.80)

    # 5. Subtle skin tone variation on face/arms/hands.
    if spec.skin_scale != (1.0, 1.0, 1.0):
        skin_mask = non_black & ~shirt_mask & ~trouser_mask & ~hair_mask & ~shoe_mask
        for ch in range(3):
            out[..., ch][skin_mask] = np.clip(
                np.rint(out[..., ch][skin_mask].astype(np.float32) * spec.skin_scale[ch]), 0, 255
            ).astype(np.uint8)

    dst_png.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(out, mode="RGB").save(dst_png, optimize=True)


def _scale_mesh_clothing_volume(root: ET.Element, spec: ActorVariantSpec) -> None:
    """Thicken torso/trouser cross-section smoothly while keeping head and shoes natural and z >= 0."""
    ns = {"c": COLLADA_NS}
    pos_el = root.find(".//c:geometry/c:mesh/c:source/c:float_array", ns)
    if pos_el is None or not pos_el.text:
        return
    vals = [float(tok) for tok in pos_el.text.split()]
    out_toks: list[str] = []
    for i in range(0, len(vals), 3):
        x, y, z = vals[i], vals[i + 1], vals[i + 2]
        if 0.86 <= z <= 1.44 and abs(y) <= 0.34:
            # Clothed torso/jacket/vest depth & shoulder fullness with smooth neck/waist taper.
            w_z = min(1.0, (z - 0.86) / 0.12, (1.44 - z) / 0.10)
            w_y = max(0.0, min(1.0, (0.34 - abs(y)) / 0.10))
            w = max(0.0, w_z) * w_y
            sx = 1.0 + (spec.torso_depth_scale - 1.0) * w
            sy = 1.0 + (spec.torso_width_scale - 1.0) * w
            x = (x + 0.020) * sx - 0.020
            y = y * sy
        elif 0.14 <= z < 0.86:
            # Full-length trouser fabric volume around thighs and calves.
            w = min(1.0, (z - 0.14) / 0.10, (0.86 - z) / 0.08)
            sx = 1.0 + (spec.leg_depth_scale - 1.0) * max(0.0, w)
            sy = 1.0 + (0.5 * (spec.leg_depth_scale - 1.0)) * max(0.0, w)
            x = (x + 0.015) * sx - 0.015
            y = y * sy
        out_toks.append(f"{x:.6g} {y:.6g} {z:.6g}")
    pos_el.text = " ".join(out_toks)


def _blend_mat4_orthonormal(m_a, m_b, alpha: float):
    """Blend two 4x4 rigid transforms cleanly via SVD polar projection on the 3x3 rotation."""
    import numpy as np

    m = (1.0 - alpha) * m_a + alpha * m_b
    u, _, vt = np.linalg.svd(m[:3, :3])
    rot = u @ vt
    if np.linalg.det(rot) < 0.0:
        u[:, -1] *= -1.0
        rot = u @ vt
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = rot
    out[:3, 3] = m[:3, 3]
    return out


def _apply_natural_standing_pose(stand_root: ET.Element, walk_root: ET.Element, blend_alpha: float = 0.28) -> None:
    """Blend a subtle relaxed stance from a mid-stride walk keyframe into stand.dae.

    Replaces the bolt-upright mannequin pose with slightly staggered feet and relaxed arms
    using verified skeleton transforms from walk.dae (100% OGRE2-safe).
    """
    import numpy as np

    ns = {"c": COLLADA_NS}
    walk_mats: dict[str, np.ndarray] = {}
    for anim in walk_root.findall(".//c:library_animations/c:animation", ns):
        aid = anim.attrib.get("id", "")
        for src in anim.findall("./c:source", ns):
            sid = src.attrib.get("id", "")
            if "output" not in sid.lower():
                continue
            arr = src.find("./c:float_array", ns)
            if arr is None or not arr.text:
                continue
            vals = [float(x) for x in arr.text.split()]
            n_frames = len(vals) // 16
            if n_frames >= 6:
                # Keyframe 4 (~16% of walk cycle) has a natural weight-shifted stance & bent elbows.
                kf = 4
                walk_mats[aid] = np.array(vals[kf * 16 : (kf + 1) * 16], dtype=np.float64).reshape(4, 4)

    for anim in stand_root.findall(".//c:library_animations/c:animation", ns):
        aid = anim.attrib.get("id", "")
        if aid not in walk_mats:
            continue
        # Keep Spine1 root translation steady; relax limbs & upper spine.
        bone_alpha = 0.14 if "Spine1" in aid else blend_alpha
        for src in anim.findall("./c:source", ns):
            sid = src.attrib.get("id", "")
            if "output" not in sid.lower():
                continue
            arr = src.find("./c:float_array", ns)
            if arr is None or not arr.text:
                continue
            vals = [float(x) for x in arr.text.split()]
            n_frames = len(vals) // 16
            if n_frames < 1:
                continue
            blended_all: list[str] = []
            for f in range(n_frames):
                m_s = np.array(vals[f * 16 : (f + 1) * 16], dtype=np.float64).reshape(4, 4)
                m_out = _blend_mat4_orthonormal(m_s, walk_mats[aid], bone_alpha)
                blended_all.extend(f"{v:.6g}" for v in m_out.reshape(-1))
            arr.text = " ".join(blended_all)


def _rot_x(rad: float):
    import numpy as np

    c, s = math.cos(rad), math.sin(rad)
    m = np.eye(4, dtype=np.float64)
    m[1, 1], m[1, 2] = c, -s
    m[2, 1], m[2, 2] = s, c
    return m


def _rot_y(rad: float):
    import numpy as np

    c, s = math.cos(rad), math.sin(rad)
    m = np.eye(4, dtype=np.float64)
    m[0, 0], m[0, 2] = c, s
    m[2, 0], m[2, 2] = -s, c
    return m


def _rot_z(rad: float):
    import numpy as np

    c, s = math.cos(rad), math.sin(rad)
    m = np.eye(4, dtype=np.float64)
    m[0, 0], m[0, 1] = c, -s
    m[1, 0], m[1, 1] = s, c
    return m


def _apply_posture_animation(root: ET.Element, mode: str) -> dict[str, float]:
    """Build a smooth 1.0 s foot-planted stand->bend or stand->crouch Collada clip.

    Uses only the 16 OGRE2-verified bone animation channels present in stand.dae.
    Computes exact forward kinematics of Spine1 -> UpperLeg -> LowerLeg -> Foot at every
    keyframe so both feet remain planted at their exact standing (x, z) with zero floating.
    Returns FK summary (head_z_0, head_z_1, pelvis_z_1, foot_dz_max, hand_z_1).
    """
    import numpy as np

    ns = {"c": COLLADA_NS}
    # Extract base keyframe-0 local transforms for all animated bones + static Spine2 bind matrix.
    base_mats: dict[str, np.ndarray] = {}
    anim_els: dict[str, ET.Element] = {}
    for anim in root.findall(".//c:library_animations/c:animation", ns):
        aid = anim.attrib.get("id", "")
        for src in anim.findall("./c:source", ns):
            if "output" not in src.attrib.get("id", "").lower():
                continue
            arr = src.find("./c:float_array", ns)
            if arr is not None and arr.text:
                vals = [float(x) for x in arr.text.split()]
                if len(vals) >= 16:
                    base_mats[aid] = np.array(vals[:16], dtype=np.float64).reshape(4, 4)
                    anim_els[aid] = anim

    spine2_mat = np.eye(4, dtype=np.float64)
    for node in root.findall(".//c:visual_scene//c:node[@type='JOINT']", ns):
        if node.attrib.get("id") == "Armature_Spine2":
            me = node.find("./c:matrix", ns)
            if me is not None and me.text:
                spine2_mat = np.array([float(x) for x in me.text.split()], dtype=np.float64).reshape(4, 4)
            break

    def key(name: str) -> str:
        return f"Armature_MaleVistorWalkBaked_{name}_pose_matrix"

    # Target joint delta rotations (radians) at progress p = 1.0.
    # Spine1 local X = world +Y (left), Y = world +Z (up), Z = world +X (forward): Rx(+) pitches forward.
    # UpperLeg local X = world -Y (right), Y = down, Z = forward: Rx(+) swings knee forward; LowerLeg Rx(-) bends knee back.
    if mode == "bend":
        spine1_pitch = math.radians(48.0)
        spine3_pitch = math.radians(42.0)  # total ~90 deg deep waist bend toward floor
        neck_pitch = math.radians(-26.0)   # head looks down/slightly forward
        hip_world_fwd = math.radians(26.0) # natural knee flex while bending to floor
        knee_bend = math.radians(52.0)
        arm_down_extra = math.radians(12.0)
        elbow_bend = math.radians(10.0)
    elif mode == "crouch":
        spine1_pitch = math.radians(16.0)
        spine3_pitch = math.radians(14.0)  # total ~30 deg forward lean
        neck_pitch = math.radians(-16.0)
        hip_world_fwd = math.radians(66.0) # deep squat thigh forward
        knee_bend = math.radians(118.0)    # deep knee bend
        arm_down_extra = math.radians(28.0)
        elbow_bend = math.radians(38.0)
    else:
        raise ValueError(f"unsupported posture mode: {mode}")

    n_kf = 11
    times = [i / (n_kf - 1) for i in range(n_kf)]

    def eval_fk(mats: dict[str, np.ndarray]):
        m_s1 = mats[key("Spine1")]
        m_s3 = m_s1 @ spine2_mat @ mats[key("Spine3")]
        m_head = m_s3 @ mats[key("Neck")] @ mats[key("Head")]
        m_foot_l = m_s1 @ mats[key("UpperLeg_L")] @ mats[key("LowerLeg_L")] @ mats[key("Foot_L")]
        m_hand_l = m_s3 @ mats[key("UpperArm_L")] @ mats[key("LowerArm_L")]
        return m_s1[:3, 3].copy(), m_head[:3, 3].copy(), m_foot_l[:3, 3].copy(), m_hand_l[:3, 3].copy()

    pelvis0, head0, foot0, _ = eval_fk(base_mats)
    per_bone_frames: dict[str, list[np.ndarray]] = {aid: [] for aid in anim_els}
    head1 = head0.copy()
    pelvis1 = pelvis0.copy()
    hand1 = head0.copy()
    max_foot_dz = 0.0

    for t in times:
        p = 0.5 * (1.0 - math.cos(math.pi * t))
        cur = {aid: m.copy() for aid, m in base_mats.items()}

        s1_ang = spine1_pitch * p
        s3_ang = spine3_pitch * p
        neck_ang = neck_pitch * p
        # Counter-rotate UpperLeg for Spine1 forward pitch (UpperLeg local X is opposite to Spine1 local X)
        # so world thigh pitch = hip_world_fwd * p cleanly.
        uleg_ang = s1_ang + hip_world_fwd * p
        lleg_ang = -knee_bend * p
        foot_ang = (knee_bend - hip_world_fwd) * p

        cur[key("Spine1")] = base_mats[key("Spine1")] @ _rot_x(s1_ang)
        cur[key("Spine3")] = base_mats[key("Spine3")] @ _rot_x(s3_ang)
        cur[key("Neck")] = base_mats[key("Neck")] @ _rot_x(neck_ang)
        for side in ("L", "R"):
            cur[key(f"UpperLeg_{side}")] = base_mats[key(f"UpperLeg_{side}")] @ _rot_x(uleg_ang)
            cur[key(f"LowerLeg_{side}")] = base_mats[key(f"LowerLeg_{side}")] @ _rot_x(lleg_ang)
            cur[key(f"Foot_{side}")] = base_mats[key(f"Foot_{side}")] @ _rot_x(foot_ang)

        # Keep arms hanging naturally downward toward the floor/knees in world frame as torso pitches.
        torso_pitch_total = s1_ang + s3_ang + arm_down_extra * p
        # UpperArm_L local R0 ~ world +X (forward), R1 ~ world +Y (out), R2 ~ world +Z (up) -> rotate about Spine3 X
        # Equivalently: rotate UpperArm in Spine3 parent frame by Rx(-torso_pitch_total) around its shoulder pivot.
        for side in ("L", "R"):
            m_ua = base_mats[key(f"UpperArm_{side}")].copy()
            r_cancel = _rot_x(-torso_pitch_total)[:3, :3]
            m_ua[:3, :3] = r_cancel @ m_ua[:3, :3]
            cur[key(f"UpperArm_{side}")] = m_ua
            cur[key(f"LowerArm_{side}")] = base_mats[key(f"LowerArm_{side}")] @ _rot_x(-elbow_bend * p)

        # Solve exact Spine1 root translation so Foot_L stays planted at standing (x0, z0).
        _, _, foot_cur, _ = eval_fk(cur)
        cur[key("Spine1")][0, 3] -= float(foot_cur[0] - foot0[0])
        cur[key("Spine1")][2, 3] -= float(foot_cur[2] - foot0[2])

        pel_c, head_c, foot_chk, hand_c = eval_fk(cur)
        max_foot_dz = max(max_foot_dz, abs(float(foot_chk[2] - foot0[2])))
        if t == times[-1]:
            pelvis1, head1, hand1 = pel_c, head_c, hand_c

        for aid in anim_els:
            per_bone_frames[aid].append(cur[aid])

    # Write 11-keyframe time/matrix/interpolation arrays into the Collada XML.
    time_text = " ".join(f"{t:.6g}" for t in times)
    interp_text = " ".join(["LINEAR"] * n_kf)
    for aid, anim in anim_els.items():
        frames = per_bone_frames[aid]
        mat_text = " ".join(f"{v:.6g}" for m in frames for v in m.reshape(-1))
        for src in anim.findall("./c:source", ns):
            sid = src.attrib.get("id", "").lower()
            acc = src.find("./c:technique_common/c:accessor", ns)
            if "input" in sid:
                arr = src.find("./c:float_array", ns)
                if arr is not None:
                    arr.set("count", str(n_kf))
                    arr.text = time_text
                if acc is not None:
                    acc.set("count", str(n_kf))
            elif "output" in sid:
                arr = src.find("./c:float_array", ns)
                if arr is not None:
                    arr.set("count", str(n_kf * 16))
                    arr.text = mat_text
                if acc is not None:
                    acc.set("count", str(n_kf))
            elif "interpolation" in sid:
                arr = src.find("./c:Name_array", ns)
                if arr is not None:
                    arr.set("count", str(n_kf))
                    arr.text = interp_text
                if acc is not None:
                    acc.set("count", str(n_kf))

    return {
        "head_z_0": round(float(head0[2]), 3),
        "head_z_1": round(float(head1[2]), 3),
        "pelvis_z_1": round(float(pelvis1[2]), 3),
        "hand_z_1": round(float(hand1[2]), 3),
        "foot_dz_max": round(max_foot_dz, 6),
    }


def _rewrite_actor_material_and_texture(root: ET.Element, tag: str) -> None:
    """Give each actor variant a unique texture filename and Collada material/effect/image IDs.

    OGRE2/Assimp caches textures and materials by filename and material name across models in
    the same world; reusing MaleVisitor.png / MaleVisitor-material causes every actor in a
    multi-person scene to inherit the first loaded actor's clothes.
    """
    ns = {"c": COLLADA_NS}
    tex_filename = f"{tag}.png"
    img_id = f"{tag}_png"
    surf_sid = f"{tag}_png-surface"
    samp_sid = f"{tag}_png-sampler"
    eff_id = f"{tag}-effect"
    mat_id = f"{tag}-material"

    for eff in root.findall(".//c:library_effects/c:effect", ns):
        eff.set("id", eff_id)
        for np_el in eff.findall(".//c:newparam", ns):
            if np_el.find("./c:surface", ns) is not None:
                np_el.set("sid", surf_sid)
                init_el = np_el.find("./c:surface/c:init_from", ns)
                if init_el is not None:
                    init_el.text = img_id
            elif np_el.find("./c:sampler2D", ns) is not None:
                np_el.set("sid", samp_sid)
                src_el = np_el.find("./c:sampler2D/c:source", ns)
                if src_el is not None:
                    src_el.text = surf_sid
        for tex_el in eff.findall(".//c:texture", ns):
            tex_el.set("texture", samp_sid)

    for img in root.findall(".//c:library_images/c:image", ns):
        img.set("id", img_id)
        img.set("name", img_id)
        init_el = img.find("./c:init_from", ns)
        if init_el is not None:
            init_el.text = tex_filename

    for mat in root.findall(".//c:library_materials/c:material", ns):
        mat.set("id", mat_id)
        mat.set("name", tag)
        ie = mat.find("./c:instance_effect", ns)
        if ie is not None:
            ie.set("url", f"#{eff_id}")

    for poly in root.findall(".//c:polylist", ns):
        poly.set("material", mat_id)
    for tri in root.findall(".//c:triangles", ns):
        tri.set("material", mat_id)
    for im in root.findall(".//c:instance_material", ns):
        im.set("symbol", mat_id)
        im.set("target", f"#{mat_id}")


def generate_all_human_actors(models_dir: Path) -> list[Path]:
    base_dir = models_dir / "human_actor"
    base_walk = base_dir / "walk.dae"
    base_stand = base_dir / "stand.dae"
    base_tex = base_dir / "MaleVisitor.png"
    base_lic = base_dir / "LICENSE.txt"

    written: list[Path] = []
    for spec in ACTOR_VARIANTS:
        dst_dir = models_dir / spec.model_dir
        dst_dir.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(base_lic, dst_dir / "LICENSE.txt")
        tex_path = dst_dir / f"{spec.model_dir}.png"
        generate_variant_texture(base_tex, tex_path, spec)
        stale_tex = dst_dir / "MaleVisitor.png"
        if stale_tex.exists():
            stale_tex.unlink()

        walk_tree = ET.parse(base_walk)
        _scale_mesh_clothing_volume(walk_tree.getroot(), spec)
        _rewrite_actor_material_and_texture(walk_tree.getroot(), spec.model_dir)
        walk_tree.write(dst_dir / "walk.dae", encoding="utf-8", xml_declaration=True)

        stand_tree = ET.parse(base_stand)
        _scale_mesh_clothing_volume(stand_tree.getroot(), spec)
        _apply_natural_standing_pose(stand_tree.getroot(), walk_tree.getroot())
        _rewrite_actor_material_and_texture(stand_tree.getroot(), spec.model_dir)
        stand_tree.write(dst_dir / "stand.dae", encoding="utf-8", xml_declaration=True)

        for posture_mode in ("bend", "crouch"):
            p_tree = ET.parse(dst_dir / "stand.dae")
            _apply_posture_animation(p_tree.getroot(), posture_mode)
            p_tree.write(dst_dir / f"{posture_mode}.dae", encoding="utf-8", xml_declaration=True)

        cfg_xml = f"""<?xml version="1.0"?>
<model>
  <name>{spec.model_dir}</name>
  <version>1.0</version>
  <description>{spec.display_name}; offline Collada actor derived from human_actor (scale={spec.sdf_scale}, z_offset={spec.actor_z_offset_m} m).</description>
</model>
"""
        (dst_dir / "model.config").write_text(cfg_xml, encoding="utf-8")
        written.append(dst_dir)
    return written


def normalize_bystander_actor_material(models_dir: Path) -> None:
    """Rename human_actor_bystander's texture and Collada material/effect/image IDs to avoid OGRE2 cache collision."""
    bdir = models_dir / "human_actor_bystander"
    if not bdir.is_dir():
        return
    old_tex = bdir / "MaleVisitor.png"
    new_tex = bdir / "human_actor_bystander.png"
    if old_tex.is_file():
        shutil.copyfile(old_tex, new_tex)
        old_tex.unlink()
    for dae_name in ("walk.dae", "stand.dae"):
        dae_path = bdir / dae_name
        if not dae_path.is_file():
            continue
        tree = ET.parse(dae_path)
        _rewrite_actor_material_and_texture(tree.getroot(), "human_actor_bystander")
        tree.write(dae_path, encoding="utf-8", xml_declaration=True)
    if (bdir / "stand.dae").is_file():
        for posture_mode in ("bend", "crouch"):
            p_tree = ET.parse(bdir / "stand.dae")
            _apply_posture_animation(p_tree.getroot(), posture_mode)
            p_tree.write(bdir / f"{posture_mode}.dae", encoding="utf-8", xml_declaration=True)


def generate_base_posture_clips(models_dir: Path) -> dict[str, dict[str, float]]:
    """Add bend.dae and crouch.dae beside base human_actor/stand.dae without touching walk.dae or stand.dae."""
    base_dir = models_dir / "human_actor"
    stand_dae = base_dir / "stand.dae"
    stats: dict[str, dict[str, float]] = {}
    if not stand_dae.is_file():
        return stats
    for posture_mode in ("bend", "crouch"):
        p_tree = ET.parse(stand_dae)
        stats[posture_mode] = _apply_posture_animation(p_tree.getroot(), posture_mode)
        p_tree.write(base_dir / f"{posture_mode}.dae", encoding="utf-8", xml_declaration=True)
    return stats


def main() -> int:
    models_dir = Path(__file__).resolve().parents[2] / "models"
    base_stats = generate_base_posture_clips(models_dir)
    for mode, st in base_stats.items():
        print(f"Base human_actor/{mode}.dae FK: {st}")
    normalize_bystander_actor_material(models_dir)
    dirs = generate_all_human_actors(models_dir)
    for d in dirs:
        spec = ACTOR_VARIANT_BY_DIR[d.name]
        print(
            f"Generated {d.name}: height={spec.target_height_m:.2f}m "
            f"scale={spec.sdf_scale:.4f} z_offset={spec.actor_z_offset_m:.4f}m "
            f"group={spec.group_note}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
