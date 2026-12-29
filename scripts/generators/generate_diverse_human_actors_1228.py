#!/usr/bin/env python3
"""Offline generator for 11 genuinely diverse animated human actors (Item 1, 2026-12-28).

Builds 11 new low-poly Collada (<actor>) models under `models/` derived from 7 distinct
free OpenRobotics / Luca Della Vedova Gazebo Fuel base rigs (CC0 1.0 and CC-BY 4.0):
  - 9 clearly different persons spanning 1.58 m to 1.90 m (female & male builds, light to
    dark skin, varied hair/cap, long coats, jackets, plaid/striped shirts, 3D handbag,
    long & short trousers, procedural woven cloth/denim/plaid/knit/wool textures).
  - 2 look-alikes wearing the exact primary worker high-vis vest + reflective stripes +
    dark shirt + navy trousers, on completely different bodies & hair (1.63 m female with
    long black hair; 1.88 m tall broad dark-skinned male with cap).

Existing 9 `models/human_actor*` models (including `human_actor_worker_hivis`) are NOT modified.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

COLLADA_NS = "http://www.collada.org/2005/11/COLLADASchema"
ET.register_namespace("", COLLADA_NS)
NS = {"c": COLLADA_NS}


@dataclass(frozen=True)
class DiverseActorSpec:
    model_dir: str
    display_name: str
    source_rig: str          # key in RIG_SOURCES
    target_height_m: float
    outfit_kind: str         # texture recipe key
    role_group: str          # "diverse" or "hivis_twin"
    backpack_default: bool = False
    notes: str = ""


RIG_SOURCES: dict[str, dict] = {
    "doctor_female": {
        "fuel_subdir": "Luca_DoctorFemaleWalk/meshes",
        "walk_dae": "DoctorFemaleWalk.dae",
        "idle_dae": None,
        "neutral_kf": 16,
        "diffuse_png": "DoctorFemaleWalk_Diffuse.png",
        "extra_pngs": ["DoctorFemaleWalk_Normal.png", "DoctorFemaleWalk_Rough.png", "DoctorFemaleWalk_Metal.png"],
        "native_height_m": 1.72,
        "native_pelvis_z_m": 0.942,
        "license_short": "CC-BY-4.0",
        "source_url": "https://fuel.gazebosim.org/1.0/Luca/models/DoctorFemaleWalk",
        "author": "Wan Yi Seow (Open Robotics) / Luca Della Vedova",
    },
    "female_visitor": {
        "fuel_subdir": "Luca_FemaleVisitorWalk/meshes",
        "walk_dae": "FemaleVisitorWalk.dae",
        "idle_dae": None,
        "neutral_kf": 14,
        "diffuse_png": "FemaleVisitor.png",
        "extra_pngs": ["Handbag.png"],
        "native_height_m": 1.58,
        "native_pelvis_z_m": 0.853,
        "license_short": "CC-BY-4.0",
        "source_url": "https://fuel.gazebosim.org/1.0/Luca/models/FemaleVisitorWalk",
        "author": "Wan Yi Seow (Open Robotics) / Luca Della Vedova",
    },
    "nurse_female": {
        "fuel_subdir": "Luca_NurseFemaleWalk/meshes",
        "walk_dae": "NurseFemaleWalk.dae",
        "idle_dae": None,
        "neutral_kf": 14,
        "diffuse_png": "NurseFemale_Diffuse.png",
        "extra_pngs": [],
        "native_height_m": 1.61,
        "native_pelvis_z_m": 0.853,
        "license_short": "CC-BY-4.0",
        "source_url": "https://fuel.gazebosim.org/1.0/Luca/models/NurseFemaleWalk",
        "author": "Wan Yi Seow (Open Robotics) / Luca Della Vedova",
    },
    "op_scrubs": {
        "fuel_subdir": "Luca_OpScrubsWalk/meshes",
        "walk_dae": "OpScrubsWalk.dae",
        "idle_dae": None,
        "neutral_kf": 14,
        "diffuse_png": "OpScrubs.png",
        "extra_pngs": [],
        "native_height_m": 1.59,
        "native_pelvis_z_m": 0.853,
        "license_short": "CC-BY-4.0",
        "source_url": "https://fuel.gazebosim.org/1.0/Luca/models/OpScrubsWalk",
        "author": "Wan Yi Seow (Open Robotics) / Luca Della Vedova",
    },
    "male_phone": {
        "fuel_subdir": "OpenRobotics_MaleVisitorPhone/meshes",
        "walk_dae": "MaleVisitorPhoneWalk.dae",
        "idle_dae": "MaleVisitorPhoneIdle.dae",
        "neutral_kf": 3,
        "diffuse_png": "MaleVisitorPhone_Diffuse.png",
        "extra_pngs": [],
        "native_height_m": 1.77,
        "native_pelvis_z_m": 0.853,
        "license_short": "CC-BY-4.0",
        "source_url": "https://fuel.gazebosim.org/1.0/OpenRobotics/models/MaleVisitorPhone",
        "author": "Open Robotics",
    },
    "visitor_kid": {
        "fuel_subdir": "Luca_VisitorKidWalk/meshes",
        "walk_dae": "VisitorKidWalk.dae",
        "idle_dae": None,
        "neutral_kf": 0,
        "diffuse_png": "VisitorKid.png",
        "extra_pngs": [],
        "native_height_m": 1.14,
        "native_pelvis_z_m": 0.588,
        "license_short": "CC-BY-4.0",
        "source_url": "https://fuel.gazebosim.org/1.0/Luca/models/VisitorKidWalk",
        "author": "Wan Yi Seow (Open Robotics) / Luca Della Vedova",
    },
    "male_visitor": {
        "fuel_subdir": None,  # uses checked-in models/human_actor
        "walk_dae": "walk.dae",
        "idle_dae": "stand.dae",
        "neutral_kf": 0,
        "diffuse_png": "MaleVisitor.png",
        "extra_pngs": [],
        "native_height_m": 1.773,
        "native_pelvis_z_m": 0.900,
        "license_short": "CC0-1.0",
        "source_url": "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Male%20visitor",
        "author": "Wan Yi Seow (Open Robotics)",
    },
}


DIVERSE_SPECS: tuple[DiverseActorSpec, ...] = (
    # 9 clearly different persons (heights 1.58 m .. 1.90 m)
    DiverseActorSpec(
        model_dir="human_actor_coat_white",
        display_name="Woman in Long White Coat (1.72 m, light skin, short dark hair)",
        source_rig="doctor_female",
        target_height_m=1.72,
        outfit_kind="coat_white",
        role_group="diverse",
        notes="Long white woven coat, teal trousers, light skin, short dark hair",
    ),
    DiverseActorSpec(
        model_dir="human_actor_coat_camel",
        display_name="Woman in Long Camel Wool Trench Coat (1.66 m, dark skin)",
        source_rig="doctor_female",
        target_height_m=1.66,
        outfit_kind="coat_camel_darkskin",
        role_group="diverse",
        notes="Long camel wool herringbone trench coat, navy trousers, dark brown skin",
    ),
    DiverseActorSpec(
        model_dir="human_actor_handbag_burgundy",
        display_name="Petite Woman with Burgundy Dress & Handbag (1.58 m, medium-dark skin)",
        source_rig="female_visitor",
        target_height_m=1.58,
        outfit_kind="handbag_burgundy",
        role_group="diverse",
        notes="Woven burgundy dress, 3D pebbled-leather handbag, long dark hair, medium-brown skin",
    ),
    DiverseActorSpec(
        model_dir="human_actor_handbag_teal",
        display_name="Woman in Teal Knit Dress & Tan Handbag (1.68 m, light skin, auburn hair)",
        source_rig="female_visitor",
        target_height_m=1.68,
        outfit_kind="handbag_teal",
        role_group="diverse",
        notes="Teal knit dress, tan 3D handbag, auburn hair, light skin",
    ),
    DiverseActorSpec(
        model_dir="human_actor_jacket_dark",
        display_name="Tall Man in Charcoal Twill Jacket & Cap (1.86 m, dark skin, backpack)",
        source_rig="op_scrubs",
        target_height_m=1.86,
        outfit_kind="jacket_dark_cargo",
        role_group="diverse",
        backpack_default=True,
        notes="Charcoal twill work jacket, khaki cargo trousers, dark cap, dark brown skin, 3D backpack",
    ),
    DiverseActorSpec(
        model_dir="human_actor_phone_jacket",
        display_name="Man Walking with Phone in Olive Jacket & Jeans (1.81 m, light skin)",
        source_rig="male_phone",
        target_height_m=1.81,
        outfit_kind="phone_olive_jeans",
        role_group="diverse",
        notes="Olive canvas jacket, blue denim twill jeans, chestnut hair, holding smartphone",
    ),
    DiverseActorSpec(
        model_dir="human_actor_shorts_plaid",
        display_name="Tall Man in Red Plaid Flannel & Khaki Shorts (1.90 m, blonde hair, backpack)",
        source_rig="male_visitor",
        target_height_m=1.90,
        outfit_kind="shorts_plaid_flannel",
        role_group="diverse",
        backpack_default=True,
        notes="Red/navy woven plaid flannel shirt, knee-length khaki shorts, light brown/blonde hair, 3D backpack",
    ),
    DiverseActorSpec(
        model_dir="human_actor_shorts_stripe",
        display_name="Compact Person in Striped Knit Tee & Denim Shorts (1.60 m, warm-tan skin)",
        source_rig="visitor_kid",
        target_height_m=1.60,
        outfit_kind="shorts_striped_tee",
        role_group="diverse",
        notes="Navy/cream horizontal striped knit shirt, blue denim shorts, white sneakers",
    ),
    DiverseActorSpec(
        model_dir="human_actor_cardigan_mustard",
        display_name="Woman in Mustard Knit Cardigan & Dark Jeans (1.69 m, medium-dark skin, long black hair)",
        source_rig="nurse_female",
        target_height_m=1.69,
        outfit_kind="cardigan_mustard_jeans",
        role_group="diverse",
        notes="Mustard/ochre ribbed knit cardigan, dark denim trousers, long black hair, medium-dark skin",
    ),
    # 2 same-worker-clothes look-alikes on completely different bodies & hair
    DiverseActorSpec(
        model_dir="human_actor_hivis_twin_female",
        display_name="Hi-Vis Twin Female (1.63 m, female build, long black hair, worker vest)",
        source_rig="nurse_female",
        target_height_m=1.63,
        outfit_kind="hivis_twin_female",
        role_group="hivis_twin",
        notes="Exact worker hi-vis yellow/orange reflective vest + dark sleeves + navy trousers on NurseFemaleWalk body",
    ),
    DiverseActorSpec(
        model_dir="human_actor_hivis_twin_tall",
        display_name="Hi-Vis Twin Tall (1.88 m, broad male build, dark skin, cap, worker vest)",
        source_rig="op_scrubs",
        target_height_m=1.88,
        outfit_kind="hivis_twin_tall",
        role_group="hivis_twin",
        notes="Exact worker hi-vis yellow/orange reflective vest + dark sleeves + navy trousers on OpScrubsWalk body",
    ),
)


# ------------------------------------------------------------------ Procedural woven cloth textures
def _cloth_pattern(h: int, w: int, kind: str, base_rgb: tuple[int, int, int]) -> np.ndarray:
    """Return an (h, w, 3) float32 RGB cloth pattern with weave/grain (never flat)."""
    yy, xx = np.mgrid[0:h, 0:w]
    rng = np.random.default_rng(abs(hash((kind, base_rgb))) % (2**32))
    grain = rng.normal(0.0, 0.032, size=(h, w)).astype(np.float32)

    base = np.zeros((h, w, 3), dtype=np.float32)
    base[..., 0], base[..., 1], base[..., 2] = base_rgb

    if kind == "twill":
        # Fine diagonal denim/workwear twill weave + warp/weft slub
        diag = np.sin(2.0 * math.pi * (xx + yy) / 5.0) * 0.075
        weft = np.sin(2.0 * math.pi * yy / 3.0) * 0.030
        mod = (1.0 + diag + weft + grain)[..., None]
        return np.clip(base * mod, 0.0, 255.0)
    if kind == "wool":
        # Herringbone wool coat weave
        zig = np.where((xx // 6) % 2 == 0, xx + yy, -xx + yy)
        hb = np.sin(2.0 * math.pi * zig / 6.0) * 0.085
        mod = (1.0 + hb + grain * 1.2)[..., None]
        return np.clip(base * mod, 0.0, 255.0)
    if kind == "knit":
        # Ribbed knit sweater / jersey texture
        rib = np.sin(2.0 * math.pi * xx / 4.0) * 0.08 + np.sin(2.0 * math.pi * yy / 6.0) * 0.04
        mod = (1.0 + rib + grain * 1.1)[..., None]
        return np.clip(base * mod, 0.0, 255.0)
    if kind == "cotton":
        # Woven cotton / poplin cross-hatch
        cross = np.sin(2.0 * math.pi * xx / 4.0) * 0.04 + np.sin(2.0 * math.pi * yy / 4.0) * 0.04
        mod = (1.0 + cross + grain)[..., None]
        return np.clip(base * mod, 0.0, 255.0)
    if kind == "plaid":
        # Red / navy / cream woven flannel plaid
        out = np.empty((h, w, 3), dtype=np.float32)
        out[..., 0], out[..., 1], out[..., 2] = 166.0, 38.0, 42.0  # crimson flannel base
        navy_x = ((xx % 34) < 11)
        navy_y = ((yy % 34) < 11)
        thin_x = ((xx % 34) == 17) | ((xx % 34) == 18)
        thin_y = ((yy % 34) == 17) | ((yy % 34) == 18)
        navy_col = np.array([32.0, 46.0, 78.0], dtype=np.float32)
        deep_col = np.array([22.0, 28.0, 46.0], dtype=np.float32)
        cream_col = np.array([224.0, 214.0, 194.0], dtype=np.float32)
        out = np.where((navy_x ^ navy_y)[..., None], 0.55 * out + 0.45 * navy_col, out)
        out = np.where((navy_x & navy_y)[..., None], deep_col, out)
        out = np.where((thin_x | thin_y)[..., None], 0.35 * out + 0.65 * cream_col, out)
        weave = (1.0 + np.sin(2.0 * math.pi * (xx + yy) / 4.0) * 0.07 + grain)[..., None]
        return np.clip(out * weave, 0.0, 255.0)
    if kind == "stripe":
        # Navy & warm off-white horizontal knit stripes
        out = np.empty((h, w, 3), dtype=np.float32)
        band = (yy % 24) < 12
        c1 = np.array([34.0, 56.0, 96.0], dtype=np.float32)
        c2 = np.array([232.0, 228.0, 218.0], dtype=np.float32)
        out = np.where(band[..., None], c1, c2)
        rib = (1.0 + np.sin(2.0 * math.pi * xx / 4.0) * 0.07 + grain)[..., None]
        return np.clip(out * rib, 0.0, 255.0)
    return base


def _apply_cloth(
    out: np.ndarray,
    luma: np.ndarray,
    mask: np.ndarray,
    rgb: tuple[int, int, int],
    pattern: str = "cotton",
    contrast: float = 0.85,
) -> None:
    if not np.any(mask):
        return
    h, w = luma.shape
    pat = _cloth_pattern(h, w, pattern, rgb)
    vals = luma[mask]
    med = float(np.median(vals))
    shade = np.clip((luma / max(med, 20.0)) ** contrast, 0.42, 1.38)[..., None]
    colored = np.clip(np.rint(pat * shade), 0.0, 255.0).astype(np.uint8)
    out[mask] = colored[mask]


def _scale_skin(out: np.ndarray, mask: np.ndarray, scale: tuple[float, float, float]) -> None:
    if not np.any(mask):
        return
    for ch in range(3):
        out[..., ch][mask] = np.clip(
            np.rint(out[..., ch][mask].astype(np.float32) * scale[ch]), 0, 255
        ).astype(np.uint8)


# ------------------------------------------------------------------ Per-outfit texture builders
def build_textures(src_png: Path, dst_png: Path, outfit_kind: str, extra_src_dir: Path | None, dst_dir: Path) -> None:
    src = np.array(Image.open(src_png).convert("RGB"), dtype=np.uint8)
    out = src.copy()
    r = src[..., 0].astype(np.float32)
    g = src[..., 1].astype(np.float32)
    b = src[..., 2].astype(np.float32)
    luma = 0.299 * r + 0.587 * g + 0.114 * b
    sat = np.maximum(np.maximum(r, g), b) - np.minimum(np.minimum(r, g), b)
    non_black = src.max(axis=2) > 10
    h, w = src.shape[:2]
    yy, xx = np.mgrid[0:h, 0:w]

    if outfit_kind == "coat_white":
        # Enhance existing white lab coat with crisp cotton-twill weave & keep teal trousers/hair/skin
        coat_mask = non_black & (yy >= 490) & (xx >= 355) & (luma > 135.0) & (sat < 38.0)
        _apply_cloth(out, luma, coat_mask, (236, 238, 240), pattern="cotton", contrast=0.80)
        pant_mask = non_black & (xx >= 520) & (yy >= 200) & (yy <= 620) & (g >= r + 4.0)
        _apply_cloth(out, luma, pant_mask, (48, 96, 98), pattern="twill", contrast=0.85)

    elif outfit_kind == "coat_camel_darkskin":
        # Long camel/tan wool trench coat, dark navy trousers, dark brown skin, ebony hair
        coat_mask = non_black & (yy >= 490) & (xx >= 355) & (luma > 135.0) & (sat < 38.0)
        _apply_cloth(out, luma, coat_mask, (176, 134, 86), pattern="wool", contrast=0.85)
        pant_mask = non_black & (xx >= 520) & (yy >= 200) & (yy <= 620) & (g >= r + 4.0)
        _apply_cloth(out, luma, pant_mask, (34, 42, 62), pattern="twill", contrast=0.85)
        skin_mask = non_black & ~coat_mask & ~pant_mask & (r > g + 8.0) & (g > b + 4.0) & (r > 95.0) & (yy <= 615)
        _scale_skin(out, skin_mask, (0.52, 0.45, 0.39))
        hair_mask = non_black & (yy <= 450) & (luma < 95.0) & ~skin_mask
        _apply_cloth(out, luma, hair_mask, (22, 18, 16), pattern="cotton", contrast=0.7)

    elif outfit_kind == "handbag_burgundy":
        # Enhance burgundy dress with woven cotton-knit grain + keep medium-brown skin & burgundy handbag
        dress_mask = non_black & (yy >= 490) & (xx <= 845) & (r < 115.0) & (g < 65.0) & (b < 65.0) & (r > g + 8.0)
        _apply_cloth(out, luma, dress_mask, (108, 36, 44), pattern="knit", contrast=0.85)
        if extra_src_dir is not None and (extra_src_dir / "Handbag.png").exists():
            shutil.copy2(extra_src_dir / "Handbag.png", dst_dir / "Handbag.png")

    elif outfit_kind == "handbag_teal":
        # Teal knit dress + light skin + auburn hair + tan leather 3D handbag
        dress_mask = non_black & (yy >= 490) & (xx <= 845) & (r < 115.0) & (g < 65.0) & (b < 65.0) & (r > g + 8.0)
        _apply_cloth(out, luma, dress_mask, (38, 118, 128), pattern="knit", contrast=0.88)
        hair_mask = non_black & (xx >= 595) & (yy <= 515) & (sat < 35.0)
        _apply_cloth(out, luma, hair_mask, (124, 64, 38), pattern="cotton", contrast=0.90)
        skin_mask = non_black & ~dress_mask & ~hair_mask & (r > g + 8.0) & (g > b + 8.0) & (r > 90.0)
        _scale_skin(out, skin_mask, (1.30, 1.32, 1.34))
        if extra_src_dir is not None and (extra_src_dir / "Handbag.png").exists():
            hb = np.array(Image.open(extra_src_dir / "Handbag.png").convert("RGB"), dtype=np.uint8)
            hbl = 0.299 * hb[..., 0] + 0.587 * hb[..., 1] + 0.114 * hb[..., 2]
            hb_mask = (hb.max(axis=2) > 15) & (hb.min(axis=2) < 235)
            hb_out = hb.copy()
            _apply_cloth(hb_out, hbl, hb_mask, (172, 118, 68), pattern="cotton", contrast=0.80)
            Image.fromarray(hb_out, mode="RGB").save(dst_dir / "Handbag.png", optimize=True)

    elif outfit_kind == "jacket_dark_cargo":
        # OpScrubsWalk (2048x2048): charcoal twill work jacket, khaki cargo trousers, dark navy cap, dark skin preserved
        teal = non_black & (g > r + 15.0)
        trouser_mask = teal & (xx >= 1150) & (yy <= 970)
        cap_mask = teal & (xx >= 1010) & (yy >= 1610)
        shoe_mask = teal & (xx <= 620) & (yy >= 1060) & (yy <= 1360)
        jacket_mask = teal & ~trouser_mask & ~cap_mask & ~shoe_mask
        _apply_cloth(out, luma, jacket_mask, (52, 58, 66), pattern="twill", contrast=0.90)
        _apply_cloth(out, luma, trouser_mask, (142, 126, 96), pattern="twill", contrast=0.88)
        _apply_cloth(out, luma, cap_mask, (34, 44, 62), pattern="cotton", contrast=0.80)
        _apply_cloth(out, luma, shoe_mask, (36, 36, 38), pattern="cotton", contrast=0.80)

    elif outfit_kind == "phone_olive_jeans":
        # MaleVisitorPhone (1024x1024): olive woven jacket/shirt + blue denim long jeans + chestnut hair
        shirt_mask = non_black & (b > g + 10.0) & (r > 35.0) & (yy >= 515) & (xx <= 650)
        _apply_cloth(out, luma, shirt_mask, (78, 96, 62), pattern="twill", contrast=0.90)
        shorts_mask = non_black & (xx >= 862) & (yy >= 210) & (yy <= 670) & ~((xx < 905) & (yy < 415) & (r > 145.0))
        calves_mask = non_black & (xx <= 250) & (yy >= 500) & (yy <= 655)
        _apply_cloth(out, luma, shorts_mask | calves_mask, (52, 76, 118), pattern="twill", contrast=0.90)
        hair_mask = non_black & (xx >= 580) & (yy >= 415) & (sat < 35.0) & ~shirt_mask & ~shorts_mask & ~((xx >= 905) & (yy >= 855))
        _apply_cloth(out, luma, hair_mask, (96, 64, 40), pattern="cotton", contrast=0.95)

    elif outfit_kind == "shorts_plaid_flannel":
        # MaleVisitor (1024x1024): red/navy plaid flannel shirt + khaki SHORT trousers (calves kept bare!) + blonde/light-brown hair
        shirt_mask = non_black & (b > g + 12.0) & (r > 40.0) & (yy >= 530) & (xx <= 660)
        _apply_cloth(out, luma, shirt_mask, (166, 38, 42), pattern="plaid", contrast=0.85)
        shorts_mask = non_black & (xx >= 868) & (yy >= 220) & (yy <= 650) & ~((xx < 902) & (yy < 430) & (r > 145.0))
        _apply_cloth(out, luma, shorts_mask, (154, 136, 104), pattern="twill", contrast=0.88)
        hair_mask = non_black & (((xx >= 592) & (yy >= 650)) | ((xx >= 655) & (xx <= 908) & (yy >= 424) & (yy <= 708)))
        _apply_cloth(out, luma, hair_mask, (168, 134, 84), pattern="cotton", contrast=0.90)

    elif outfit_kind == "shorts_striped_tee":
        # VisitorKidWalk (1024x1024): horizontal navy/cream striped knit shirt + denim SHORT trousers (calves kept bare!)
        shirt_box = ((xx <= 390) & (yy >= 540)) | ((xx <= 748) & (yy >= 415) & (yy <= 865))
        shirt_mask = non_black & shirt_box & (g > b + 20.0) & (r > b + 20.0) & ~((xx >= 485) & (yy >= 855))
        _apply_cloth(out, luma, shirt_mask, (34, 56, 96), pattern="stripe", contrast=0.85)
        shorts_mask = non_black & (xx >= 610) & (yy >= 795) & (b > r)
        _apply_cloth(out, luma, shorts_mask, (48, 68, 108), pattern="twill", contrast=0.90)

    elif outfit_kind == "cardigan_mustard_jeans":
        # NurseFemaleWalk (1024x1024): mustard knit cardigan + dark denim trousers + medium-dark skin + long black hair
        cloth_all = non_black & (yy >= 510) & (xx <= 855) & (luma > 130.0) & (sat < 45.0)
        top_mask = cloth_all & (yy <= 815)
        bot_mask = cloth_all & (yy > 815)
        calves_mask = non_black & (xx >= 765) & (yy >= 755) & (r > b + 20.0)
        _apply_cloth(out, luma, top_mask, (186, 138, 44), pattern="knit", contrast=0.88)
        _apply_cloth(out, luma, bot_mask | calves_mask, (40, 52, 76), pattern="twill", contrast=0.90)
        skin_mask = non_black & ~cloth_all & ~calves_mask & (r > g + 10.0) & (g > b + 12.0) & (r > 130.0)
        _scale_skin(out, skin_mask, (0.76, 0.68, 0.58))

    elif outfit_kind == "hivis_twin_female":
        # Exact worker high-vis vest + dual silver reflective stripes + orange piping + dark shirt + navy trousers
        # on NurseFemaleWalk female body (long black hair, slimmer build, female walk)
        cloth_all = non_black & (yy >= 510) & (xx <= 855) & (luma > 120.0) & (sat < 55.0)
        top_mask = cloth_all & (yy <= 815)
        bot_mask = cloth_all & (yy > 815)
        calves_mask = non_black & (xx >= 765) & (yy >= 755) & (r > b + 20.0)
        _apply_cloth(out, luma, top_mask, (54, 62, 74), pattern="cotton", contrast=0.85)
        _apply_cloth(out, luma, bot_mask | calves_mask, (36, 46, 68), pattern="twill", contrast=0.90)
        # Hi-vis vest core on front (xx 115..330) & back (xx 525..745), torso yy 535..805
        vest_core = top_mask & (
            ((xx >= 112) & (xx <= 332) & (yy >= 535) & (yy <= 808))
            | ((xx >= 522) & (xx <= 748) & (yy >= 535) & (yy <= 808))
        )
        _apply_cloth(out, luma, vest_core, (216, 232, 34), pattern="cotton", contrast=0.55)
        stripe = vest_core & (((yy >= 648) & (yy <= 676)) | ((yy >= 728) & (yy <= 756)))
        _apply_cloth(out, luma, stripe, (238, 242, 246), pattern="cotton", contrast=0.30)
        piping = vest_core & (
            ((yy >= 641) & (yy < 648)) | ((yy > 676) & (yy <= 683))
            | ((yy >= 721) & (yy < 728)) | ((yy > 756) & (yy <= 763))
        )
        _apply_cloth(out, luma, piping, (236, 114, 24), pattern="cotton", contrast=0.45)

    elif outfit_kind == "hivis_twin_tall":
        # Exact worker high-vis vest + dual silver reflective stripes + orange piping + dark shirt + navy trousers
        # on OpScrubsWalk tall broad dark-skinned male body with cap
        teal = non_black & (g > r + 15.0)
        trouser_mask = teal & (xx >= 1150) & (yy <= 970)
        cap_mask = teal & (xx >= 1010) & (yy >= 1610)
        shoe_mask = teal & (xx <= 620) & (yy >= 1060) & (yy <= 1360)
        top_mask = teal & ~trouser_mask & ~cap_mask & ~shoe_mask
        _apply_cloth(out, luma, top_mask, (54, 62, 74), pattern="cotton", contrast=0.85)
        _apply_cloth(out, luma, trouser_mask, (36, 46, 68), pattern="twill", contrast=0.90)
        _apply_cloth(out, luma, cap_mask, (42, 46, 54), pattern="cotton", contrast=0.80)
        _apply_cloth(out, luma, shoe_mask, (38, 36, 34), pattern="cotton", contrast=0.80)
        # Hi-vis vest core on back shirt torso (xx 880..1225, yy 1130..1625) & front jacket torso (xx 235..635, yy 1515..1985)
        vest_core = top_mask & (
            ((xx >= 880) & (xx <= 1225) & (yy >= 1130) & (yy <= 1625))
            | ((xx >= 235) & (xx <= 635) & (yy >= 1515) & (yy <= 1985))
        )
        _apply_cloth(out, luma, vest_core, (216, 232, 34), pattern="cotton", contrast=0.55)
        stripe = vest_core & (
            ((yy >= 1320) & (yy <= 1368)) | ((yy >= 1465) & (yy <= 1512))
            | ((yy >= 1690) & (yy <= 1738)) | ((yy >= 1835) & (yy <= 1882))
        )
        _apply_cloth(out, luma, stripe, (238, 242, 246), pattern="cotton", contrast=0.30)
        piping = vest_core & (
            ((yy >= 1308) & (yy < 1320)) | ((yy > 1368) & (yy <= 1380))
            | ((yy >= 1453) & (yy < 1465)) | ((yy > 1512) & (yy <= 1524))
            | ((yy >= 1678) & (yy < 1690)) | ((yy > 1738) & (yy <= 1750))
            | ((yy >= 1823) & (yy < 1835)) | ((yy > 1882) & (yy <= 1894))
        )
        _apply_cloth(out, luma, piping, (236, 114, 24), pattern="cotton", contrast=0.45)

    dst_png.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(out, mode="RGB").save(dst_png, optimize=True)


# ------------------------------------------------------------------ Collada flattening & stand.dae
def _flatten_and_normalize_dae(src_dae: Path, local_diffuse_name: str) -> tuple[ET.ElementTree, float]:
    tree = ET.parse(src_dae)
    root = tree.getroot()

    # Rewrite diffuse image reference to local filename; strip any directory prefix on all images
    for im in root.findall("./c:library_images/c:image", NS):
        init = im.find("./c:init_from", NS)
        if init is not None and init.text:
            fname = Path(init.text.strip()).name
            if "handbag" in fname.lower():
                init.text = "Handbag.png"
            else:
                init.text = local_diffuse_name

    # Collect valid JOINT node IDs so non-joint wrapper channels (e.g. Armature/transform,
    # Baked_Walk/transform) are stripped. This matches human_actor_worker_hivis's convention
    # where the animated root is Spine1 (both WalkingPersonPlugin z_offset=0 and standalone
    # <script> pelvis-z trajectories plant feet squarely on z=0).
    joint_ids = {
        n.attrib.get("id", "")
        for n in root.findall(".//c:library_visual_scenes//c:node", NS)
        if n.attrib.get("type") == "JOINT" and n.attrib.get("id")
    }

    # Flatten nested <animation> containers into direct children of <library_animations>
    lib_anim = root.find("./c:library_animations", NS)
    duration_s = 1.083333
    if lib_anim is not None:
        leaves = []
        for a in lib_anim.findall(".//c:animation", NS):
            ch = a.find("./c:channel", NS)
            if ch is None:
                continue
            tgt_node = ch.attrib.get("target", "").split("/")[0]
            if joint_ids and tgt_node not in joint_ids:
                continue
            leaves.append(a)
        for child in list(lib_anim):
            lib_anim.remove(child)
        for leaf in leaves:
            lib_anim.append(leaf)

        # Normalize timestamps so t0 = 0.0
        t_min = float("inf")
        t_max = 0.0
        for leaf in leaves:
            for src in leaf.findall("./c:source", NS):
                if "input" in src.attrib.get("id", "").lower():
                    fa = src.find("./c:float_array", NS)
                    if fa is not None and fa.text:
                        vs = [float(x) for x in fa.text.split()]
                        if vs:
                            t_min = min(t_min, min(vs))
                            t_max = max(t_max, max(vs))
        if math.isfinite(t_min) and t_max > t_min:
            duration_s = round(t_max - t_min, 6)
            for leaf in leaves:
                for src in leaf.findall("./c:source", NS):
                    if "input" in src.attrib.get("id", "").lower():
                        fa = src.find("./c:float_array", NS)
                        if fa is not None and fa.text:
                            vs = [max(0.0, float(x) - t_min) for x in fa.text.split()]
                            fa.text = " ".join(f"{v:.6g}" for v in vs)
    return tree, duration_s


def _derive_stand_from_walk(walk_dae: Path, dst_stand_dae: Path, neutral_kf: int) -> None:
    tree = ET.parse(walk_dae)
    root = tree.getroot()
    lib_anim = root.find("./c:library_animations", NS)
    if lib_anim is not None:
        for leaf in lib_anim.findall("./c:animation", NS):
            # Drop tangent inputs from sampler so LINEAR 3-keyframe clip is clean & OGRE2-safe
            sampler = leaf.find("./c:sampler", NS)
            drop_src_ids: set[str] = set()
            if sampler is not None:
                for inp in list(sampler.findall("./c:input", NS)):
                    sem = inp.attrib.get("semantic", "")
                    if sem in ("IN_TANGENT", "OUT_TANGENT"):
                        drop_src_ids.add(inp.attrib.get("source", "").lstrip("#"))
                        sampler.remove(inp)
            for src in list(leaf.findall("./c:source", NS)):
                sid = src.attrib.get("id", "")
                if sid in drop_src_ids:
                    leaf.remove(src)
                    continue
                sid_l = sid.lower()
                if "input" in sid_l:
                    fa = src.find("./c:float_array", NS)
                    if fa is not None:
                        fa.attrib["count"] = "3"
                        fa.text = "0 1 2"
                    acc = src.find(".//c:accessor", NS)
                    if acc is not None:
                        acc.attrib["count"] = "3"
                elif "interpolation" in sid_l:
                    na = src.find("./c:Name_array", NS)
                    if na is not None:
                        na.attrib["count"] = "3"
                        na.text = "LINEAR LINEAR LINEAR"
                    acc = src.find(".//c:accessor", NS)
                    if acc is not None:
                        acc.attrib["count"] = "3"
                elif "output" in sid_l:
                    fa = src.find("./c:float_array", NS)
                    if fa is not None and fa.text:
                        vs = fa.text.split()
                        n_kf = len(vs) // 16
                        if n_kf >= 1:
                            kf = max(0, min(neutral_kf, n_kf - 1))
                            m16 = vs[kf * 16 : (kf + 1) * 16]
                            fa.attrib["count"] = "48"
                            fa.text = " ".join(m16 * 3)
                    acc = src.find(".//c:accessor", NS)
                    if acc is not None:
                        acc.attrib["count"] = "3"
    tree.write(dst_stand_dae, encoding="utf-8", xml_declaration=True)


def _write_model_config(dst_dir: Path, spec: DiverseActorSpec, rig: dict) -> None:
    cfg = f"""<?xml version="1.0"?>
<model>
  <name>{spec.model_dir}</name>
  <version>1.0</version>
  <author>
    <name>{rig['author']}</name>
  </author>
  <description>{spec.display_name}. Derived from {rig['source_url']} ({rig['license_short']}).</description>
</model>
"""
    (dst_dir / "model.config").write_text(cfg, encoding="utf-8")


def _write_license(dst_dir: Path, spec: DiverseActorSpec, rig: dict) -> None:
    lic = f"""Human Actor 3D Mesh, Skeleton Animations, and Texture ({spec.model_dir})

Source:
  {rig['source_url']}
  Original author(s): {rig['author']}

License:
  {rig['license_short']}
  {"Creative Commons Zero v1.0 Universal (CC0 1.0)" if rig['license_short'] == "CC0-1.0" else "Creative Commons Attribution 4.0 International (CC BY 4.0)"}

Local offline modifications:
  - walk.dae / stand.dae: Collada animation hierarchy flattened and timestamps
    normalized to t = 0.0 s for direct Gazebo Jetty OGRE2 skeletal loading;
    image references rewritten to local filenames (zero network fetches).
  - {spec.model_dir}.png: Procedural woven cloth texture, skin/hair/outfit variant
    ({spec.notes}).
"""
    (dst_dir / "LICENSE.txt").write_text(lic, encoding="utf-8")


def generate_all(repo_root: Path, fuel_root: Path) -> list[dict]:
    models_root = repo_root / "models"
    manifest: list[dict] = []

    for spec in DIVERSE_SPECS:
        rig = RIG_SOURCES[spec.source_rig]
        dst_dir = models_root / spec.model_dir
        dst_dir.mkdir(parents=True, exist_ok=True)
        local_png_name = f"{spec.model_dir}.png"

        if rig["fuel_subdir"] is None:
            src_dir = models_root / "human_actor"
        else:
            src_dir = fuel_root / rig["fuel_subdir"]

        src_walk = src_dir / rig["walk_dae"]
        src_png = src_dir / rig["diffuse_png"]
        if not src_walk.is_file():
            raise FileNotFoundError(f"missing source walk DAE: {src_walk}")
        if not src_png.is_file():
            raise FileNotFoundError(f"missing source diffuse PNG: {src_png}")

        # 1. Textures
        build_textures(src_png, dst_dir / local_png_name, spec.outfit_kind, src_dir, dst_dir)

        # 2. Flattened, zero-based walk.dae
        walk_tree, walk_dur_s = _flatten_and_normalize_dae(src_walk, local_png_name)
        dst_walk = dst_dir / "walk.dae"
        walk_tree.write(dst_walk, encoding="utf-8", xml_declaration=True)

        # 3. Matching stand.dae (always derived from walk.dae so skeleton joint IDs match 100%)
        dst_stand = dst_dir / "stand.dae"
        _derive_stand_from_walk(dst_walk, dst_stand, int(rig["neutral_kf"]))
        stand_dur_s = 2.0

        # 4. model.config & LICENSE.txt
        _write_model_config(dst_dir, spec, rig)
        _write_license(dst_dir, spec, rig)

        scale = round(spec.target_height_m / float(rig["native_height_m"]), 4)
        z_off = round(float(rig["native_pelvis_z_m"]) * scale, 4)
        entry = {
            "model_dir": spec.model_dir,
            "display_name": spec.display_name,
            "source_rig": spec.source_rig,
            "license": rig["license_short"],
            "source_url": rig["source_url"],
            "role_group": spec.role_group,
            "height_m": spec.target_height_m,
            "scale": scale,
            "actor_z_m": z_off,
            "walk_period_s": round(walk_dur_s, 6),
            "stand_period_s": round(stand_dur_s, 6),
            "backpack_default": spec.backpack_default,
            "notes": spec.notes,
        }
        manifest.append(entry)
        print(f"GENERATED {spec.model_dir:32s} rig={spec.source_rig:14s} h={spec.target_height_m:.2f}m scale={scale:.4f} z={z_off:.4f} walk={walk_dur_s:.3f}s lic={rig['license_short']}")

    return manifest


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo-root", type=Path, default=Path(__file__).resolve().parents[2])
    ap.add_argument(
        "--fuel-root",
        type=Path,
        default=Path(
            os.environ.get(
                "GAZEBO_SIM_FUEL_HUMANS_DIR",
                str(Path(__file__).resolve().parents[3] / "orca_work" / "scratch" / "lead" / "gz_agy_lead" / "fuel_humans"),
            )
        ),
    )
    ap.add_argument("--manifest-out", type=Path, default=None)
    args = ap.parse_args()
    manifest = generate_all(args.repo_root, args.fuel_root)
    if args.manifest_out:
        args.manifest_out.parent.mkdir(parents=True, exist_ok=True)
        args.manifest_out.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
