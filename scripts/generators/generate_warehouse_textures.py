#!/usr/bin/env python3
"""Deterministic procedural PNG texture generator for offline warehouse worlds.

Generates crisp signage, hazard striping, wet-floor caution graphics, shipping
labels, and industrial concrete floor textures into
models/warehouse_props/textures/. All outputs are 100% original and offline.
"""

from __future__ import annotations

import argparse
import hashlib
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

FONT_BOLD_CANDIDATES = (
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
)


def _load_bold_font(size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for path in FONT_BOLD_CANDIDATES:
        if Path(path).is_file():
            return ImageFont.truetype(path, size=size)
    return ImageFont.load_default()


def _save_png(img: Image.Image, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    img.convert("RGB").save(path, format="PNG", optimize=True, compress_level=9)


def _draw_centered_text(
    draw: ImageDraw.ImageDraw,
    box: tuple[int, int, int, int],
    text: str,
    font: ImageFont.FreeTypeFont | ImageFont.ImageFont,
    fill: tuple[int, int, int],
) -> None:
    bbox = draw.textbbox((0, 0), text, font=font)
    tw = bbox[2] - bbox[0]
    th = bbox[3] - bbox[1]
    x = box[0] + (box[2] - box[0] - tw) // 2 - bbox[0]
    y = box[1] + (box[3] - box[1] - th) // 2 - bbox[1]
    draw.text((x, y), text, font=font, fill=fill)


def make_aisle_sign(num_text: str) -> Image.Image:
    """High-contrast white rectangular aisle number plaque (e.g. '01'..'06')."""
    w, h = 256, 192
    img = Image.new("RGB", (w, h), (244, 245, 247))
    draw = ImageDraw.Draw(img)
    draw.rectangle([4, 4, w - 5, h - 5], outline=(36, 40, 46), width=6)
    draw.rectangle([12, 12, w - 13, h - 13], outline=(202, 206, 212), width=2)
    for rx, ry in ((20, 20), (w - 21, 20), (20, h - 21), (w - 21, h - 21)):
        draw.ellipse([rx - 4, ry - 4, rx + 4, ry + 4], fill=(120, 126, 134))
    _draw_centered_text(draw, (14, 10, w - 14, h - 12), num_text, _load_bold_font(128), (20, 24, 30))
    return img


def make_rack_load_sign() -> Image.Image:
    """Compact black/white industrial rack max-load plaque mounted below aisle signs."""
    w, h = 256, 128
    img = Image.new("RGB", (w, h), (240, 242, 244))
    draw = ImageDraw.Draw(img)
    draw.rectangle([4, 4, w - 5, h - 5], outline=(24, 26, 30), width=5)
    draw.rectangle([4, 4, w - 5, 44], fill=(24, 26, 30))
    _draw_centered_text(draw, (8, 6, w - 8, 42), "MAX LOAD", _load_bold_font(26), (244, 245, 247))
    _draw_centered_text(draw, (8, 48, w - 8, 92), "2500 KG", _load_bold_font(36), (22, 24, 28))
    _draw_centered_text(draw, (8, 92, w - 8, 122), "PER BEAM LEVEL", _load_bold_font(16), (60, 64, 70))
    return img


def make_bay_sign(bay_label: str) -> Image.Image:
    """Dark navy industrial loading dock bay header plaque with yellow stripe."""
    w, h = 320, 128
    img = Image.new("RGB", (w, h), (28, 40, 56))
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, h - 22, w, h], fill=(240, 190, 22))
    draw.rectangle([4, 4, w - 5, h - 5], outline=(210, 218, 226), width=3)
    _draw_centered_text(draw, (8, 6, w - 8, h - 24), bay_label, _load_bold_font(72), (244, 246, 248))
    return img


def make_wet_floor_sign() -> Image.Image:
    """Safety-yellow A-frame caution / wet floor sign face."""
    w, h = 192, 256
    img = Image.new("RGB", (w, h), (242, 196, 18))
    draw = ImageDraw.Draw(img)
    draw.rectangle([6, 6, w - 7, h - 7], outline=(36, 34, 28), width=4)
    draw.rectangle([14, 18, w - 15, 58], fill=(24, 24, 24))
    _draw_centered_text(draw, (14, 18, w - 15, 58), "CAUTION", _load_bold_font(28), (242, 196, 18))
    tri = [(w // 2, 74), (36, 178), (w - 36, 178)]
    draw.polygon(tri, outline=(20, 20, 20), fill=(242, 196, 18))
    draw.line(tri + [tri[0]], fill=(20, 20, 20), width=8)
    draw.rectangle([w // 2 - 5, 108, w // 2 + 5, 146], fill=(20, 20, 20))
    draw.ellipse([w // 2 - 6, 154, w // 2 + 6, 166], fill=(20, 20, 20))
    _draw_centered_text(draw, (12, 190, w - 12, 242), "WET FLOOR", _load_bold_font(24), (20, 20, 20))
    return img


def make_hazard_stripes(
    color_a: tuple[int, int, int],
    color_b: tuple[int, int, int],
    *,
    w: int = 256,
    h: int = 64,
    stripe_w: int = 24,
) -> Image.Image:
    """Crisp diagonal 45-degree safety hazard chevron tape."""
    img = Image.new("RGB", (w, h), color_a)
    px = img.load()
    for y in range(h):
        for x in range(w):
            band = ((x + y) // stripe_w) % 2
            px[x, y] = color_a if band == 0 else color_b
    return img


def make_high_voltage_sign() -> Image.Image:
    """Small yellow/black electrical cabinet danger decal."""
    w, h = 128, 128
    img = Image.new("RGB", (w, h), (238, 190, 20))
    draw = ImageDraw.Draw(img)
    draw.rectangle([4, 4, w - 5, h - 5], outline=(20, 20, 20), width=5)
    tri = [(w // 2, 16), (22, 92), (w - 22, 92)]
    draw.line(tri + [tri[0]], fill=(20, 20, 20), width=6)
    bolt = [(68, 34), (50, 62), (63, 62), (55, 84), (78, 54), (64, 54)]
    draw.polygon(bolt, fill=(20, 20, 20))
    _draw_centered_text(draw, (6, 94, w - 6, 122), "480V", _load_bold_font(22), (20, 20, 20))
    return img


def make_shipping_label() -> Image.Image:
    """White thermal shipping barcode label for cardboard boxes."""
    w, h = 128, 96
    img = Image.new("RGB", (w, h), (242, 240, 234))
    draw = ImageDraw.Draw(img)
    draw.rectangle([3, 3, w - 4, h - 4], outline=(40, 40, 40), width=2)
    draw.rectangle([10, 10, w - 11, 24], fill=(32, 32, 32))
    draw.line([(10, 34), (w - 11, 34)], fill=(60, 60, 60), width=2)
    draw.line([(10, 44), (82, 44)], fill=(80, 80, 80), width=2)
    x = 14
    widths = (3, 2, 5, 2, 3, 4, 2, 5, 3, 2, 4, 2, 3, 5, 2, 3, 4, 2, 3)
    for idx, bw in enumerate(widths):
        if x + bw >= w - 12:
            break
        if idx % 2 == 0:
            draw.rectangle([x, 54, x + bw, 84], fill=(20, 20, 20))
        x += bw + 2
    return img


def make_concrete_floor(
    base_rgb: tuple[int, int, int],
    seam_rgb: tuple[int, int, int],
    *,
    size: int = 512,
    grid_n: int = 4,
    seed_salt: int = 17,
    contrast: int = 1,
) -> Image.Image:
    """Deterministic mottled concrete slab texture with subtle trowel & aggregate variation."""
    img = Image.new("RGB", (size, size), base_rgb)
    px = img.load()
    cell = size // grid_n
    br, bg, bb = base_rgb
    for y in range(size):
        cy = y // cell
        in_seam_y = (y % cell) <= 1 or (y % cell) >= cell - 1
        for x in range(size):
            cx = x // cell
            in_seam_x = (x % cell) <= 1 or (x % cell) >= cell - 1
            if in_seam_x or in_seam_y:
                px[x, y] = seam_rgb
                continue
            h1 = ((x * 73856093) ^ (y * 19349663) ^ (seed_salt * 83492791)) & 0xFFFF
            bx, by = x // 8, y // 8
            h2 = ((bx * 2654435761) ^ (by * 2246822519) ^ (seed_salt * 3266489917)) & 0xFFFF
            tx, ty = x // 32, y // 32
            h3 = ((tx * 668265263) ^ (ty * 374761393) ^ (seed_salt * 1274126177)) & 0xFFFF
            slab_tint = (((cx * 31 + cy * 17 + seed_salt) % 5) - 2) * 2
            delta = (
                ((h1 % 9) - 4)
                + (((h2 % 11) - 5) * contrast)
                + (((h3 % 9) - 4) * contrast)
                + slab_tint
            )
            r = max(0, min(255, br + delta))
            g = max(0, min(255, bg + delta))
            b = max(0, min(255, bb + delta))
            px[x, y] = (r, g, b)
    return img


def generate_all(out_dir: Path) -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []

    for i in range(1, 7):
        p = out_dir / f"aisle_{i:02d}.png"
        _save_png(make_aisle_sign(f"{i:02d}"), p)
        written.append(p)

    for i in range(1, 5):
        p = out_dir / f"bay_{i}.png"
        _save_png(make_bay_sign(f"BAY {i}"), p)
        written.append(p)

    spec_map = {
        "rack_load_sign.png": make_rack_load_sign(),
        "wet_floor_sign.png": make_wet_floor_sign(),
        "hazard_red_white.png": make_hazard_stripes((216, 36, 30), (242, 244, 246), stripe_w=24),
        "hazard_yellow_black.png": make_hazard_stripes((240, 192, 18), (24, 26, 30), stripe_w=22),
        "high_voltage_sign.png": make_high_voltage_sign(),
        "box_shipping_label.png": make_shipping_label(),
        "concrete_slate_floor.png": make_concrete_floor((68, 82, 98), (94, 108, 124), size=512, grid_n=4, seed_salt=17, contrast=1),
        "concrete_polished_floor.png": make_concrete_floor((182, 187, 193), (146, 152, 158), size=512, grid_n=4, seed_salt=41, contrast=1),
    }
    for name, img in spec_map.items():
        p = out_dir / name
        _save_png(img, p)
        written.append(p)
    return written


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_out = Path(__file__).resolve().parents[2] / "models" / "warehouse_props" / "textures"
    parser.add_argument("--out-dir", type=Path, default=default_out)
    args = parser.parse_args()
    files = generate_all(args.out_dir)
    for f in files:
        digest = hashlib.sha256(f.read_bytes()).hexdigest()[:12]
        print(f"wrote {f.name} ({f.stat().st_size} B, sha256={digest})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
