#!/usr/bin/env python3
"""Deterministic stdlib-only generator for the square warehouse floor slip-map PNG.

Produces an 8-bit RGB PNG with width == height (required by gz-sim LookupWheelSlip's
square-image stride invariant) encoding four warehouse floor traction patches over
[-size_x/2, +size_x/2] x [-size_y/2, +size_y/2] centered at world (0, 0).
"""
from __future__ import annotations

import argparse
import pathlib
import struct
import sys
import zlib

# Nominal floor parameters paired with generic_diff_drive LookupWheelSlip deltas
# (c_lat_nom=0.02, c_lon_nom=0.01, mu_nom=1.20; d_lat=0.005, d_lon=0.005, d_mu=0.01):
#   c_lat(u,v) = max(0, c_lat_nom + (R - 128) * d_lat)
#   c_lon(u,v) = max(0, c_lon_nom + (G - 128) * d_lon)
#   mu(u,v)    = max(0, mu_nom    + (B - 128) * d_mu)
RGB_DRY_CONCRETE = (128, 128, 128)
RGB_DUSTY_AISLE = (148, 138, 103)
RGB_WET_EPOXY = (208, 188, 43)
RGB_STEEL_DOCK = (168, 148, 78)

DEFAULT_SIZE_PX = 512
DEFAULT_SPAN_M = 20.0
DEFAULT_OUT_PATH = pathlib.Path(__file__).resolve().parents[2] / "worlds" / "warehouse" / "warehouse_slip_map.png"


def _png_chunk(chunk_type: bytes, payload: bytes) -> bytes:
    crc = zlib.crc32(chunk_type + payload) & 0xFFFFFFFF
    return struct.pack(">I", len(payload)) + chunk_type + payload + struct.pack(">I", crc)


def encode_rgb_png(width: int, height: int, rows_rgb: list[bytes]) -> bytes:
    """Encode 8-bit RGB scanlines into a deterministic PNG byte stream."""
    if width <= 0 or height <= 0:
        raise ValueError(f"PNG dimensions must be positive (got {width}x{height})")
    if len(rows_rgb) != height:
        raise ValueError(f"expected {height} rows, got {len(rows_rgb)}")
    expected_row_bytes = width * 3
    raw = bytearray()
    for row in rows_rgb:
        if len(row) != expected_row_bytes:
            raise ValueError(f"row length mismatch: got {len(row)}, expected {expected_row_bytes}")
        raw.append(0)  # filter type 0 (None)
        raw.extend(row)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    idat = zlib.compress(bytes(raw), level=9)
    return (
        b"\x89PNG\r\n\x1a\n"
        + _png_chunk(b"IHDR", ihdr)
        + _png_chunk(b"IDAT", idat)
        + _png_chunk(b"IEND", b"")
    )


def patch_rgb_for_world_xy(x_m: float, y_m: float) -> tuple[int, int, int]:
    """Return the (R, G, B) slip-map value at world coordinates (x_m, y_m)."""
    if 1.0 <= x_m <= 7.0 and -3.5 <= y_m <= 3.5:
        return RGB_WET_EPOXY
    if -9.0 <= x_m <= 9.0 and 4.5 <= y_m <= 8.5:
        return RGB_DUSTY_AISLE
    if -9.0 <= x_m <= 9.0 and -8.5 <= y_m <= -4.5:
        return RGB_STEEL_DOCK
    return RGB_DRY_CONCRETE


def render_warehouse_slip_map_png(size_px: int = DEFAULT_SIZE_PX, span_m: float = DEFAULT_SPAN_M) -> bytes:
    """Render the square warehouse floor slip-map PNG deterministically."""
    if size_px < 16:
        raise ValueError(f"size_px must be >= 16 (got {size_px})")
    if span_m <= 0.0:
        raise ValueError(f"span_m must be > 0 (got {span_m})")

    half = 0.5 * span_m
    rows: list[bytes] = []
    for v in range(size_px):
        # Map row v=0 -> +half (north) and v=size_px-1 -> -half (south).
        y_m = half - ((v + 0.5) / size_px) * span_m
        row = bytearray(size_px * 3)
        for u in range(size_px):
            x_m = -half + ((u + 0.5) / size_px) * span_m
            r, g, b = patch_rgb_for_world_xy(x_m, y_m)
            off = u * 3
            row[off] = r
            row[off + 1] = g
            row[off + 2] = b
        rows.append(bytes(row))
    return encode_rgb_png(size_px, size_px, rows)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=pathlib.Path, default=DEFAULT_OUT_PATH, help="Output PNG path.")
    parser.add_argument("--size", type=int, default=DEFAULT_SIZE_PX, help="Square pixel width/height.")
    parser.add_argument("--span-m", type=float, default=DEFAULT_SPAN_M, help="World span in metres.")
    parser.add_argument("--check", action="store_true", help="Verify output file matches generator bytes.")
    args = parser.parse_args(argv)

    png_bytes = render_warehouse_slip_map_png(size_px=args.size, span_m=args.span_m)
    if args.check:
        if not args.out.is_file() or args.out.read_bytes() != png_bytes:
            print(f"SLIP_MAP: DRIFT -- {args.out} does not match generator output", file=sys.stderr)
            return 1
        print(f"SLIP_MAP: OK path={args.out} size={args.size}x{args.size} bytes={len(png_bytes)}")
        return 0

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(png_bytes)
    print(f"SLIP_MAP: WROTE path={args.out} size={args.size}x{args.size} bytes={len(png_bytes)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
