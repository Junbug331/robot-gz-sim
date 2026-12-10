#!/usr/bin/env python3
"""Export a 2D Nav2 occupancy grid (.pgm + .yaml) from a Gazebo Jetty SDF world.

Runs headless gz sim with models/map_probe/model.sdf (SweptLidarPlugin +
gz-sim-free-space-explorer-system), triggers /start_exploration, decodes the
/scan_image gz.msgs.Image (RGB_INT8 or COMPRESSED_PNG), and writes a Nav2
map_server-compatible P5 binary PGM and YAML pair.

Strictly for Nav2 costmap/planner test fixtures — never attached to driving
robots and never replaces realistic noisy swept-LiDAR SLAM validation.
"""
from __future__ import annotations

import argparse
import os
import pathlib
import queue
import re
import struct
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET
import zlib

_SCRIPT_PARENT_1 = pathlib.Path(__file__).resolve().parent.parent
_SCRIPT_PARENT_2 = _SCRIPT_PARENT_1.parent
MODULE_ROOT = _SCRIPT_PARENT_1 if (_SCRIPT_PARENT_1 / "models").is_dir() else _SCRIPT_PARENT_2
DEFAULT_PROBE_SDF = MODULE_ROOT / "models" / "map_probe" / "model.sdf"

_PROTO_STR_RE = re.compile(r'^\s*data:\s*"(.*)"\s*$')
_PROTO_INT_RE = re.compile(r"^\s*(width|height|step):\s*(\d+)\s*$")
_PROTO_FMT_RE = re.compile(r"^\s*pixel_format_type:\s*([A-Z0-9_]+)\s*$")


def decode_proto_bytes_literal(escaped: str) -> bytes:
    """Decode protobuf text-format byte string literal escapes into raw bytes."""
    out = bytearray()
    i = 0
    n = len(escaped)
    while i < n:
        ch = escaped[i]
        if ch != "\\":
            out.append(ord(ch))
            i += 1
            continue
        i += 1
        if i >= n:
            break
        esc = escaped[i]
        if esc in "01234567":
            j = i
            while j < n and j < i + 3 and escaped[j] in "01234567":
                j += 1
            out.append(int(escaped[i:j], 8) & 0xFF)
            i = j
        elif esc == "x" and i + 2 < n:
            out.append(int(escaped[i + 1 : i + 3], 16) & 0xFF)
            i += 3
        else:
            simple = {"n": 10, "r": 13, "t": 9, "\\": 92, '"': 34, "'": 39, "a": 7, "b": 8, "f": 12, "v": 11}
            out.append(simple.get(esc, ord(esc)))
            i += 1
    return bytes(out)


def decode_png_rgb(png_bytes: bytes) -> tuple[int, int, bytes]:
    """Minimal pure-stdlib PNG decoder supporting 8-bit RGB/RGBA/Grayscale images."""
    if not png_bytes.startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError("invalid PNG signature")
    pos = 8
    width = height = bit_depth = color_type = 0
    idat = bytearray()
    while pos + 8 <= len(png_bytes):
        length, ctype = struct.unpack_from(">I4s", png_bytes, pos)
        pos += 8
        chunk = png_bytes[pos : pos + length]
        pos += length + 4
        if ctype == b"IHDR":
            width, height, bit_depth, color_type, _, _, interlace = struct.unpack(">IIBBBBB", chunk)
            if bit_depth != 8 or interlace != 0:
                raise ValueError(f"unsupported PNG bit_depth={bit_depth} interlace={interlace}")
        elif ctype == b"IDAT":
            idat.extend(chunk)
        elif ctype == b"IEND":
            break
    channels = {0: 1, 2: 3, 6: 4}.get(color_type)
    if channels is None:
        raise ValueError(f"unsupported PNG color_type={color_type}")
    raw = zlib.decompress(bytes(idat))
    stride = width * channels
    recon = bytearray(height * stride)
    in_off = 0
    for y in range(height):
        flt = raw[in_off]
        in_off += 1
        row_off = y * stride
        for x in range(stride):
            v = raw[in_off]
            in_off += 1
            a = recon[row_off + x - channels] if x >= channels else 0
            b = recon[row_off - stride + x] if y > 0 else 0
            c = recon[row_off - stride + x - channels] if (y > 0 and x >= channels) else 0
            if flt == 0:
                p = v
            elif flt == 1:
                p = (v + a) & 0xFF
            elif flt == 2:
                p = (v + b) & 0xFF
            elif flt == 3:
                p = (v + ((a + b) >> 1)) & 0xFF
            elif flt == 4:
                pa, pb, pc = abs(b - c), abs(a - c), abs(a + b - 2 * c)
                pr = a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
                p = (v + pr) & 0xFF
            else:
                raise ValueError(f"unsupported PNG filter={flt}")
            recon[row_off + x] = p
    if channels == 3:
        return width, height, bytes(recon)
    rgb = bytearray(width * height * 3)
    for i in range(width * height):
        if channels == 1:
            g = recon[i]
            rgb[3 * i : 3 * i + 3] = bytes((g, g, g))
        else:
            rgb[3 * i : 3 * i + 3] = recon[4 * i : 4 * i + 3]
    return width, height, bytes(rgb)


def rgb_to_nav2_pgm_pixels(width: int, height: int, rgb: bytes, flip_y: bool) -> bytes:
    """Map FreeSpaceExplorer RGB pixels (0=occ, 255=free, 128=unknown) to Nav2 P5 trinary PGM."""
    expected = width * height * 3
    if len(rgb) < expected:
        raise ValueError(f"RGB buffer too short: got {len(rgb)}, expected {expected}")
    rows: list[bytes] = []
    for y in range(height):
        row = bytearray(width)
        base = y * width * 3
        for x in range(width):
            r = rgb[base + 3 * x]
            if r < 64:
                row[x] = 0
            elif r > 192:
                row[x] = 254
            else:
                row[x] = 205
        rows.append(bytes(row))
    if flip_y:
        rows.reverse()
    return b"".join(rows)


def build_world_with_probe(
    world_sdf: pathlib.Path,
    probe_sdf: pathlib.Path,
    width: int,
    height: int,
    resolution: float,
    start_x: float,
    start_y: float,
    scan_z: float,
) -> str:
    world_tree = ET.parse(world_sdf)
    world_root = world_tree.getroot()
    world_el = world_root.find("world")
    if world_el is None:
        raise ValueError(f"no <world> element found in {world_sdf}")

    probe_tree = ET.parse(probe_sdf)
    probe_model = probe_tree.getroot().find("model")
    if probe_model is None:
        raise ValueError(f"no <model> element found in {probe_sdf}")

    pose_el = probe_model.find("pose")
    if pose_el is None:
        pose_el = ET.SubElement(probe_model, "pose")
    pose_el.text = f"{start_x:.4f} {start_y:.4f} {scan_z:.4f} 0 0 0"

    for plugin_el in probe_model.findall("plugin"):
        if "free-space-explorer" in (plugin_el.attrib.get("filename") or ""):
            for tag, val in (("width", str(width)), ("height", str(height)), ("resolution", f"{resolution:.6f}")):
                child = plugin_el.find(tag)
                if child is None:
                    child = ET.SubElement(plugin_el, tag)
                child.text = val

    world_el.append(probe_model)
    return ET.tostring(world_root, encoding="unicode")


def _drain_scan_images(proc: subprocess.Popen[str], out_q: queue.Queue[dict]) -> None:
    cur: dict = {}
    assert proc.stdout is not None
    for line in proc.stdout:
        m_int = _PROTO_INT_RE.match(line)
        if m_int:
            key, val = m_int.group(1), int(m_int.group(2))
            if key == "width" and "data" in cur:
                out_q.put(cur)
                cur = {}
            cur[key] = val
            continue
        m_fmt = _PROTO_FMT_RE.match(line)
        if m_fmt:
            cur["pixel_format_type"] = m_fmt.group(1)
            continue
        m_str = _PROTO_STR_RE.match(line)
        if m_str:
            cur["data"] = decode_proto_bytes_literal(m_str.group(1))
            out_q.put(cur)
            cur = {}


def _drain_gz_logs(proc: subprocess.Popen[str], done_evt: threading.Event, lines_out: list[str]) -> None:
    assert proc.stdout is not None
    for line in proc.stdout:
        lines_out.append(line.rstrip())
        if "Scan complete" in line or "No reachable unknown cells" in line:
            done_evt.set()


def export_map(args: argparse.Namespace) -> tuple[pathlib.Path, pathlib.Path, dict]:
    world_path = pathlib.Path(args.world).resolve()
    probe_path = pathlib.Path(args.probe_sdf).resolve()
    out_prefix = pathlib.Path(args.out_prefix).resolve()
    out_prefix.parent.mkdir(parents=True, exist_ok=True)

    env = os.environ.copy()
    env["GZ_IP"] = "127.0.0.1"
    env["GZ_PARTITION"] = f"gazebo_sim_map_export_{os.getpid()}"

    with tempfile.TemporaryDirectory(prefix="gazebo_sim_map_export_") as tmpdir:
        tmp_world = pathlib.Path(tmpdir) / "export_world.sdf"
        tmp_world.write_text(
            build_world_with_probe(
                world_path,
                probe_path,
                args.width,
                args.height,
                args.resolution,
                args.start_x,
                args.start_y,
                args.scan_z,
            ),
            encoding="utf-8",
        )

        gz_proc = subprocess.Popen(
            ["stdbuf", "-oL", "-eL", "gz", "sim", "-v", "4", "-r", "-s", "--headless-rendering", str(tmp_world)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env=env,
        )
        topic_proc = subprocess.Popen(
            ["stdbuf", "-oL", "gz", "topic", "-e", "-t", "/scan_image"],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            env=env,
        )

        done_evt = threading.Event()
        gz_logs: list[str] = []
        img_q: queue.Queue[dict] = queue.Queue()
        t_gz = threading.Thread(target=_drain_gz_logs, args=(gz_proc, done_evt, gz_logs), daemon=True)
        t_img = threading.Thread(target=_drain_scan_images, args=(topic_proc, img_q), daemon=True)
        t_gz.start()
        t_img.start()

        latest_frame: dict | None = None
        try:
            deadline = time.monotonic() + args.timeout_s
            triggered = False
            while time.monotonic() < deadline:
                if gz_proc.poll() is not None:
                    raise RuntimeError(f"gz sim exited early (rc={gz_proc.returncode}):\n" + "\n".join(gz_logs[-20:]))
                if not triggered:
                    probe = subprocess.run(
                        ["timeout", "3", "gz", "topic", "-l"],
                        capture_output=True,
                        text=True,
                        env=env,
                        check=False,
                    )
                    if "/start_exploration" in probe.stdout:
                        subprocess.run(
                            [
                                "timeout",
                                "5",
                                "gz",
                                "topic",
                                "-t",
                                "/start_exploration",
                                "-m",
                                "gz.msgs.Boolean",
                                "-p",
                                "data: true",
                            ],
                            check=False,
                            env=env,
                        )
                        triggered = True
                try:
                    latest_frame = img_q.get(timeout=0.25)
                except queue.Empty:
                    pass
                if done_evt.is_set() and latest_frame is not None:
                    settle_end = time.monotonic() + 0.5
                    while time.monotonic() < settle_end:
                        try:
                            latest_frame = img_q.get(timeout=0.1)
                        except queue.Empty:
                            break
                    break
        finally:
            for proc in (topic_proc, gz_proc):
                if proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait(timeout=5)
            t_gz.join(timeout=2)
            t_img.join(timeout=2)

    if latest_frame is None:
        raise RuntimeError("timed out waiting for /scan_image from FreeSpaceExplorer:\n" + "\n".join(gz_logs[-25:]))

    fmt = latest_frame.get("pixel_format_type", "RGB_INT8")
    raw_data = latest_frame["data"]
    if fmt == "COMPRESSED_PNG" or raw_data.startswith(b"\x89PNG\r\n\x1a\n"):
        img_w, img_h, rgb = decode_png_rgb(raw_data)
    else:
        img_w = int(latest_frame.get("width", args.width))
        img_h = int(latest_frame.get("height", args.height))
        rgb = raw_data

    flip_y = args.flip_y == "true"
    pgm_pixels = rgb_to_nav2_pgm_pixels(img_w, img_h, rgb, flip_y=flip_y)
    pgm_path = out_prefix.with_suffix(".pgm")
    yaml_path = out_prefix.with_suffix(".yaml")

    pgm_header = f"P5\n{img_w} {img_h}\n255\n".encode("ascii")
    pgm_path.write_bytes(pgm_header + pgm_pixels)

    origin_x = args.start_x - 0.5 * img_w * args.resolution
    origin_y = args.start_y - 0.5 * img_h * args.resolution
    yaml_text = (
        f"image: {pgm_path.name}\n"
        f"mode: trinary\n"
        f"resolution: {args.resolution:.6f}\n"
        f"origin: [{origin_x:.6f}, {origin_y:.6f}, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.196\n"
    )
    yaml_path.write_text(yaml_text, encoding="utf-8")

    meta = {
        "width": img_w,
        "height": img_h,
        "pixel_format_type": fmt,
        "origin_x": origin_x,
        "origin_y": origin_y,
        "resolution": args.resolution,
        "flip_y": flip_y,
        "scan_complete": done_evt.is_set(),
    }
    return pgm_path, yaml_path, meta


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Export a Nav2 P5 PGM + YAML occupancy grid via FreeSpaceExplorer.")
    parser.add_argument("--world", required=True, help="Path to Gazebo SDF world file.")
    parser.add_argument("--out-prefix", required=True, help="Output prefix (writes <prefix>.pgm and <prefix>.yaml).")
    parser.add_argument("--width", type=int, default=240, help="Grid width in cells (default: 240).")
    parser.add_argument("--height", type=int, default=240, help="Grid height in cells (default: 240).")
    parser.add_argument("--resolution", type=float, default=0.05, help="Grid resolution in m/cell (default: 0.05).")
    parser.add_argument("--start-x", type=float, default=0.0, help="Initial free-space probe X in world frame [m].")
    parser.add_argument("--start-y", type=float, default=0.0, help="Initial free-space probe Y in world frame [m].")
    parser.add_argument("--scan-z", type=float, default=0.30, help="Probe Z height [m] (default: 0.30).")
    parser.add_argument("--timeout-s", type=float, default=30.0, help="Max wall time to wait for exploration [s].")
    parser.add_argument("--probe-sdf", default=str(DEFAULT_PROBE_SDF), help="Path to map_probe model.sdf.")
    parser.add_argument(
        "--flip-y",
        choices=("true", "false"),
        default="true",
        help="Vertically flip ExportToRGBImage rows into top-down Nav2 PGM order (default: true).",
    )
    args = parser.parse_args(argv)
    pgm_path, yaml_path, meta = export_map(args)
    print(
        f"OCCUPANCY_GRID_EXPORTED pgm={pgm_path} yaml={yaml_path} "
        f"size={meta['width']}x{meta['height']} fmt={meta['pixel_format_type']} "
        f"origin=({meta['origin_x']:.3f},{meta['origin_y']:.3f}) flip_y={meta['flip_y']} "
        f"scan_complete={meta['scan_complete']}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
