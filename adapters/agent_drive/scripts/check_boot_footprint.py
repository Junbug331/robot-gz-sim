#!/usr/bin/env python3
"""Verify that agent_drive_web_live's '[Boot] robot_footprint ...' log line matches the profile.

Mirrors agent_drive/app/robot_footprint/RobotFootprint.cpp::footprintText() and
SeedBridge.cpp lines 400-411 verbatim. Refuses with exit code 2 and prints BOTH the
expected and actual lines whenever the boot footprint differs or is absent.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import re
import sys
from typing import Any

import yaml

_BOOT_PRESENT_RE = re.compile(r"\[Boot\] robot_footprint of (?P<path>[^:]+): (?P<desc>.+?)\s*$")
_BOOT_NONE_RE = re.compile(r"\[Boot\] robot_footprint: none in (?P<path>[^;]+); (?P<rest>.+?)\s*$")
_BUILD_SOURCE_RE = re.compile(r"\[Build\]\s+\S+.*\bsource=(?P<rev>[0-9a-fA-F]{7,40}(?:[+-]dirty)?)")
_BOOT_REV_RE = re.compile(r"\[BOOT\]\s+\S+.*\brev=(?P<rev>[0-9a-fA-F]{7,40}(?:[+-]dirty)?)")
_HEX_REV_RE = re.compile(r"^(?P<hex>[0-9a-fA-F]{7,40})(?P<dirty>[+-]dirty)?$")
_NONE_SUFFIX = "the page and the obstacle stop draw the 0.30 m disk"


def _metres(value: float) -> str:
    return f"{float(value):.3f}"


def _parse_robot_footprint(main_yaml_path: Path) -> tuple[bool, str]:
    """Return (present, canonical_descriptor) matching RobotFootprint.cpp::footprintText()."""
    raw = yaml.safe_load(main_yaml_path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict) or "robot_footprint" not in raw or raw["robot_footprint"] is None:
        return False, f"none; {_NONE_SUFFIX}"

    rf = raw["robot_footprint"]
    provisional = False
    source = ""
    if isinstance(rf, dict):
        verts = rf.get("vertices")
        provisional = bool(rf.get("provisional", False))
        src_val = rf.get("source", "")
        source = "" if src_val is None else str(src_val)
    elif isinstance(rf, list):
        verts = rf
    else:
        raise ValueError(f"{main_yaml_path}: invalid robot_footprint type {type(rf).__name__}")

    if not isinstance(verts, list) or len(verts) < 3:
        raise ValueError(f"{main_yaml_path}: robot_footprint needs at least 3 [x, y] vertices")

    xs: list[float] = []
    ys: list[float] = []
    for i, pt in enumerate(verts):
        if not isinstance(pt, (list, tuple)) or len(pt) != 2:
            raise ValueError(f"{main_yaml_path}: vertex {i} is not a 2-element [x, y] pair")
        x, y = float(pt[0]), float(pt[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError(f"{main_yaml_path}: vertex {i} has non-finite coordinates")
        xs.append(x)
        ys.append(y)

    kind = "PROVISIONAL (derived, not measured on the robot)" if provisional else "stated"
    src_text = source if source else "not given"
    desc = (
        f"{len(verts)} vertices, x {_metres(min(xs))}..{_metres(max(xs))} m, "
        f"y {_metres(min(ys))}..{_metres(max(ys))} m, {kind}, source: {src_text}"
    )
    return True, desc


def format_expected_boot_line(main_yaml_path: Path) -> tuple[bool, str, str]:
    """Return (present, canonical_descriptor, full_expected_boot_line)."""
    present, desc = _parse_robot_footprint(main_yaml_path)
    if present:
        return True, desc, f"[Boot] robot_footprint of {main_yaml_path}: {desc}"
    return False, desc, f"[Boot] robot_footprint: none in {main_yaml_path}; {_NONE_SUFFIX}"


def extract_boot_footprint_line(web_log_path: Path) -> tuple[bool, str, str] | None:
    """Scan web_live.log for the latest '[Boot] robot_footprint ...' line.

    Returns (present, canonical_descriptor, raw_boot_line) or None if not found.
    """
    if not web_log_path.is_file():
        return None
    found: tuple[bool, str, str] | None = None
    for raw_line in web_log_path.read_text(encoding="utf-8", errors="replace").splitlines():
        idx = raw_line.find("[Boot] robot_footprint")
        if idx < 0:
            continue
        boot_part = raw_line[idx:].strip()
        m_pres = _BOOT_PRESENT_RE.match(boot_part)
        if m_pres:
            found = (True, m_pres.group("desc").strip(), boot_part)
            continue
        m_none = _BOOT_NONE_RE.match(boot_part)
        if m_none:
            found = (False, f"none; {m_none.group('rest').strip()}", boot_part)
    return found


def extract_boot_revision_line(web_log_path: Path) -> tuple[str, str, str] | None:
    """Scan web_live.log for the program's reported git revision.

    Parses both:
      - '[Build] agent_drive_web_live build-id=... source=<sha[+dirty]>'
      - '[BOOT] agent_drive_web_live rev=<short_sha[-dirty|+dirty]> ...'

    Returns (base_hex_lower, raw_rev_token, raw_log_line) preferring the full SHA from
    [Build] when both are present, or None if the program log states no hex git revision.
    """
    if not web_log_path.is_file():
        return None
    build_hit: tuple[str, str, str] | None = None
    boot_hit: tuple[str, str, str] | None = None
    for raw_line in web_log_path.read_text(encoding="utf-8", errors="replace").splitlines():
        b_idx = raw_line.find("[Build]")
        if b_idx >= 0:
            part = raw_line[b_idx:].strip()
            m_b = _BUILD_SOURCE_RE.search(part)
            if m_b:
                raw_rev = m_b.group("rev")
                m_hex = _HEX_REV_RE.match(raw_rev)
                if m_hex:
                    build_hit = (m_hex.group("hex").lower(), raw_rev, part)
        r_idx = raw_line.find("[BOOT]")
        if r_idx >= 0:
            part = raw_line[r_idx:].strip()
            m_r = _BOOT_REV_RE.search(part)
            if m_r:
                raw_rev = m_r.group("rev")
                m_hex = _HEX_REV_RE.match(raw_rev)
                if m_hex:
                    boot_hit = (m_hex.group("hex").lower(), raw_rev, part)
    if build_hit is not None:
        # Preserve the [BOOT] line if also present for clearest operator output when short rev suffices,
        # while keeping the full 40-char base_hex from [Build] for exact comparison.
        if boot_hit is not None:
            return build_hit[0], boot_hit[1], f"{boot_hit[2]} | {build_hit[2]}"
        return build_hit
    return boot_hit


def _load_staged_meta(profile_main_yaml: Path) -> dict[str, Any]:
    meta_path = profile_main_yaml.parent / "staged_meta.json"
    if not meta_path.is_file():
        return {}
    try:
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        return meta if isinstance(meta, dict) else {}
    except (OSError, ValueError):
        return {}


def verify_boot_revision(
    web_log_path: Path,
    profile_main_yaml: Path,
    staged_meta: dict[str, Any] | None = None,
) -> tuple[bool, str | None]:
    """Refuse when the program under test names a git revision that differs from the staged tree."""
    meta = staged_meta if staged_meta is not None else _load_staged_meta(profile_main_yaml)
    prog = extract_boot_revision_line(web_log_path)
    if prog is None:
        return True, None
    prog_hex, prog_raw, prog_line = prog

    staged_rev_raw = str(meta.get("agent_drive_git_rev", "")).strip()
    staged_hex_m = _HEX_REV_RE.match(staged_rev_raw)
    if not staged_hex_m:
        return True, None
    staged_hex = staged_hex_m.group("hex").lower()
    staged_root = str(meta.get("agent_drive_root", "")).strip() or "<unknown>"
    staged_via = str(meta.get("agent_drive_resolution", "")).strip() or "unknown"
    staged_label = str(meta.get("agent_drive_git_label", "")).strip() or staged_hex[:10]

    if not (staged_hex.startswith(prog_hex) or prog_hex.startswith(staged_hex)):
        msg = (
            "[check_boot_footprint] REFUSED: staged agent_drive tree revision differs from program under test!\n"
            f"  staged  (tree {staged_root} via={staged_via}): rev={staged_label} ({staged_hex})\n"
            f"  program (log {web_log_path}): {prog_line}"
        )
        return False, msg

    return True, f"rev={prog_raw} matched staged={staged_label} (tree={staged_root} via={staged_via})"


def verify_boot_footprint(
    web_log_path: Path,
    profile_main_yaml: Path,
    source_main_yaml: Path | None = None,
    staged_meta: dict[str, Any] | None = None,
) -> tuple[bool, str]:
    """Verify web_live.log '[Boot] robot_footprint ...' and '[BOOT] rev=...' against the staged profile."""
    exp_present, exp_desc, exp_line = format_expected_boot_line(profile_main_yaml)

    if source_main_yaml is not None and source_main_yaml.is_file():
        src_present, src_desc, src_line = format_expected_boot_line(source_main_yaml)
        if (exp_present, exp_desc) != (src_present, src_desc):
            msg = (
                "[check_boot_footprint] REFUSED: staged profile robot_footprint differs from real source profile!\n"
                f"  expected (source {source_main_yaml}): {src_line}\n"
                f"  staged   (staged {profile_main_yaml}): {exp_line}"
            )
            return False, msg

    actual = extract_boot_footprint_line(web_log_path)
    if actual is None:
        msg = (
            "[check_boot_footprint] REFUSED: missing '[Boot] robot_footprint ...' line in web_live.log!\n"
            f"  expected (profile {profile_main_yaml}): {exp_line}\n"
            f"  actual   (log {web_log_path}): <missing>"
        )
        return False, msg

    act_present, act_desc, act_line = actual
    if (act_present, act_desc) != (exp_present, exp_desc):
        msg = (
            "[check_boot_footprint] REFUSED: '[Boot] robot_footprint' in web_live.log differs from profile!\n"
            f"  expected (profile {profile_main_yaml}): {exp_line}\n"
            f"  actual   (log {web_log_path}):          {act_line}"
        )
        return False, msg

    rev_ok, rev_note = verify_boot_revision(web_log_path, profile_main_yaml, staged_meta=staged_meta)
    if not rev_ok:
        return False, rev_note or "[check_boot_footprint] REFUSED: revision mismatch"

    suffix = f" | {rev_note}" if rev_note else ""
    return True, f"[check_boot_footprint] OK: {act_line}{suffix}"


def _resolve_source_from_staged_meta(profile_main_yaml: Path) -> Path | None:
    meta_path = profile_main_yaml.parent / "staged_meta.json"
    if not meta_path.is_file():
        return None
    try:
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    # Profiles with an explicit documented robot_footprint overlay in profile_overlays.yaml
    # (e.g. tb3_pi_omx_surge) declare footprint_overlaid=true in staged_meta.json.
    if meta.get("footprint_overlaid"):
        return None
    src_main = str(meta.get("source_profile_main_yaml", "")).strip()
    if src_main:
        p = Path(src_main)
        if p.is_file():
            return p
    return None


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--web-log", required=True, help="Path to web_live.log")
    ap.add_argument("--profile", required=True, help="Path to staged profile main.yaml")
    ap.add_argument(
        "--source-profile",
        default=None,
        help="Optional real agent_drive/config/<Robot>/main.yaml (auto-read from staged_meta.json if omitted)",
    )
    args = ap.parse_args(argv)

    profile_path = Path(args.profile).resolve()
    web_log_path = Path(args.web_log).resolve()
    source_path = Path(args.source_profile).resolve() if args.source_profile else _resolve_source_from_staged_meta(profile_path)

    ok, message = verify_boot_footprint(web_log_path, profile_path, source_main_yaml=source_path)
    print(message, file=sys.stdout if ok else sys.stderr)
    return 0 if ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
