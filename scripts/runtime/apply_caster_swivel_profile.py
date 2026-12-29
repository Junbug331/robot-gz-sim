#!/usr/bin/env python3
"""Apply an opt-in rolltainer caster swivel bearing profile to a world SDF.

Profiles:
- `fitted_uniform` (default): strict no-op (keeps the 1cb7cee fitted uniform
  0.018 Nm / 0.040 Nms dynamics and vertical (0, 0, 1) kingpin axes baked into
  all 26 checked-in worlds).
- `loose_spread_est`: opt-in estimated per-caster bearing spread on vertical axes.
- `fitted_c_1229`: opt-in per-corner hanging-caster fit from real recording C
  (`casters_raw_C.csv`, judged once on `HELD_BACK_casters_raw_A.csv`): two free
  unloaded bearings (0.00458 Nm / 0.00975 Nms) with 0.80 deg and 0.61 deg kingpin
  cant, plus two stiff bearings (0.080 Nm / 0.080 Nms) on vertical axes.
"""
from __future__ import annotations

import argparse
import math
import re
import sys
from pathlib import Path


def _cant_axis(tilt_deg: float, dir_deg: float) -> tuple[float, float, float]:
    b = math.radians(tilt_deg)
    d = math.radians(dir_deg)
    return (
        round(math.sin(b) * math.cos(d), 6),
        round(math.sin(b) * math.sin(d), 6),
        round(math.cos(b), 6),
    )


# Each profile maps to: (damping_nms[4], friction_nm[4], axis_xyz[4])
PROFILES: dict[
    str,
    tuple[
        tuple[float, float, float, float],
        tuple[float, float, float, float],
        tuple[tuple[float, float, float], ...],
    ],
] = {
    "fitted_uniform": (
        (0.040, 0.040, 0.040, 0.040),
        (0.018, 0.018, 0.018, 0.018),
        ((0.0, 0.0, 1.0),) * 4,
    ),
    "loose_spread_est": (
        (0.012, 0.020, 0.035, 0.045),
        (0.004, 0.006, 0.012, 0.018),
        ((0.0, 0.0, 1.0),) * 4,
    ),
    "fitted_c_1229": (
        (0.00975, 0.00975, 0.080, 0.080),
        (0.00458, 0.00458, 0.080, 0.080),
        (
            _cant_axis(0.80, 145.1),
            _cant_axis(0.61, 56.3),
            (0.0, 0.0, 1.0),
            (0.0, 0.0, 1.0),
        ),
    ),
}

_JOINT_RE = re.compile(
    r'(<joint\b[^>]*\bname="caster_(\d+)_swivel_joint"[^>]*>)(.*?)(</joint>)',
    re.S,
)
_DYN_RE = re.compile(
    r"(<dynamics>\s*<damping>)([^<]+)(</damping>\s*<friction>)([^<]+)(</friction>\s*</dynamics>)",
    re.S,
)
_XYZ_RE = re.compile(r"(<axis>\s*<xyz>)([^<]+)(</xyz>)", re.S)
_WHEEL_COL_RE = re.compile(
    r'(<collision\b[^>]*\bname="caster_\d+_wheel_col"[^>]*>)(.*?)(</collision>)',
    re.S,
)
_KPKD_RE = re.compile(
    r"(<kp>)([^<]+)(</kp>\s*<kd>)([^<]+)(</kd>)",
    re.S,
)

# Opt-in canted kingpin profiles swing wheel height by L*sin(0.80 deg) = 0.63 mm;
# realistic PU-tire + rack-frame vertical compliance (kp=65000 N/m -> ~1.7 mm under 110 N)
# keeps all 4 wheels planted on a flat floor without tripod liftoff of the opposite corner.
PROFILE_WHEEL_CONTACT_KPKD: dict[str, tuple[float, float]] = {
    "fitted_c_1229": (65000.0, 500.0),
}


def apply_profile_to_sdf_text(sdf_text: str, profile: str) -> tuple[str, int]:
    if profile not in PROFILES:
        raise ValueError(f"unknown caster swivel profile {profile!r}; allowed: {', '.join(PROFILES)}")
    if profile == "fitted_uniform":
        return sdf_text, 0

    damps, frics, axes = PROFILES[profile]
    updated = 0

    def _replace_joint(m: re.Match[str]) -> str:
        nonlocal updated
        head, idx_s, body, tail = m.group(1), m.group(2), m.group(3), m.group(4)
        idx = int(idx_s) % len(damps)
        d_val = f"{damps[idx]:g}"
        f_val = f"{frics[idx]:g}"
        ax = axes[idx]
        xyz_val = f"{ax[0]:g} {ax[1]:g} {ax[2]:g}"
        new_body, n_d = _DYN_RE.subn(rf"\g<1>{d_val}\g<3>{f_val}\g<5>", body, count=1)
        new_body, _ = _XYZ_RE.subn(rf"\g<1>{xyz_val}\g<3>", new_body, count=1)
        updated += n_d
        return head + new_body + tail

    out_text = _JOINT_RE.sub(_replace_joint, sdf_text)
    if profile in PROFILE_WHEEL_CONTACT_KPKD:
        kp_val, kd_val = PROFILE_WHEEL_CONTACT_KPKD[profile]

        def _replace_wheel_col(m: re.Match[str]) -> str:
            head, body, tail = m.group(1), m.group(2), m.group(3)
            new_body, _ = _KPKD_RE.subn(rf"\g<1>{kp_val:g}\g<3>{kd_val:g}\g<5>", body, count=1)
            return head + new_body + tail

        out_text = _WHEEL_COL_RE.sub(_replace_wheel_col, out_text)
    return out_text, updated


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--in", dest="in_path", type=Path, required=True)
    ap.add_argument("--out", dest="out_path", type=Path, required=True)
    ap.add_argument("--profile", required=True)
    args = ap.parse_args(argv)

    if args.profile not in PROFILES:
        print(
            f"[apply_caster_swivel_profile] REFUSED: unknown profile '{args.profile}' "
            f"(allowed: {', '.join(PROFILES)})",
            file=sys.stderr,
        )
        return 2

    src = args.in_path.read_text(encoding="utf-8")
    dst, n = apply_profile_to_sdf_text(src, args.profile)
    args.out_path.parent.mkdir(parents=True, exist_ok=True)
    args.out_path.write_text(dst, encoding="utf-8")
    print(f"CASTER_SWIVEL_PROFILE: profile={args.profile} joints_updated={n}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
