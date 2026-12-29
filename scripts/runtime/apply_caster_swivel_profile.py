#!/usr/bin/env python3
"""Apply an opt-in rolltainer caster swivel bearing profile to a world SDF.

Default profile (`fitted_uniform`) is a strict no-op (keeps the 1cb7cee fitted
uniform 0.018 Nm / 0.040 Nms dynamics already baked into all 26 checked-in worlds).
Opt-in profile (`loose_spread_est`) rewrites ONLY the <dynamics> block inside
<joint name="caster_<idx>_swivel_joint"> elements to the estimated per-caster
spread so two freer casters swing under turns without changing default baselines.
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

PROFILES: dict[str, tuple[tuple[float, float, float, float], tuple[float, float, float, float]]] = {
    # (damping_nms_per_caster, friction_nm_per_caster)
    "fitted_uniform": (
        (0.040, 0.040, 0.040, 0.040),
        (0.018, 0.018, 0.018, 0.018),
    ),
    "loose_spread_est": (
        (0.012, 0.020, 0.035, 0.045),
        (0.004, 0.006, 0.012, 0.018),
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


def apply_profile_to_sdf_text(sdf_text: str, profile: str) -> tuple[str, int]:
    if profile not in PROFILES:
        raise ValueError(f"unknown caster swivel profile {profile!r}; allowed: {', '.join(PROFILES)}")
    if profile == "fitted_uniform":
        return sdf_text, 0

    damps, frics = PROFILES[profile]
    updated = 0

    def _replace_joint(m: re.Match[str]) -> str:
        nonlocal updated
        head, idx_s, body, tail = m.group(1), m.group(2), m.group(3), m.group(4)
        idx = int(idx_s) % len(damps)
        d_val = f"{damps[idx]:g}"
        f_val = f"{frics[idx]:g}"
        new_body, n = _DYN_RE.subn(
            rf"\g<1>{d_val}\g<3>{f_val}\g<5>",
            body,
            count=1,
        )
        updated += n
        return head + new_body + tail

    out_text = _JOINT_RE.sub(_replace_joint, sdf_text)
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
