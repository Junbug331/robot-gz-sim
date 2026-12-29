#!/usr/bin/env python3
"""Apply an opt-in rolltainer caster swivel bearing profile to a world SDF.

Profiles:
- `fitted_uniform` (default): strict no-op (keeps the 1cb7cee fitted uniform
  0.018 Nm / 0.040 Nms dynamics and vertical (0, 0, 1) kingpin axes baked into
  all 26 checked-in worlds).
- `loose_spread_est`: opt-in estimated per-caster bearing spread on vertical axes.
- `fitted_c_1229`: opt-in per-corner hanging-caster fit from real recording C
  (`casters_raw_C.csv`, judged once on `HELD_BACK_casters_raw_A.csv`): two free
  unloaded bearings (0.00458 Nm / 0.00975 Nms) + two stiff bearings (0.080 Nm /
  0.080 Nms) on strictly vertical (0, 0, 1) axes (zero floor tripod liftoff),
  plus `libCasterCantTorquePlugin.so` applying the fitted 0.80 deg / 0.61 deg
  gravity cant restoring torque on free corners 0 & 1.
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

# Each profile maps to: (damping_nms[4], friction_nm[4], cant_specs)
# where cant_specs is a tuple of (joint_idx, ml_kgm, tilt_deg, dir_deg).
PROFILES: dict[
    str,
    tuple[
        tuple[float, float, float, float],
        tuple[float, float, float, float],
        tuple[tuple[int, float, float, float], ...],
    ],
] = {
    "fitted_uniform": (
        (0.040, 0.040, 0.040, 0.040),
        (0.018, 0.018, 0.018, 0.018),
        (),
    ),
    "loose_spread_est": (
        (0.012, 0.020, 0.035, 0.045),
        (0.004, 0.006, 0.012, 0.018),
        (),
    ),
    "fitted_c_1229": (
        (0.00975, 0.00975, 0.080, 0.080),
        (0.00458, 0.00458, 0.080, 0.080),
        (
            (0, 0.03375, 0.80, 145.1),
            (1, 0.03375, 0.61, 56.3),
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
_ROLLTAINER_MODEL_RE = re.compile(
    r'(<model\b[^>]*\bname="rolltainer_[^"]*"[^>]*>)(.*?)(</model>)',
    re.S,
)


def render_cant_plugin_xml(cant_specs: tuple[tuple[int, float, float, float], ...]) -> str:
    if not cant_specs:
        return ""
    lines = [
        '      <plugin filename="libCasterCantTorquePlugin.so" name="gazebo_sim::CasterCantTorquePlugin">'
    ]
    for idx, ml_kgm, tilt_deg, dir_deg in cant_specs:
        lines.append(
            f'        <caster joint="caster_{idx}_swivel_joint" ml_kgm="{ml_kgm:g}" '
            f'tilt_deg="{tilt_deg:g}" dir_deg="{dir_deg:g}"/>'
        )
    lines.append("      </plugin>")
    return "\n" + "\n".join(lines) + "\n    "


def apply_profile_to_sdf_text(sdf_text: str, profile: str) -> tuple[str, int]:
    if profile not in PROFILES:
        raise ValueError(f"unknown caster swivel profile {profile!r}; allowed: {', '.join(PROFILES)}")
    if profile == "fitted_uniform":
        return sdf_text, 0

    damps, frics, cant_specs = PROFILES[profile]
    updated = 0

    def _replace_joint(m: re.Match[str]) -> str:
        nonlocal updated
        head, idx_s, body, tail = m.group(1), m.group(2), m.group(3), m.group(4)
        idx = int(idx_s) % len(damps)
        d_val = f"{damps[idx]:g}"
        f_val = f"{frics[idx]:g}"
        new_body, n_d = _DYN_RE.subn(rf"\g<1>{d_val}\g<3>{f_val}\g<5>", body, count=1)
        updated += n_d
        return head + new_body + tail

    out_text = _JOINT_RE.sub(_replace_joint, sdf_text)
    if cant_specs:
        plug_xml = render_cant_plugin_xml(cant_specs)

        def _inject_plugin(m: re.Match[str]) -> str:
            head, body, tail = m.group(1), m.group(2), m.group(3)
            if "libCasterCantTorquePlugin.so" in body or "caster_0_swivel_joint" not in body:
                return m.group(0)
            return head + body.rstrip() + plug_xml + tail

        out_text = _ROLLTAINER_MODEL_RE.sub(_inject_plugin, out_text)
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
