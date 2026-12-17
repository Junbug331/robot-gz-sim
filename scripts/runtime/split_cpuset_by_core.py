#!/usr/bin/env python3
"""Split a Linux cpuset list into disjoint physical-core sets for sim vs web containers."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys


def parse_cpuset(spec: str) -> list[int]:
    cpus: set[int] = set()
    for token in (spec or "").split(","):
        tok = token.strip()
        if not tok:
            continue
        if "-" in tok:
            lo_s, hi_s = tok.split("-", 1)
            lo, hi = int(lo_s), int(hi_s)
            if lo < 0 or hi < lo:
                raise ValueError(f"invalid cpuset range: {tok!r}")
            cpus.update(range(lo, hi + 1))
        else:
            val = int(tok)
            if val < 0:
                raise ValueError(f"invalid cpu id: {tok!r}")
            cpus.add(val)
    return sorted(cpus)


def format_cpuset(cpus: list[int]) -> str:
    if not cpus:
        return ""
    ordered = sorted(set(cpus))
    ranges: list[str] = []
    start = prev = ordered[0]
    for cpu in ordered[1:]:
        if cpu == prev + 1:
            prev = cpu
        else:
            ranges.append(f"{start}" if start == prev else f"{start}-{prev}")
            start = prev = cpu
    ranges.append(f"{start}" if start == prev else f"{start}-{prev}")
    return ",".join(ranges)


def _physical_core_key(cpu: int, sysfs_cpu_dir: Path) -> tuple[int, int] | None:
    topo = sysfs_cpu_dir / f"cpu{cpu}" / "topology"
    core_p = topo / "core_id"
    pkg_p = topo / "physical_package_id"
    if not core_p.is_file():
        return None
    try:
        core_id = int(core_p.read_text(encoding="utf-8").strip())
        pkg_id = int(pkg_p.read_text(encoding="utf-8").strip()) if pkg_p.is_file() else 0
        return (pkg_id, core_id)
    except ValueError:
        return None


def split_cpuset_by_core(spec: str, sysfs_cpu_dir: Path = Path("/sys/devices/system/cpu")) -> tuple[str, str]:
    cpus = parse_cpuset(spec)
    if len(cpus) < 2:
        clean = format_cpuset(cpus) if cpus else spec.strip()
        return clean, clean

    groups: dict[tuple[int, int], list[int]] = {}
    group_order: list[tuple[int, int]] = []
    for cpu in cpus:
        key = _physical_core_key(cpu, sysfs_cpu_dir)
        if key is None:
            clean = format_cpuset(cpus)
            return clean, clean
        if key not in groups:
            groups[key] = []
            group_order.append(key)
        groups[key].append(cpu)

    if len(group_order) < 2:
        clean = format_cpuset(cpus)
        return clean, clean

    # Give ceil(N/2) physical cores to Gazebo physics/sensors and floor(N/2) to web_live.
    sim_core_count = (len(group_order) + 1) // 2
    sim_cpus: list[int] = []
    web_cpus: list[int] = []
    for key in group_order[:sim_core_count]:
        sim_cpus.extend(groups[key])
    for key in group_order[sim_core_count:]:
        web_cpus.extend(groups[key])
    return format_cpuset(sim_cpus), format_cpuset(web_cpus)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("cpuset", help="Granted Linux cpuset specification (e.g. 0-3,16-19)")
    ap.add_argument(
        "--sysfs-cpu-dir",
        default="/sys/devices/system/cpu",
        help="Sysfs CPU directory (override for unit tests)",
    )
    args = ap.parse_args(argv)
    sim_set, web_set = split_cpuset_by_core(args.cpuset, Path(args.sysfs_cpu_dir))
    print(f"{sim_set} {web_set}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
