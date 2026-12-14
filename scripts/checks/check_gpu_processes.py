#!/usr/bin/env python3
"""Fail-closed GPU process audit via `nvidia-smi -q -x` (compute + graphics processes).

Exit codes:
  0 = PASS: every GPU reported a valid <processes> block (empty is PASS) and all entries belong to self UID.
  1 = REFUSED: at least one foreign-UID process (C, G, C+G, or other), invalid/N/A PID, or unreadable /proc/<pid>.
  2 = QUERY_FAILED: nvidia-smi -q -x failed, timed out, returned malformed XML, or omitted/disabled <processes>.
"""

import argparse
import os
import subprocess
import sys
import xml.etree.ElementTree as ET


def _child_text(elem: ET.Element, tag: str) -> str:
    child = elem.find(tag)
    if child is None or child.text is None:
        return ""
    return child.text.strip()


def audit_nvidia_smi_xml(xml_text: str, self_uid: int) -> tuple[int, str]:
    """Parse `nvidia-smi -q -x` output and return (exit_code, summary_message)."""
    if not xml_text or not xml_text.strip():
        return 2, "nvidia-smi -q -x returned empty output"
    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError as exc:
        return 2, f"malformed nvidia-smi -q -x XML: {exc}"

    gpus = root.findall("gpu")
    if not gpus:
        return 2, "nvidia-smi -q -x XML contained no <gpu> elements"

    total_processes = 0
    blockers: list[str] = []

    for gpu_idx, gpu in enumerate(gpus):
        procs_el = gpu.find("processes")
        if procs_el is None:
            return 2, f"gpu[{gpu_idx}] missing <processes> element in nvidia-smi -q -x XML"

        proc_infos = procs_el.findall("process_info")
        direct_text = (procs_el.text or "").strip()
        if not proc_infos:
            if direct_text:
                return 2, f"gpu[{gpu_idx}] <processes> unavailable ({direct_text})"
            continue

        for info in proc_infos:
            total_processes += 1
            pid_txt = _child_text(info, "pid")
            ptype = _child_text(info, "type") or "unknown"
            pname = _child_text(info, "process_name") or "unknown"
            mem = _child_text(info, "used_memory") or "unknown"

            if not pid_txt or not pid_txt.isascii() or not pid_txt.isdigit():
                blockers.append(
                    f"gpu={gpu_idx} unreadable_pid='{pid_txt}' type={ptype} name={pname} mem={mem}"
                )
                continue

            pid_int = int(pid_txt)
            try:
                st_uid = os.stat(f"/proc/{pid_int}").st_uid
            except OSError:
                blockers.append(
                    f"gpu={gpu_idx} pid={pid_int} uid=unreadable type={ptype} name={pname} mem={mem}"
                )
                continue

            if st_uid != self_uid:
                blockers.append(
                    f"gpu={gpu_idx} pid={pid_int} uid={st_uid} type={ptype} name={pname} mem={mem}"
                )

    if blockers:
        return 1, "; ".join(blockers)
    return 0, f"gpus={len(gpus)} self_processes={total_processes}"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--timeout-s", type=float, default=15.0, help="nvidia-smi query timeout in seconds (default: 15.0)")
    args = parser.parse_args(argv)

    try:
        proc = subprocess.run(
            ["nvidia-smi", "-q", "-x"],
            capture_output=True,
            text=True,
            timeout=args.timeout_s,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        print(f"nvidia-smi -q -x failed: {exc}", file=sys.stderr)
        return 2

    if proc.returncode != 0:
        err = (proc.stderr or proc.stdout or "").strip()
        print(f"nvidia-smi -q -x exited rc={proc.returncode}: {err}", file=sys.stderr)
        return 2

    rc, msg = audit_nvidia_smi_xml(proc.stdout, os.getuid())
    if rc == 0:
        print(msg)
    else:
        print(msg, file=sys.stderr)
    return rc


if __name__ == "__main__":
    sys.exit(main())
