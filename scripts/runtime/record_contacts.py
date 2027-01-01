#!/usr/bin/env python3
"""Record and filter authoritative Gazebo contact JSON streams (/gazebo_sim/contacts or GZ_GROUND_TRUTH).

Parses compact JSON envelopes without brittle protobuf text scraping, filters out ground-plane,
wheel/caster, shroud/pocket, and non-target-robot contacts, writes filtered events to contacts.jsonl,
and emits explicit availability metadata (contacts_available: true|false, stream: ...).
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from typing import Any, Iterable

AUTHORITATIVE_CONTACT_STREAM = "/gazebo_sim/contacts"
GROUND_TRUTH_CONTACT_STREAM = "gz_ground_truth"

_EXCLUDED_SUBSTRINGS = (
    "ground_plane",
    "wheel",
    "caster",
    "castor",
    "tire",
    "tread",
    "_pocket_",
    "_shroud_",
)
_EXCLUDED_SEGMENTS = frozenset({"ground", "floor", "floor_plane"})
_SEGMENT_SPLIT_RE = re.compile(r"::|/")


def is_ignored_contact_name(scoped_name: str) -> bool:
    """Return True if a collision scoped name is ground, rolling tread, or internal occluder."""
    if not scoped_name:
        return True
    lower = scoped_name.lower()
    if any(tok in lower for tok in _EXCLUDED_SUBSTRINGS):
        return True
    return any(seg in _EXCLUDED_SEGMENTS for seg in _SEGMENT_SPLIT_RE.split(lower))


def _matches_robot_prefix(scoped_name: str, robot_prefix: str) -> bool:
    if not robot_prefix:
        return True
    prefix_l = robot_prefix.strip().lower()
    if not prefix_l:
        return True
    name_l = scoped_name.lower()
    if name_l == prefix_l or name_l.startswith(f"{prefix_l}::") or name_l.startswith(f"{prefix_l}/"):
        return True
    return prefix_l in _SEGMENT_SPLIT_RE.split(name_l)


def _is_finite_number(val: Any) -> bool:
    try:
        return math.isfinite(float(val))
    except (TypeError, ValueError):
        return False


def parse_contact_message(raw_line: str) -> dict[str, Any] | None:
    """Parse one /gazebo_sim/contacts JSON line, gz --json-output wrapper, or GZ_GROUND_TRUTH JSON."""
    text = raw_line.strip()
    if not text or not text.startswith("{"):
        return None
    try:
        obj = json.loads(text)
    except json.JSONDecodeError:
        return None
    if not isinstance(obj, dict):
        return None

    # Unwrap gz topic -e --json-output StringMsg wrapper: {"data": "{...}"}
    if "contacts" not in obj and isinstance(obj.get("data"), str):
        try:
            inner = json.loads(obj["data"])
        except json.JSONDecodeError:
            return None
        if not isinstance(inner, dict):
            return None
        obj = inner

    contacts = obj.get("contacts")
    if not isinstance(contacts, list):
        return None

    raw_sim_ns = obj.get("sim_ns", obj.get("sim_time_ns", 0))
    raw_seq = obj.get("contact_seq", 0)
    raw_count = obj.get("contact_count", len(contacts))
    try:
        sim_ns = int(raw_sim_ns)
        contact_seq = int(raw_seq)
        contact_count = int(raw_count)
    except (TypeError, ValueError):
        return None

    return {
        "sim_ns": sim_ns,
        "contact_seq": contact_seq,
        "contact_count": contact_count,
        "contacts": contacts,
    }


def filter_contact_entry(
    entry: dict[str, Any],
    *,
    robot_prefix: str = "",
    include_ground: bool = False,
) -> tuple[bool, str]:
    """Validate and filter one contact object. Returns (keep, reason)."""
    if not isinstance(entry, dict):
        return False, "malformed"
    self_name = str(entry.get("self", "")).strip()
    other_name = str(entry.get("other", "")).strip()
    if not self_name or not other_name:
        return False, "malformed"
    for num_key in ("px", "py", "pz", "nx", "ny", "nz", "depth_m"):
        if num_key in entry and not _is_finite_number(entry[num_key]):
            return False, "non_finite"
    if not include_ground and (is_ignored_contact_name(self_name) or is_ignored_contact_name(other_name)):
        return False, "ground_or_ignored"
    if robot_prefix and not (
        _matches_robot_prefix(self_name, robot_prefix) or _matches_robot_prefix(other_name, robot_prefix)
    ):
        return False, "non_robot"
    return True, "keep"


def _atomic_write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.parent / f".{path.name}.tmp.{os.getpid()}"
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def record_contacts_from_lines(
    lines: Iterable[str],
    out_jsonl: Path,
    *,
    summary_path: Path | None = None,
    robot_prefix: str = "",
    include_ground: bool = False,
    stream_name: str = AUTHORITATIVE_CONTACT_STREAM,
) -> dict[str, Any]:
    """Parse JSON lines, write filtered contacts.jsonl, and return availability summary metadata."""
    envelopes_seen = 0
    raw_contact_entries = 0
    filtered_events: list[dict[str, Any]] = []
    ground_or_ignored_filtered = 0
    non_robot_filtered = 0
    unique_pairs: set[tuple[str, str]] = set()

    for line in lines:
        env = parse_contact_message(line)
        if env is None:
            continue
        envelopes_seen += 1
        sim_ns = env["sim_ns"]
        contact_seq = env["contact_seq"]
        for entry in env["contacts"]:
            raw_contact_entries += 1
            keep, reason = filter_contact_entry(
                entry,
                robot_prefix=robot_prefix,
                include_ground=include_ground,
            )
            if not keep:
                if reason == "ground_or_ignored":
                    ground_or_ignored_filtered += 1
                elif reason == "non_robot":
                    non_robot_filtered += 1
                continue
            self_name = str(entry["self"]).strip()
            other_name = str(entry["other"]).strip()
            record = {
                "sim_ns": sim_ns,
                "contact_seq": contact_seq,
                "self": self_name,
                "other": other_name,
                "px": float(entry.get("px", 0.0)),
                "py": float(entry.get("py", 0.0)),
                "pz": float(entry.get("pz", 0.0)),
                "nx": float(entry.get("nx", 0.0)),
                "ny": float(entry.get("ny", 0.0)),
                "nz": float(entry.get("nz", 0.0)),
                "depth_m": float(entry.get("depth_m", 0.0)),
            }
            filtered_events.append(record)
            pair = (self_name, other_name) if self_name <= other_name else (other_name, self_name)
            unique_pairs.add(pair)

    jsonl_body = "".join(json.dumps(ev, sort_keys=False) + "\n" for ev in filtered_events)
    _atomic_write_text(out_jsonl, jsonl_body)

    summary: dict[str, Any] = {
        "stream": stream_name,
        "contacts_available": envelopes_seen > 0,
        "envelopes_seen": envelopes_seen,
        "raw_contact_entries": raw_contact_entries,
        "filtered_contact_events": len(filtered_events),
        "ground_or_ignored_filtered": ground_or_ignored_filtered,
        "non_robot_filtered": non_robot_filtered,
        "robot_prefix": robot_prefix,
        "unique_pairs": [list(p) for p in sorted(unique_pairs)],
    }
    if summary_path is not None:
        _atomic_write_text(summary_path, json.dumps(summary, indent=2) + "\n")
    return summary


def _iter_gz_topic_lines(topic: str, duration_s: float, *, sim_time_duration: bool = False) -> Iterable[str]:
    proc = subprocess.Popen(
        ["gz", "topic", "-e", "--json-output", "-t", topic],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
    )
    wall_cap = max(30.0, duration_s * 20.0) if sim_time_duration else duration_s
    deadline = time.monotonic() + wall_cap if duration_s > 0.0 else None
    start_sim_ns: int | None = None
    target_sim_ns = int(round(duration_s * 1e9)) if (sim_time_duration and duration_s > 0.0) else 0
    try:
        assert proc.stdout is not None
        for line in proc.stdout:
            yield line
            if target_sim_ns > 0:
                env = parse_contact_message(line)
                if env is not None and env["sim_ns"] > 0:
                    if start_sim_ns is None or env["sim_ns"] < start_sim_ns:
                        start_sim_ns = env["sim_ns"]
                    elif env["sim_ns"] - start_sim_ns >= target_sim_ns:
                        break
            if deadline is not None and time.monotonic() >= deadline:
                break
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2.0)


def _iter_gt_zmq_lines(endpoint: str, duration_s: float, *, sim_time_duration: bool = False) -> Iterable[str]:
    try:
        import zmq
    except ImportError as exc:
        raise SystemExit(f"[record_contacts] REFUSED: pyzmq required for --gt-endpoint ({exc})")
    ctx = zmq.Context.instance()
    sock = ctx.socket(zmq.SUB)
    sock.setsockopt(zmq.SUBSCRIBE, b"")
    sock.setsockopt(zmq.RCVTIMEO, 250)
    sock.connect(endpoint)
    wall_cap = max(30.0, duration_s * 20.0) if sim_time_duration else duration_s
    deadline = time.monotonic() + wall_cap if duration_s > 0.0 else None
    start_sim_ns: int | None = None
    target_sim_ns = int(round(duration_s * 1e9)) if (sim_time_duration and duration_s > 0.0) else 0
    try:
        while True:
            if deadline is not None and time.monotonic() >= deadline:
                break
            try:
                frame = sock.recv()
            except zmq.Again:
                continue
            text = frame.decode("utf-8", errors="ignore")
            yield text
            if target_sim_ns > 0:
                env = parse_contact_message(text)
                if env is not None and env["sim_ns"] > 0:
                    if start_sim_ns is None or env["sim_ns"] < start_sim_ns:
                        start_sim_ns = env["sim_ns"]
                    elif env["sim_ns"] - start_sim_ns >= target_sim_ns:
                        break
    finally:
        sock.close(linger=0)


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Record and filter authoritative Gazebo contact JSON envelopes into contacts.jsonl."
    )
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--input", help="Path to JSONL file (or '-' for stdin) containing contact envelopes")
    src.add_argument("--gz-topic", default=None, help=f"Live Gazebo JSON topic (default: {AUTHORITATIVE_CONTACT_STREAM})")
    src.add_argument("--gt-endpoint", default=None, help="Live GZ_GROUND_TRUTH ZMQ endpoint (e.g. tcp://127.0.0.1:26595)")
    p.add_argument("--out", required=True, help="Output contacts.jsonl path")
    p.add_argument("--summary-out", default=None, help="Optional output path for availability/summary metadata JSON")
    p.add_argument("--robot", default="", help="Optional robot model name prefix filter (e.g. trolley_cart)")
    p.add_argument("--include-ground", action="store_true", help="Keep ground/wheel/caster contacts instead of filtering")
    p.add_argument("--duration-s", type=float, default=10.0, help="Capture duration in seconds for live topic/ZMQ sources")
    p.add_argument("--sim-time-duration", action="store_true", help="Measure --duration-s in simulated time from envelope sim_ns (for fast-forward runs)")
    p.add_argument("--require-available", action="store_true", help="Exit 1 if contacts_available is false")
    return p


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    out_jsonl = Path(args.out)
    summary_path = Path(args.summary_out) if args.summary_out else None

    if args.input is not None:
        stream_name = AUTHORITATIVE_CONTACT_STREAM
        if args.input == "-":
            lines: Iterable[str] = sys.stdin
            summary = record_contacts_from_lines(
                lines,
                out_jsonl,
                summary_path=summary_path,
                robot_prefix=args.robot,
                include_ground=args.include_ground,
                stream_name=stream_name,
            )
        else:
            in_path = Path(args.input)
            if not in_path.is_file():
                print(f"[record_contacts] REFUSED: input file not found: {in_path}", file=sys.stderr)
                return 2
            with in_path.open("r", encoding="utf-8", errors="replace") as fh:
                summary = record_contacts_from_lines(
                    fh,
                    out_jsonl,
                    summary_path=summary_path,
                    robot_prefix=args.robot,
                    include_ground=args.include_ground,
                    stream_name=stream_name,
                )
    elif args.gz_topic is not None:
        summary = record_contacts_from_lines(
            _iter_gz_topic_lines(args.gz_topic, args.duration_s, sim_time_duration=args.sim_time_duration),
            out_jsonl,
            summary_path=summary_path,
            robot_prefix=args.robot,
            include_ground=args.include_ground,
            stream_name=args.gz_topic,
        )
    else:
        summary = record_contacts_from_lines(
            _iter_gt_zmq_lines(args.gt_endpoint, args.duration_s, sim_time_duration=args.sim_time_duration),
            out_jsonl,
            summary_path=summary_path,
            robot_prefix=args.robot,
            include_ground=args.include_ground,
            stream_name=GROUND_TRUTH_CONTACT_STREAM,
        )

    print(json.dumps(summary, indent=2))
    if args.require_available and not summary["contacts_available"]:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
