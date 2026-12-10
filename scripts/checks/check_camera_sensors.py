#!/usr/bin/env python3
"""Fail-closed scanner for GPU-rendering Gazebo sensors in expanded SDF/URDF files.

Scans a world SDF (recursively resolving local <include><uri> models) and optional
expanded URDF files for GPU-rendering <sensor> types. Fails closed (exit 2) naming
the file and reason on any parse/read error, <xacro:include>, unresolved <include>,
or unexpanded xacro construct (xacro:* elements or $(...)/${...} substitutions).
"""

import argparse
import os
import re
import sys
from typing import List, Optional, Set
import xml.etree.ElementTree as ET

XACRO_NS = "http://www.ros.org/wiki/xacro"
GPU_RENDERING_SENSOR_TYPES = frozenset({
    "camera",
    "wideanglecamera",
    "rgbd_camera",
    "depth_camera",
    "gpu_lidar",
    "thermal_camera",
    "segmentation_camera",
    "boundingbox_camera",
})
XACRO_EXPR_RE = re.compile(r"\$\((?:arg|find|optenv|env)\b|\$\{[^}]+\}")


class GuardRefusal(Exception):
    """Raised when an input file cannot be safely verified (fail closed)."""


def _local_tag(tag: str) -> str:
    return tag.rsplit("}", 1)[1] if "}" in tag else tag


def _tag_namespace(tag: str) -> str:
    if tag.startswith("{") and "}" in tag:
        return tag[1:].split("}", 1)[0]
    return ""


def _resolve_include_uri(uri: str, base_dir: str, models_dir: Optional[str]) -> Optional[str]:
    if not uri:
        return None
    resource_dirs = [d for d in os.environ.get("GZ_SIM_RESOURCE_PATH", "").split(":") if d and os.path.isdir(d)]
    if uri.startswith("model://"):
        rel = uri[len("model://"):].strip("/")
        if not rel:
            return None
        roots = ([models_dir] if models_dir else []) + resource_dirs
        for root in roots:
            for cand in (os.path.join(root, rel, "model.sdf"), os.path.join(root, rel)):
                if os.path.isfile(cand):
                    return os.path.abspath(cand)
        return None
    if uri.startswith("file://"):
        cand = uri[len("file://"):]
        return os.path.abspath(cand) if os.path.isfile(cand) else None
    for root in [base_dir] + ([models_dir] if models_dir else []) + resource_dirs:
        for cand in (os.path.join(root, uri, "model.sdf"), os.path.join(root, uri)):
            if os.path.isfile(cand):
                return os.path.abspath(cand)
    return None


def scan_file(
    path: str,
    models_dir: Optional[str],
    seen: Set[str],
    found: List[str],
) -> None:
    abs_path = os.path.abspath(path)
    if abs_path in seen:
        return
    if not os.path.isfile(abs_path):
        raise GuardRefusal(f"unreadable or missing file '{abs_path}'")
    seen.add(abs_path)

    if abs_path.endswith(".xacro"):
        raise GuardRefusal(
            f"unexpanded xacro file '{abs_path}' (expand xacro to URDF/SDF before camera-sensor check)"
        )

    try:
        root = ET.parse(abs_path).getroot()
    except (ET.ParseError, OSError) as exc:
        raise GuardRefusal(f"XML parse error in '{abs_path}': {exc}") from exc

    base_dir = os.path.dirname(abs_path)
    for elem in root.iter():
        ns = _tag_namespace(elem.tag)
        tag = _local_tag(elem.tag)

        # Refuse xacro:include explicitly by name before generic unexpanded xacro checks.
        if (ns == XACRO_NS and tag == "include") or (tag == "include" and "filename" in elem.attrib):
            target = (elem.attrib.get("filename") or "").strip() or "<missing filename>"
            raise GuardRefusal(
                f"xacro include in '{abs_path}': <xacro:include filename='{target}'> "
                "(cannot verify unexpanded xacro include)"
            )

        # Refuse any other unexpanded xacro element (e.g. xacro:if, xacro:macro, xacro:property, xacro:arg).
        if ns == XACRO_NS or elem.tag.startswith("xacro:"):
            raise GuardRefusal(
                f"unexpanded xacro element <xacro:{tag}> in '{abs_path}' "
                "(expand xacro to URDF/SDF before camera-sensor check)"
            )

        # Refuse unexpanded xacro substitutions in attribute values or element text.
        for attr_k, attr_v in elem.attrib.items():
            match = XACRO_EXPR_RE.search(attr_v)
            if match:
                raise GuardRefusal(
                    f"unexpanded xacro expression '{match.group(0)}' in attribute '{attr_k}' of '{abs_path}'"
                )
        if elem.text:
            match = XACRO_EXPR_RE.search(elem.text)
            if match:
                raise GuardRefusal(
                    f"unexpanded xacro expression '{match.group(0)}' in <{tag}> of '{abs_path}'"
                )

        if tag == "sensor":
            stype = (elem.attrib.get("type") or "").strip().lower()
            if stype in GPU_RENDERING_SENSOR_TYPES:
                sname = (elem.attrib.get("name") or "unnamed").strip()
                found.append(f"{sname}({stype})")
        elif tag == "include":
            uri_text = ""
            for child in elem:
                if _local_tag(child.tag) == "uri" and child.text:
                    uri_text = child.text.strip()
                    break
            resolved = _resolve_include_uri(uri_text, base_dir, models_dir)
            if resolved is None:
                raise GuardRefusal(
                    f"unresolved <include> uri='{uri_text}' in '{abs_path}' "
                    "(cannot verify included model for camera sensors)"
                )
            scan_file(resolved, models_dir, seen, found)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", required=True, help="Path to world SDF file")
    parser.add_argument("--models-dir", default="", help="Local models directory for model:// URIs")
    parser.add_argument("--urdf", action="append", default=[], help="Optional expanded URDF/SDF file(s)")
    args = parser.parse_args(argv)

    models_dir = os.path.abspath(args.models_dir) if args.models_dir else None
    seen: Set[str] = set()
    found: List[str] = []
    try:
        scan_file(args.world, models_dir, seen, found)
        for urdf_path in args.urdf:
            scan_file(urdf_path, models_dir, seen, found)
    except GuardRefusal as exc:
        print(f"[check_camera_sensors] REFUSED: {exc}", file=sys.stderr)
        return 2

    if found:
        print(",".join(found))
    return 0


if __name__ == "__main__":
    sys.exit(main())
