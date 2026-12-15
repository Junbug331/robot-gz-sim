#!/usr/bin/env python3
"""Print the ready-to-copy manual agent_drive_web_live command for a standalone robot-gz-sim session.

Dynamically discovers the adapter config and optional tools folder from robots/*.robot.yaml
and config/*/main.yaml with zero hardcoded host or repository paths.
"""

from __future__ import annotations

import os
from pathlib import Path
import re
import sys


def _resolve_profile(adapter_dir: Path, query: str) -> str | None:
    cfg_root = adapter_dir / "config"
    if (cfg_root / query / "main.yaml").is_file():
        return query
    robots_dir = adapter_dir / "robots"
    if not robots_dir.is_dir():
        return None
    matches: list[str] = []
    for rf in sorted(robots_dir.glob("*.robot.yaml")):
        text = rf.read_text(encoding="utf-8", errors="replace")
        m = re.search(r"^\s*sim_model\s*:\s*['\"]?([A-Za-z0-9_.-]+)['\"]?", text, re.M)
        if m and m.group(1) == query:
            stem = rf.name[:-len(".robot.yaml")]
            if (cfg_root / stem / "main.yaml").is_file():
                matches.append(stem)
    return matches[0] if matches else None


def main(argv: list[str]) -> int:
    query = argv[1].strip() if len(argv) > 1 else ""
    repo_name = argv[2].strip() if len(argv) > 2 else ""
    if not query:
        return 0

    adapter_dir = Path(__file__).resolve().parent.parent
    sim_dir = adapter_dir.parent.parent
    if not repo_name:
        repo_name = sim_dir.name

    profile = _resolve_profile(adapter_dir, query)
    if not profile:
        return 0

    profile_dir = adapter_dir / "config" / profile
    main_yaml = profile_dir / "main.yaml"

    ws_root = os.environ.get("AGENT_DRIVE_CONTAINER_WORKSPACE", "/root/workspace").rstrip("/")
    cfg_rel = main_yaml.relative_to(sim_dir).as_posix()
    cfg_in_container = f"{ws_root}/{repo_name}/{cfg_rel}"

    tools_dir = profile_dir / "tools"
    if tools_dir.is_dir():
        tools_rel = tools_dir.relative_to(sim_dir).as_posix()
        tools_in_container = f"{ws_root}/{repo_name}/{tools_rel}"
        print(
            f"  Manual client (inside container): "
            f"AGENT_DRIVE_TOOLS_DIR={tools_in_container} "
            f"./build/app/agent_drive_web_live {cfg_in_container} --config-selected"
        )
    else:
        print(
            f"  Manual client (inside container): "
            f"./build/app/agent_drive_web_live {cfg_in_container} --config-selected"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
