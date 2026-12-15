#!/usr/bin/env python3
"""Enforce strict module boundaries and zero hardcoded user/workspace paths in robot-gz-sim.

Core simulator directories (models, worlds, plugins, policy, cpp, ros2_ws, ros2_adapters,
ros2_examples, scripts, tools, fleets, sim.sh) must stay 100% client-agnostic:
  - zero references to 'agent_drive'
  - zero hardcoded machine/workspace paths (/home/<user>, /root/agent_drive, agent_drive_ws)
Adapter scripts and adapter tests must also avoid hardcoded user/workspace paths.
"""

from __future__ import annotations

from pathlib import Path
import re
import unittest


REPO_ROOT = Path(__file__).resolve().parents[2]

CORE_DIRS = (
    "cpp",
    "fleets",
    "models",
    "plugins",
    "policy",
    "ros2_adapters",
    "ros2_examples",
    "ros2_ws",
    "scripts",
    "tools",
    "worlds",
)
CORE_FILES = ("sim.sh", "CMakeLists.txt")

TEXT_SUFFIXES = {
    ".py", ".sh", ".bash", ".cpp", ".cc", ".c", ".h", ".hpp",
    ".cmake", ".txt", ".yaml", ".yml", ".json", ".sdf", ".xacro", ".xml", ".md",
}

FORBIDDEN_HARDCODED_PATTERNS = (
    re.compile(r"/home/[A-Za-z0-9_.-]+/"),
    re.compile(r"\bagent_drive_ws\b"),
)

FORBIDDEN_CORE_CLIENT_PATTERN = re.compile(r"\bagent_drive\b")


def _iter_text_files(base: Path) -> list[Path]:
    out: list[Path] = []
    if base.is_file():
        return [base]
    if not base.is_dir():
        return out
    for p in sorted(base.rglob("*")):
        if not p.is_file():
            continue
        if any(part in (".git", "__pycache__", "build", "install", "log") for part in p.parts):
            continue
        if p.name == "test_module_boundaries.py":
            continue
        if p.suffix.lower() in TEXT_SUFFIXES or p.name in ("CMakeLists.txt", "Dockerfile", "sim.sh"):
            out.append(p)
    return out


class TestModuleBoundaries(unittest.TestCase):
    def test_core_has_no_agent_drive_references(self) -> None:
        hits: list[str] = []
        targets = [REPO_ROOT / d for d in CORE_DIRS] + [REPO_ROOT / f for f in CORE_FILES]
        for t in targets:
            for p in _iter_text_files(t):
                text = p.read_text(encoding="utf-8", errors="replace")
                for lineno, line in enumerate(text.splitlines(), start=1):
                    if FORBIDDEN_CORE_CLIENT_PATTERN.search(line):
                        rel = p.relative_to(REPO_ROOT)
                        hits.append(f"{rel}:{lineno}: {line.strip()[:120]}")
        self.assertEqual(hits, [], "Core simulator files must not reference 'agent_drive':\n" + "\n".join(hits))

    def test_core_and_adapter_scripts_have_no_hardcoded_user_paths(self) -> None:
        hits: list[str] = []
        targets = (
            [REPO_ROOT / d for d in CORE_DIRS]
            + [REPO_ROOT / f for f in CORE_FILES]
            + [REPO_ROOT / "adapters" / "agent_drive" / "scripts"]
            + [REPO_ROOT / "adapters" / "agent_drive" / "tests"]
        )
        for t in targets:
            for p in _iter_text_files(t):
                text = p.read_text(encoding="utf-8", errors="replace")
                for lineno, line in enumerate(text.splitlines(), start=1):
                    for pat in FORBIDDEN_HARDCODED_PATTERNS:
                        if pat.search(line):
                            rel = p.relative_to(REPO_ROOT)
                            hits.append(f"{rel}:{lineno}: {line.strip()[:120]}")
                    if p.suffix in (".sh", ".py") and "/root/agent_drive" in line and "AGENT_DRIVE_CONTAINER_SRC" not in line:
                        rel = p.relative_to(REPO_ROOT)
                        hits.append(f"{rel}:{lineno} (hardcoded /root/agent_drive): {line.strip()[:120]}")
        self.assertEqual(hits, [], "Hardcoded user/workspace paths found:\n" + "\n".join(hits))


if __name__ == "__main__":
    unittest.main()
