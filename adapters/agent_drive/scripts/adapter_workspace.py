"""Shared standalone + nested workspace resolver for adapters/agent_drive/scripts/.

Resolves SIM_DIR unconditionally from adapters/agent_drive/scripts/../../.. and resolves
AGENT_DRIVE_ROOT with deterministic precedence:
  1. explicit --agent-drive-root <path>
  2. AGENT_DRIVE_ROOT environment variable
  3. nested parent (SIM_DIR/../.. when parent dir is 'sim' and CMakeLists.txt + app/ exist)
  4. standalone sibling (SIM_DIR/../agent_drive when CMakeLists.txt + app/ exist)
  5. None (never falls back to SIM_DIR)
"""
from __future__ import annotations

import os
from collections.abc import Mapping
from pathlib import Path


class WorkspaceResolutionError(ValueError):
    """Raised when robot-gz-sim or agent_drive workspace validation fails."""


def is_agent_drive_root(path: Path) -> bool:
    return path.is_dir() and (path / "CMakeLists.txt").is_file() and (path / "app").is_dir()


def resolve_sim_dir(script_path: Path | str | None = None) -> Path:
    base = Path(os.path.abspath(str(script_path if script_path is not None else __file__)))
    script_dir = base if base.is_dir() else base.parent
    try:
        sim_dir = script_dir.parents[2]
    except IndexError as exc:
        raise WorkspaceResolutionError(f"cannot derive robot-gz-sim root from '{script_dir}'") from exc
    if not (sim_dir / "models").is_dir() or not (sim_dir / "scripts" / "run_gazebo_sim.sh").is_file():
        raise WorkspaceResolutionError(
            f"invalid robot-gz-sim checkout at '{sim_dir}' (missing models/ or scripts/run_gazebo_sim.sh)"
        )
    return sim_dir


def resolve_agent_drive_root(
    sim_dir: Path,
    explicit: str | Path | None = None,
    env: Mapping[str, str] | None = None,
) -> Path | None:
    env_map = os.environ if env is None else env
    if explicit is not None and str(explicit).strip():
        cand = Path(os.path.abspath(str(explicit).strip()))
        if not is_agent_drive_root(cand):
            raise WorkspaceResolutionError(
                f"--agent-drive-root '{explicit}' is not a valid agent_drive checkout (missing CMakeLists.txt or app/)"
            )
        return cand

    env_val = str(env_map.get("AGENT_DRIVE_ROOT", "")).strip()
    if env_val:
        cand = Path(os.path.abspath(env_val))
        if not is_agent_drive_root(cand):
            raise WorkspaceResolutionError(
                f"AGENT_DRIVE_ROOT='{env_val}' is not a valid agent_drive checkout (missing CMakeLists.txt or app/)"
            )
        return cand

    if sim_dir.parent.name == "sim":
        nested = sim_dir.parent.parent
        if is_agent_drive_root(nested):
            return nested

    sibling = sim_dir.parent / "agent_drive"
    if is_agent_drive_root(sibling):
        return sibling

    return None


def require_agent_drive_root(
    sim_dir: Path,
    explicit: str | Path | None = None,
    env: Mapping[str, str] | None = None,
    *,
    caller: str = "adapter",
) -> Path:
    root = resolve_agent_drive_root(sim_dir, explicit=explicit, env=env)
    if root is None:
        raise WorkspaceResolutionError(
            f"[{caller}] REFUSED: could not locate an agent_drive checkout "
            "(checked nested parent and sibling ../agent_drive). "
            "Pass --agent-drive-root <path> or set AGENT_DRIVE_ROOT=<path>."
        )
    return root
