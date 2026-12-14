#!/usr/bin/env python3
"""Wrapper entrypoint for models/arm_amr/generate_arm_amr_meshes.py."""

from __future__ import annotations

from pathlib import Path
import sys

_ARM_DIR = Path(__file__).resolve().parents[2] / "models" / "arm_amr"
if str(_ARM_DIR) not in sys.path:
    sys.path.insert(0, str(_ARM_DIR))

from generate_arm_amr_meshes import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
