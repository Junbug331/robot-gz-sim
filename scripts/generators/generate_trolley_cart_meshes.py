#!/usr/bin/env python3
"""Wrapper entrypoint for models/trolley_cart/trolley_visuals.py."""

from __future__ import annotations

from pathlib import Path
import sys

_TROLLEY_DIR = Path(__file__).resolve().parents[2] / "models" / "trolley_cart"
if str(_TROLLEY_DIR) not in sys.path:
    sys.path.insert(0, str(_TROLLEY_DIR))

from trolley_visuals import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
