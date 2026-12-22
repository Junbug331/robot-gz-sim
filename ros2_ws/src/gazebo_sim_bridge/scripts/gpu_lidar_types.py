"""Shared 2D pose and angle/seed helpers for GPU 2D LiDAR modules."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

_TWO_PI = 2.0 * math.pi
_K_GHOST_SEED_SALT = 0x47485354
_K_ROTOR_SEED_SALT = 0x524F544F


def wrap_pi(angle_rad: float) -> float:
    w = (angle_rad + math.pi) % _TWO_PI
    return w - math.pi


def wrap_pi_array(angles_rad: np.ndarray) -> np.ndarray:
    return np.mod(angles_rad + math.pi, _TWO_PI) - math.pi


def derive_sub_seed(base_seed: int, salt: int) -> int:
    s = ((int(base_seed) & 0xFFFFFFFF) ^ (int(salt) & 0xFFFFFFFF)) & 0xFFFFFFFF
    s = ((s * 0x9E3779B1) ^ (s >> 16)) & 0xFFFFFFFF
    return s if s != 0 else 1



@dataclass(frozen=True)
class Pose2D:
    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0


