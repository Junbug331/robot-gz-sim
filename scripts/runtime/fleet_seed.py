"""Deterministic uint32 noise-seed derivation for multi-robot fleets (per robot and per sensor)."""

from __future__ import annotations

import hashlib

SENSOR_TAGS = (
    "wheel",
    "lidar_0",
    "lidar_1",
    "imu_model",
    "imu_jitter",
    "depth_0",
    "depth_1",
    "d455_front",
    "d455_back",
    "arm",
    "camera_0",
    "camera_1",
)


def sha256_u32(key: str) -> int:
    """Return a deterministic non-zero uint32 derived from SHA-256(key)."""
    digest = hashlib.sha256(key.encode("utf-8")).digest()
    val = int.from_bytes(digest[:4], "little")
    return val if val != 0 else 1


def derive_robot_seed(fleet_seed: int, robot_name: str, explicit_seed: int | None = None) -> int:
    """Return explicit uint32 robot seed when given, else deterministic SHA-256(fleet_seed:robot_name)."""
    if explicit_seed is not None:
        if isinstance(explicit_seed, bool) or not isinstance(explicit_seed, int):
            raise ValueError(f"noise_seed must be an integer, got {explicit_seed!r}")
        if explicit_seed < 1 or explicit_seed > 0xFFFFFFFF:
            raise ValueError(f"noise_seed {explicit_seed} out of range 1..4294967295")
        return explicit_seed
    return sha256_u32(f"{int(fleet_seed)}:{robot_name}")


def derive_sensor_seeds(robot_seed: int) -> dict[str, int]:
    """Derive independent non-zero uint32 seeds for every sensor on one robot."""
    return {tag: sha256_u32(f"{int(robot_seed)}:{tag}") for tag in SENSOR_TAGS}


def derive_d2d_seed(fleet_seed: int) -> int:
    """Derive deterministic uint32 RNG seed for the optional D2D link impairment proxy."""
    return sha256_u32(f"{int(fleet_seed)}:d2d")
