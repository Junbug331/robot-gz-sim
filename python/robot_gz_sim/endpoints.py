"""Slot-aware GZS1 endpoint resolution and robot kinematics loaded from model.yaml."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Mapping

DEFAULT_PORTS: Mapping[str, int] = {
    "sim_clock": 26549,
    "wheel_state": 26550,
    "wheel_cmd": 26551,
    "lidar_0": 26560,
    "lidar_1": 26561,
    "imu": 26570,
    "depth_0": 26575,
    "depth_1": 26576,
    "lift_state": 26580,
    "lift_cmd": 26581,
    "arm_state": 26582,
    "arm_cmd": 26583,
    "gripper_state": 26584,
    "gripper_cmd": 26585,
    "camera_0": 26586,
    "camera_1": 26587,
    "camera_ctrl": 26590,
    "clock_sync": 26594,
    "ground_truth": 26595,
}

ROBOT_ALIASES: Mapping[str, str] = {
    "trolley": "trolley_cart",
    "smart_cart": "trolley_cart",
    "kt_cart": "trolley_cart",
    "lifter": "lifter_amr",
    "generic": "generic_diff_drive",
    "dual_lidar": "dual_lidar_amr",
    "arm": "arm_amr",
    "tb3": "tb3_pi_omx",
}


def canonical_robot_name(name: str) -> str:
    """Resolve user-friendly robot shorthand (e.g. 'smart_cart', 'lifter') to model name."""
    key = name.strip().lower()
    return ROBOT_ALIASES.get(key, key)


@dataclass(frozen=True, slots=True)
class SlotEndpoints:
    """Concrete ZeroMQ endpoints for one simulator slot (port shift = slot * 100)."""

    slot: int
    host: str
    sim_clock: str
    wheel_state: str
    wheel_cmd: str
    lidar_0: str
    lidar_1: str
    imu: str
    depth_0: str
    depth_1: str
    lift_state: str
    lift_cmd: str
    arm_state: str
    arm_cmd: str
    gripper_state: str
    gripper_cmd: str
    camera_0: str
    camera_1: str
    camera_ctrl: str
    ground_truth: str

    @classmethod
    def for_slot(
        cls,
        slot: int = 0,
        host: str = "127.0.0.1",
        *,
        overrides: Mapping[str, str] | None = None,
    ) -> "SlotEndpoints":
        if slot < 0:
            raise ValueError(f"slot must be >= 0, got {slot}")
        shift = slot * 100
        eps = {
            k: f"tcp://{host}:{port + shift}"
            for k, port in DEFAULT_PORTS.items()
            if k != "clock_sync"
        }
        if overrides:
            for k, v in overrides.items():
                if k not in eps:
                    raise ValueError(f"unknown endpoint override key: {k!r}")
                eps[k] = str(v)
        return cls(slot=slot, host=host, **eps)


@dataclass(frozen=True, slots=True)
class SensorMount:
    xyz_m: tuple[float, float, float]
    yaw_rad: float = 0.0
    upside_down: bool = False


@dataclass(frozen=True, slots=True)
class RobotKinematics:
    """Differential-drive kinematics and limits for one robot model."""

    model: str
    wheel_base_m: float
    wheel_radius_m: float
    max_wheel_speed_rad_s: float
    default_stop_decel_rad_s2: float
    sensors: Mapping[str, SensorMount] = field(default_factory=dict)

    @property
    def max_linear_mps(self) -> float:
        return self.max_wheel_speed_rad_s * self.wheel_radius_m

    @property
    def max_angular_rad_s(self) -> float:
        return 2.0 * self.max_linear_mps / self.wheel_base_m

    def twist_to_wheel_rad_s(
        self,
        linear_mps: float,
        angular_rad_s: float,
        *,
        clamp: bool = True,
    ) -> tuple[float, float]:
        """Convert body (v [m/s], w [rad/s]) to (left, right) wheel speeds [rad/s]."""
        if not (math.isfinite(linear_mps) and math.isfinite(angular_rad_s)):
            raise ValueError(f"non-finite twist ({linear_mps}, {angular_rad_s})")
        v_left = linear_mps - 0.5 * self.wheel_base_m * angular_rad_s
        v_right = linear_mps + 0.5 * self.wheel_base_m * angular_rad_s
        wl = v_left / self.wheel_radius_m
        wr = v_right / self.wheel_radius_m
        if clamp and self.max_wheel_speed_rad_s > 0.0:
            peak = max(abs(wl), abs(wr))
            if peak > self.max_wheel_speed_rad_s:
                scale = self.max_wheel_speed_rad_s / peak
                wl *= scale
                wr *= scale
        return (wl, wr)

    def wheel_rad_s_to_twist(
        self, left_rad_s: float, right_rad_s: float
    ) -> tuple[float, float]:
        """Convert (left, right) wheel speeds [rad/s] to body (v [m/s], w [rad/s])."""
        vl = left_rad_s * self.wheel_radius_m
        vr = right_rad_s * self.wheel_radius_m
        return (0.5 * (vl + vr), (vr - vl) / self.wheel_base_m)


_BUILTIN_KINEMATICS: Mapping[str, tuple[float, float, float, float]] = {
    "arm_amr": (0.565, 0.080, 24.0855, 18.9235),
    "compact_amr_wb461": (0.461, 0.080, 31.6833, 19.01),
    "compact_amr_wb474": (0.474, 0.080, 31.883, 19.1298),
    "dual_lidar_amr": (0.552, 0.080, 16.66, 9.9961),
    "generic_diff_drive": (0.500, 0.080, 25.0, 18.0),
    "lifter_amr": (0.605, 0.050, 40.0, 10.0),
    "tb3_burger_omx": (0.160, 0.033, 6.67, 22.0),
    "tb3_pi_omx": (0.288, 0.033, 7.88, 25.0),
    "tb3_pi_so101": (0.288, 0.033, 7.88, 25.0),
    "tb3_pi_tim571_so101": (0.288, 0.033, 7.88, 25.0),
    "trolley_cart": (0.264, 0.0855, 37.638, 130.0),
}


def find_repo_root() -> Path | None:
    """Locate the robot-gz-sim root directory (source checkout or /opt/gazebo_sim)."""
    here = Path(__file__).resolve()
    candidates = [
        here.parents[2],  # <repo>/python/robot_gz_sim/endpoints.py -> <repo>
        Path("/opt/gazebo_sim"),
    ]
    for root in candidates:
        if (root / "models").is_dir():
            return root
    return None


def list_builtin_robots() -> tuple[str, ...]:
    """Return canonical names of all built-in differential-drive robots."""
    return tuple(sorted(_BUILTIN_KINEMATICS.keys()))


def load_robot_kinematics(
    robot: str,
    *,
    repo_root: str | Path | None = None,
) -> RobotKinematics:
    """Load robot geometry/limits from models/<robot>/model.yaml with built-in fallback."""
    model = canonical_robot_name(robot)
    root = Path(repo_root) if repo_root is not None else find_repo_root()

    if root is not None:
        yaml_path = root / "models" / model / "model.yaml"
        if yaml_path.is_file():
            try:
                import yaml

                doc = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
                if isinstance(doc, dict) and isinstance(doc.get("geometry"), dict):
                    geom = doc["geometry"]
                    limits = doc.get("limits", {}) if isinstance(doc.get("limits"), dict) else {}
                    sensors_out: dict[str, SensorMount] = {}
                    raw_sensors = doc.get("sensors", {})
                    if isinstance(raw_sensors, dict):
                        for sname, sdata in raw_sensors.items():
                            if isinstance(sdata, dict) and "mount_xyz_m" in sdata:
                                xyz = sdata["mount_xyz_m"]
                                if isinstance(xyz, list) and len(xyz) == 3:
                                    sensors_out[str(sname)] = SensorMount(
                                        xyz_m=(float(xyz[0]), float(xyz[1]), float(xyz[2])),
                                        yaw_rad=float(sdata.get("mount_yaw_rad", 0.0)),
                                        upside_down=bool(sdata.get("upside_down", False)),
                                    )
                    return RobotKinematics(
                        model=model,
                        wheel_base_m=float(geom["wheel_base_m"]),
                        wheel_radius_m=float(geom["wheel_radius_m"]),
                        max_wheel_speed_rad_s=float(limits.get("max_wheel_speed_rad_s", 25.0)),
                        default_stop_decel_rad_s2=float(
                            limits.get("default_stop_decel_rad_s2", 18.0)
                        ),
                        sensors=sensors_out,
                    )
            except ImportError:
                pass

    if model not in _BUILTIN_KINEMATICS:
        raise KeyError(
            f"unknown robot {robot!r} (canonical={model!r}); known: {list_builtin_robots()}"
        )
    wb, wr, max_w, decel = _BUILTIN_KINEMATICS[model]
    return RobotKinematics(
        model=model,
        wheel_base_m=wb,
        wheel_radius_m=wr,
        max_wheel_speed_rad_s=max_w,
        default_stop_decel_rad_s2=decel,
    )
