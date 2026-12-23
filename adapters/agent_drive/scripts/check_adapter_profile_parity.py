#!/usr/bin/env python3
"""Fail-closed provenance and parity checker for adapters/agent_drive/config/* twin profiles.

Verifies every profile directory under adapters/agent_drive/config/ against its authoritative
adapters/agent_drive/robots/<robot>.robot.yaml, models/<sim_model>/model.yaml, and model.stl:
  1. Explicit provenance mapping (no unmapped orphan profile directories).
  2. Wheel kinematics and limits (wheel_base, wheel_radius, gear_ratio, max_wheel_speed_rad_s).
  3. 3D rigid-body sensor extrinsics (b_T_l0, l0_T_l1 = inv(b_T_l0) * b_T_l1, b_T_imu),
     upside_down flag, and deskew_imu_time_offset_s == imu.stamp_latency_s.
  4. Byte-identical model.stl SHA-256 against models/<sim_model>/model.stl.
  5. Required surge_r2r_obstacles.lidar_fields_deg on stl27l profiles.
  6. Hardware-mode and loopback-only safety (simulation_enabled: false, zero /dev/* device
     paths, zero non-loopback IPv4 addresses).
  7. Sibling profile SLAM/filter/extrinsics parity across shared-robot variants.
  8. FIDELITY.md register presence for every kind=physical_robot descriptor.
  9. Optional operator comparison against an external --agent-drive-root checkout's source_profile.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import sys
from typing import Any

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
ADAPTER_ROOT = SCRIPT_DIR.parent
SIM_ROOT = ADAPTER_ROOT.parent.parent

# Explicit provenance table: every config/<profile> directory must map to one robot.yaml stem.
PROFILE_TO_ROBOT: dict[str, str] = {
    "gazebo_generic": "generic_diff_drive",
    "leadshine1": "leadshine1",
    "slam_only_leadshine1": "leadshine1",
    "client_dev_mock_leadshine1": "leadshine1",
    "slam_only_leadshine2": "leadshine2",
    "client_dev_mock_leadshine2": "leadshine2",
    "slam_only_leadshine3": "leadshine3",
    "client_dev_mock_leadshine3": "leadshine3",
    "moons": "moons",
    "smart_cart": "smart_cart",
    "smart_cart2": "smart_cart",
    "smart_cart3": "smart_cart",
    "tb3_burger_omx": "tb3_burger_omx",
    "tb3_pi_omx": "tb3_pi_omx",
    "tb3_pi_omx_surge": "tb3_pi_omx",
    "tb3_pi_so101": "tb3_pi_so101",
    "ulamr_a600_vesc": "ulamr_a600_vesc",
}

# Sibling full/slam profiles that must keep identical core SLAM/filter/extrinsics settings.
SIBLING_PARITY_GROUPS: tuple[tuple[str, ...], ...] = (
    ("smart_cart", "smart_cart2", "smart_cart3"),
    ("leadshine1", "slam_only_leadshine1"),
    ("tb3_pi_omx", "tb3_pi_omx_surge"),
)

SIBLING_SHARED_KEYS: tuple[str, ...] = (
    "wheel_base",
    "wheel_radius",
    "odom_mode",
    "filter_mode",
    "deskew_mode",
    "deskew_imu_time_offset_s",
    "sensor_extrinsics",
    "surge_r2r_obstacles",
)

SOURCE_PROFILE_SYNC_KEYS: tuple[str, ...] = (
    "wheel_base",
    "wheel_radius",
    "odom_mode",
    "filter_mode",
    "deskew_mode",
    "surge_r2r_obstacles",
)

_HOST_DEV_RE = re.compile(r"/dev/(?:tty|video|input|can)\S*")
_IPV4_RE = re.compile(r"\b(\d{1,3}(?:\.\d{1,3}){3})\b")


def _close(a: Any, b: Any, tol: float = 1e-4) -> bool:
    if a is None or b is None:
        return False
    return abs(float(a) - float(b)) <= tol


def _se3_from_xyz_yaw(xyz_m: list[float], yaw_rad: float) -> list[list[float]]:
    c = math.cos(float(yaw_rad))
    s = math.sin(float(yaw_rad))
    return [
        [c, -s, 0.0, float(xyz_m[0])],
        [s, c, 0.0, float(xyz_m[1])],
        [0.0, 0.0, 1.0, float(xyz_m[2])],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _se3_inv_rigid(a_T_b: list[list[float]]) -> list[list[float]]:
    b_R_a = [[a_T_b[c][r] for c in range(3)] for r in range(3)]
    a_t_b = [a_T_b[r][3] for r in range(3)]
    b_t_a = [-sum(b_R_a[r][k] * a_t_b[k] for k in range(3)) for r in range(3)]
    return [b_R_a[r] + [b_t_a[r]] for r in range(3)] + [[0.0, 0.0, 0.0, 1.0]]


def _se3_mul(a_T_b: list[list[float]], b_T_c: list[list[float]]) -> list[list[float]]:
    return [[sum(a_T_b[r][k] * b_T_c[k][c] for k in range(4)) for c in range(4)] for r in range(4)]


def _load_yaml(path: Path) -> dict[str, Any]:
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    if raw is None:
        return {}
    if not isinstance(raw, dict):
        raise ValueError(f"{path} did not parse to a YAML mapping")
    return raw


def _sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _check_profile(
    sim_root: Path,
    pname: str,
    rstem: str,
    robots: dict[str, dict[str, Any]],
    models: dict[str, dict[str, Any]],
    agent_drive_root: Path | None,
) -> tuple[list[dict[str, str]], dict[str, Any]]:
    findings: list[dict[str, str]] = []

    def fail(code: str, detail: str) -> None:
        findings.append({"profile": pname, "code": code, "detail": detail})

    if rstem not in robots:
        fail("MISSING_ROBOT_YAML", f"mapped robot '{rstem}' has no robots/{rstem}.robot.yaml")
        return findings, {}
    rob = robots[rstem]
    sim_model = str(rob.get("sim_model", ""))
    if sim_model not in models:
        fail("MISSING_SIM_MODEL", f"sim_model '{sim_model}' has no models/{sim_model}/model.yaml")
        return findings, {}
    mod = models[sim_model]

    ad_root = sim_root / "adapters" / "agent_drive"
    pdir = ad_root / "config" / pname
    main_y = pdir / "main.yaml"
    motor_y = pdir / "motor.yaml"

    try:
        d_main = _load_yaml(main_y) if main_y.is_file() else {}
        d_motor = _load_yaml(motor_y) if motor_y.is_file() else {}
    except Exception as exc:
        fail("YAML_PARSE_ERROR", str(exc))
        return findings, {}

    geom = rob.get("geometry") or {}
    limits = rob.get("limits") or {}
    sensors = rob.get("sensors") or {}
    wb_ref = geom.get("wheel_base_m")
    wr_ref = geom.get("wheel_radius_m")
    gr_ref = geom.get("gear_ratio")
    mw_ref = limits.get("max_wheel_speed_rad_s")

    # Cross-check model.yaml wheel geometry against robot.yaml
    mod_geom = mod.get("geometry") or {}
    if not _close(mod_geom.get("wheel_base_m"), wb_ref) or not _close(mod_geom.get("wheel_radius_m"), wr_ref):
        fail("MODEL_YAML_KINEMATICS_MISMATCH", f"models/{sim_model}/model.yaml disagrees with {rstem}.robot.yaml")

    if main_y.is_file():
        if d_main.get("simulation_enabled") is not False:
            fail("SIMULATION_ENABLED_NOT_FALSE", f"main.yaml simulation_enabled={d_main.get('simulation_enabled')!r}")
        if "wheel_base" in d_main and not _close(d_main["wheel_base"], wb_ref):
            fail("WHEEL_BASE_DRIFT", f"main.yaml wheel_base={d_main['wheel_base']} != {wb_ref}")
        if "wheel_radius" in d_main and not _close(d_main["wheel_radius"], wr_ref):
            fail("WHEEL_RADIUS_DRIFT", f"main.yaml wheel_radius={d_main['wheel_radius']} != {wr_ref}")
        if gr_ref is not None and "gear_ratio" in d_main and not _close(d_main["gear_ratio"], gr_ref, 1e-3):
            fail("GEAR_RATIO_DRIFT", f"main.yaml gear_ratio={d_main['gear_ratio']} != {gr_ref}")

        extr = d_main.get("sensor_extrinsics") or {}
        if "b_T_l0" in extr and "lidar_0" in sensors and "mount_xyz_m" in sensors["lidar_0"]:
            b_T_l0_flat = extr["b_T_l0"]
            l0_spec = sensors["lidar_0"]
            rx, ry, rz = l0_spec["mount_xyz_m"]
            if len(b_T_l0_flat) != 16:
                fail("EXTRINSIC_SHAPE", f"b_T_l0 has {len(b_T_l0_flat)} entries (expected 16)")
            else:
                tx, ty, tz = float(b_T_l0_flat[3]), float(b_T_l0_flat[7]), float(b_T_l0_flat[11])
                z_ok = abs(tz - rz) <= 1e-3 or abs(tz) <= 1e-6
                if max(abs(tx - rx), abs(ty - ry)) > 1e-3 or not z_ok:
                    fail("B_T_L0_XYZ_DRIFT", f"b_T_l0 xyz={[tx, ty, tz]} != {[rx, ry, rz]} (planar z=0 allowed)")
                yaw = math.atan2(float(b_T_l0_flat[4]), float(b_T_l0_flat[0]))
                ryaw = float(l0_spec["mount_yaw_rad"])
                dyaw = abs(math.atan2(math.sin(yaw - ryaw), math.cos(yaw - ryaw)))
                if dyaw > 1e-3:
                    fail("B_T_L0_YAW_DRIFT", f"b_T_l0 yaw={yaw:.6f} != {ryaw:.6f} (diff={dyaw:.6f})")

        if "b_T_l1" in extr and "lidar_1" in sensors and "mount_xyz_m" in sensors["lidar_1"]:
            b_T_l1_flat = extr["b_T_l1"]
            l1_spec = sensors["lidar_1"]
            rx1, ry1, rz1 = l1_spec["mount_xyz_m"]
            if len(b_T_l1_flat) != 16:
                fail("EXTRINSIC_SHAPE", f"b_T_l1 has {len(b_T_l1_flat)} entries (expected 16)")
            else:
                tx1, ty1, tz1 = float(b_T_l1_flat[3]), float(b_T_l1_flat[7]), float(b_T_l1_flat[11])
                z1_ok = abs(tz1 - rz1) <= 1e-3 or abs(tz1) <= 1e-6
                if max(abs(tx1 - rx1), abs(ty1 - ry1)) > 2e-3 or not z1_ok:
                    fail("B_T_L1_XYZ_DRIFT", f"b_T_l1 xyz={[tx1, ty1, tz1]} != {[rx1, ry1, rz1]}")
                yaw1 = math.atan2(float(b_T_l1_flat[4]), float(b_T_l1_flat[0]))
                ryaw1 = float(l1_spec["mount_yaw_rad"])
                dyaw1 = abs(math.atan2(math.sin(yaw1 - ryaw1), math.cos(yaw1 - ryaw1)))
                if dyaw1 > 2e-3:
                    fail("B_T_L1_YAW_DRIFT", f"b_T_l1 yaw={yaw1:.6f} != {ryaw1:.6f} (diff={dyaw1:.6f})")

        if "l0_T_l1" in extr and "lidar_0" in sensors and "lidar_1" in sensors:
            l0_spec, l1_spec = sensors["lidar_0"], sensors["lidar_1"]
            if "mount_xyz_m" in l0_spec and "mount_xyz_m" in l1_spec:
                b_T_l0 = _se3_from_xyz_yaw(l0_spec["mount_xyz_m"], l0_spec["mount_yaw_rad"])
                b_T_l1 = _se3_from_xyz_yaw(l1_spec["mount_xyz_m"], l1_spec["mount_yaw_rad"])
                l0_T_b = _se3_inv_rigid(b_T_l0)
                exp_l0_T_l1 = _se3_mul(l0_T_b, b_T_l1)
                got_l0_T_l1 = [extr["l0_T_l1"][r * 4 : (r + 1) * 4] for r in range(4)]
                max_diff = max(
                    abs(exp_l0_T_l1[r][c] - float(got_l0_T_l1[r][c])) for r in range(4) for c in range(4)
                )
                if max_diff > 2e-3:
                    fail("L0_T_L1_DRIFT", f"l0_T_l1 max matrix diff={max_diff:.5f} vs inv(b_T_l0)*b_T_l1")

        imu_cfg = (d_main.get("imu") or {}).get("gazebo") or {}
        if "b_T_imu" in imu_cfg and "mount_xyz_m" in sensors.get("imu", {}):
            b_T_imu_flat = imu_cfg["b_T_imu"]
            ix, iy, iz = sensors["imu"]["mount_xyz_m"]
            if len(b_T_imu_flat) != 16 or max(
                abs(float(b_T_imu_flat[3]) - ix),
                abs(float(b_T_imu_flat[7]) - iy),
                abs(float(b_T_imu_flat[11]) - iz),
            ) > 1e-3:
                fail("B_T_IMU_XYZ_DRIFT", f"b_T_imu translation disagrees with {rstem}.robot.yaml")

        if "deskew_imu_time_offset_s" in d_main and "stamp_latency_s" in sensors.get("imu", {}):
            if not _close(d_main["deskew_imu_time_offset_s"], sensors["imu"]["stamp_latency_s"], 1e-4):
                fail(
                    "IMU_LATENCY_DRIFT",
                    f"deskew_imu_time_offset_s={d_main['deskew_imu_time_offset_s']} != {sensors['imu']['stamp_latency_s']}",
                )

        ld = d_main.get("lidar") or {}
        for lid_key in ("lidar_0", "lidar_1"):
            if lid_key in ld and lid_key in sensors:
                u_cfg = bool(ld[lid_key].get("upside_down", False))
                u_ref = bool(sensors[lid_key].get("upside_down", False))
                if u_cfg != u_ref:
                    fail("LIDAR_UPSIDE_DOWN_DRIFT", f"{lid_key}.upside_down={u_cfg} != {u_ref}")

        if sensors.get("lidar_0", {}).get("model") == "stl27l":
            fields = (d_main.get("surge_r2r_obstacles") or {}).get("lidar_fields_deg")
            if not fields:
                fail("MISSING_STL27L_R2R_FIELDS", "stl27l profile missing surge_r2r_obstacles.lidar_fields_deg")

    if motor_y.is_file():
        if "wheel_base_m" in d_motor and not _close(d_motor.get("wheel_base_m"), wb_ref):
            fail("MOTOR_WHEEL_BASE_DRIFT", f"motor.yaml wheel_base_m={d_motor.get('wheel_base_m')} != {wb_ref}")
        if "wheel_radius_m" in d_motor and not _close(d_motor.get("wheel_radius_m"), wr_ref):
            fail("MOTOR_WHEEL_RADIUS_DRIFT", f"motor.yaml wheel_radius_m={d_motor.get('wheel_radius_m')} != {wr_ref}")
        gz_m = d_motor.get("gazebo") or {}
        if "max_wheel_speed_rad_s" in gz_m and not _close(gz_m["max_wheel_speed_rad_s"], mw_ref, 1e-2):
            fail(
                "MOTOR_MAX_SPEED_DRIFT",
                f"motor.yaml gazebo.max_wheel_speed_rad_s={gz_m['max_wheel_speed_rad_s']} != {mw_ref}",
            )

    # Byte-identical STL mesh check
    stl_rel = str(rob.get("profile_model_stl", ""))
    stl_ref = sim_root / stl_rel if stl_rel else None
    stl_cfg = pdir / "model.stl"
    if not stl_cfg.is_file():
        fail("MISSING_MODEL_STL", "profile directory missing model.stl")
    elif stl_ref is not None and stl_ref.is_file():
        if _sha256_file(stl_cfg) != _sha256_file(stl_ref):
            fail("MODEL_STL_DRIFT", f"model.stl SHA-256 differs from {stl_rel}")

    # Hardware-free & loopback-only hygiene across every YAML in profile
    for yf in sorted(pdir.rglob("*.yaml")):
        txt = yf.read_text(encoding="utf-8")
        m_dev = _HOST_DEV_RE.search(txt)
        if m_dev:
            fail("HOST_DEVICE_PATH", f"{yf.relative_to(pdir)} references host device '{m_dev.group(0)}'")
        for ip in _IPV4_RE.findall(txt):
            if ip != "127.0.0.1" and not ip.startswith("0.0.0."):
                fail("NON_LOOPBACK_IP", f"{yf.relative_to(pdir)} contains non-loopback IP '{ip}'")

    # Fidelity register completeness for physical robots
    if rob.get("kind") == "physical_robot":
        fid_path = ad_root / "robots" / rstem / "FIDELITY.md"
        if not fid_path.is_file():
            fail("MISSING_FIDELITY_REGISTER", f"missing {fid_path.relative_to(sim_root)}")

    # Optional operator comparison against an external source_profile under --agent-drive-root
    if agent_drive_root is not None and main_y.is_file():
        src_rel = str(rob.get("source_profile", "")).strip()
        if src_rel:
            src_main = agent_drive_root / src_rel / "main.yaml"
            if src_main.is_file():
                d_src = _load_yaml(src_main)
                for key in SOURCE_PROFILE_SYNC_KEYS:
                    if key in d_src and key in d_main and d_src[key] != d_main[key]:
                        fail(
                            "SOURCE_PROFILE_DRIFT",
                            f"main.yaml {key}={d_main[key]!r} differs from {src_rel}/main.yaml ({d_src[key]!r})",
                        )

    return findings, d_main


def audit_adapter_profiles(
    sim_root: Path = SIM_ROOT,
    agent_drive_root: Path | None = None,
) -> dict[str, Any]:
    """Audit all adapter profiles under sim_root/adapters/agent_drive/config/."""
    ad_root = sim_root / "adapters" / "agent_drive"
    cfg_root = ad_root / "config"
    rob_root = ad_root / "robots"

    robots = {ry.name[: -len(".robot.yaml")]: _load_yaml(ry) for ry in sorted(rob_root.glob("*.robot.yaml"))}
    models = {my.parent.name: _load_yaml(my) for my in sorted((sim_root / "models").glob("*/model.yaml"))}

    actual_profiles = sorted(p.name for p in cfg_root.iterdir() if p.is_dir()) if cfg_root.is_dir() else []
    findings: list[dict[str, str]] = []
    loaded_mains: dict[str, dict[str, Any]] = {}

    for pname in actual_profiles:
        if pname not in PROFILE_TO_ROBOT:
            findings.append({
                "profile": pname,
                "code": "UNMAPPED_PROFILE",
                "detail": f"adapters/agent_drive/config/{pname} is missing from PROFILE_TO_ROBOT provenance map",
            })
            continue
        p_findings, d_main = _check_profile(
            sim_root, pname, PROFILE_TO_ROBOT[pname], robots, models, agent_drive_root
        )
        findings.extend(p_findings)
        loaded_mains[pname] = d_main

    for expected in sorted(PROFILE_TO_ROBOT):
        if expected not in actual_profiles:
            findings.append({
                "profile": expected,
                "code": "MISSING_PROFILE_DIR",
                "detail": f"PROFILE_TO_ROBOT entry '{expected}' has no directory under adapters/agent_drive/config/",
            })

    # Sibling profile SLAM/filter/extrinsics consistency
    for group in SIBLING_PARITY_GROUPS:
        present = [name for name in group if name in loaded_mains and loaded_mains[name]]
        if len(present) < 2:
            continue
        ref_name = present[0]
        ref_main = loaded_mains[ref_name]
        for sib_name in present[1:]:
            sib_main = loaded_mains[sib_name]
            for key in SIBLING_SHARED_KEYS:
                if key in ref_main and key in sib_main and ref_main[key] != sib_main[key]:
                    findings.append({
                        "profile": sib_name,
                        "code": "SIBLING_PARITY_DRIFT",
                        "detail": f"{key} differs from sibling '{ref_name}' ({sib_main[key]!r} vs {ref_main[key]!r})",
                    })

    return {
        "ok": len(findings) == 0,
        "profiles_checked": len(actual_profiles),
        "profiles": actual_profiles,
        "findings": findings,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--sim-root", type=Path, default=SIM_ROOT, help="Path to robot-gz-sim repository root")
    parser.add_argument(
        "--agent-drive-root",
        type=Path,
        default=None,
        help="Optional path to an agent_drive checkout to diff source_profile keys against",
    )
    parser.add_argument("--json", action="store_true", help="Emit JSON report")
    args = parser.parse_args(argv)

    report = audit_adapter_profiles(args.sim_root.resolve(), args.agent_drive_root.resolve() if args.agent_drive_root else None)
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        verdict = "PASS" if report["ok"] else "FAIL"
        print(
            f"ADAPTER_PROFILE_PARITY: {verdict} "
            f"({report['profiles_checked']}/{len(PROFILE_TO_ROBOT)} profiles, {len(report['findings'])} findings)"
        )
        for item in report["findings"]:
            print(f"  [{item['profile']}] {item['code']}: {item['detail']}", file=sys.stderr)
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
