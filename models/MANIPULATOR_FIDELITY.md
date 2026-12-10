# Manipulator Fidelity Evidence (`sim/robot-gz-sim/models/arm_amr/`, 6-DOF Arm)

Every 6-DOF manipulator kinematics, trajectory, and joint-sensor parameter in `sim/robot-gz-sim/` records its provenance or is marked **`UNKNOWN`** with the measurement that settles it.

| Parameter | Value | Basis / Provenance |
|---|---|---|
| Joint chain (`arm_base_joint`, `arm_j1..arm_j6`) | `d1=0.152 m`, `a2=-0.425 m`, `a3=-0.395 m`, `d4=0.102 m`, `d5=-0.102 m`, `d6=0.100 m`; mount `(-0.260, 0.0, 0.5245) m`, `yaw=pi` | 6-DOF modified-DH kinematic table pinned to `< 1e-5 m` across `zero`, `ready`, `home` checkpoints in both `test_arm_amr_fk.py` and `test_arm_kinematics_and_encoder.cpp` |
| Joint limits & velocity/accel bounds | `[-175, +175] deg`, `max_vel = 180 deg/s`, `max_accel = 180 deg/s^2`, synchronized trapezoidal profile + `limit + 1e-6` fault latch | Catalog joint limits & `ArmTrajectoryController.h` (`test_arm_trajectory_policy.cpp`) |
| Wire cadence & freshness | `50 Hz` state (`GZS1`), `50 ms` ahead / `500 ms` stale command refusal | `Gzs1ArmPlugin.cpp` & `ArmTrajectoryController.h` |
| Joint encoder noise (`joint_pos_noise_std_rad`, `joint_vel_noise_std_rad_s`), resolution (`joint_encoder_ticks_per_rev`), gear backlash (`joint_backlash_half_rad`) | Default `0.0` / `0` (configurable opt-in SDF tags on `Gzs1ArmPlugin`) | **`UNKNOWN`** on the physical 6-DOF unit — settle via static hold (noise sigma & LSB) and bidirectional reversal repeatability test (backlash deadzone) |
| Link masses, inertias, and joint torque/effort readout | Link masses `0.5–6.0 kg` placeholders; wire `effort_nm = 0.0` (velocity servo) | **`UNKNOWN`** — settle via CAD inertial table / torque telemetry capture |
