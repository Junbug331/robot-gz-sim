# Model Sheet: `generic_diff_drive`

Generic configurable differential-drive simulator rig. Claims nothing about any physical robot.

| Parameter | Value | Basis / Provenance |
|---|---|---|
| Chassis box | `0.600 x 0.450 x 0.250 m` | Procedural primitive (`generic_diff_drive.urdf.xacro`) |
| Drive kinematics | `wheel_base = 0.50 m`, `wheel_radius = 0.08 m` | Synthetic generic defaults |
| Wheel limits | `max_wheel_speed = 25.0 rad/s`, `decel = 18.0 rad/s^2`, `max_watchdog_stop_s = 1.578 s` | Derived by `stop_bound_policy.py` |
| LiDAR / IMU | 360 deg 2160 beams @ 10 Hz / 100 Hz IMU | Synthetic generic defaults |
| External meshes | None (`0` STL files) | Pure SDF/URDF primitives |
