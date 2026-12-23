# Model Spec — `tb3_pi_so101`

TurtleBot3 Waffle Pi mobile base paired with the SO-ARM101 Follower Pro kit (6× Feetech STS3215 12V 1:345, 5-DOF arm + 1-DOF revolute jaw gripper) and a zero-occlusion gripper-mounted Intel RealSense D435.

- **Base:** Waffle Pi (`0.288 m` track, `0.033 m` wheel radius, 2× XM430-W210-T, `4096` ticks/rev, `7.88 rad/s` max, 2 rear ball casters at `(-0.177, ±0.064, 0.005) m`).
- **Arm:** SO-ARM101 Follower (`shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`; wire `model_id = "so_arm101"`, mounted at `(-0.165, 0.0, 0.101) m` matching `config/TurtleBot3-SO101`; kinematics & Apache-2.0 visual STLs from `TheRobotStudio/SO-ARM100` `so101_new_calib.urdf` with primitive DART collisions).
- **Gripper:** 1-DOF revolute jaw (`gripper`, `[-0.174533, +1.74533] rad`, high-friction `mu=1.8` fixed & moving jaw pads, GZS1 `26584/26585`).
- **Wrist RGB-D & Stock Sensors:** Wrist D435 on `gripper_link` at `(-0.054, 0.0, -0.032) m, rpy=(0, +pi/2, 0)`, stock OpenCR 1.0 ICM-20648 IMU (`100 Hz` at `(0, 0, 0.078) m`), and swappable 360° 2D LiDAR at `(-0.024, 0, 0.132) m` (`lds_02` default).
