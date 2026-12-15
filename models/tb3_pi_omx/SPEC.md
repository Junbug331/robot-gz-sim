# Model Spec — `tb3_pi_omx`

TurtleBot3 Waffle Pi mobile base paired with ROBOTIS OpenMANIPULATOR-X (4-DOF arm + 1-DOF symmetric parallel gripper) and a zero-occlusion gripper-mounted Intel RealSense D435.

- **Base:** Waffle Pi (`0.288 m` track, `0.033 m` wheel radius, 2× XM430-W210-T, `4096` ticks/rev, `7.88 rad/s` max, 2 rear ball casters at `(-0.177, ±0.064, 0.005) m`).
- **Arm:** OpenMANIPULATOR-X (`joint1..joint4`, wire `model_id = "openmanip_x"`, mounted on `base_link` at `(-0.092, 0.0, 0.094) m`).
- **Gripper:** Symmetric parallel 2-finger (`gripper_left_joint` + mimic `gripper_right_joint`, `[-0.010, +0.019] m` joint travel = `[0.020, 0.078] m` inner pad span, high-friction `mu=1.8` pads, GZS1 `26584/26585`).
- **Wrist RGB-D:** Intel RealSense D435 on `link5` at `(0.065, 0.0, 0.052) m` (`50 mm` baseline, `t_color_from_depth_opt_m = [+0.015, 0, 0]`, `640×480 @ 30 Hz` default, `min_depth_m = 0.195 m`, no internal IMU).
- **Stock sensors:** OpenCR 1.0 ICM-20648 IMU (`100 Hz` at `(0, 0, 0.078) m`) and swappable 360° 2D LiDAR at `(-0.024, 0, 0.132) m` (`lidar_model:=lds_02|ydlidar_tg50|ydlidar_tg15|rplidar_s3`, default `lds_02`).
