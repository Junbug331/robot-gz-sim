# Model Spec — `tb3_burger_omx`

TurtleBot3 Burger (lowered 3-tier manipulation stack) paired with ROBOTIS OpenMANIPULATOR-X (4-DOF arm + 1-DOF symmetric parallel gripper) and a zero-occlusion gripper-mounted Intel RealSense D435.

- **Base:** Burger (`0.160 m` track, `0.033 m` wheel radius, 2× XL430-W250-T, `4096` ticks/rev, `6.67 rad/s` max, 1 stock rear ball caster at `(-0.081, 0.0, 0.005) m`).
- **Stability / Anti-Tip Controls:** Because stock unballasted Burger (`~1.0 kg`, zero front casters) physically tips forward when OpenMANIPULATOR-X + D435 reaches forward (`x_cg > 0`), `tb3_burger_omx.urdf.xacro` enables `enable_front_anti_tip_caster:=true` (`(+0.038, 0.0, 0.0065) m`, `1.5 mm` ground clearance) and `rear_ballast_mass_kg:=0.35` (`(-0.085, 0.0, 0.030) m`) by default. Pass `stock_unballasted:=true` to disable both and reproduce raw stock-Burger forward tipping.
- **Arm & Gripper:** OpenMANIPULATOR-X (`joint1..joint4`, wire `model_id = "openmanip_x"`, mounted aft at `(-0.060, 0.0, 0.105) m`) + symmetric parallel 2-finger gripper (`26584/26585`).
- **Wrist RGB-D & Stock Sensors:** Wrist D435 on `link5` at `(0.065, 0.0, 0.052) m`, stock OpenCR 1.0 ICM-20648 IMU (`100 Hz` at `(-0.032, 0.0, 0.078) m`), and swappable 360° 2D LiDAR at `(+0.012, 0.0, 0.138) m` (`lds_02` default).
