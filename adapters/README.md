# Two-Shell Tutorial (`robot-gz-sim` + `agent_drive`)

Run `robot-gz-sim` on the host in **Shell 1**, and `agent_drive` inside its Docker container in **Shell 2**.

---

## 1. Build `agent_drive` Once (with Sim Devices)

Inside the `agent_drive` container:

```bash
cd /root/agent_drive
cmake -S . -B build -G Ninja -DBUILD_SIM_DEVICES=ON
cmake --build build --target agent_drive_web_live
```

---

## 2. Easy Two-Shell Workflow (`./sim.sh manual`)

### Shell 1 — Start the Simulator (Host)

Pick one robot example:

```bash
# Smart-Cart (2D LiDAR + IMU)
./sim.sh manual --robot smart_cart --world cluttered_indoor_room --realism realistic

# Lifter AMR (2x LiDAR + IMU + D455 depth + CAN lift)
./sim.sh manual --robot ulamr_a600_vesc --world rolltainer_real_rack --can-lift-deck --enable-depth --realism realistic

# TB3 Waffle Pi + OpenMANIPULATOR-X arm + gripper + wrist D435
./sim.sh manual --robot tb3_pi_omx --world calib --enable-arm --enable-gripper --enable-depth --enable-cameras --realism realistic

# TB3 Waffle Pi + SO-ARM101 arm + gripper + wrist D435
./sim.sh manual --robot tb3_pi_so101 --world calib --enable-arm --enable-gripper --enable-depth --enable-cameras --realism realistic

# Paired slam_only (LiDAR + IMU) + client_dev_mock (motor) on Leadshine rigs (leadshine1|2|3)
./adapters/agent_drive/scripts/run_gazebo_slam_only_pair.sh --robot leadshine1 --world calib --manual
```

When ready, Shell 1 prints `GAZEBO_MANUAL_READY` and a 1-line command for Shell 2.

### Shell 2 — Start `agent_drive` (Inside Container)

Copy-paste the line printed by Shell 1:

```bash
source /tmp/gazebo_robot_.../env.sh
cd "$AGENT_DRIVE_SIM_RUN_DIR"
/root/agent_drive/build/app/agent_drive_web_live "$AGENT_DRIVE_SIM_CONFIG" --port=$AGENT_DRIVE_SIM_PORT --config-selected
```

Open the Web UI at `http://127.0.0.1:9090`.

---

## 3. Direct Standalone Two-Shell Workflow (No Helper Script)

### Shell 1 — Standalone Simulator (Host)

```bash
./scripts/run_gazebo_sim.sh --gui --robot tb3_pi_omx --world calib \
  --enable-arm --enable-gripper --enable-depth --enable-cameras --realism realistic
```

### Shell 2 — `agent_drive` (Inside Container)

```bash
cd /root/agent_drive
AGENT_DRIVE_TOOLS_DIR=/root/workspace/robot-gz-sim/adapters/agent_drive/config/tb3_pi_omx/tools \
  ./build/app/agent_drive_web_live \
  /root/workspace/robot-gz-sim/adapters/agent_drive/config/tb3_pi_omx/main.yaml \
  --config-selected --port=9090
```

---

## 4. What Must Match

| Shell 1 (`robot-gz-sim`) | Shell 2 (`agent_drive`) |
|---|---|
| `--robot` model (`trolley_cart`, `lifter_amr`, `tb3_pi_omx`, `tb3_pi_so101`) | Matching profile (`smart_cart`, `ulamr_a600_vesc`, `tb3_pi_omx`, `tb3_pi_so101`) |
| `--world` SDF | Matching `.pcd` map for localization (or start in Mapping mode) |
| `--enable-arm` / `--enable-gripper` | `tool_capabilities.arm` / `gripper: true` + `tools/robot_manipulator/config.yaml` |
| `--enable-depth` / `--enable-cameras` | `camera_source: gazebo` + `camera_devices` (`[0]` RGB, `[-5]` front/wrist depth, `[-6]` rear depth) |
| `--can-lift-deck` | `tools/orgo_lift/config.yaml` with `interface: can2` (host needs `vcan` loaded) |
| `--slot 0` (ports `26550..26595`) | Loopback endpoints `127.0.0.1:26550..26595` |

---

## 5. Things to Watch Out For

- **Same machine & `--network=host`:** The `agent_drive` container must run with `--network=host` on the same host as Gazebo. Both share loopback `127.0.0.1` and the same system clock.
- **No `--simulate` flag:** Run `agent_drive` in hardware mode (`simulation_enabled: false`). Do not pass `--simulate`.
- **Keep `--config-selected`:** Prevents loading a stale saved profile from a previous session.
- **GPU for cameras / GPU depth:** `--enable-cameras` and `--enable-gpu-depth` require an NVIDIA GPU (`--gpu nvidia` or `--gpu auto`).
- **One robot per port slot:** If ports `26550..26595` are busy, stop old containers first (`./sim.sh down --all`) or use `--slot 1`.
- **Clean stop order:** Stop `agent_drive` (`Ctrl+C` in Shell 2) first, then stop Gazebo (`Ctrl+C` in Shell 1).

---

## 6. Live Sensor Testing (Optional Shell 3)

Unplug or replug simulated sensors while both shells keep running:

```bash
./sim.sh sensor status
./sim.sh sensor unplug imu
./sim.sh sensor replug imu
./sim.sh sensor unplug lidar_0
./sim.sh sensor replug lidar_0
```

More adapter details: [agent_drive/README.md](agent_drive/README.md) · [agent_drive/CONTRACT.md](agent_drive/CONTRACT.md)
