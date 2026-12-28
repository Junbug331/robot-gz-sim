# Precision Docking Worlds (`worlds/docking/`)

Frozen `10 m x 8 m` warehouse-style rooms for repeatable forward + backward precision docking (`+-5 mm` evaluation).

**No pre-built `.pcd` map is shipped here** (SLAM builds its own realistic noisy map by driving in mapping mode under `--realism standard`).

## Assets
- **Lifter (`lifter_amr`):**
  - World: `worlds/docking/precision_docking_lifter.sdf`
  - Nav graph (`nodes.json` schema, world frame): `worlds/docking/precision_docking_lifter_nodes.json`
  - Metadata (spawn pose, bay geometry, SHA-256): `worlds/docking/precision_docking_lifter_meta.json`
  - Spawn: `(0.0, 0.0, 0.0)` at node `3` (`gen_hub`)
  - Dock A (`id=1`, `forward`, East wall): `(4.000, 0.000, 0.0)` — nose `0.020 m` from charger face `x = 4.700 m`
  - Dock B (`id=2`, `backward`, North wall): `(0.000, 3.000, -1.5707963)` — tail `0.020 m` from charger face `y = 3.700 m`
- **Trolley Cart (`trolley_cart`):**
  - World: `worlds/docking/precision_docking_smart_cart.sdf`
  - Nav graph: `worlds/docking/precision_docking_smart_cart_nodes.json`
  - Metadata: `worlds/docking/precision_docking_smart_cart_meta.json`
  - Spawn: `(0.0, 0.0, 0.0)` at node `3` (`gen_hub`)
  - Dock A (`id=1`, `forward`, East wall): `(4.240, 0.000, 0.0)` — nose `+0.440 m` sits `0.020 m` from charger face `x = 4.700 m`
  - Dock B (`id=2`, `backward`, North wall): `(0.000, 3.305, -1.5707963)` — tail `-0.375 m` sits `0.020 m` from charger face `y = 3.700 m`
- **Real-Gap Variants (identical node graphs, real measured dock clearances for CP-on runs):**
  - **Lifter Real-Gap (`lifter_amr`):** `worlds/docking/precision_docking_lifter_realgap.{sdf,_nodes.json,_meta.json}` — Dock A `(4.000, 0.000, 0.0)` front face `4.680 m` to charger face `4.830 m` (`0.150 m` gap, East wall `5.130 m`); Dock B `(0.000, 3.000, -1.5707963)` rear face `3.680 m` to charger face `3.830 m` (`0.150 m` gap, North wall `4.130 m`); real `.93` map side clearances (`docking_test_2.pcd` / `battery_test_map.pcd`): right (`-y` robot) structure at `0.360 m` from body along `b_x in [+0.100, +0.750] m`, left (`+y` robot) structure at `0.500 m` from body along `b_x in [-0.680, +0.120] m` (forward exit open).
  - **Trolley Cart Real-Gap (`trolley_cart`):** `worlds/docking/precision_docking_smart_cart_realgap.{sdf,_nodes.json,_meta.json}` — Dock A `(4.240, 0.000, 0.0)` front face `4.680 m` to charger face `5.597 m` (`0.917 m` gap, East wall `5.897 m`); Dock B `(0.000, 3.305, -1.5707963)` rear face `3.680 m` to charger face `4.038 m` (`0.358 m` gap, North wall `4.338 m`); bay side walls removed.

## Slot-Checked Launch Recipe
```bash
./scripts/run_gazebo_sim.sh \
  --image ghcr.io/junbug331/gazebo_sim:latest --robot lifter_amr \
  --world worlds/docking/precision_docking_lifter.sdf \
  --realism standard --slot "${BUILDPOOL_SIM_SLOT:-0}" \
  --cpuset-cpus "${BUILDPOOL_SIM_CPUSET}" --expose-ground-truth \
  --ready-file /tmp/dock_run/ready.txt --run-meta-file /tmp/dock_run/meta.txt \
  -- spawn_x:=0.0 spawn_y:=0.0 spawn_yaw:=0.0 random_seed:=42
```
Record `true_poses.jsonl` from ZMQ `tcp://127.0.0.1:$((26595 + 100 * BUILDPOOL_SIM_SLOT))` (pass `--label buildpool_run=${BUILDPOOL_SIM_RUN_ID}` on any helper container using the Gazebo image), then verify slot/spawn/LiDAR identity with `scripts/runtime/check_slot_and_spawn.py`.
