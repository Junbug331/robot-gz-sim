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

## Slot-Checked Launch Recipe
```bash
./scripts/run_gazebo_sim.sh \
  --image rovifylab/gazebo_sim:latest --robot lifter_amr \
  --world worlds/docking/precision_docking_lifter.sdf \
  --realism standard --slot "${BUILDPOOL_SIM_SLOT:-0}" \
  --cpuset-cpus "${BUILDPOOL_SIM_CPUSET}" --expose-ground-truth \
  --ready-file /tmp/dock_run/ready.txt --run-meta-file /tmp/dock_run/meta.txt \
  -- spawn_x:=0.0 spawn_y:=0.0 spawn_yaw:=0.0 random_seed:=42
```
Record `true_poses.jsonl` from ZMQ `tcp://127.0.0.1:$((26595 + 100 * BUILDPOOL_SIM_SLOT))` (pass `--label buildpool_run=${BUILDPOOL_SIM_RUN_ID}` on any helper container using the Gazebo image), then verify slot/spawn/LiDAR identity with `scripts/runtime/check_slot_and_spawn.py`.
