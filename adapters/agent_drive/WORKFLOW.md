# Running the rolltainer room with a separate product process

Use the standalone simulator checkout for changes. An integration checkout should pin the tested revision. A clean published checkout may lack local changes. Check the actual plugin, bridge and world hashes before collecting evidence. A local model overlay does not replace compiled plugins.

## Prepare a matching map once

From the standalone repository on the Docker host, with the adjacent product checkout and existing product map tools, run

```bash
export AGENT_DRIVE_ROOT="$HOME/agent_drive_ws/agent_drive"
bash adapters/agent_drive/scripts/build_rolltainer_map.sh "$AGENT_DRIVE_ROOT/maps/gz_rolltainer"
```

Use a fresh destination. The exporter supports the static surfaces in this room. The moving rack and robot stay out of the map. The product p2d_extract_map tool fits the floor and extracts a 120 ± 50 mm slice. SURGE uses the companion 3D obstacle tiles and topology. The emitted 2D PCD and 3D PCD share world XY in meters. For a private run, point the builder to a fresh scratch directory instead and stage the checked folder with

```bash
python3 adapters/agent_drive/scripts/stage_rolltainer_map.py "$export_root/gz_rolltainer" \
  worlds/rolltainer/rolltainer_real_rack.sdf "$run_root/maps"
```

This checks the exact SDF digest and map inputs. Keep the entire folder together. Regenerate when the world changes. A world file digest alone cannot cover external includes. Only use the self-contained room here.

## Start the two processes

1. In a simulation-only environment start the world and robot. The baseline is
   ```bash
   ./sim.sh --sim-only --headless --gpu cpu --robot lifter --world rolltainer/rolltainer_real_rack.sdf --local-assets --enable-depth --enable-sim-clock
   ```
   This selects analytic depth. Verify relay endpoints, advancing clock and fresh wheel, scan and IMU frames. Match the profile to the actual relay transport. For direct loopback use the same private network namespace, no host port bindings and only virtual CAN. Do not connect a physical backend. The clock is progress evidence. Measure receipt age on the same host monotonic clock.
2. Start a Gazebo-enabled product build with the matching virtual device profile. For web_live use an explicit profile with --config-selected or a fresh --device-state-dir without a profile. A previously used state directory can restore devices. In Device Setup activate the virtual profile, Apply, wait for /api/devices/apply to report applied and verify fresh frames. Applying reconnects devices. Avoid the product's internal --simulate mode. Check channel order and sensor transforms against scripts/checks/lifter_transforms.py.
3. Select maps/gz_rolltainer/gz_rolltainer_2d.pcd in the map chooser and initialize localization at the actual world spawn, nominally x and y zero, yaw zero. Manual selection does not check the world digest. Check scan-to-wall agreement and pose against independent Gazebo truth before planning. Verify SURGE loaded the matching tiles and topology and check the planned path against the room. Preserve collision prevention and observe the moving rack through sensors.
4. For localization alone, slam_only needs a positional profile. Ensure the paired client supplies the same wheel velocity and timebase. The standard client_dev mock has synthetic wheel behavior. Never run two wheel producers. This path does not run SURGE or the motor loop.

The optional run_gazebo_robot.sh adapter can stage a matching --map-folder for combined launches. Product setup, mapping and staging belong here. The simulator core never loads the product profile or map. A passing transport test leaves UI activation, localization, planning and collision decisions to verify in the product.
