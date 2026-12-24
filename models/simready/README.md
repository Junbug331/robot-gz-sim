# NVIDIA SimReady Warehouse Props (`models/simready/`)

Curated warehouse, cargo, safety, and parked-vehicle props converted offline from the
[NVIDIA SimReady Assets](https://huggingface.co/datasets/nvidia/simready-assets) dataset
(licensed under **Creative Commons Attribution 4.0 International — CC-BY-4.0**; see `LICENSE.txt`).

## Design Guarantees
- **Offline conversion only:** OpenUSD (`usd-core`), `Pillow`, and `pymeshlab` are used only offline via
  `scripts/generators/simready_to_gazebo.py` and are never installed inside the simulator runtime image.
- **Primitive-only collisions:** Every model uses `<box>` or `<cylinder>` collision geometry for full
  compatibility with `SweptLidarPlugin` and fast DART physics (`check_world_primitives.py` green).
- **Static by default:** All background warehouse props default to `<static>true</static>` to keep
  headless simulation at real-time (`RTF >= 0.99`).
- **Self-contained URIs:** All visual `.obj` meshes and PBR textures use
  `file:///opt/gazebo_sim/models/simready/<asset>/...` URIs validated by `check_gazebo_sim_meshes.py`.

## Usage in SDF Worlds
Include any asset via:
```xml
<include>
  <uri>model://simready/pallet_a01</uri>
  <name>pallet_01</name>
  <pose>2.0 1.5 0 0 0 0</pose>
</include>
```
See `worlds/warehouse/simready_warehouse_showcase.sdf` for a complete showcase world containing all Pack B models,
and `manifest.json` for exact converted dimensions, triangle counts, and disk sizes.
