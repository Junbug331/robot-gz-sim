# Private rolltainer camera comparison

Use a disposable Jetty simulator with matching DepthCameraPlugin, SweptLidarPlugin,
gazebo_sim_link_bridge_node and d455_depth_processor_node. Record their hashes,
the selected world digest and the image ID. No product or physical interface
should be running in the namespace. The recorder moves and removes simulated
objects. Start each suite in a fresh world.

For a direct, isolated run inside the ROS environment, use absolute launch and
world paths. The following assumes the checkout is the working directory.

```bash
world="$PWD/worlds/rolltainer/rolltainer_real_rack.sdf"
launch="$PWD/ros2_ws/src/gazebo_sim_bridge/launch/generic_diff_drive_sim.launch.py"
ros2 launch "$launch" robot:=lifter_amr world:="$world" headless:=true \
  enable_depth:=true enable_sim_clock:=true depth_source:=d455 d455_depth_width:=640
```

In a second shell in the same private simulator, run

```bash
run=$(mktemp -d)
world="$PWD/worlds/rolltainer/rolltainer_real_rack.sdf"
python3 -B scripts/checks/lifter_transforms.py > "$run/tf.json"
python3 -Bu scripts/checks/rack_depth_replay.py "$world" "$run/tf.json" "$run/capture" \
  --disposable-scene --width 640
```

Use the running world file as the first argument. The tool records that input,
the current optical transforms and independent pose snapshots. Check the launch
digest against the saved input. The stock rack starts at x 1.500 m. The next
positions are 1.353 and 1.349 m, then 1.753 m and absent. These are test positions.
A wheel fit can shift with caster direction. It does not define the frame center.
The XY bands count all depths and a separate diagnostic subset above 100 mm
using every fourth pixel starting at (2,2) on rendered frames. The analytic
comparison uses every pixel. No product filtering or stop verdict is applied.

Add `--controls` on a fresh run for a separate suite with the rack removed.
It inserts thin targets at the specified return coordinates, a farther patch,
a visible control with removal and restoration and a rear control. Target shapes
are synthetic. The scan plane is below each patch. Use width 848 on both commands
for the wider comparison. For the analytic baseline set `depth_source:=analytic`,
omit the launch width, and pass `--width 64` to the recorder.

Each case folder has original little-endian type 8 packets named by ID and
sequence. The two lists in frames.json hold filenames, timestamps and matching
rendered K. See PROTOCOL.md for the time domains. Compare streams within their own
timebase. No steady camera exposure stamp is available for rendered frames.
The matched subset is for comparing images. Use the complete timing.txt stream
to measure delivery rates. Use the optional separate read-only observer

```bash
timeout 100 python3 -B scripts/checks/rack_truth.py "$run/world.jsonl" --seconds 90
```

It records Gazebo scene time, monotonic observation receipt and poses. Links are
relative to their model. Compose each with its model pose for world coordinates.
The stock world exposes no contact-force stream. Deck travel alone cannot prove
load support. Check rack rise, four wheel heights and return to floor independently.

## Collect simultaneous streams

Inside the same simulator set RT_NONCE to a fresh run token before starting the
producer. Use one value throughout the trial. Start the timing observer before
the packet tap and keep it active through the final hold. For example, in
the simulator shell with a fresh run directory and both rendered cameras live

```bash
python3 -Bu scripts/checks/rack_timing.py "$run/meta" --seconds 90 &
observer=$!
sleep 2
python3 -Bu scripts/checks/rack_streams.py "$run/tap" --seconds 60 --width 640
sleep 1
touch "$run/meta/finish"
wait "$observer"
python3 -B scripts/checks/rack_timing.py "$run/meta" --verify "$run/tap/index.jsonl"
```

The tap stores original LiDAR and camera packets separately. Other packets
are concatenated in fast.bin, indexed by byte offset and length. Each row
in index.jsonl has the port, sequence and subscriber monotonic receipt.
Use timing.jsonl to join by run token, sensor ID, sequence and bridge stamp,
then info.jsonl by run token, sensor ID, simulation stamp and optical frame.
Transfer only consistently pseudonymized run tokens. The observer checks frame
identity, stable calibration, gaps and missing joins on the measured interval.
Independent truth is for scoring only. Record the sample interval used for each
scene and exclude sweeps spanning a scene change.
