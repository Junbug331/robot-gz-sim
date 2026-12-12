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

## Stationary controls with private Zenoh

Use one fresh disposable simulator per case, network none, no exposed ports,
devices, capabilities or host mounts, non-root with no-new-privileges. Stage
the source and matching installed runtime before launch. Use loopback alone
or loopback and the isolated virtual lift bus. Keep all drive and lift
commands off. Never run on a shared simulator. Discard the instance on error.

Set these in **every** simulator shell, including observers, before starting
ROS. The direct launch above needs one router already running. Skip manual
router startup if the container launcher already owns it.

```bash
test -z "${ZENOH_CONFIG_OVERRIDE:-}" || exit 1
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_ROUTER_CONFIG_URI=/opt/gazebo_sim/zenoh/router_local.json5
export ZENOH_SESSION_CONFIG_URI=/opt/gazebo_sim/zenoh/session_local.json5
cmp docker/zenoh/router_local.json5 "$ZENOH_ROUTER_CONFIG_URI" || exit 1
cmp docker/zenoh/session_local.json5 "$ZENOH_SESSION_CONFIG_URI" || exit 1
exec "$(ros2 pkg prefix rmw_zenoh_cpp)/lib/rmw_zenoh_cpp/rmw_zenohd"
```

From another shell with the same exports, check the local router and middleware
before starting the stock 640×480 launch above.

```bash
python3 -B -c 'import socket; socket.create_connection(("127.0.0.1",7447),1).close(); from rclpy.utilities import get_rmw_implementation_identifier as rmw; print(rmw())'
```

Require rmw_zenoh_cpp. Start the independent truth and timing observers and
the full packet tap as above with a shared run token. Allow 150 seconds for
the observers and 120 for the tap. Keep the same run directory across shells.
Once the streams are live, run one of these commands in a separate shell.

```bash
python3 -B scripts/checks/rack_stationary.py front "$run/front"
# In a separate fresh instance and run directory
python3 -B scripts/checks/rack_stationary.py rear-loss "$run/rear"
```

The front sequence holds rack X at 1.500, 1.353 and 1.500 m, then adds and
removes an elevated box. The rear sequence leaves the rack at 1.500 m,
adds and removes the rear box, then requests four **scene seconds** of
silence on front-right scanner 0 at (+0.580, −0.290, 0.120) m. The box
near face is at X = ±1.000 m, Y within ±0.120 m and Z = 0.170–0.250 m.
All dimensions are synthetic. The fixture writes target.sdf, tf.json and
holds.jsonl with boundary poses, scene time and local monotonic receipt.
The fault attempt is saved in attempt.json before dispatch. The reply or
timeout is in event.json. A bounded wait for five scene seconds follows
acceptance before the recovery hold. Retain the simulator timer
expiry log and any independent virtual deck telemetry separately.

These are stimuli. Check the following independently before scoring.

- Verify the timing join above, unchanged base and deck poses, measured
  wheel speeds, actual mount matrices, rack and target positions. Exclude
  transition sweeps. Use original calibrated pixels to verify target returns
  only while present. The 120 mm scans should miss the elevated box.
- Compare scanner 0's last and next arrivals with clock brackets and the
  timer expiry. A sequence can stay consecutive through a time gap. Require
  a settled post-expiry interval with advancing scans. Record both cameras,
  rear-left scans, IMU, wheels and deck during the loss. A service acceptance
  or a hold label alone cannot prove loss or recovery.
- A separate passive consumer can record source ages, field winners and
  limits before, during and after each change. Keep the first failure.
  Never use simulator truth as a consumer input or infer protection from
  raw visibility. Preserve every missing timing or calibration join.
