"""World SDF plugin injection, pose-spec metadata parsing, and Gazebo process actions."""

import math
import os
import re
import tempfile

_POSE_SPEC_RE = re.compile(r"<!--\s*rig_pose_spec:\s*(.*?)\s*-->", re.DOTALL)
_WORLD_NAME_RE = re.compile(r'<world\s+name="([^"]+)"')
_RTF_TAG_RE = re.compile(r"<real_time_factor>.*?</real_time_factor>", re.DOTALL)
_RTUR_TAG_RE = re.compile(r"<real_time_update_rate>.*?</real_time_update_rate>", re.DOTALL)
_MAX_STEP_RE = re.compile(r"<max_step_size>\s*([^<\s]+)\s*</max_step_size>", re.DOTALL)


def patch_world_physics_rtf(text: str, real_time_factor: float) -> str:
    """Return world SDF text with <real_time_factor> (and legacy <real_time_update_rate>) updated
    while strictly preserving <max_step_size>."""
    if not math.isfinite(real_time_factor) or real_time_factor < 0.0:
        raise RuntimeError(f"invalid real_time_factor {real_time_factor!r} (expected finite >= 0)")
    tag = f"<real_time_factor>{real_time_factor:g}</real_time_factor>"
    out = text
    if _RTF_TAG_RE.search(out):
        out = _RTF_TAG_RE.sub(tag, out, count=1)
    else:
        close_phys = out.find("</physics>")
        if close_phys >= 0:
            out = out[:close_phys] + f"      {tag}\n    " + out[close_phys:]
        else:
            insert_at = out.rfind("</world>")
            if insert_at >= 0:
                snippet = (
                    '    <physics name="1ms" type="ignored">\n'
                    "      <max_step_size>0.001</max_step_size>\n"
                    f"      {tag}\n"
                    "    </physics>\n"
                )
                out = out[:insert_at] + snippet + out[insert_at:]
    if _RTUR_TAG_RE.search(out):
        if real_time_factor == 0.0:
            rtur_val = "0"
        else:
            step_m = _MAX_STEP_RE.search(out)
            step_s = float(step_m.group(1)) if step_m else 0.001
            if not math.isfinite(step_s) or step_s <= 0.0:
                step_s = 0.001
            rtur_val = f"{real_time_factor / step_s:g}"
        out = _RTUR_TAG_RE.sub(f"<real_time_update_rate>{rtur_val}</real_time_update_rate>", out, count=1)
    return out


def resolve_can_lift_auto_raise_script(scripts_root: str, launch_file: str) -> str:
    candidates = [
        os.path.join(scripts_root, "can_lift_auto_raise.py"),
        os.path.abspath(
            os.path.join(os.path.dirname(launch_file), "..", "..", "..", "..", "scripts", "can_lift_auto_raise.py")
        ),
    ]
    for cand in candidates:
        if os.path.isfile(cand):
            return cand
    raise RuntimeError(f"can_lift_auto_raise.py not found (checked: {', '.join(candidates)})")


def resolve_bridge_script(filename: str, launch_file: str, get_package_share_directory) -> str:
    candidates = [
        os.path.join(get_package_share_directory("gazebo_sim_bridge"), "scripts", filename),
        os.path.abspath(os.path.join(os.path.dirname(launch_file), "..", "scripts", filename)),
    ]
    for cand in candidates:
        if os.path.isfile(cand):
            return cand
    raise RuntimeError(f"{filename} not found (checked: {', '.join(candidates)})")


def ensure_world_plugins(
    world_path: str,
    *,
    need_sensors: bool = False,
    need_contact: bool = False,
    need_contact_monitor: bool = True,
    real_time_factor: float | None = None,
) -> str:
    """Return a world SDF path with requested Gazebo system plugins and optional RTF override present."""
    if (
        not need_sensors
        and not need_contact
        and not need_contact_monitor
        and real_time_factor is None
    ) or not world_path or not os.path.isfile(world_path):
        return world_path
    with open(world_path, encoding="utf-8") as fh:
        text = fh.read()
    add_sensors = need_sensors and ("gz-sim-sensors-system" not in text and "gz::sim::systems::Sensors" not in text)
    add_contact = need_contact and ("gz-sim-contact-system" not in text and "gz::sim::systems::Contact" not in text)
    add_contact_monitor = need_contact_monitor and (
        "libContactMonitorPlugin.so" not in text and "gazebo_sim::ContactMonitorPlugin" not in text
    )
    if not add_sensors and not add_contact and not add_contact_monitor and real_time_factor is None:
        return world_path
    snippets = []
    if add_sensors:
        snippets.append(
            '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">\n'
            "      <render_engine>ogre2</render_engine>\n"
            "    </plugin>\n"
        )
    if add_contact:
        snippets.append(
            '    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>\n'
        )
    if add_contact_monitor:
        snippets.append(
            '    <plugin filename="libContactMonitorPlugin.so" name="gazebo_sim::ContactMonitorPlugin"/>\n'
        )
    patched = text
    if snippets:
        insert_at = patched.rfind("</world>")
        if insert_at >= 0:
            patched = patched[:insert_at] + "".join(snippets) + patched[insert_at:]
        else:
            match = _WORLD_NAME_RE.search(patched)
            if not match:
                return world_path
            close_idx = patched.find("/>", match.start())
            if close_idx < 0:
                return world_path
            patched = patched[:close_idx] + ">\n" + "".join(snippets) + "  </world>" + patched[close_idx + 2 :]
    if real_time_factor is not None:
        patched = patch_world_physics_rtf(patched, real_time_factor)
    tmp_dir = os.environ.get("ROS_HOME") or tempfile.gettempdir()
    os.makedirs(tmp_dir, exist_ok=True)
    fd, out_path = tempfile.mkstemp(prefix="gz_sensors_world_", suffix=".sdf", dir=tmp_dir)
    with os.fdopen(fd, "w", encoding="utf-8") as fh:
        fh.write(patched)
    return out_path


def ensure_world_sensors_plugin(world_path: str) -> str:
    """Return a world SDF path with gz-sim-sensors-system (ogre2) present when GPU sensors are enabled."""
    return ensure_world_plugins(world_path, need_sensors=True)


def read_world_pose_meta(world_path: str) -> tuple[str, dict[str, float]]:
    """Read <world name='...'> and optional <!-- rig_pose_spec: ... --> from a world SDF."""
    if not world_path or not os.path.isfile(world_path):
        return ("default", {})
    with open(world_path, encoding="utf-8") as fh:
        text = fh.read()
    wm = _WORLD_NAME_RE.search(text)
    world_name = wm.group(1) if wm else "default"
    pm = _POSE_SPEC_RE.search(text)
    if not pm:
        if "rig_pose_spec:" in text:
            raise RuntimeError(f"malformed rig_pose_spec comment in {world_path}")
        return (world_name, {})
    body = pm.group(1).strip()
    if not body:
        raise RuntimeError(f"empty rig_pose_spec comment in {world_path}")
    spec: dict[str, float] = {}
    for tok in body.split():
        key, sep, val = tok.partition("=")
        if not sep:
            raise RuntimeError(f"invalid rig_pose_spec token '{tok}' in {world_path}")
        fv = float(val)
        if not math.isfinite(fv):
            raise RuntimeError(f"non-finite rig_pose_spec {key}={val!r} in {world_path}")
        spec[key] = fv
    return (world_name, spec)


def build_gz_sim_actions(
    sim_backend: str,
    headless: bool,
    start_paused: bool,
    world_path: str,
    *,
    IncludeLaunchDescription,
    PythonLaunchDescriptionSource,
    ExecuteProcess,
    get_package_share_directory,
) -> list:
    """Create Gazebo Jetty server/GUI launch actions using official OGRE2 headless or GUI rendering."""
    if sim_backend == "gzserver":
        gz_actions = [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_server.launch.py")
                ),
                launch_arguments={"world_sdf_file": world_path, "verbosity_level": "3"}.items(),
            )
        ]
        if not headless:
            gz_actions.append(
                ExecuteProcess(cmd=["stdbuf", "-oL", "-eL", "gz", "sim", "-g", "-v", "3"], output="screen")
            )
        return gz_actions

    gz_cmd = ["stdbuf", "-oL", "-eL", "gz", "sim", "-v", "3"]
    if not start_paused:
        gz_cmd.append("-r")
    if headless:
        gz_cmd.extend(["-s", "--headless-rendering"])
    gz_cmd.append(world_path)
    return [ExecuteProcess(cmd=gz_cmd, output="screen")]


def build_world_control_actions(
    start_paused: bool,
    initial_lift_h: float,
    orgo_deck_on: bool,
    world_name: str,
    spawn_entity,
    scripts_root: str,
    launch_file: str,
    *,
    lockstep_enabled: bool = False,
    wait_for_unpause: bool = False,
    ExecuteProcess,
    RegisterEventHandler,
    OnProcessExit,
    EmitEvent,
    Shutdown,
) -> list:
    """Create post-spawn world unpause or CAN lift auto-raise event handlers."""
    actions = []
    if lockstep_enabled or wait_for_unpause:
        return actions
    if start_paused:
        unpause_proc = ExecuteProcess(
            cmd=[
                "gz", "service", "-s", f"/world/{world_name}/control",
                "--reqtype", "gz.msgs.WorldControl",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000",
                "--req", "pause: false",
            ],
            output="screen",
        )
        actions.append(RegisterEventHandler(OnProcessExit(target_action=spawn_entity, on_exit=[unpause_proc])))
    elif initial_lift_h > 1e-6 and orgo_deck_on:
        auto_raise_script = resolve_can_lift_auto_raise_script(scripts_root, launch_file)
        auto_raise_proc = ExecuteProcess(cmd=["python3", "-B", auto_raise_script], output="screen")
        actions.append(RegisterEventHandler(OnProcessExit(target_action=spawn_entity, on_exit=[auto_raise_proc])))

        def _on_auto_raise_exit(event, _context):
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(reason="ORGO_AUTO_RAISE: FAILED -- can2 auto-raise failed"))]
            return []

        actions.append(
            RegisterEventHandler(OnProcessExit(target_action=auto_raise_proc, on_exit=_on_auto_raise_exit))
        )
    return actions
