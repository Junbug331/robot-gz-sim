#!/usr/bin/env python3
"""Single-clock E2E measurement: browser gamepad -> Gazebo ORGO deck -> web 3D lift view.

Runs Gazebo (ulamr_a600_vesc on private vcan can2) + agent_drive_web_live (ROBOT_MANIPULATOR_OBSERVE_ONLY=1)
+ headless Chromium (Playwright) with a scripted standard gamepad feeding navigator.getGamepads().
Stamps browser events, can2 0x607/0x587 frames, and /model/lifter_amr/lift_joint_state on CLOCK_MONOTONIC.
"""
import argparse, contextlib, json, math, os, re, shutil, signal, statistics, subprocess, sys, tempfile, threading, time, urllib.request
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))
from adapter_workspace import WorkspaceResolutionError, require_agent_drive_root, resolve_sim_dir  # noqa: E402

SIM_DIR = resolve_sim_dir(SCRIPT_DIR)
_RUNTIME_DIR = str(SIM_DIR / "scripts" / "runtime")
if _RUNTIME_DIR not in sys.path:
    sys.path.insert(0, _RUNTIME_DIR)
from process_guard import stop_process  # noqa: E402

GZ_ENTRYPOINT = "/usr/local/bin/gazebo_sim_entrypoint.sh"
_GZ_WHEEL_MARKER = b"Gazebo Sim wheels"
_GZ_LIDAR_MARKER = b"[LiDAR-Gazebo]"


def _find_device_plugins_dir(bin_path: Path) -> Path | None:
    resolved = bin_path.expanduser().resolve()
    for cand in (resolved.parent / "device_plugins", resolved.parent.parent / "device_plugins"):
        if cand.is_dir():
            return cand.resolve()
    return None


def is_gazebo_on_binary(bin_path: Path) -> bool:
    try:
        resolved = bin_path.expanduser().resolve()
        data = resolved.read_bytes()
    except OSError:
        return False
    if _GZ_WHEEL_MARKER not in data:
        return False
    if _GZ_LIDAR_MARKER in data:
        return True
    for cand_dir in (resolved.parent / "device_plugins", resolved.parent.parent / "device_plugins"):
        so_path = cand_dir / "sim_devices_lidar_plugin.so"
        drv_path = cand_dir / "sim_devices_lidar_plugin.driver"
        if so_path.is_file() and drv_path.is_file() and not drv_path.is_symlink():
            try:
                if _GZ_LIDAR_MARKER in so_path.read_bytes():
                    return True
            except OSError:
                continue
    return False


def resolve_web_binary(repo_root: Path, explicit: str) -> tuple[Path, str]:
    candidates: list[Path] = []
    if explicit:
        p = Path(explicit)
        candidates.append(p if p.is_absolute() else (repo_root / p))
    else:
        candidates.extend([
            repo_root / "build_gazebo" / "app" / "agent_drive_web_live",
            repo_root / "build" / "app" / "agent_drive_web_live",
            repo_root / "build" / "agent_drive_web_live",
        ])
    off_bins: list[Path] = []
    for cand in candidates:
        if cand.is_file() and os.access(cand, os.X_OK):
            resolved = cand.resolve()
            if is_gazebo_on_binary(resolved):
                try:
                    rel = resolved.relative_to(repo_root.resolve()).as_posix()
                except ValueError as exc:
                    raise SystemExit(
                        f"[lift-sync] REFUSED: binary '{resolved}' must live under agent_drive root '{repo_root}'"
                    ) from exc
                return resolved, rel
            off_bins.append(resolved)
    if off_bins:
        raise SystemExit(
            f"[lift-sync] REFUSED: '{off_bins[0]}' was built with BUILD_ROS_GAZEBO_SIM=OFF "
            "(rebuild with -DBUILD_ROS_GAZEBO_SIM=ON into build_gazebo/)"
        )
    raise SystemExit(
        f"[lift-sync] REFUSED: no executable BUILD_ROS_GAZEBO_SIM=ON agent_drive_web_live found "
        f"(checked: {', '.join(str(c) for c in candidates)})"
    )

PAGE_INIT_JS = r"""
(() => {
  const mkBtns = (n) => Array.from({ length: n }, () => ({ pressed: false, touched: false, value: 0 }));
  let pads = [];
  window.__testPad = {
    connectStandard(left = 0, right = 0) {
      const p = { connected: true, index: 0, id: 'Standard Gamepad (scripted)', mapping: 'standard',
                  timestamp: performance.now(), axes: [0, 0, 0, 0], buttons: mkBtns(16) };
      p.buttons[6] = { pressed: left >= 0.5, touched: left > 0, value: left };
      p.buttons[7] = { pressed: right >= 0.5, touched: right > 0, value: right };
      pads = [p];
      window.dispatchEvent(new Event('gamepadconnected'));
    },
    connectNonStandard(left = 0, right = 0) {
      const p = { connected: true, index: 0, id: 'Raw Pad 8-axis (scripted)', mapping: '',
                  timestamp: performance.now(), axes: [0, 0, -1, 0, 0, -1, 0, 0], buttons: mkBtns(11) };
      p.buttons[6] = { pressed: left >= 0.5, touched: left > 0, value: left };
      p.buttons[7] = { pressed: right >= 0.5, touched: right > 0, value: right };
      pads = [p];
      window.dispatchEvent(new Event('gamepadconnected'));
    },
    setTriggers(left, right) {
      if (!pads[0]) return;
      pads[0].buttons[6] = { pressed: left >= 0.5, touched: left > 0, value: left };
      pads[0].buttons[7] = { pressed: right >= 0.5, touched: right > 0, value: right };
      pads[0].timestamp = performance.now();
    },
    disconnect() {
      const old = pads[0] || null; pads = [];
      const ev = new Event('gamepaddisconnected'); if (old) ev.gamepad = old;
      window.dispatchEvent(ev);
    },
  };
  Object.defineProperty(navigator, 'getGamepads', { configurable: true, value: () => pads.slice() });

  window.__wsLog = []; window.__dropTeleopSend = false; window.__droppedSockets = [];
  const OrigWS = window.WebSocket;
  window.WebSocket = function(url, protocols) {
    const ws = protocols !== undefined ? new OrigWS(url, protocols) : new OrigWS(url);
    if (String(url).includes('/ws/teleop')) {
      const origSend = ws.send.bind(ws), origClose = ws.close.bind(ws);
      ws.__origClose = origClose;
      ws.send = (data) => {
        if (window.__dropTeleopSend) return;
        const perf_ms = performance.now();
        try { window.__wsLog.push({ dir: 'tx', perf_ms, msg: JSON.parse(data) }); } catch (_) {}
        return origSend(data);
      };
      ws.close = (...a) => { if (window.__dropTeleopSend) { window.__droppedSockets.push(ws); return; } return origClose(...a); };
      ws.addEventListener('message', (ev) => {
        const perf_ms = performance.now();
        try { window.__wsLog.push({ dir: 'rx', perf_ms, msg: JSON.parse(ev.data) }); } catch (_) {}
      });
    }
    return ws;
  };
  window.WebSocket.prototype = OrigWS.prototype;
  for (const k of ['CONNECTING', 'OPEN', 'CLOSING', 'CLOSED']) window.WebSocket[k] = OrigWS[k];
  window.__restoreDroppedSockets = () => {
    window.__dropTeleopSend = false;
    while (window.__droppedSockets.length) { try { window.__droppedSockets.pop().__origClose(1000, 'restore'); } catch (_) {} }
  };

  window.__statusLog = [];
  const origFetch = window.fetch.bind(window);
  window.fetch = async (input, init) => {
    const url = typeof input === 'string' ? input : (input && input.url) || '';
    const res = await origFetch(input, init);
    if (url.includes('/api/tools/orgo_lift/status')) {
      try {
        const data = await res.clone().json();
        const lifts = (data.lift && data.lift.lifts) || [];
        window.__statusLog.push({
          perf_ms: performance.now(), moving: (data.lift && data.lift.moving) || '',
          homed: Boolean(data.lift && data.lift.homed),
          l1_mm: lifts[0] ? lifts[0].mm : null, l2_mm: lifts[1] ? lifts[1].mm : null,
        });
      } catch (_) {}
    }
    return res;
  };
})();
"""

VIEW_SAMPLER_JS = r"""
async () => {
  const core = await import('/js/core.js');
  window.__viewLog = []; window.__viewSampling = true;
  const sampleOnce = () => {
    const perf_ms = performance.now();
    const snap = core.askViewer((v) => {
      const l = v.lift, st = l && l.state, d = st && st.deck, plate = l && l.plateMesh;
      const mesh_top_mm = (plate && d && Number.isFinite(d.rest_top_z_m) && Number.isFinite(d.thickness_m))
        ? ((plate.position.z + d.thickness_m / 2) - d.rest_top_z_m) * 1000.0 : null;
      return { drawn_mm: l ? l.drawnHeightMm : null, mesh_top_mm, report_mm: st ? st.deckHeightMm : null,
               state_word: st ? st.stateWord : '', moving: st ? st.moving : '', plate_visible: Boolean(plate && plate.visible) };
    }, () => ({ drawn_mm: null, mesh_top_mm: null, report_mm: null, state_word: '', moving: '', plate_visible: false }));
    window.__viewLog.push({
      perf_ms, ...snap,
      teleop_lift: (document.getElementById('teleop-lift-status') || {}).textContent || '',
      legend_lift: (document.getElementById('lift-layer-status') || {}).textContent || '',
    });
  };
  const loop = () => { if (!window.__viewSampling) return; sampleOnce(); requestAnimationFrame(loop); };
  requestAnimationFrame(loop);
  window.__readViewNow = () => { sampleOnce(); return window.__viewLog[window.__viewLog.length - 1]; };
}
"""

CAN_SNIFFER_PY = r"""
import json, select, socket, struct, sys, time
sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
sock.bind(('can2',)); sock.setblocking(False)
OPS = {(0xf0,0,0): 'up', (0x0f,0,0): 'down', (0,0,0): 'stop', (0,2,0xcc): 'origin', (0,0x10,0): 'release_emg', (0,1,0): 'clear_alarm'}
while True:
    r, _, _ = select.select([sock, sys.stdin], [], [], 0.2)
    if sys.stdin in r and not sys.stdin.read(1): break
    if sock in r:
        while True:
            try: frame = sock.recv(16)
            except BlockingIOError: break
            t_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            cid, dlc, data = struct.unpack('=IB3x8s', frame); cid &= 0x1FFFFFFF
            if cid not in (0x607, 0x587) or dlc != 8 or data[2] != 0x27: continue
            d = list(data)
            if cid == 0x607 and d[0] == 0x23 and d[1] == 0 and d[3] == 0:
                op = 'emg' if d[4] == 0xaa else (OPS.get((d[5], d[6], d[7]), 'unknown') if d[4] == 0 else 'unknown')
                print(json.dumps({'t_ns': t_ns, 'dir': 'tx', 'id': '0x607', 'op': op, 'hex': data.hex()}), flush=True)
            elif cid == 0x587 and d[0] == 0x60 and d[1] == 0 and d[3] == 0:
                print(json.dumps({'t_ns': t_ns, 'dir': 'rx', 'id': '0x587', 'op': 'ack', 'hex': data.hex()}), flush=True)
"""

GZ_SUB_PY = r"""
import json, os, select, signal, subprocess, sys, time
mode, topic = sys.argv[1], sys.argv[2]
proc = subprocess.Popen(['gz', 'topic', '-e', '-t', topic, '--json-output'],
                        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, start_new_session=True)
try:
    buf = b''
    while True:
        r, _, _ = select.select([proc.stdout, sys.stdin], [], [], 0.2)
        if sys.stdin in r and not sys.stdin.read(1): break
        if proc.stdout in r:
            chunk = os.read(proc.stdout.fileno(), 65536)
            if not chunk: break
            t_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            *lines, buf = (buf + chunk).split(b'\n')
            for line in lines:
                if not line.strip(): continue
                msg = json.loads(line)
                if mode == 'joint':
                    js = msg.get('joint') or []
                    if not js: continue
                    ax = js[0].get('axis1') or {}
                    if ax.get('position') is None: continue
                    st = (msg.get('header') or {}).get('stamp') or {}
                    sim_s = int(st.get('sec', 0)) + int(st.get('nsec', 0)) * 1e-9
                    print(f"{t_ns} {sim_s:.6f} {float(ax['position'])*1000.0:.4f} {float(ax.get('velocity') or 0.0)*1000.0:.4f}", flush=True)
                else:
                    sim, real = msg.get('sim') or {}, msg.get('real') or {}
                    print(f"{int(sim.get('sec',0))+int(sim.get('nsec',0))*1e-9:.6f} {int(real.get('sec',0))+int(real.get('nsec',0))*1e-9:.6f}", flush=True)
finally:
    try: os.killpg(proc.pid, signal.SIGTERM)
    except OSError: pass
    proc.wait()
"""


def pct(vals, p):
    if not vals:
        return None
    s = sorted(vals)
    return s[min(len(s) - 1, max(0, int(math.ceil(len(s) * p / 100.0)) - 1))]


def api_json(port, path, body=None, timeout=5.0):
    req = urllib.request.Request(
        f"http://127.0.0.1:{port}{path}",
        data=None if body is None else json.dumps(body).encode(),
        headers={"Content-Type": "application/json"},
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.status, json.loads(resp.read().decode())


def eventually(pred, label, timeout_s=30.0, step_s=0.05):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        val = pred()
        if val:
            return val
        time.sleep(step_s)
    raise RuntimeError(f"timed out after {timeout_s}s: {label}")


def calibrate_clock(page):
    best = None
    for _ in range(11):
        t0 = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        perf_ms = page.evaluate("() => performance.now()")
        t1 = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        rtt = t1 - t0
        origin = ((t0 + t1) // 2) - int(round(perf_ms * 1e6))
        if best is None or rtt < best[0]:
            best = (rtt, origin)
    return best[1], best[0] / 1e6


def lift_text(page):
    return page.evaluate("() => (document.getElementById('teleop-lift-status') || {}).textContent || ''")


def current_session_id(page):
    return page.evaluate("""() => {
        const rx = window.__wsLog.filter(x => x.dir === 'rx' && x.msg.type === 'grant' && x.msg.session);
        return rx.length ? Number(rx[rx.length - 1].msg.session) : 0;
    }""")


def wait_session_rest_ready(page, min_session=0, timeout_s=8.0):
    def ready():
        return page.evaluate("""(minSess) => {
            const rx = window.__wsLog.filter(x => x.dir === 'rx' && x.msg.type === 'grant' && x.msg.ready === true && Number(x.msg.session) > minSess);
            if (!rx.length) return false;
            const last = rx[rx.length - 1].msg;
            return last.ack_seq >= 1 && last.lift === 'stop' && !last.lift_reason
                && ((document.getElementById('teleop-lift-status') || {}).textContent === 'Lift: stop');
        }""", min_session)
    eventually(ready, f"ready WS session > {min_session} with acknowledged rest", timeout_s=timeout_s)


def run_browser_session(port, shots_dir, trace_out=None):
    """Run all scripted-gamepad browser scenarios against live web_live and stamp CLOCK_MONOTONIC."""
    from playwright.sync_api import sync_playwright

    shots_dir = Path(shots_dir)
    shots_dir.mkdir(parents=True, exist_ok=True)
    console_errors, page_errors, marks, ui_checks = [], [], {}, {}

    with sync_playwright() as p:
        browser = p.chromium.launch(
            headless=True,
            args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-webgl", "--ignore-gpu-blocklist"],
        )
        context = browser.new_context(viewport={"width": 1280, "height": 800})
        context.add_init_script(PAGE_INIT_JS)
        page = context.new_page()
        page.on("console", lambda m: console_errors.append(m.text) if m.type == "error" else None)
        page.on("pageerror", lambda e: page_errors.append(str(e)))
        page.goto(f"http://127.0.0.1:{port}/", wait_until="domcontentloaded", timeout=30000)
        page.wait_for_selector("#toggle-3d", timeout=20000)
        page.evaluate("() => { const cb = document.getElementById('toggle-3d'); if (cb && !cb.checked) cb.click(); }")
        page.evaluate(VIEW_SAMPLER_JS)
        eventually(lambda: (page.evaluate("() => window.__readViewNow()") or {}).get("drawn_mm") is not None, "3D deck drawn", 15.0)
        page.evaluate("""async () => {
            const core = await import('/js/core.js');
            core.drawOnViewer((v) => { v.camera.position.set(1.9, -1.7, 1.35);
                if (v.controls) { v.controls.target.set(0.15, 0.0, 0.20); v.controls.update(); } v.requestRender(); });
        }""")
        time.sleep(0.4)
        page.screenshot(path=str(shots_dir / "01_rest_bottom.png"))
        origin_ns_start, rtt_start_ms = calibrate_clock(page)

        # Edge case 1: Non-standard pad.
        marks["ns_start_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.evaluate("() => window.__testPad.connectNonStandard(0, 0)")
        eventually(lambda: lift_text(page) == "Lift: off (non-standard pad)", "non-standard pad status", 5.0)
        page.evaluate("() => window.__testPad.setTriggers(0, 0.95)")
        time.sleep(0.6)
        ui_checks["non_standard_pad"] = {
            "teleop_lift_status": lift_text(page),
            "ws_sent_lift_triggers": page.evaluate("() => window.__wsLog.filter(x => x.dir==='tx' && x.msg.type==='input').slice(-5).some(x => x.msg.lift_triggers !== undefined)"),
        }
        marks["ns_end_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.evaluate("() => window.__testPad.disconnect()")
        time.sleep(0.8)

        # Edge case 2: First-pull held at connect.
        marks["fp_start_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.evaluate("() => window.__testPad.connectStandard(0, 0.9)")
        eventually(lambda: lift_text(page) == "Lift: release the trigger", "first-pull release note", 6.0)
        time.sleep(0.5)
        ui_checks["first_pull_held_at_connect"] = {"teleop_lift_status": lift_text(page)}
        marks["fp_end_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.evaluate("() => window.__testPad.setTriggers(0, 0)")
        eventually(lambda: lift_text(page) == "Lift: stop", "Lift: stop after rest", 5.0)
        time.sleep(0.4)
        marks["rest_bottom_start_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        time.sleep(0.5)
        marks["rest_bottom_end_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)

        # 1. Raise + Release.
        marks["raise_cmd_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.evaluate("() => window.__testPad.setTriggers(0, 0.9)")
        time.sleep(2.4); page.screenshot(path=str(shots_dir / "02_raising_mid.png")); time.sleep(1.6)
        marks["release_up_cmd_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.evaluate("() => window.__testPad.setTriggers(0, 0)")
        time.sleep(1.3)
        marks["rest_mid1_start_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC); time.sleep(0.5)
        marks["rest_mid1_end_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.screenshot(path=str(shots_dir / "03_stopped_mid.png"))

        # 2. Lower + Release.
        marks["lower_cmd_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.evaluate("() => window.__testPad.setTriggers(0.9, 0)")
        time.sleep(1.4); page.screenshot(path=str(shots_dir / "04_lowering_mid.png")); time.sleep(1.1)
        marks["release_down_cmd_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.evaluate("() => window.__testPad.setTriggers(0, 0)")
        time.sleep(1.3)
        marks["rest_mid2_start_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC); time.sleep(0.5)
        marks["rest_mid2_end_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)

        # 3. Both triggers while raising + partial release refusal.
        page.evaluate("() => window.__testPad.setTriggers(0, 0.9)"); time.sleep(1.6)
        marks["both_cmd_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.evaluate("() => window.__testPad.setTriggers(0.9, 0.9)"); time.sleep(1.2)
        marks["both_partial_start_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.evaluate("() => window.__testPad.setTriggers(0, 0.9)"); time.sleep(0.6)
        ui_checks["both_triggers_partial_release"] = {"teleop_lift_status": lift_text(page)}
        marks["both_partial_end_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.evaluate("() => window.__testPad.setTriggers(0, 0)")
        eventually(lambda: lift_text(page) == "Lift: stop", "Lift: stop after both release", 5.0)
        time.sleep(0.5)

        # 4. Lost link (silent WS drop, no TCP FIN) while raising.
        sess_before_lost = current_session_id(page)
        page.evaluate("() => window.__testPad.setTriggers(0, 0.9)")
        eventually(lambda: lift_text(page) == "Lift: up", "Lift: up before lost link", 4.0)
        time.sleep(1.5)
        marks["lost_link_cmd_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.evaluate("() => { window.__dropTeleopSend = true; }"); time.sleep(1.8)
        page.evaluate("() => { window.__restoreDroppedSockets(); window.__testPad.setTriggers(0, 0); }")
        wait_session_rest_ready(page, min_session=sess_before_lost, timeout_s=8.0)
        time.sleep(0.5)

        # 5. Closed tab while raising.
        page.evaluate("() => window.__testPad.setTriggers(0, 0.9)")
        eventually(lambda: lift_text(page) == "Lift: up", "Lift: up before tab close", 4.0)
        time.sleep(1.5)
        snap_pre_close = page.evaluate("() => window.__readViewNow()")
        assert (snap_pre_close.get("report_mm") or 0) < 90.0, f"deck too close to top before tab close: {snap_pre_close}"
        origin_ns_end, rtt_end_ms = calibrate_clock(page)
        ws_log_raw = page.evaluate("() => window.__wsLog")
        view_log_raw = page.evaluate("() => window.__viewLog")
        status_log_raw = page.evaluate("() => window.__statusLog")
        marks["close_tab_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page.close(); time.sleep(1.6)

        # Edge case 4: Lift tool switched off.
        page2 = context.new_page()
        page2.on("console", lambda m: console_errors.append(m.text) if m.type == "error" else None)
        page2.on("pageerror", lambda e: page_errors.append(str(e)))
        page2.goto(f"http://127.0.0.1:{port}/", wait_until="domcontentloaded", timeout=30000)
        page2.wait_for_selector("#toggle-3d", timeout=20000)
        page2.evaluate("() => { const cb = document.getElementById('toggle-3d'); if (cb && !cb.checked) cb.click(); }")
        page2.evaluate(VIEW_SAMPLER_JS)
        eventually(lambda: current_session_id(page2) > 0, "page2 initial session", 8.0)
        s2_before = current_session_id(page2)
        page2.evaluate("() => window.__testPad.connectStandard(0, 0)")
        wait_session_rest_ready(page2, min_session=s2_before, timeout_s=8.0)
        assert api_json(port, "/api/tools/orgo_lift/enable", {"enabled": False})[0] == 200
        eventually(lambda: (page2.evaluate("() => window.__readViewNow()") or {}).get("legend_lift") == "Off", "3D lift off", 8.0)
        snap_off = page2.evaluate("() => window.__readViewNow()")
        marks["tool_off_start_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page2.evaluate("() => window.__testPad.setTriggers(0, 0.9)")
        eventually(lambda: "Lift: stop (" in lift_text(page2), "tool-off refusal text", 5.0)
        time.sleep(0.5)
        ui_checks["lift_tool_off"] = {
            "legend_lift_status": snap_off["legend_lift"], "plate_visible": snap_off["plate_visible"],
            "drawn_mm": snap_off["drawn_mm"], "teleop_lift_status": lift_text(page2),
        }
        marks["tool_off_end_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        page2.close(); browser.close()

    origin_ns = origin_ns_start
    trace = {
        "clock_calibration": {"start_rtt_ms": round(rtt_start_ms, 3), "end_rtt_ms": round(rtt_end_ms, 3),
                              "drift_ms": round((origin_ns_end - origin_ns_start) / 1e6, 3)},
        "marks": marks, "ui_checks": ui_checks, "console_errors": console_errors, "page_errors": page_errors,
        "ws_events": [{"t_ns": origin_ns + int(round(e["perf_ms"] * 1e6)), **e} for e in ws_log_raw],
        "view_events": [{"t_ns": origin_ns + int(round(e["perf_ms"] * 1e6)), **e} for e in view_log_raw],
        "status_events": [{"t_ns": origin_ns + int(round(e["perf_ms"] * 1e6)), **e} for e in status_log_raw],
    }
    if trace_out:
        Path(trace_out).write_text(json.dumps(trace))
    return trace


def interp_gz(samples, t_ns):
    if not samples:
        return None, None
    lo, hi = 0, len(samples) - 1
    if t_ns <= samples[0][0]:
        return samples[0][2], samples[0][3]
    if t_ns >= samples[hi][0]:
        return samples[hi][2], samples[hi][3]
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if samples[mid][0] <= t_ns:
            lo = mid
        else:
            hi = mid
    t0, _, p0, v0 = samples[lo]
    t1, _, p1, v1 = samples[hi]
    frac = 0.0 if t1 <= t0 else (t_ns - t0) / (t1 - t0)
    return p0 + frac * (p1 - p0), v0 + frac * (v1 - v0)


class StreamCollector:
    def __init__(self, cid, script, extra_args=(), use_gz_entrypoint=False):
        cmd = ["docker", "exec", "-i", cid] + ([GZ_ENTRYPOINT] if use_gz_entrypoint else [])
        cmd += ["python3", "-B", "-u", "-c", script, *extra_args]
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        self.lines, self._lock = [], threading.Lock()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def _reader(self):
        for line in self.proc.stdout:
            s = line.strip()
            if s:
                with self._lock:
                    self.lines.append(s)

    def snapshot(self):
        with self._lock:
            return list(self.lines)

    def close(self):
        try:
            if self.proc.stdin:
                self.proc.stdin.close()
        except OSError:
            pass
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            with contextlib.redirect_stdout(sys.stderr):
                ended = stop_process(self.proc, name="docker exec collector",
                                     stop_signal=signal.SIGKILL, expect_status=-signal.SIGKILL)
            if ended.failure:
                print(f"[lift-sync] teardown note: {ended.failure}", file=sys.stderr, flush=True)
        self._thread.join(timeout=2)


class ManagedStack:
    """Fail-safe stack holder: tears down partial resources if startup fails or times out."""

    def __init__(self):
        self.sim_proc = None
        self.sim_id = None
        self.sim_log = None
        self.web_proc = None
        self.web_cid_file = None
        self.web_log = None
        self.can_col = None
        self.gz_col = None
        self.clk_col = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    def close(self):
        for col in (self.can_col, self.gz_col, self.clk_col):
            if col is not None:
                try:
                    col.close()
                except Exception:
                    pass
        self.can_col = self.gz_col = self.clk_col = None
        stop_stack(self.sim_proc, self.web_proc, self.web_cid_file, self.sim_log, self.web_log, sim_id=self.sim_id)
        self.sim_proc = self.web_proc = self.sim_log = self.web_log = self.web_cid_file = self.sim_id = None


def start_stack(args, tmp_dir, repo_root: Path, web_rel: str) -> ManagedStack:
    stack = ManagedStack()
    try:
        run_sim_sh = str(SIM_DIR / "scripts" / "run_gazebo_sim.sh")
        world_src = (
            Path(args.world)
            if Path(args.world).is_file()
            else Path(subprocess.check_output(["bash", run_sim_sh, "--resolve-world", args.world], text=True).strip())
        )
        mounted_world = tmp_dir / Path(args.world).name
        shutil.copyfile(world_src, mounted_world)

        staged_profile = tmp_dir / "profile"
        subprocess.run(
            [
                sys.executable, "-B", str(SCRIPT_DIR / "stage_robot_profile.py"),
                "--gazebo-dir", str(SIM_DIR / "adapters" / "agent_drive"),
                "--sim-dir", str(SIM_DIR),
                "--profile", "ulamr_a600_vesc",
                "--robot", "ulamr_a600_vesc",
                "--out-dir", str(staged_profile),
                "--can-lift-deck",
            ],
            check=True,
        )
        tools_dir = tmp_dir / "tools"
        if (staged_profile / "tools").is_dir():
            shutil.copytree(staged_profile / "tools", tools_dir, dirs_exist_ok=True)
            shutil.rmtree(staged_profile / "tools")
        else:
            tools_dir.mkdir(parents=True, exist_ok=True)
        (tmp_dir / "home").mkdir(parents=True, exist_ok=True)
        shutil.copytree(staged_profile, tmp_dir / "config" / "ulamr_a600_vesc", dirs_exist_ok=True)

        sim_ready = tmp_dir / "sim.ready"
        stack.sim_log = (Path(args.out_dir) / "gazebo_sim.log").open("w")
        sim_cmd = [
            run_sim_sh, "--headless", "--gpu", args.gpu, "--robot", "lifter_amr",
            "--world", str(mounted_world), "--can-lift-deck", "--web-relay-port", str(args.port),
            "--parent-pid", str(os.getpid()),
            "--timeout-s", str(args.timeout_s), "--ready-file", str(sim_ready),
        ]
        image_explicit = getattr(
            args,
            "image_explicit",
            bool(args.image and args.image != "gazebo_sim:local") or bool(os.environ.get("GAZEBO_SIM_IMAGE")),
        )
        if image_explicit and args.image:
            sim_cmd.extend(["--image", args.image])
        stack.sim_proc = subprocess.Popen(
            sim_cmd,
            stdout=stack.sim_log, stderr=subprocess.STDOUT, start_new_session=True,
        )

        def sim_is_ready():
            if stack.sim_proc.poll() is not None:
                raise RuntimeError(f"run_gazebo_sim.sh exited early rc={stack.sim_proc.returncode}")
            return sim_ready.is_file() and sim_ready.stat().st_size > 0

        eventually(sim_is_ready, "Gazebo ready", timeout_s=args.timeout_s)
        m = re.search(r"container_id=([0-9a-f]{64})", sim_ready.read_text())
        if not m:
            raise RuntimeError(f"missing container_id in {sim_ready.read_text()!r}")
        stack.sim_id = m.group(1)

        stack.can_col = StreamCollector(stack.sim_id, CAN_SNIFFER_PY)
        stack.gz_col = StreamCollector(stack.sim_id, GZ_SUB_PY, ("joint", "/model/lifter_amr/lift_joint_state"), True)
        stack.clk_col = StreamCollector(stack.sim_id, GZ_SUB_PY, ("clock", "/clock"), True)
        eventually(lambda: len(stack.gz_col.snapshot()) >= 5, "Gazebo lift_joint_state live", timeout_s=args.timeout_s)

        stack.web_cid_file = tmp_dir / "web.cid"
        stack.web_log = (Path(args.out_dir) / "web_live.log").open("w")
        uid, gid = os.getuid(), os.getgid()
        omp_threads = os.environ.get("OMP_NUM_THREADS") or "4"
        omp_wait = os.environ.get("OMP_WAIT_POLICY") or "passive"
        web_bin = (repo_root / web_rel).resolve()
        web_extra_mounts: list[str] = [
            "--mount", f"type=bind,src={web_bin},dst=/run/agent_drive_web_live,readonly",
        ]
        dp_dir = _find_device_plugins_dir(web_bin)
        if dp_dir is not None:
            web_extra_mounts.extend(["--mount", f"type=bind,src={dp_dir},dst=/run/device_plugins,readonly"])
        if (web_bin.parent / "lib").is_dir():
            web_extra_mounts.extend(["--mount", f"type=bind,src={(web_bin.parent / 'lib').resolve()},dst=/run/lib,readonly"])
        elif (repo_root / "config" / "lib").is_dir():
            web_extra_mounts.extend(["--mount", f"type=bind,src={(repo_root / 'config' / 'lib').resolve()},dst=/run/lib,readonly"])
        stack.web_proc = subprocess.Popen(
            ["docker", "run", "--rm", "--pull=never", "--cidfile", str(stack.web_cid_file),
             "--network", f"container:{stack.sim_id}", "--cap-drop", "ALL", "--security-opt", "no-new-privileges:true",
             "--user", f"{uid}:{gid}",
             "--mount", f"type=bind,src={repo_root},dst=/opt/agent_drive,readonly",
             "--mount", f"type=bind,src={tmp_dir},dst=/run/orgo-deck",
             *web_extra_mounts,
             "--workdir", "/run/orgo-deck",
             "-e", "ROBOT_MANIPULATOR_OBSERVE_ONLY=1",
             "-e", f"OMP_NUM_THREADS={omp_threads}", "-e", f"OMP_WAIT_POLICY={omp_wait}",
             "-e", "HOME=/run/orgo-deck/home",
             "-e", "AGENT_DRIVE_TOOLS_DIR=/run/orgo-deck/tools", "--entrypoint", "/bin/bash", args.web_image, "-ec",
             'exec /run/agent_drive_web_live /run/orgo-deck/profile/main.yaml '
             '"--port=$1" --frontend-dir=/opt/agent_drive/web/frontend',
             "_", str(args.port)],
            stdout=stack.web_log, stderr=subprocess.STDOUT, start_new_session=True,
        )

        def web_ready():
            if stack.web_proc.poll() is not None:
                raise RuntimeError(f"web_live exited early rc={stack.web_proc.returncode}")
            try:
                return api_json(args.port, "/api/status", timeout=1.0)[0] == 200
            except OSError:
                return False

        eventually(web_ready, "agent_drive_web_live /api/status", timeout_s=args.timeout_s)
        return stack
    except BaseException:
        stack.close()
        raise


def stop_stack(sim_proc, web_proc, web_cid_file, sim_log, web_log, sim_id=None):
    if web_cid_file and web_cid_file.is_file():
        cid = web_cid_file.read_text().strip()
        if cid:
            subprocess.run(["docker", "stop", "-t", "5", cid], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
            subprocess.run(["docker", "rm", "-f", cid], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    for proc, name, expect in (
        (web_proc, "docker run web_live", 0),
        (sim_proc, "run_gazebo_sim.sh", 143),
    ):
        if proc is None:
            continue
        with contextlib.redirect_stdout(sys.stderr):
            ended = stop_process(proc, name=name, expect_status=expect, stop_signal=signal.SIGTERM)
        if ended.failure:
            print(f"[lift-sync] teardown note: {ended.failure}", file=sys.stderr, flush=True)
        if proc is sim_proc and ended.timed_out and sim_id:
            subprocess.run(["docker", "rm", "-f", sim_id], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    for f in (web_log, sim_log):
        if f:
            try:
                f.close()
            except OSError:
                pass


def compute_rtf(clock_lines):
    pts = [tuple(map(float, ln.split())) for ln in clock_lines if len(ln.split()) == 2]
    if len(pts) < 2:
        return {"whole_run_rtf": None, "worst_1s_rtf": None, "samples": len(pts)}
    whole = (pts[-1][0] - pts[0][0]) / (pts[-1][1] - pts[0][1]) if pts[-1][1] > pts[0][1] else 0.0
    worst, j = whole, 0
    for i in range(len(pts)):
        while j < i and pts[i][1] - pts[j][1] >= 1.0:
            if pts[i][1] - pts[j + 1][1] < 1.0:
                worst = min(worst, (pts[i][0] - pts[j][0]) / (pts[i][1] - pts[j][1]))
                break
            j += 1
    return {"whole_run_rtf": round(whole, 6), "worst_1s_rtf": round(worst, 6), "samples": len(pts)}


def first_after(events, t_ns, pred):
    return next((e for e in events if e["t_ns"] >= t_ns and pred(e)), None)


def settled_gz(samples, t_start_ns, window_s=2.0, stop_before_ns=None):
    end_ns = t_start_ns + int(window_s * 1e9)
    if stop_before_ns is not None:
        end_ns = min(end_ns, stop_before_ns - 50_000_000)
    seg = [s for s in samples if t_start_ns <= s[0] <= end_ns]
    if not seg:
        return None, None
    final_mm = statistics.median(s[2] for s in seg[-min(40, len(seg)):])
    first_ns = next((s[0] for s in seg if abs(s[2] - final_mm) <= 0.03 and abs(s[3]) <= 0.2), seg[-1][0])
    return final_mm, first_ns


def _container_path(path, ws_host, ws_ctr):
    try:
        return ws_ctr / path.resolve().relative_to(ws_host)
    except ValueError:
        return None


def invoke_browser(args, out_dir, shots_dir):
    """Run browser session locally if Playwright is installed, else inside --browser-container."""
    if not args.browser_container:
        return run_browser_session(args.port, shots_dir)
    ws_host = Path(args.host_workspace).resolve()
    ws_ctr = Path(args.container_workspace)
    script_ctr = _container_path(Path(__file__), ws_host, ws_ctr)
    if script_ctr is None:
        raise ValueError(f"script {Path(__file__).resolve()} is outside --host-workspace {ws_host}")
    trace_host = out_dir / "browser_trace.json"
    trace_ctr = _container_path(trace_host, ws_host, ws_ctr)
    shots_ctr = _container_path(shots_dir, ws_host, ws_ctr)
    stage_host = stage_ctr = None
    if trace_ctr is None or shots_ctr is None:
        stage_host = Path(tempfile.mkdtemp(prefix=".lift_sync_stage_", dir=ws_host))
        stage_ctr = ws_ctr / stage_host.name
        if trace_ctr is None:
            trace_ctr = stage_ctr / "browser_trace.json"
        if shots_ctr is None:
            shots_ctr = stage_ctr / "shots"
    try:
        cmd = [
            "docker", "exec", args.browser_container, "python3", "-B", str(script_ctr),
            "--browser-only", "--port", str(args.port),
            "--browser-trace-out", str(trace_ctr), "--shots-dir", str(shots_ctr),
        ]
        subprocess.run(cmd, check=True)
        if stage_host is not None:
            staged_trace = stage_host / "browser_trace.json"
            if staged_trace.is_file():
                shutil.copyfile(staged_trace, trace_host)
            staged_shots = stage_host / "shots"
            if staged_shots.is_dir():
                for png in staged_shots.glob("*.png"):
                    shutil.copyfile(png, shots_dir / png.name)
        return json.loads(trace_host.read_text())
    finally:
        if stage_ctr is not None:
            subprocess.run(["docker", "exec", args.browser_container, "rm", "-rf", str(stage_ctr)],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
        if stage_host is not None and stage_host.exists():
            shutil.rmtree(stage_host, ignore_errors=True)


def run_proof(args):
    try:
        repo_root = require_agent_drive_root(SIM_DIR, explicit=args.agent_drive_root, caller="lift-sync")
    except WorkspaceResolutionError as exc:
        print(str(exc), file=sys.stderr)
        return 2
    _, web_rel = resolve_web_binary(repo_root, args.binary)
    if not args.host_workspace:
        args.host_workspace = str(repo_root.parent)
    if args.browser_container and _container_path(Path(__file__), Path(args.host_workspace).resolve(), Path(args.container_workspace)) is None:
        raise ValueError(f"script {Path(__file__).resolve()} is outside --host-workspace {Path(args.host_workspace).resolve()}")
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    shots_dir = Path(args.shots_dir).resolve() if args.shots_dir else out_dir
    shots_dir.mkdir(parents=True, exist_ok=True)
    tmp_parent = os.environ.get("TMPDIR") or tempfile.gettempdir()

    with tempfile.TemporaryDirectory(prefix="lift_sync_e2e_", dir=tmp_parent) as tmp_s:
        print("[lift-sync] starting Gazebo + agent_drive_web_live ...", flush=True)
        with start_stack(args, Path(tmp_s), repo_root, web_rel) as stack:
            print(f"[lift-sync] ready sim_id={stack.sim_id[:12]} port={args.port}", flush=True)

            eventually(lambda: api_json(args.port, "/api/tools/orgo_lift/status")[1].get("connected") is True, "orgo_lift connected", 15.0)
            assert api_json(args.port, "/api/tools/orgo_lift/config", {"allow_motion": True})[0] == 200
            assert api_json(args.port, "/api/tools/orgo_lift/cmd/origin", {})[0] == 200
            print("[lift-sync] homing ORGO deck ...", flush=True)
            eventually(
                lambda: (api_json(args.port, "/api/tools/orgo_lift/status")[1].get("lift") or {}).get("homed") is True
                and (api_json(args.port, "/api/tools/orgo_lift/status")[1].get("lift") or {}).get("moving") == "",
                "orgo_lift homed", 40.0, 0.25,
            )
            time.sleep(0.5)
            print("[lift-sync] running Playwright scripted-gamepad session ...", flush=True)
            trace = invoke_browser(args, out_dir, shots_dir)

            can_events = [json.loads(x) for x in stack.can_col.snapshot()]
            gz_samples = [(int(a), float(b), float(c), float(d)) for a, b, c, d in (ln.split() for ln in stack.gz_col.snapshot()) if a]
            rtf_stats = compute_rtf(stack.clk_col.snapshot())
            marks, ui_checks = trace["marks"], trace["ui_checks"]
            ws_ev, view_ev, stat_ev = trace["ws_events"], trace["view_events"], trace["status_events"]

            def can_moves_between(a_ns, b_ns):
                return [e for e in can_events if a_ns <= e["t_ns"] <= b_ns and e["dir"] == "tx" and e["op"] in ("up", "down")]

            def gz_delta(a_ns, b_ns):
                p0, _ = interp_gz(gz_samples, a_ns)
                p1, _ = interp_gz(gz_samples, b_ns)
                if p0 is None or p1 is None:
                    return 0.0
                return round(abs(p1 - p0), 4)

            edge_cases = {
                "non_standard_pad": {**ui_checks["non_standard_pad"],
                                     "can_move_orders": len(can_moves_between(marks["ns_start_ns"], marks["ns_end_ns"])),
                                     "gazebo_delta_mm": gz_delta(marks["ns_start_ns"], marks["ns_end_ns"])},
                "first_pull_held_at_connect": {**ui_checks["first_pull_held_at_connect"],
                                               "can_move_orders": len(can_moves_between(marks["fp_start_ns"], marks["fp_end_ns"])),
                                               "gazebo_delta_mm": gz_delta(marks["fp_start_ns"], marks["fp_end_ns"])},
                "both_triggers_partial_release": {**ui_checks["both_triggers_partial_release"],
                                                  "can_move_orders": len(can_moves_between(marks["both_partial_start_ns"], marks["both_partial_end_ns"]))},
                "lift_tool_off": {**ui_checks["lift_tool_off"],
                                  "can_move_orders": len(can_moves_between(marks["tool_off_start_ns"], marks["tool_off_end_ns"])),
                                  "gazebo_delta_mm": gz_delta(marks["tool_off_start_ns"], marks["tool_off_end_ns"])},
            }

            missing_event_findings: list[str] = []

            def measure_move(label, mark_ns, direction):
                key = "right" if direction == "up" else "left"
                trig = first_after(ws_ev, mark_ns, lambda e: e["dir"] == "tx" and e["msg"].get("type") == "input" and (e["msg"].get("lift_triggers") or {}).get(key, 0) >= 0.6)
                if trig is None:
                    msg = f"{label}: missing WS trigger event ({key}>=0.6)"
                    missing_event_findings.append(msg)
                    return {"error": msg}
                t0 = trig["t_ns"]
                can_cmd = first_after(can_events, t0, lambda e: e["dir"] == "tx" and e["op"] == direction)
                if can_cmd is None:
                    msg = f"{label}: missing CAN tx '{direction}' event after trigger"
                    missing_event_findings.append(msg)
                    return {"error": msg}
                can_ack = first_after(can_events, can_cmd["t_ns"], lambda e: e["dir"] == "rx" and e["op"] == "ack")
                gz0, _ = interp_gz(gz_samples, t0)
                if gz0 is None:
                    msg = f"{label}: missing Gazebo joint sample at trigger time"
                    missing_event_findings.append(msg)
                    return {"error": msg}
                sign = 1.0 if direction == "up" else -1.0
                gz_move = next((s for s in gz_samples if s[0] >= t0 and sign * (s[2] - gz0) >= 0.10), None)
                if gz_move is None:
                    msg = f"{label}: Gazebo lift did not move >=0.10 mm in direction '{direction}'"
                    missing_event_findings.append(msg)
                    return {"error": msg}
                prev_v = [e for e in view_ev if e["t_ns"] <= t0 and e["drawn_mm"] is not None]
                v_base = prev_v[-1] if prev_v else first_after(view_ev, t0, lambda e: e["drawn_mm"] is not None)
                if v_base is None:
                    msg = f"{label}: missing baseline 3D view height sample"
                    missing_event_findings.append(msg)
                    return {"error": msg}
                v0 = v_base["drawn_mm"]
                v_move = first_after(view_ev, t0, lambda e: e["drawn_mm"] is not None and sign * (e["drawn_mm"] - v0) >= 0.10)
                if v_move is None:
                    msg = f"{label}: 3D view lift did not move >=0.10 mm in direction '{direction}'"
                    missing_event_findings.append(msg)
                    return {"error": msg}
                return {
                    "start_gz_mm": round(gz0, 3),
                    "trigger_to_can_order_ms": round((can_cmd["t_ns"] - t0) / 1e6, 2),
                    "can_order_to_ack_ms": round((can_ack["t_ns"] - can_cmd["t_ns"]) / 1e6, 2) if can_ack else None,
                    "trigger_to_gazebo_motion_ms": round((gz_move[0] - t0) / 1e6, 2),
                    "trigger_to_3d_motion_ms": round((v_move["t_ns"] - t0) / 1e6, 2),
                }

            def measure_stop(label, mark_ns, pred, expect_view=True, prev_moving="up"):
                if pred:
                    ref_ev = first_after(ws_ev, mark_ns, pred)
                    if ref_ev is None:
                        msg = f"{label}: missing WS stop reference event"
                        missing_event_findings.append(msg)
                        return {"error": msg}
                    t0 = ref_ev["t_ns"]
                else:
                    t0 = mark_ns
                can_stop = first_after(can_events, t0, lambda e: e["dir"] == "tx" and e["op"] == "stop")
                if can_stop is None:
                    msg = f"{label}: missing CAN tx 'stop' event"
                    missing_event_findings.append(msg)
                    return {"error": msg}
                can_ack = first_after(can_events, can_stop["t_ns"], lambda e: e["dir"] == "rx" and e["op"] == "ack")
                next_move = first_after(can_events, can_stop["t_ns"] + 1, lambda e: e["dir"] == "tx" and e["op"] in ("up", "down"))
                gz_t0, _ = interp_gz(gz_samples, t0)
                gz_can, _ = interp_gz(gz_samples, can_stop["t_ns"])
                final_mm, settled_ns = settled_gz(gz_samples, t0, stop_before_ns=next_move["t_ns"] if next_move else None)
                if gz_t0 is None or gz_can is None or final_mm is None or settled_ns is None:
                    msg = f"{label}: missing Gazebo settled samples after stop"
                    missing_event_findings.append(msg)
                    return {"error": msg}
                v_stop = first_after(view_ev, t0, lambda e: e["moving"] != prev_moving) if expect_view else None
                return {
                    "ref_to_can_stop_ms": round((can_stop["t_ns"] - t0) / 1e6, 2),
                    "can_stop_to_ack_ms": round((can_ack["t_ns"] - can_stop["t_ns"]) / 1e6, 2) if can_ack else None,
                    "ref_to_gazebo_stop_ms": round((settled_ns - t0) / 1e6, 2),
                    "ref_to_3d_stop_ms": round((v_stop["t_ns"] - t0) / 1e6, 2) if v_stop else None,
                    "gazebo_mm_at_ref": round(gz_t0, 3), "gazebo_mm_at_can_stop": round(gz_can, 3),
                    "gazebo_mm_final": round(final_mm, 3),
                    "travel_after_ref_mm": round(abs(final_mm - gz_t0), 3),
                    "travel_after_can_stop_mm": round(abs(final_mm - gz_can), 3),
                }

            is_rel = lambda e: e["dir"] == "tx" and e["msg"].get("type") == "input" and (e["msg"].get("lift_triggers") or {}).get("left", 1) <= 0.4 and (e["msg"].get("lift_triggers") or {}).get("right", 1) <= 0.4
            is_both = lambda e: e["dir"] == "tx" and e["msg"].get("type") == "input" and (e["msg"].get("lift_triggers") or {}).get("left", 0) >= 0.6 and (e["msg"].get("lift_triggers") or {}).get("right", 0) >= 0.6
            before_lost_list = [e for e in ws_ev if e["dir"] == "tx" and e["msg"].get("type") == "input" and e["t_ns"] <= marks["lost_link_cmd_ns"] + 50_000_000]

            raise_m = measure_move("raise", marks["raise_cmd_ns"], "up")
            rel_up_m = measure_stop("release_after_raise", marks["release_up_cmd_ns"], is_rel, True, "up")
            lower_m = measure_move("lower", marks["lower_cmd_ns"], "down")
            rel_dn_m = measure_stop("release_after_lower", marks["release_down_cmd_ns"], is_rel, True, "down")
            both_m = measure_stop("both_triggers", marks["both_cmd_ns"], is_both, True, "up")
            if before_lost_list:
                lost_m = measure_stop("lost_link", before_lost_list[-1]["t_ns"], None, True, "up")
            else:
                msg = "lost_link: missing WS input event before lost_link mark"
                missing_event_findings.append(msg)
                lost_m = {"error": msg}
            close_m = measure_stop("closed_tab", marks["close_tab_ns"], None, False, "up")

            moving_abs, moving_signed, mesh_diffs = [], [], []
            for e in view_ev:
                if e["drawn_mm"] is None or e["t_ns"] < marks["raise_cmd_ns"]:
                    continue
                if e["mesh_top_mm"] is not None:
                    mesh_diffs.append(abs(e["mesh_top_mm"] - e["drawn_mm"]))
                gz_mm, gz_vel = interp_gz(gz_samples, e["t_ns"])
                if gz_mm is not None and e["moving"] in ("up", "down") and abs(gz_vel) >= 5.0:
                    moving_signed.append(e["drawn_mm"] - gz_mm)
                    moving_abs.append(abs(e["drawn_mm"] - gz_mm))

            rest_wins, all_rest = {}, []
            for name, a, b in (("bottom_0mm", marks["rest_bottom_start_ns"], marks["rest_bottom_end_ns"]),
                               ("mid_after_raise", marks["rest_mid1_start_ns"], marks["rest_mid1_end_ns"]),
                               ("mid_after_lower", marks["rest_mid2_start_ns"], marks["rest_mid2_end_ns"])):
                errs = [abs(e["drawn_mm"] - interp_gz(gz_samples, e["t_ns"])[0]) for e in view_ev if a <= e["t_ns"] <= b and e["drawn_mm"] is not None and interp_gz(gz_samples, e["t_ns"])[0] is not None]
                all_rest.extend(errs)
                rest_wins[name] = {"samples": len(errs), "mean_abs_mm": round(statistics.mean(errs), 4) if errs else None, "max_abs_mm": round(max(errs), 4) if errs else None}

            polls_ms = [(b["t_ns"] - a["t_ns"]) / 1e6 for a, b in zip(stat_ev, stat_ev[1:])
                        if a["moving"] in ("up", "down") and b["moving"] in ("up", "down") and 10.0 <= (b["t_ns"] - a["t_ns"]) / 1e6 <= 500.0]

            sync_moving = {
                "samples": len(moving_abs),
                "abs_mean_mm": round(statistics.mean(moving_abs), 3) if moving_abs else None,
                "abs_p50_mm": round(pct(moving_abs, 50), 3) if moving_abs else None,
                "abs_p95_mm": round(pct(moving_abs, 95), 3) if moving_abs else None,
                "abs_max_mm": round(max(moving_abs), 3) if moving_abs else None,
                "signed_mean_mm": round(statistics.mean(moving_signed), 3) if moving_signed else None,
                "mesh_vs_drawn_max_mm": round(max(mesh_diffs), 4) if mesh_diffs else None,
                "status_poll_moving_median_ms": round(statistics.median(polls_ms), 2) if polls_ms else None,
                "status_poll_moving_mean_ms": round(statistics.mean(polls_ms), 2) if polls_ms else None,
            }
            sync_rest = {"samples": len(all_rest), "abs_mean_mm": round(statistics.mean(all_rest), 4) if all_rest else None,
                         "abs_max_mm": round(max(all_rest), 4) if all_rest else None, "windows": rest_wins}

            findings = list(missing_event_findings)
            if trace["console_errors"] or trace["page_errors"]:
                findings.append(f"browser errors: console={len(trace['console_errors'])} page={len(trace['page_errors'])}")
            if not rtf_stats["whole_run_rtf"] or rtf_stats["whole_run_rtf"] < 0.99:
                findings.append(f"RTF below 0.99 bar: {rtf_stats}")
            if not sync_moving["abs_max_mm"] or sync_moving["abs_max_mm"] > 3.0:
                findings.append(f"moving max height diff > 3.0 mm: {sync_moving}")
            if sync_rest["abs_max_mm"] is None or sync_rest["abs_max_mm"] > 0.5:
                findings.append(f"rest max height diff > 0.5 mm: {sync_rest}")
            for k in ("non_standard_pad", "first_pull_held_at_connect"):
                if edge_cases[k]["can_move_orders"] != 0 or edge_cases[k]["gazebo_delta_mm"] > 0.05:
                    findings.append(f"{k} moved lift: {edge_cases[k]}")
            if edge_cases["both_triggers_partial_release"]["can_move_orders"] != 0:
                findings.append(f"both_triggers partial release moved lift: {edge_cases['both_triggers_partial_release']}")
            if edge_cases["lift_tool_off"]["can_move_orders"] != 0 or edge_cases["lift_tool_off"]["plate_visible"]:
                findings.append(f"lift_tool_off failed: {edge_cases['lift_tool_off']}")

            summary = {
                "world": args.world, "sim_image": args.image, "binary": web_rel,
                "clock_calibration": trace["clock_calibration"], "rtf": rtf_stats,
                "counts": {"gz_joint_samples": len(gz_samples), "view_samples": len(view_ev), "can_cmd_ack_events": len(can_events),
                           "ws_events": len(ws_ev), "console_errors": len(trace["console_errors"]), "page_errors": len(trace["page_errors"])},
                "raise": raise_m, "release_after_raise": rel_up_m, "lower": lower_m, "release_after_lower": rel_dn_m,
                "both_triggers": both_m, "lost_link": lost_m, "closed_tab": close_m,
                "sync_moving": sync_moving, "sync_rest": sync_rest, "edge_cases": edge_cases,
                "findings": findings, "verdict": "PASS" if not findings else "FINDING",
            }
            (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
            (out_dir / "can_events.json").write_text(json.dumps(can_events, indent=2) + "\n")
            print("[lift-sync] SUMMARY:\n" + json.dumps(summary, indent=2), flush=True)
            return 0 if not findings else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--agent-drive-root", default="", help="Path to agent_drive checkout (overrides AGENT_DRIVE_ROOT env, nested parent, and sibling ../agent_drive)")
    ap.add_argument("--browser-only", action="store_true", help="Run only the Playwright browser session")
    ap.add_argument("--browser-trace-out", default="")
    ap.add_argument("--browser-container", default="", help="Optional Docker container with Playwright installed")
    ap.add_argument("--host-workspace", default="", help="Host workspace root mounted into --browser-container (default: parent of agent_drive root)")
    ap.add_argument("--container-workspace", default="/root/workspace")
    ap.add_argument("--binary", default="", help="Checkout-relative or absolute path to BUILD_ROS_GAZEBO_SIM=ON agent_drive_web_live (default: auto build_gazebo/ then build/)")
    ap.add_argument("--image", default=None, help="Simulator Docker image tag (default: $GAZEBO_SIM_IMAGE or gazebo_sim:local / ghcr.io/junbug331/gazebo_sim:latest auto-fallback)")
    ap.add_argument("--web-image", default="rovifylab/agent_drive_dev:latest")
    ap.add_argument("--world", default="rolltainer_real_rack.sdf")
    ap.add_argument("--gpu", default="auto", choices=("cpu", "nvidia", "auto"))
    ap.add_argument("--port", type=int, default=19090)
    ap.add_argument("--timeout-s", type=float, default=60.0)
    ap.add_argument("--out-dir", default=".")
    ap.add_argument("--shots-dir", default="")
    args = ap.parse_args()
    args.image_explicit = bool(args.image) or bool(os.environ.get("GAZEBO_SIM_IMAGE"))
    if not args.image:
        args.image = os.environ.get("GAZEBO_SIM_IMAGE") or "gazebo_sim:local"
    if args.browser_only:
        run_browser_session(args.port, args.shots_dir or args.out_dir, args.browser_trace_out or None)
        sys.exit(0)
    sys.exit(run_proof(args))


if __name__ == "__main__":
    main()
