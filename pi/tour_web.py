#!/usr/bin/env python3
"""NEXUS-4 4-option touchscreen web UI for Raspberry Pi OS Lite (no desktop/X).

Serves a full-screen, phone/tablet/touchscreen-friendly menu on port 8080:
    1. Library   2. Reception   3. Management Office   4. Exit Door
plus E-STOP and live navigation status. Pure Python stdlib — no Tkinter,
Flask, or X server required.

On Pi OS Lite, open from any device joined to NEXUS-4-PI:
    http://192.168.50.1:8080     (or http://nexuspi.local:8080)

For a touchscreen attached directly to the Pi, run with --kiosk (needs
chromium installed) or point any kiosk browser at http://127.0.0.1:8080.
Test without hardware:  python3 tour_web.py --simulate
"""

from __future__ import annotations

import argparse
import html
import json
import os
import shutil
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from lidar_c1 import RPLidarC1, find_lidar_port, open_lidar
from tour_gui import SimHardware, TourNavigator, load_config
from wifi_link import DEFAULT_ESP_IP, WifiRover

PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>NEXUS-4 College Tour Guide</title>
<style>
  * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; user-select: none; }
  html, body { margin:0; height:100%; background:#101827; color:#e6edf7;
               font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", DejaVu Sans, sans-serif; }
  .wrap { display:flex; flex-direction:column; height:100%; padding:14px; gap:12px; }
  .top { display:flex; align-items:center; justify-content:space-between; gap:12px; }
  h1 { margin:0; font-size:clamp(20px,3.2vw,36px); letter-spacing:.04em; }
  .stop { background:#d32f2f; color:#fff; border:0; border-radius:12px;
          font-size:clamp(16px,2.2vw,24px); font-weight:800; padding:14px 26px; cursor:pointer; }
  .stop:active { background:#a61e1e; }
  .status { background:#1b263b; color:#8ad4ff; border-radius:12px; padding:12px 16px;
            font-size:clamp(14px,1.8vw,20px); font-weight:600; }
  .status.warn { color:#ffd166; } .status.err { color:#ff6b6b; } .status.ok { color:#6ee7b7; }
  .grid { flex:1; display:grid; grid-template-columns:1fr 1fr; gap:14px; min-height:0; }
  .dest { background:#2b7fff; color:#fff; border:0; border-radius:18px; cursor:pointer;
          font-size:clamp(20px,3.4vw,40px); font-weight:800; line-height:1.25;
          display:flex; flex-direction:column; align-items:center; justify-content:center; }
  .dest small { font-size:.48em; font-weight:500; opacity:.85; margin-top:6px; }
  .dest:active, .dest.active { background:#1e64d8; transform:scale(.99); }
  .foot { display:flex; justify-content:space-between; align-items:center; gap:12px;
          color:#9fb3c8; font-size:clamp(11px,1.3vw,15px); }
  .foot button { background:#24324a; color:#e6edf7; border:0; border-radius:8px;
                 padding:8px 14px; font-size:1em; cursor:pointer; }
</style>
</head>
<body>
<div class="wrap">
  <div class="top">
    <h1>NEXUS-4 &middot; WHERE TO?</h1>
    <button class="stop" onclick="act('estop')">E-STOP</button>
  </div>
  <div id="status" class="status">Connecting to tour controller...</div>
  <div id="grid" class="grid"></div>
  <div class="foot">
    <span id="info"></span>
    <span><button onclick="act('reset')">Reset Pose</button></span>
  </div>
</div>
<script>
const DESTS = __DESTS__;
const grid = document.getElementById('grid');
for (const [k, v] of Object.entries(DESTS)) {
  const b = document.createElement('button');
  b.className = 'dest';
  b.innerHTML = `${htmlEscape(k)}. ${htmlEscape(v.name.toUpperCase())}<small>${htmlEscape(v.x)}m, ${htmlEscape(v.y)}m</small>`;
  b.onclick = () => act('go', {dest: k});
  grid.appendChild(b);
}
function htmlEscape(s){return String(s).replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));}
async function act(op, extra={}) {
  const p = new URLSearchParams({op, ...extra});
  await fetch('/control?' + p.toString());
  refresh();
}
async function refresh() {
  try {
    const s = await (await fetch('/status')).json();
    const st = document.getElementById('status');
    st.textContent = `${s.state}  ·  ${s.destination}  ·  ${s.detail}`;
    st.className = 'status ' + (['BLOCKED','AVOID'].includes(s.state) ? 'warn'
      : ['error','timeout'].includes(s.state) ? 'err'
      : s.state === 'arrived' ? 'ok' : '');
    const [x,y,th] = s.pose;
    document.getElementById('info').textContent =
      `Wi-Fi: ${s.link}   LiDAR: ${s.lidar_pts} pts   Pose: (${x.toFixed(2)}, ${y.toFixed(2)}) m, ${(th*180/Math.PI).toFixed(0)}°   t=${s.elapsed.toFixed(1)}s`;
  } catch(e) {
    document.getElementById('status').textContent = 'Controller offline: ' + e;
    document.getElementById('status').className = 'status err';
  }
}
setInterval(refresh, 250);
refresh();
</script>
</body>
</html>
"""


class TourWebServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, addr: tuple[str, int], nav: TourNavigator, cfg: dict):
        self.nav = nav
        self.cfg = cfg
        super().__init__(addr, TourHandler)


class TourHandler(BaseHTTPRequestHandler):
    server: TourWebServer  # type: ignore[assignment]

    def _send(self, body: bytes, ctype: str = "text/html; charset=utf-8", code: int = 200) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        path, _, query = self.path.partition("?")
        nav, cfg = self.server.nav, self.server.cfg
        if path in ("/", "/index.html"):
            page = PAGE.replace("__DESTS__", json.dumps(cfg["destinations"]))
            self._send(page.encode("utf-8"))
        elif path == "/status":
            self._send(json.dumps(nav.snapshot()).encode(), "application/json")
        elif path == "/control":
            q = parse_qs(query)
            op = (q.get("op") or [""])[0]
            if op == "go":
                dest = (q.get("dest") or [""])[0]
                if dest in cfg["destinations"]:
                    # TourNavigator._run clears the estop latch under its own
                    # command-lock/generation guard.
                    nav.start(dest)
                    self._send(b"ok", "text/plain")
                else:
                    self._send(b"bad destination", "text/plain", 400)
            elif op == "estop":
                # Cancel navigation even if the HTTP estop request fails, and
                # do it before /estop so an in-flight start cannot clear it.
                nav.cancel("EMERGENCY STOP - press a destination to resume")
                try:
                    if hasattr(nav.rover, "estop"):
                        nav.rover.estop()
                except Exception as exc:
                    self._send(str(exc).encode(), "text/plain", 502)
                    return
                self._send(b"ok", "text/plain")
            elif op == "stop":
                nav.cancel("Stopped")
                self._send(b"ok", "text/plain")
            elif op == "reset":
                nav.reset_pose()
                self._send(b"ok", "text/plain")
            else:
                self._send(b"unknown op", "text/plain", 400)
        else:
            self._send(b"not found", "text/plain", 404)

    def log_message(self, fmt: str, *args: object) -> None:
        pass


def launch_kiosk(port: int) -> None:
    """Optional: open the touch UI fullscreen in a local browser (Pi with screen)."""
    browser = next(
        (b for b in ("chromium", "chromium-browser", "google-chrome", "firefox")
         if shutil.which(b)),
        None,
    )
    if not browser:
        print("--kiosk requested but no browser found; open http://127.0.0.1:%d in a browser" % port)
        return
    args = [browser, "--noerrdialogs", "--disable-infobars", "--kiosk",
            "--app=http://127.0.0.1:%d/" % port]
    if os.environ.get("DISPLAY"):
        env = None
    else:
        env = dict(os.environ, SDL_VIDEODRIVER="fbcon")
    subprocess.Popen(args, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main() -> None:
    ap = argparse.ArgumentParser(description="NEXUS-4 web touchscreen menu (Pi OS Lite)")
    ap.add_argument("--simulate", action="store_true", help="use synthetic LiDAR/rover")
    ap.add_argument("--host", default=DEFAULT_ESP_IP, help="ESP32 IP on the Pi AP")
    ap.add_argument("--lidar-port", default=None)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--kiosk", action="store_true", help="launch local kiosk browser if available")
    args = ap.parse_args()

    cfg = load_config()
    if args.simulate:
        print("SIMULATE mode: synthetic LiDAR + kinematics")
        hw = SimHardware(cfg)
        rover, lidar = hw, hw
    else:
        print(f"Connecting to ESP32 at http://{args.host} ...")
        rover = WifiRover(host=args.host)
        port = args.lidar_port or find_lidar_port() or "/dev/ttyUSB0"
        print(f"Starting RPLidar C1 on {port} @ 460800 baud ...")
        lidar = open_lidar(port)

    nav = TourNavigator(cfg, rover, lidar)
    srv = TourWebServer((args.bind, args.port), nav, cfg)
    print(f"NEXUS-4 tour UI running at http://192.168.50.1:{args.port}/ "
          f"(local: http://127.0.0.1:{args.port}/)")
    if args.kiosk:
        launch_kiosk(args.port)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        nav.cancel("Shutting down")
        srv.shutdown()
        try:
            lidar.stop()
        except Exception:
            pass
        rover.close()


if __name__ == "__main__":
    main()
