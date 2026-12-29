#!/usr/bin/env python3
"""Fast hermetic tests for probe_health, WifiRover.estop, and TourNavigator telemetry."""
from __future__ import annotations

import copy
import http.server
import json
import socket
import threading

from tour_gui import SimHardware, TourNavigator, load_config
from wifi_link import WifiRover, probe_health


class FakeEsp(http.server.BaseHTTPRequestHandler):
    hits: list[str] = []
    health_body: bytes = b'{"ok": true, "s": "RUN", "wifi": "STA", "rssi": -50}'

    def do_GET(self) -> None:
        type(self).hits.append(self.path)
        if self.path.startswith("/health"):
            body = type(self).health_body
            ctype = "application/json"
        else:
            body = b"ok"
            ctype = "text/plain"
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args: object) -> None:
        pass


def _closed_port() -> int:
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class GatedSim(SimHardware):
    """SimHardware that blocks at start of _run until released, for race-free snapshots."""

    def __init__(self, cfg: dict) -> None:
        super().__init__(cfg)
        self.gate = threading.Event()

    def clear_estop(self) -> None:
        self.gate.wait(2.0)


class UnreachableRover:
    connected = False
    last_contact = 1.0

    def stop(self) -> None:
        pass

    def set_motors(self, left: int, right: int, dt: float | None = None) -> None:
        pass


def main() -> int:
    FakeEsp.hits = []
    srv = http.server.HTTPServer(("127.0.0.1", 0), FakeEsp)
    port = srv.server_address[1]
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
        # --- probe_health success ---
        h = probe_health("127.0.0.1", port, timeout_s=1.0)
        assert isinstance(h, dict) and h["ok"] is True and h["wifi"] == "STA", h
        print("PASS  probe_health returns parsed dict")

        # --- probe_health ignores WifiRover._lock (safe while driving) ---
        rover = WifiRover(host="127.0.0.1", port=port, keepalive_s=10.0)
        try:
            got: dict = {}
            with rover._lock:
                th = threading.Thread(
                    target=lambda: got.setdefault("h", probe_health("127.0.0.1", port, 1.0)),
                    daemon=True,
                )
                th.start()
                th.join(1.0)
                assert not th.is_alive(), "probe_health blocked on WifiRover._lock"
            assert got["h"]["s"] == "RUN"
            print("PASS  probe_health does not touch WifiRover._lock")
        finally:
            rover.close()

        # --- probe_health network failure / bad JSON / non-dict JSON ---
        assert probe_health("127.0.0.1", _closed_port(), timeout_s=0.2) is None
        print("PASS  probe_health returns None on connection error")

        FakeEsp.health_body = b"not json"
        assert probe_health("127.0.0.1", port, timeout_s=1.0) is None
        FakeEsp.health_body = b"[1, 2, 3]"
        assert probe_health("127.0.0.1", port, timeout_s=1.0) is None
        FakeEsp.health_body = b'{"ok": true, "s": "RUN", "wifi": "STA", "rssi": -50}'
        print("PASS  probe_health returns None on invalid/non-dict JSON")

        # --- estop always attempts /estop even when connected is False ---
        rover = WifiRover(host="127.0.0.1", port=port, keepalive_s=10.0)
        try:
            rover._last = (120, 120)
            rover.last_contact = 0.0
            assert rover.connected is False
            FakeEsp.hits.clear()
            rover.estop()
            assert "/estop" in FakeEsp.hits, FakeEsp.hits
            assert rover._last is None
            print("PASS  estop sends /estop while disconnected and clears keepalive command")
        finally:
            rover.close()

        # --- estop concurrent calls are safe ---
        rover = WifiRover(host="127.0.0.1", port=port, keepalive_s=10.0)
        try:
            FakeEsp.hits.clear()
            errors: list[BaseException] = []

            def worker() -> None:
                try:
                    for _ in range(3):
                        rover.estop()
                except BaseException as exc:  # pragma: no cover
                    errors.append(exc)

            threads = [threading.Thread(target=worker, daemon=True) for _ in range(4)]
            for th in threads:
                th.start()
            for th in threads:
                th.join(2.0)
            assert all(not th.is_alive() for th in threads), "concurrent estop deadlocked"
            assert not errors, errors
            assert FakeEsp.hits.count("/estop") == 12, FakeEsp.hits
            print("PASS  concurrent estop calls all deliver /estop")
        finally:
            rover.close()

        # --- estop failure: clears _last and raises ConnectionError ---
        rover = WifiRover(
            host="127.0.0.1", port=_closed_port(), timeout_s=0.2, keepalive_s=10.0
        )
        try:
            rover._last = (100, 100)
            rover.last_contact = 0.0
            try:
                rover.estop()
                raise AssertionError("estop should raise ConnectionError when offline")
            except ConnectionError:
                pass
            assert rover._last is None
            print("PASS  failed estop raises ConnectionError and clears _last")
        finally:
            rover.close()

        # --- TourNavigator status keys: initial / driving / arrived / error / cancel ---
        cfg = copy.deepcopy(load_config())
        cfg["destinations"] = {"near": {"name": "Near", "x": 1.35, "y": 1.2}}
        hw = GatedSim(cfg)
        nav = TourNavigator(cfg, hw, hw)
        s = nav.snapshot()
        assert s["dist_remaining"] is None and s["progress"] is None, s
        print("PASS  TourNavigator idle snapshot has dist_remaining=None progress=None")

        nav.start("near")
        s = nav.snapshot()
        assert s["state"] == "DRIVING" and s["destination"] == "near. Near", s
        assert abs(s["dist_remaining"] - 0.15) < 1e-6, s
        assert s["progress"] == 0.0, s
        hw.gate.set()
        if nav._thread:
            nav._thread.join(2.0)
            assert not nav._thread.is_alive()
        s = nav.snapshot()
        assert s["state"] == "arrived", s
        assert s["dist_remaining"] == 0.0 and s["progress"] == 1.0, s
        print("PASS  TourNavigator start->arrived telemetry (0.15m -> 0.0m, progress 0.0 -> 1.0)")

        # cancel clears telemetry
        hw2 = GatedSim(cfg)
        nav2 = TourNavigator(cfg, hw2, hw2)
        nav2.start("near")
        s = nav2.snapshot()
        assert s["state"] == "DRIVING" and s["dist_remaining"] is not None
        nav2.cancel("Stopped")
        s = nav2.snapshot()
        assert s["state"] == "IDLE", s
        assert s["dist_remaining"] is None and s["progress"] is None, s
        hw2.gate.set()
        if nav2._thread:
            nav2._thread.join(2.0)
        print("PASS  TourNavigator cancel clears dist_remaining/progress")

        # error path sets None
        nav3 = TourNavigator(cfg, UnreachableRover(), UnreachableRover())
        nav3.start("near")
        if nav3._thread:
            nav3._thread.join(2.0)
            assert not nav3._thread.is_alive()
        s = nav3.snapshot()
        assert s["state"] == "error", s
        assert s["dist_remaining"] is None and s["progress"] is None, s
        print("PASS  TourNavigator error snapshot has dist_remaining=None progress=None")

        # progress helper clamping
        nav._total_dist = 10.0
        assert nav._progress_for(10.0) == 0.0
        assert abs(nav._progress_for(2.5) - 0.75) < 1e-9
        assert nav._progress_for(0.0) == 1.0
        assert nav._progress_for(-5.0) == 1.0
        assert nav._progress_for(20.0) == 0.0
        nav._total_dist = 0.0
        assert nav._progress_for(0.0) == 0.0
        print("PASS  progress helper clamps to 0.0..1.0")
    finally:
        srv.shutdown()
        srv.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
