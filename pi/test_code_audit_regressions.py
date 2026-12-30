#!/usr/bin/env python3
"""Regression tests for the 2026-12-30 drive-path code audit.

Covered (see audit_report.md):
 1. WifiRover keepalive must not re-send a stale drive after stop()/estop().
 2. WifiRover._request must survive a connection whose close() raises.
 3. WifiRover.probe() must not hold _lock across its HTTP exchange.
 4. TourNavigator restart must supersede the previous _run thread
    (single shared _cancel Event let both threads drive concurrently).
 5. TourNavigator per-tick grid must not double-inflate static geometry.
 6. Characterization: deployed PurePursuit never emits a one-side-zero
    command, and the WifiRover mixing inverse is within 1 PWM everywhere.
 7. Firmware guards (static): slew is closed-loop only; /motor test mode
    is governed by the watchdog.

Run from pi/:  python3 test_code_audit_regressions.py
"""
from __future__ import annotations

import copy
import http.server
import math
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

import wifi_link
from nav_core import LidarScan, Pose
from tour_gui import SimHardware, TourNavigator, load_config, make_controller
from wifi_link import WifiRover


class FakeEsp(http.server.BaseHTTPRequestHandler):
    hits: list[str] = []

    def do_GET(self) -> None:
        type(self).hits.append(self.path)
        body = b"ok"
        self.send_response(200)
        self.send_header("Content-Type", "text/plain")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args: object) -> None:
        pass


def _start_fake_esp():
    FakeEsp.hits = []
    srv = http.server.HTTPServer(("127.0.0.1", 0), FakeEsp)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, srv.server_address[1]


class KeepaliveStopRaceTests(unittest.TestCase):
    def setUp(self):
        self.srv, self.port = _start_fake_esp()

    def tearDown(self):
        self.srv.shutdown()
        self.srv.server_close()

    def _gated_rover(self):
        """WifiRover whose first keepalive send of (200,200) pauses mid-send."""
        rover = WifiRover(host="127.0.0.1", port=self.port, keepalive_s=0.03)
        rover.set_motors(200, 200)
        orig = rover._send_drive
        paused = threading.Event()
        release = threading.Event()
        gated_once = []

        def gated(left, right):
            if (left, right) == (200, 200) and not gated_once:
                gated_once.append(True)
                paused.set()
                release.wait(5.0)
            return orig(left, right)

        rover._send_drive = gated  # type: ignore[assignment]
        return rover, paused, release

    def test_no_stale_drive_after_stop(self):
        rover, paused, release = self._gated_rover()
        try:
            self.assertTrue(paused.wait(2.0), "keepalive never reached gated send")
            stopper = threading.Thread(target=rover.stop, daemon=True)
            stopper.start()
            time.sleep(0.15)
            # Whether stop() is blocked on the in-flight send (fixed) it must
            # not have overtaken it yet with the zero command.
            release.set()
            stopper.join(2.0)
            self.assertFalse(stopper.is_alive())
            time.sleep(0.15)  # a few more keepalive cycles; _last must stay None
            hits = FakeEsp.hits
            self.assertIn("/drive?t=0&r=0", hits)
            last_zero = len(hits) - 1 - hits[::-1].index("/drive?t=0&r=0")
            self.assertNotIn("/drive?t=200&r=0", hits[last_zero + 1:],
                             f"stale drive sent after stop: {hits}")
        finally:
            release.set()
            rover.close()

    def test_no_stale_drive_after_estop(self):
        rover, paused, release = self._gated_rover()
        try:
            self.assertTrue(paused.wait(2.0), "keepalive never reached gated send")
            stopper = threading.Thread(target=rover.estop, daemon=True)
            stopper.start()
            time.sleep(0.15)
            release.set()
            stopper.join(2.0)
            self.assertFalse(stopper.is_alive())
            time.sleep(0.15)
            hits = FakeEsp.hits
            self.assertIn("/estop", hits)
            estop_at = hits.index("/estop")
            self.assertNotIn("/drive?t=200&r=0", hits[estop_at + 1:],
                             f"stale drive sent after estop: {hits}")
        finally:
            release.set()
            rover.close()


class _StubResponse:
    def read(self):
        return b"ok"

    def close(self):
        pass


class _StubConn:
    """First connection fails on request and its close() also raises."""

    instances = 0
    started = threading.Event()
    release = threading.Event()
    block = False

    def __init__(self, *args, **kwargs):
        type(self).instances += 1
        self.n = type(self).instances

    def request(self, *args, **kwargs):
        if type(self).block:
            type(self).started.set()
            type(self).release.wait(5.0)
            return
        if self.n == 1:
            raise ConnectionResetError("stale connection")

    def getresponse(self):
        return _StubResponse()

    def close(self):
        if self.n == 1:
            raise OSError("close failed")


class RequestRobustnessTests(unittest.TestCase):
    def _rover_without_threadproblem(self):
        # keepalive_s huge: thread parks in wait() for the test duration.
        return WifiRover(host="127.0.0.1", port=9, keepalive_s=60.0)

    def test_request_retries_when_close_raises(self):
        _StubConn.instances = 0
        _StubConn.block = False
        rover = self._rover_without_threadproblem()
        try:
            with mock.patch.object(wifi_link.http.client, "HTTPConnection", _StubConn):
                body = rover._request("/drive?t=1&r=2")
            self.assertEqual(body, "ok")
            self.assertEqual(_StubConn.instances, 2, "did not retry on a fresh connection")
        finally:
            rover.close()

    def test_probe_does_not_hold_lock_across_http(self):
        _StubConn.instances = 0
        _StubConn.block = True
        _StubConn.started.clear()
        _StubConn.release.clear()
        rover = self._rover_without_threadproblem()
        probe_thread = threading.Thread(target=rover.probe, daemon=True)
        try:
            with mock.patch.object(wifi_link.http.client, "HTTPConnection", _StubConn):
                probe_thread.start()
                self.assertTrue(_StubConn.started.wait(2.0), "probe never started HTTP")
                acquired = rover._lock.acquire(timeout=1.0)
                try:
                    self.assertTrue(acquired, "probe() held _lock across its HTTP exchange")
                finally:
                    if acquired:
                        rover._lock.release()
                _StubConn.release.set()
                probe_thread.join(2.0)
        finally:
            _StubConn.release.set()
            _StubConn.block = False
            rover.close()


class _GatedSim(SimHardware):
    def __init__(self, cfg):
        super().__init__(cfg)
        self.gate = threading.Event()

    def clear_estop(self) -> None:
        self.gate.wait(5.0)


class TourRestartTests(unittest.TestCase):
    def test_restart_supersedes_previous_run_thread(self):
        cfg = copy.deepcopy(load_config())
        hw = _GatedSim(cfg)
        nav = TourNavigator(cfg, hw, hw)
        nav.start("1")
        t1 = nav._thread
        nav.start("3")  # immediate restart, first thread still gated in clear_estop
        t2 = nav._thread
        try:
            self.assertIsNot(t1, t2)
            hw.gate.set()
            assert t1 is not None and t2 is not None
            t1.join(3.0)
            self.assertFalse(t1.is_alive(),
                             "superseded _run thread kept driving after restart")
            self.assertTrue(t2.is_alive(), "replacement _run thread died")
            alive = [t.name for t in threading.enumerate()
                     if t.name.startswith("tour-") and t.is_alive()]
            self.assertEqual(alive, ["tour-3"], alive)
        finally:
            hw.gate.set()
            nav.cancel("test end")
            if t2 is not None:
                t2.join(3.0)


class TickGridTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.hw = SimHardware(self.cfg)
        self.nav = TourNavigator(self.cfg, self.hw, self.hw)

    def test_tick_grid_does_not_double_inflate_static_map(self):
        scan = self.hw.get_scan()
        grid = self.nav._tick_grid(Pose(**self.cfg["start_pose"]), scan, 8.0)
        base_blocked = sum(row.count(True) for row in self.nav.base_grid._blocked)
        tick_blocked = sum(row.count(True) for row in grid._blocked)
        self.assertEqual(tick_blocked, base_blocked,
                         "per-tick grid inflated static geometry a second time")

    def test_tick_grid_inflates_new_hit_once(self):
        pose = Pose(1.2, 1.2, 0.0)
        scan = LidarScan([(0.0, 3.0, True)])  # hit at (4.2, 1.2), open floor
        grid = self.nav._tick_grid(pose, scan, 8.0)

        def blocked_at(x, y):
            cx, cy = grid.world_to_cell(x, y)
            return grid.is_blocked_cell(cx, cy)

        self.assertTrue(blocked_at(4.2, 1.2))
        self.assertTrue(blocked_at(4.5, 1.2))    # 0.3 m from hit: inside inflation
        self.assertFalse(blocked_at(4.9, 1.2))   # 0.7 m from hit: outside


class CharacterizationTests(unittest.TestCase):
    def test_deployed_pure_pursuit_never_commands_one_side_zero(self):
        pp = make_controller(load_config())
        checked = 0
        for deg in range(-180, 181, 5):
            for dist in (0.5, 1.0, 2.0, 5.0):
                target = (dist * math.cos(math.radians(deg)),
                          dist * math.sin(math.radians(deg)))
                left, right, status = pp.compute(Pose(0.0, 0.0, 0.0), [target], None)
                if status != "tracking":
                    continue
                checked += 1
                self.assertEqual((left == 0), (right == 0),
                                 f"one-side-zero at deg={deg}: {(left, right)}")
                if left != 0:
                    self.assertGreaterEqual(abs(left), pp.deadband_left_pwm)
                if right != 0:
                    self.assertGreaterEqual(abs(right), pp.deadband_right_pwm)
        self.assertGreater(checked, 250)

    def test_wifi_mixing_inverse_within_one_pwm(self):
        rover = WifiRover.__new__(WifiRover)
        sent: dict[str, int] = {}

        def fake_request(path):
            query = path.split("?", 1)[1]
            parts = dict(kv.split("=") for kv in query.split("&"))
            sent["t"], sent["r"] = int(parts["t"]), int(parts["r"])
            return "ok"

        rover._request = fake_request  # type: ignore[assignment]
        worst = 0
        for left in range(-255, 256, 3):
            for right in range(-255, 256, 3):
                rover._send_drive(left, right)
                mix_l = sent["t"] + sent["r"]
                mix_r = sent["t"] - sent["r"]
                peak = max(abs(mix_l), abs(mix_r))
                if peak > 255:
                    mix_l = round(mix_l * 255 / peak)
                    mix_r = round(mix_r * 255 / peak)
                worst = max(worst, abs(mix_l - left), abs(mix_r - right))
                if abs(left) >= 2:
                    self.assertNotEqual(mix_l, 0, (left, right, mix_l, mix_r))
                if abs(right) >= 2:
                    self.assertNotEqual(mix_r, 0, (left, right, mix_l, mix_r))
        self.assertLessEqual(worst, 1)


class FirmwareGuardTests(unittest.TestCase):
    def test_slew_only_in_closed_loop_branch_and_testmode_watchdog(self):
        src = (Path(__file__).parent.parent / "esp32" / "nexus_wifi"
               / "nexus_wifi.ino").read_text(encoding="utf-8", errors="replace")
        slew_at = src.index("THROTTLE_SLEW_PER_SEC * dt")
        guard_at = src.rindex("#if CLOSED_LOOP_ENABLED", 0, slew_at)
        self.assertLess(guard_at, slew_at)
        self.assertIn("testMode && age > CMD_TIMEOUT_MS", src)


if __name__ == "__main__":
    unittest.main(verbosity=2)
