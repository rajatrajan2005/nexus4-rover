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
import re
import threading
import time
import urllib.error
import urllib.request
import unittest
from pathlib import Path
from unittest import mock

import wifi_link
from nav_core import LidarScan, Pose, PurePursuit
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


class StraightDriveInvariantTests(unittest.TestCase):
    def test_equal_wheel_commands_never_request_a_turn(self):
        rover = WifiRover.__new__(WifiRover)
        sent: list[tuple[int, int]] = []

        def fake_request(path: str) -> str:
            query = path.split("?", 1)[1]
            parts = dict(kv.split("=") for kv in query.split("&"))
            sent.append((int(parts["t"]), int(parts["r"])))
            return "ok"

        rover._request = fake_request  # type: ignore[assignment]
        for value in range(-255, 256):
            rover._send_drive(value, value)
            self.assertEqual(sent[-1], (value, 0),
                             f"straight command {value} became {sent[-1]}")

    def test_symmetric_pure_pursuit_straight_target_is_equal(self):
        # Explicitly symmetric fallback model still produces equal PWMs.
        pp = PurePursuit(
            wheel_base_m=0.42, wheel_diameter_m=0.072,
            max_linear_speed_mps=0.12, cruise_speed_mps=0.10,
            slow_speed_mps=0.06, lookahead_m=0.6, goal_tolerance_m=0.35,
            heading_slowdown_rad=0.8, obstacle_stop_distance_m=0.45,
            obstacle_slow_distance_m=0.9, deadband_pwm=60,
            left_k_mps_per_duty=0.003999, right_k_mps_per_duty=0.003999,
            deadband_left_pwm=60, deadband_right_pwm=60,
        )
        for dist in (0.5, 1.0, 2.0, 5.0):
            left, right, status = pp.compute(Pose(0.0, 0.0, 0.0), [(dist, 0.0)], None)
            self.assertEqual(status, "tracking")
            self.assertEqual(left, right, f"straight target {dist}m -> {(left, right)}")

    def test_deployed_pure_pursuit_straight_target_balances_ground_speed(self):
        # Deployed per-side calibration: a straight target may use unequal
        # integer PWMs, but the calibrated ground speeds must match within
        # the integer-PWM quantisation floor (<1%).
        from nav_core import wheel_speed_from_pwm

        cfg = load_config()
        r = cfg["robot"]
        pp = make_controller(cfg)
        for dist in (0.5, 1.0, 2.0, 5.0):
            left, right, status = pp.compute(Pose(0.0, 0.0, 0.0), [(dist, 0.0)], None)
            self.assertEqual(status, "tracking")
            vl = wheel_speed_from_pwm(left, "L", r)
            vr = wheel_speed_from_pwm(right, "R", r)
            self.assertLess(
                abs(vr - vl) / max(abs((vr + vl) / 2.0), 1e-9), 0.01,
                f"straight target {dist}m -> pwms {(left, right)} speeds {(vl, vr)}",
            )

    def test_equal_wheel_sim_and_calibration_pose_go_straight(self):
        # A symmetric fallback config still drives perfectly straight for
        # equal wheel commands; the deployed asymmetric config follows its
        # per-side model consistently across all dead-reckoning consumers.
        from nav_core import wheel_speed_from_pwm
        from tour_gui import SimHardware

        cfg = load_config()
        r = cfg["robot"]
        hw = SimHardware(cfg)
        hw.pose = Pose(1.2, 1.2, 0.0)
        for _ in range(20):
            hw.set_motors(135, 135, dt=0.05)
        vl = wheel_speed_from_pwm(135, "L", r)
        vr = wheel_speed_from_pwm(135, "R", r)
        self.assertNotAlmostEqual(vl, vr, places=6)
        self.assertLess(hw.pose.y, 1.2)  # weak right side -> slight right arc
        self.assertLess(hw.pose.theta, 0.0)

        sym = copy.deepcopy(cfg)
        sym["robot"].update(
            left_k_mps_per_duty=0.003999, right_k_mps_per_duty=0.003999,
            left_reverse_k_mps_per_duty=0.003999,
            right_reverse_k_mps_per_duty=0.003999,
        )
        hw2 = SimHardware(sym)
        hw2.pose = Pose(1.2, 1.2, 0.0)
        for _ in range(20):
            hw2.set_motors(135, 135, dt=0.05)
        self.assertAlmostEqual(hw2.pose.y, 1.2, places=9)
        self.assertAlmostEqual(hw2.pose.theta, 0.0, places=9)

    def test_keepalive_repeats_a_straight_command_straight(self):
        srv, port = _start_fake_esp()
        rover = WifiRover(host="127.0.0.1", port=port, keepalive_s=0.02)
        try:
            rover.set_motors(135, 135)
            time.sleep(0.12)
            rover.stop()
        finally:
            rover.close()
            srv.shutdown()
            srv.server_close()
        drive_hits = [h for h in FakeEsp.hits if h.startswith("/drive?")]
        self.assertGreaterEqual(drive_hits.count("/drive?t=135&r=0"), 2, drive_hits)
        self.assertTrue(all(h in ("/drive?t=135&r=0", "/drive?t=0&r=0")
                            for h in drive_hits), drive_hits)


class _EmptyLidar:
    def latest_scan(self) -> LidarScan:
        return LidarScan([])


class _RaceRover:
    """Records motor state; first set_motors pauses before becoming active."""

    connected = True

    def __init__(self) -> None:
        self.entered = threading.Event()
        self.release = threading.Event()
        self.active = (0, 0)
        self.stop_count = 0
        self.set_count = 0
        self._lock = threading.Lock()
        self._blocked = False

    def clear_estop(self) -> None:
        pass

    def set_motors(self, left: int, right: int, dt: float | None = None) -> None:
        with self._lock:
            self.set_count += 1
            block = not self._blocked
            self._blocked = True
        if block:
            self.entered.set()
            self.release.wait(5.0)
        with self._lock:
            self.active = (left, right)

    def stop(self) -> None:
        with self._lock:
            self.stop_count += 1
            self.active = (0, 0)


class TourConcurrencySafetyTests(unittest.TestCase):
    def _cfg(self, dests: dict) -> dict:
        cfg = copy.deepcopy(load_config())
        cfg["robot"]["wheel_sync_verified"] = True
        cfg["destinations"] = dests
        return cfg

    def test_cancel_after_command_check_never_leaves_stale_drive(self):
        cfg = self._cfg({"far": {"name": "Far", "x": 6.0, "y": 1.2}})
        rover = _RaceRover()
        nav = TourNavigator(cfg, rover, _EmptyLidar())
        try:
            nav.start("far")
            self.assertTrue(rover.entered.wait(2.0), "never tried to drive")
            canceller = threading.Thread(target=nav.cancel,
                                         args=("Stopped",), daemon=True)
            canceller.start()
            time.sleep(0.05)
            rover.release.set()
            canceller.join(2.0)
            if nav._thread is not None:
                nav._thread.join(2.0)
            self.assertEqual(rover.active, (0, 0),
                             "stale set_motors landed after stop()")
            self.assertEqual(nav.snapshot()["state"], "IDLE",
                             "cancelled run resurrected DRIVING status")
        finally:
            rover.release.set()
            nav.cancel("test end")
            if nav._thread is not None:
                nav._thread.join(2.0)

    def test_concurrent_start_is_serialized_to_one_run(self):
        class GateClearRover:
            connected = True

            def __init__(self) -> None:
                self.clear_entered = 0
                self.clear_release = threading.Event()
                self._lock = threading.Lock()

            def clear_estop(self) -> None:
                with self._lock:
                    self.clear_entered += 1
                self.clear_release.wait(3.0)

            def stop(self) -> None:
                pass

            def set_motors(self, left: int, right: int, dt: float | None = None) -> None:
                pass

        cfg = self._cfg({
            "1": {"name": "One", "x": 6.0, "y": 1.2},
            "3": {"name": "Three", "x": 6.0, "y": 6.0},
        })
        rover = GateClearRover()
        nav = TourNavigator(cfg, rover, _EmptyLidar())
        try:
            nav.start("1")
            deadline = time.monotonic() + 2.0
            while rover.clear_entered < 1 and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual(rover.clear_entered, 1)
            starter = threading.Thread(target=nav.start, args=("3",), daemon=True)
            starter.start()
            time.sleep(0.15)
            # The second start() must wait behind the first run instead of
            # spawning a second thread that shares the same generation.
            self.assertEqual(rover.clear_entered, 1)
            rover.clear_release.set()
            starter.join(2.0)
            self.assertFalse(starter.is_alive())
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                alive = [t for t in threading.enumerate()
                         if t.name.startswith("tour-") and t.is_alive()]
                if len(alive) == 1:
                    break
                time.sleep(0.01)
            self.assertEqual(len(alive), 1,
                             f"concurrent start left {len(alive)} runs alive")
        finally:
            rover.clear_release.set()
            nav.cancel("test end")
            if nav._thread is not None:
                nav._thread.join(2.0)

    def test_superseded_blocked_tick_cannot_stop_new_run(self):
        class RecRover:
            connected = True

            def __init__(self) -> None:
                self.stops = 0
                self._lock = threading.Lock()

            def clear_estop(self) -> None:
                pass

            def stop(self) -> None:
                with self._lock:
                    self.stops += 1

            def set_motors(self, left: int, right: int, dt: float | None = None) -> None:
                pass

        cfg = self._cfg({
            "1": {"name": "One", "x": 6.0, "y": 1.2},
            "3": {"name": "Three", "x": 6.0, "y": 6.0},
        })
        rover = RecRover()
        nav = TourNavigator(cfg, rover, _EmptyLidar())
        orig_compute = nav.controller.compute
        first_started = threading.Event()
        first_release = threading.Event()
        calls = {"n": 0}

        def gated_compute(pose, path, scan=None):
            calls["n"] += 1
            if calls["n"] == 1:
                first_started.set()
                first_release.wait(3.0)
                return 0, 0, "blocked"
            return orig_compute(pose, path, scan)

        nav.controller.compute = gated_compute  # type: ignore[assignment]
        try:
            nav.start("1")
            self.assertTrue(first_started.wait(2.0))
            old_thread = nav._thread
            nav.start("3")
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                snap = nav.snapshot()
                if (snap["state"] == "DRIVING"
                        and str(snap["destination"]).startswith("3.")):
                    break
                time.sleep(0.01)
            with rover._lock:
                stops_before = rover.stops
            first_release.set()
            if old_thread is not None:
                old_thread.join(2.0)
                self.assertFalse(old_thread.is_alive())
            time.sleep(0.1)
            with rover._lock:
                stops_after = rover.stops
            self.assertEqual(stops_after, stops_before,
                             "superseded run stopped the replacement rover")
            self.assertTrue(str(nav.snapshot()["destination"]).startswith("3."),
                            nav.snapshot())
        finally:
            first_release.set()
            nav.cancel("test end")
            if nav._thread is not None:
                nav._thread.join(2.0)


class LidarAndNavTests(unittest.TestCase):
    def test_open_lidar_starts_reader_and_stops_on_failure(self):
        import lidar_c1
        from unittest import mock

        with mock.patch.object(lidar_c1, "RPLidarC1") as cls:
            fake = cls.return_value
            got = lidar_c1.open_lidar("/dev/ttyUSB0")
            cls.assert_called_once_with("/dev/ttyUSB0")
            fake.start.assert_called_once_with()
            self.assertIs(got, fake)
        with mock.patch.object(lidar_c1, "RPLidarC1") as cls:
            fake = cls.return_value
            fake.start.side_effect = RuntimeError("spin failed")
            with self.assertRaises(RuntimeError):
                lidar_c1.open_lidar("/dev/ttyUSB0")
            fake.stop.assert_called_once_with()

    def test_all_tour_drivers_use_started_lidar(self):
        pi = Path(__file__).parent
        for name in ("tour_gui.py", "tour_web.py", "tour_lite.py", "touch_fb.py"):
            text = (pi / name).read_text(encoding="utf-8")
            self.assertIn("open_lidar(", text,
                          f"{name} must start the LiDAR reader via open_lidar()")

    def test_lidar_resync_waits_for_complete_descriptor(self):
        from lidar_c1 import RPLidarC1

        lidar = object.__new__(RPLidarC1)
        lidar._starting = True
        lidar._buf = bytearray(b"\xa5\x5a\x40\x00")
        lidar._resync()
        self.assertTrue(lidar._starting,
                        "partial descriptor consumed before it arrived")
        self.assertEqual(bytes(lidar._buf), b"\xa5\x5a\x40\x00")
        lidar._buf.extend(b"\x00\x00\x04")
        lidar._resync()
        self.assertFalse(lidar._starting)
        self.assertEqual(bytes(lidar._buf), b"")


class TourWebEstopTests(unittest.TestCase):
    def test_estop_request_failure_still_cancels_nav(self):
        import tour_web

        class EstopFails:
            def estop(self) -> None:
                raise ConnectionError("offline")

        class FakeNav:
            def __init__(self) -> None:
                self.rover = EstopFails()
                self.cancelled: list[str] = []

            def cancel(self, message: str = "Stopped") -> None:
                self.cancelled.append(message)

        nav = FakeNav()
        srv = tour_web.TourWebServer(("127.0.0.1", 0), nav, {"destinations": {}})
        th = threading.Thread(target=srv.serve_forever, daemon=True)
        th.start()
        try:
            port = srv.server_address[1]
            with self.assertRaises(urllib.error.HTTPError) as cm:
                urllib.request.urlopen(
                    f"http://127.0.0.1:{port}/control?op=estop", timeout=2.0)
            self.assertEqual(cm.exception.code, 502)
            self.assertTrue(nav.cancelled,
                            "E-STOP failure returned without cancelling nav")
            self.assertIn("EMERGENCY STOP", nav.cancelled[0])
        finally:
            srv.shutdown()
            srv.server_close()


class HeadlessTourGuiTests(unittest.TestCase):
    def test_missing_tk_exits_before_opening_hardware(self):
        import sys
        import tour_gui

        with mock.patch.object(tour_gui, "tk", None), \
                mock.patch.object(tour_gui, "WifiRover") as rover_cls, \
                mock.patch.object(tour_gui, "open_lidar") as lidar_open, \
                mock.patch.object(sys, "argv", ["tour_gui.py"]):
            with self.assertRaises(SystemExit) as cm:
                tour_gui.main()
        rover_cls.assert_not_called()
        lidar_open.assert_not_called()
        self.assertIn("Tkinter", str(cm.exception))


class DeployScriptTests(unittest.TestCase):
    def _run_deploy(self, ssh_rc: int, scp_rc: int):
        import os
        import shutil
        import subprocess
        import tempfile

        expect = shutil.which("expect")
        if not expect:
            self.skipTest("expect not installed")
        with tempfile.TemporaryDirectory() as td:
            fakebin = Path(td) / "bin"
            fakebin.mkdir()
            for name, rc in (("ssh", ssh_rc), ("scp", scp_rc)):
                f = fakebin / name
                f.write_text(f"#!/bin/sh\nexit {rc}\n")
                f.chmod(0o755)
            env = dict(os.environ, PATH=f"{fakebin}:/usr/bin:/bin",
                       NEXUS4_PI_PASSWORD="fake")
            return subprocess.run(
                [expect, str(Path(__file__).parent / "deploy.exp"), "127.0.0.1"],
                capture_output=True, text=True, timeout=30, env=env,
            )

    def test_failed_ssh_aborts_before_scp_and_exits_nonzero(self):
        p = self._run_deploy(ssh_rc=1, scp_rc=0)
        self.assertNotEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertNotIn("Deployed", p.stdout)

    def test_failed_scp_reports_failure(self):
        p = self._run_deploy(ssh_rc=0, scp_rc=1)
        self.assertNotEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertNotIn("Deployed", p.stdout)

    def test_successful_deploy_exits_zero(self):
        p = self._run_deploy(ssh_rc=0, scp_rc=0)
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertIn("Deployed", p.stdout)


class PolarityPersistenceTests(unittest.TestCase):
    def test_pi_production_code_never_writes_esp_config(self):
        pi = Path(__file__).parent
        for path in sorted(pi.glob("*.py")):
            if path.name.startswith("test_"):
                continue
            text = path.read_text(encoding="utf-8", errors="replace")
            self.assertNotIn("/config", text,
                             f"{path.name} must not mutate ESP config")
        for path in list(pi.glob("*.sh")) + [pi / "deploy.exp"]:
            if not path.exists():
                continue
            text = path.read_text(encoding="utf-8", errors="replace")
            self.assertNotIn("/config", text,
                             f"{path.name} must not mutate ESP config")


class FirmwareGuardTests(unittest.TestCase):
    SKETCHES = (
        Path(__file__).parent.parent / "esp32" / "nexus_wifi" / "nexus_wifi.ino",
        Path(__file__).parent.parent / "esp32" / "espcode" / "espcode.ino",
    )

    @staticmethod
    def _body(src: str, name: str) -> str:
        start = src.index(name)
        brace = src.index("{", start)
        depth = 0
        for i in range(brace, len(src)):
            if src[i] == "{":
                depth += 1
            elif src[i] == "}":
                depth -= 1
                if depth == 0:
                    return src[brace:i + 1]
        raise AssertionError(f"unclosed function {name}")

    def test_slew_only_in_closed_loop_branch_and_testmode_watchdog(self):
        for path in self.SKETCHES:
            with self.subTest(sketch=path.name):
                src = path.read_text(encoding="utf-8", errors="replace")
                slew_at = src.index("THROTTLE_SLEW_PER_SEC * dt")
                guard_at = src.rindex("#if CLOSED_LOOP_ENABLED", 0, slew_at)
                self.assertLess(guard_at, slew_at)
                self.assertIn("testMode && age > CMD_TIMEOUT_MS", src)

    def test_firmware_defaults_match_rewired_hardware_and_reset(self):
        for path in self.SKETCHES:
            with self.subTest(sketch=path.name):
                src = path.read_text(encoding="utf-8", errors="replace")
                self.assertRegex(
                    src, r"DEFAULT_LEFT_MOTOR_REVERSED\s*=\s*true")
                self.assertRegex(
                    src, r"DEFAULT_RIGHT_MOTOR_REVERSED\s*=\s*true")
                self.assertRegex(src, r"DEFAULT_LEFT_TRIM\s*=\s*1\.0f")
                self.assertRegex(src, r"DEFAULT_RIGHT_TRIM\s*=\s*1\.0f")
                for key in ('"leftRev"', '"rightRev"',
                            '"leftTrim"', '"rightTrim"'):
                    self.assertIn(key, src)
                reset = self._body(src, "void resetDriveConfig()")
                self.assertIn("DEFAULT_LEFT_MOTOR_REVERSED", reset)
                self.assertIn("DEFAULT_RIGHT_MOTOR_REVERSED", reset)

    def test_firmware_mixing_and_cmd_directions_cannot_turn_a_straight_cmd(self):
        for path in self.SKETCHES:
            with self.subTest(sketch=path.name):
                src = path.read_text(encoding="utf-8", errors="replace")
                self.assertIn("float mixL = activeThrottle + activeTurn;", src)
                self.assertIn("float mixR = activeThrottle - activeTurn;", src)
                cmd = self._body(src, "void handleCmd()")
                self.assertRegex(cmd, r'dir == "fwd"\s*\)\s*throttle\s*=\s*spd;')
                self.assertRegex(cmd, r'dir == "back"\s*\)\s*throttle\s*=\s*-spd;')
                self.assertRegex(cmd, r'dir == "left"\s*\)\s*turn\s*=\s*-spd;')
                self.assertRegex(cmd, r'dir == "right"\s*\)\s*turn\s*=\s*spd;')
                self.assertIn('server.hasArg("reset") && readBoolArg("reset", false)', src)
                for side in ("Left", "Right"):
                    setter = self._body(src, f"void set{side}MotorDirect(int speed)")
                    self.assertIn(f"{side.lower()}Trim", setter)
                    self.assertIn(f"{side.lower()}MotorReversed", setter)

    def test_phone_ui_never_posts_config_before_loading_and_only_edits_one_field(self):
        for path in self.SKETCHES:
            with self.subTest(sketch=path.name):
                src = path.read_text(encoding="utf-8", errors="replace")
                self.assertIn('id="leftReverse" type="checkbox" disabled', src)
                self.assertIn('id="leftTrim" type="range" min="50" max="100" value="100" disabled', src)
                self.assertIn('id="resetConfig"', src)
                self.assertRegex(src, r'id="resetConfig"[^>]*disabled')
                self.assertIn("var configLoaded = false;", src)
                self.assertIn("configLoaded = true;", src)
                self.assertNotIn('/config?leftReverse="', src)

    def test_legacy_uart_sketches_match_rewired_polarity(self):
        root = Path(__file__).parent.parent / "esp32"
        for rel in ("nexus_motor.ino", "nexus_motor_uart0/nexus_motor_uart0.ino"):
            with self.subTest(sketch=rel):
                src = (root / rel).read_text(encoding="utf-8", errors="replace")
                self.assertRegex(
                    src, r"\{\s*18,\s*26,\s*27,\s*14,\s*-1\.0f\s*\}")
                self.assertRegex(
                    src, r"\{\s*32,\s*33,\s*12,\s*13,\s*-1\.0f\s*\}")

    def test_config_and_stop_paths_clear_stale_commands(self):
        for path in self.SKETCHES:
            with self.subTest(sketch=path.name):
                src = path.read_text(encoding="utf-8", errors="replace")
                self.assertIn("void clearMotionCommands()", src)
                for fn in ("void handleConfig()", "void handleMotorTest()",
                           "void handleEstop()", "void handleClearEstop()"):
                    body = self._body(src, fn)
                    self.assertIn("clearMotionCommands()", body, fn)
                bool_body = self._body(src, "bool readBoolArg(")
                self.assertGreaterEqual(bool_body.count("return cur;"), 2)
                self.assertIn('v == "false"', bool_body)
                trim_body = self._body(src, "float readTrimArg(")
                self.assertGreaterEqual(trim_body.count("return cur;"), 2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
