#!/usr/bin/env python3
"""Tests for the permanent LiDAR ride recorder and TourNavigator integration."""
from __future__ import annotations

import copy
import json
import math
import tempfile
import time
import unittest
from pathlib import Path

from nav_core import LidarScan, Pose
from ride_recorder import (
    NullRideRecorder,
    RideRecorder,
    iter_jsonl,
    load_run_records,
    scan_points,
)
from tour_gui import SimHardware, TourNavigator, load_config


def _fake_scan(n=200):
    readings = []
    for i in range(n):
        a = -math.pi + 2.0 * math.pi * i / n
        d = 1.0 + 0.5 * (i % 7) / 7.0
        readings.append((a, d, True))
    readings.append((0.1, 0.0, False))
    return LidarScan(readings)


class ScanPointsTests(unittest.TestCase):
    def test_downsample_and_input_formats(self):
        scan = _fake_scan(400)
        pts = scan_points(scan, max_points=50)
        self.assertEqual(len(pts), 50)
        self.assertTrue(all(0.05 < d < 12.0 for _, d in pts))
        # Saved scan dict and raw point list are accepted too.
        raw = [[0.1, 2.0], [0.2, 2.5], [0.3, 0.01]]
        self.assertEqual(len(scan_points({"raw": raw}, max_points=10)), 2)
        self.assertEqual(len(scan_points(raw, max_points=10)), 2)
        self.assertEqual(scan_points(None), [])
        self.assertEqual(scan_points(LidarScan([])), [])


class RecorderTests(unittest.TestCase):
    def test_records_all_required_fields_and_reloads(self):
        with tempfile.TemporaryDirectory() as td:
            cfg = load_config()
            rec = RideRecorder(td, config=cfg, flush_interval_s=0.01, batch_size=4, max_points=40)
            run_id = rec.start_run(name="unit_run", source="direct", meta={"leg": "fwd"})
            self.assertTrue(run_id.startswith("run-"))
            pose = Pose(1.0, 2.0, 0.1)
            scan = _fake_scan(300)
            rec.log_scan(scan, pose=pose, kind="start")
            rec.log_command(144, 145, pose=pose, dt=0.05)  # odd parity -> encoded safely
            rec.log_command(136, 136, pose=pose, dt=0.05)
            rec.log_health({"ok": True, "s": "RUN", "rssi": -47})
            rec.log_scan_match({"dx": 0.02, "dy": -0.01, "dtheta": 0.01,
                                "score_before": 0.4, "score_after": 0.8, "n_points": 80}, pose)
            rec.begin_leg("fwd_leg", direction="forward", target_distance_m=5.0, scan=scan, pose=pose)
            rec.end_leg("ok", scan=scan, pose=pose)
            rec.finish_run("ok", state="arrived")
            rec.close()

            files = sorted(Path(td).glob("*.jsonl"))
            self.assertEqual(len(files), 1)
            records = load_run_records(td)
            types = [r["type"] for r in records]
            self.assertEqual(types[0], "run_start")
            self.assertEqual(types[-1], "run_end")
            for expected in ("scan", "command", "health", "scan_match", "leg_start", "leg_end"):
                self.assertIn(expected, types)
            rs = records[0]
            self.assertEqual(rs["run_id"], run_id)
            self.assertEqual(rs["source"], "direct")
            self.assertEqual(rs["config_version"], cfg.get("calibration_version"))
            self.assertEqual(len(rs["config_digest"]), 16)
            self.assertEqual(rs["robot"]["wheel_diameter_m"], 0.072)
            scan_rec = next(r for r in records if r["type"] == "scan")
            self.assertLessEqual(len(scan_rec["points"]), 40)
            self.assertEqual(scan_rec["pose"], {"x": 1.0, "y": 2.0, "theta": 0.1})
            cmds = [r for r in records if r["type"] == "command"]
            # Odd-parity request is recorded with both requested and encoded values.
            c0 = cmds[0]
            self.assertEqual((c0["left"], c0["right"]), (144, 145))
            self.assertEqual((c0["actual_left"], c0["actual_right"]),
                             (c0["t"] + c0["r"], c0["t"] - c0["r"]))
            self.assertEqual((c0["t"], c0["r"]), (144, -1))
            health = next(r for r in records if r["type"] == "health")
            self.assertEqual(health["rssi"], -47)
            self.assertEqual(health["state"], "RUN")
            sm = next(r for r in records if r["type"] == "scan_match")
            self.assertTrue(sm["accepted"])
            self.assertEqual(sm["score_after"], 0.8)

    def test_nonblocking_drop_oldest_under_backpressure(self):
        with tempfile.TemporaryDirectory() as td:
            rec = RideRecorder(td, queue_max=8, batch_size=4, flush_interval_s=0.02)
            real_write = rec._write_batch

            def slow_write(batch):
                time.sleep(0.02)
                real_write(batch)

            rec._write_batch = slow_write  # type: ignore[assignment]
            rec.start_run(name="flood")
            t0 = time.monotonic()
            for i in range(500):
                rec.record("tick", i=i, payload="x" * 40)
            elapsed = time.monotonic() - t0
            # Must return quickly (queueing is async; never waits for disk).
            self.assertLess(elapsed, 0.35)
            st = rec.stats
            self.assertGreater(st["dropped"], 0)
            rec.finish_run("ok")
            rec.close(timeout=3.0)
            records = load_run_records(td)
            self.assertGreater(len(records), 0)
            self.assertTrue(all(r["type"] in ("run_start", "tick", "run_end") for r in records))
            # Latest records survive drop-oldest.
            self.assertEqual(records[-1]["type"], "run_end")

    def test_size_capped_rotation_and_reload(self):
        with tempfile.TemporaryDirectory() as td:
            rec = RideRecorder(td, max_file_bytes=350, flush_interval_s=0.01, batch_size=1)
            rec.start_run(name="rotate")
            for i in range(20):
                rec.record("event", i=i, data="y" * 60)
            rec.finish_run("ok")
            rec.close()
            files = sorted(Path(td).glob("*.jsonl"))
            self.assertGreater(len(files), 2)
            self.assertTrue(all("part" in f.name for f in files))
            records = [r for f in files for r in iter_jsonl(f)]
            self.assertEqual(len(records), 22)  # run_start + 20 events + run_end
            ev = [r["i"] for r in records if r["type"] == "event"]
            self.assertEqual(ev, list(range(20)))
            # Each file is append-only JSONL bounded by the cap (except impossible single lines).
            for f in files:
                lines = [ln for ln in f.read_text().splitlines() if ln.strip()]
                self.assertTrue(all(isinstance(json.loads(ln), dict) for ln in lines))
                if len(lines) > 1:
                    self.assertLessEqual(f.stat().st_size, 350)

    def test_null_recorder_and_disabled_config(self):
        null = NullRideRecorder()
        self.assertFalse(null.enabled)
        self.assertEqual(null.start_run(), "")
        self.assertFalse(null.log_scan(_fake_scan()))
        self.assertFalse(null.log_command(1, 1))
        self.assertFalse(null.record("x"))
        null.close()
        cfg = copy.deepcopy(load_config())
        cfg["logging"] = {"enabled": False}
        hw = SimHardware(cfg)
        nav = TourNavigator(cfg, hw, hw)
        self.assertFalse(getattr(nav.recorder, "enabled", False))

    def test_tour_navigator_records_real_run_with_injected_recorder(self):
        with tempfile.TemporaryDirectory() as td:
            cfg = copy.deepcopy(load_config())
            cfg["navigation"]["control_hz"] = 50
            cfg["navigation"]["goal_tolerance_m"] = 0.2
            cfg["destinations"]["test"] = {"name": "Nearby", "x": 1.8, "y": 1.2}
            rec = RideRecorder(td, config=cfg, flush_interval_s=0.01, batch_size=8, max_points=80)
            hw = SimHardware(cfg)
            nav = TourNavigator(cfg, hw, hw, recorder=rec)
            nav.start("test")
            deadline = time.monotonic() + 10.0
            while nav._thread and nav._thread.is_alive() and time.monotonic() < deadline:
                time.sleep(0.02)
            if nav._thread and nav._thread.is_alive():
                nav.cancel("timeout")
            time.sleep(0.05)
            rec.close()
            records = load_run_records(td)
            types = [r["type"] for r in records]
            self.assertIn("run_start", types)
            self.assertIn("run_end", types)
            self.assertIn("scan", types)
            self.assertIn("command", types)
            start = next(r for r in records if r["type"] == "run_start")
            self.assertEqual(start["source"], "tour_navigator")
            self.assertEqual(start["meta"]["dest_key"], "test")
            scan_rec = next(r for r in records if r["type"] == "scan")
            self.assertLessEqual(len(scan_rec["points"]), 80)


if __name__ == "__main__":
    unittest.main(verbosity=2)
