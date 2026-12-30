#!/usr/bin/env python3
"""Offline synthetic-LiDAR tests for pi/recalibrate.py and recorder ingest."""
from __future__ import annotations

import copy
import io
import json
import math
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

import recalibrate as rc
from nav_core import Pose
from ride_recorder import RideRecorder
from simulator import SimulatorMap
from tour_gui import load_config

ROOM_CFG = {
    "grid": {"width_m": 12.0, "height_m": 12.0},
    "known_obstacles": [
        {"name": "w1", "x1": 4.0, "y1": 2.0, "x2": 4.4, "y2": 5.5},
        {"name": "w2", "x1": 7.0, "y1": 4.0, "x2": 9.8, "y2": 4.4},
        {"name": "w3", "x1": 2.0, "y1": 8.0, "x2": 6.0, "y2": 8.5},
        {"name": "w4", "x1": 8.5, "y1": 7.5, "x2": 8.9, "y2": 10.0},
    ],
}


def make_raw_scan(smap: SimulatorMap, pose: Pose, n: int = 180, max_range: float = 10.0):
    raw = []
    for i in range(n):
        a = -math.pi + 2.0 * math.pi * i / n
        d = smap.raycast(pose.x, pose.y, pose.theta + a, max_range)
        if d < max_range - 0.01:
            raw.append([round(a, 4), round(d, 3)])
    return raw


def arc_endpoint(start: Pose, v_left: float, v_right: float, b: float, duration_s: float) -> Pose:
    v = 0.5 * (v_left + v_right)
    omega = (v_right - v_left) / b
    theta = omega * duration_s
    if abs(omega) > 1e-9:
        R = v / omega
        dx = R * math.sin(theta)
        dy = R * (1.0 - math.cos(theta))
    else:
        dx, dy = v * duration_s, 0.0
    c, s = math.cos(start.theta), math.sin(start.theta)
    return Pose(start.x + c * dx - s * dy, start.y + s * dx + c * dy, start.theta + theta)


class FakeClock:
    def __init__(self, t: float = 100.0):
        self.t = t

    def __call__(self) -> float:
        return self.t


class ICPTests(unittest.TestCase):
    def test_icp_recovers_synthetic_transform(self):
        smap = SimulatorMap(ROOM_CFG)
        start = Pose(3.0, 5.0, 0.0)
        vL, vR = 0.324, 0.316
        T = 4.0
        end = arc_endpoint(start, vL, vR, 0.42, T)
        a = rc.scan_spec_to_points({"points": make_raw_scan(smap, start)})
        b = rc.scan_spec_to_points({"points": make_raw_scan(smap, end)})
        res = rc.match_scans(a, b, seed_fwd_m=1.2, seed_lat_m=0.0, seed_dtheta_deg=-2.0)
        self.assertTrue(res["accepted"], res)
        self.assertAlmostEqual(res["path_m"], 1.28, delta=0.03)
        self.assertAlmostEqual(res["dtheta_deg"], math.degrees((vR - vL) / 0.42 * T), delta=0.6)
        self.assertLess(res["median_residual_m"], 0.04)

    def test_rejects_empty_or_unrelated_scans(self):
        self.assertFalse(rc.match_scans([], [])["accepted"])
        pts = [(math.cos(i * 0.1), math.sin(i * 0.1)) for i in range(50)]
        far = [(100 + x, 100 + y) for x, y in pts]
        res = rc.match_scans(pts, far, seed_fwd_m=0.0)
        self.assertFalse(res["accepted"])


class FitAndClampTests(unittest.TestCase):
    def test_fit_recovers_known_slopes(self):
        kLf, kRf = 0.00405, 0.00395
        kLr, kRr = 0.00430, 0.00400
        b = 0.42
        legs = []
        # Forward leg: equal duty140 for 4 s.
        T = 4.0
        effL = effR = 80.0
        DL = effL * T
        DR = effR * T
        s = 0.5 * (kLf * DL + kRf * DR)
        dth = (kRf * DR - kLf * DL) / b
        legs.append(rc.LegObservation("f_syn", "forward", T, DL, DR, [], [], accepted=True,
                                      path_m=s, dtheta_rad=dth))
        # Reverse leg: asymmetric duty pairs (effects D_L != D_R).
        T2 = 3.0
        DL2, DR2 = 75.0 * 3.0, 78.0 * 3.0
        s2 = 0.5 * (kLr * DL2 + kRr * DR2)
        dth2 = (kLr * DL2 - kRr * DR2) / b
        legs.append(rc.LegObservation("r_syn", "reverse", T2, DL2, DR2, [], [], accepted=True,
                                      path_m=s2, dtheta_rad=dth2))
        fit = rc.fit_calibration(legs, load_config()["robot"])
        self.assertAlmostEqual(fit["forward"]["k_left"], kLf, places=9)
        self.assertAlmostEqual(fit["forward"]["k_right"], kRf, places=9)
        self.assertAlmostEqual(fit["reverse"]["k_left"], kLr, places=9)
        self.assertAlmostEqual(fit["reverse"]["k_right"], kRr, places=9)

    def test_clamps_limit_change_bounds_and_ratio(self):
        robot = {"left_k_mps_per_duty": 0.004, "right_k_mps_per_duty": 0.004,
                 "left_reverse_k_mps_per_duty": 0.004, "right_reverse_k_mps_per_duty": 0.004,
                 "wheel_base_m": 0.42}
        fit = {
            "forward": {"k_left": 0.010, "k_right": 0.001, "n_legs": 1},
            "reverse": {"k_left": 0.0041, "k_right": 0.0040, "n_legs": 1},
            "warnings": [],
        }
        cl = rc.clamp_slopes(fit, robot, max_change=0.25)
        fl = cl["forward"]
        self.assertLessEqual(fl["k_left"], 0.004 * 1.25 + 1e-9)
        self.assertGreaterEqual(fl["k_right"], 0.004 * 0.75 - 1e-9)
        self.assertGreaterEqual(fl["k_left"] / fl["k_right"], rc.RATIO_MIN - 1e-6)
        self.assertLessEqual(fl["k_left"] / fl["k_right"], rc.RATIO_MAX + 1e-6)
        self.assertTrue(cl["warnings"])
        # Small legitimate change is untouched.
        fit2 = {"forward": {"k_left": 0.0041, "k_right": 0.0039, "n_legs": 2},
                "reverse": {"k_left": 0.0041, "k_right": 0.0039, "n_legs": 2}, "warnings": []}
        cl2 = rc.clamp_slopes(fit2, robot, max_change=0.25)
        self.assertAlmostEqual(cl2["forward"]["k_left"], 0.0041, places=6)
        self.assertAlmostEqual(cl2["forward"]["k_right"], 0.0039, places=6)


class ApplyBackupRollbackTests(unittest.TestCase):
    def test_apply_versioned_backup_dry_run_and_rollback(self):
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            map_path = tdp / "tour_map.json"
            map_path.write_text(json.dumps(load_config(), indent=2) + "\n")
            orig = json.loads(map_path.read_text())
            bdir = tdp / "backups"
            fit = {
                "forward": {"k_left": 0.00405, "k_right": 0.00395, "n_legs": 3},
                "reverse": {"k_left": 0.00430, "k_right": 0.00400, "n_legs": 3},
                "warnings": [],
            }
            # Dry run: reports plan, writes nothing.
            before_text = map_path.read_text()
            plan = rc.apply_calibration(map_path, fit, backup_dir=bdir, dry_run=True)
            self.assertTrue(plan["dry_run"])
            self.assertEqual(map_path.read_text(), before_text)
            self.assertFalse(bdir.exists())
            # Apply: writes values, increments version, creates backup.
            plan = rc.apply_calibration(map_path, fit, backup_dir=bdir, max_change=0.25)
            self.assertFalse(plan["dry_run"])
            new = json.loads(map_path.read_text())
            self.assertEqual(new["calibration_version"], orig["calibration_version"] + 1)
            self.assertAlmostEqual(new["robot"]["left_k_mps_per_duty"], 0.00405, places=6)
            self.assertAlmostEqual(new["robot"]["right_k_mps_per_duty"], 0.00395, places=6)
            self.assertAlmostEqual(new["robot"]["left_reverse_k_mps_per_duty"], 0.00430, places=6)
            self.assertAlmostEqual(new["robot"]["right_reverse_k_mps_per_duty"], 0.00400, places=6)
            # Safety/config fields untouched.
            self.assertEqual(new["robot"]["wheel_base_m"], orig["robot"]["wheel_base_m"])
            self.assertEqual(new["robot"]["wheel_diameter_m"], 0.072)
            self.assertIs(new["robot"]["wheel_sync_verified"], False)
            self.assertTrue(Path(plan["backup"]).exists())
            # Rollback restores exact original map and previous version.
            bf = rc.rollback_map(map_path, backup_dir=bdir)
            self.assertTrue(bf.exists())
            self.assertEqual(json.loads(map_path.read_text()), orig)

    def test_apply_refuses_insufficient_data_without_changing_map(self):
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            map_path = tdp / "tour_map.json"
            map_path.write_text(json.dumps(load_config(), indent=2) + "\n")
            before = map_path.read_text()
            fit = {"forward": {"k_left": 0.004, "k_right": 0.0039, "n_legs": 1},
                   "reverse": None, "warnings": ["missing reverse"]}
            with self.assertRaises(rc.RecalibrationError):
                rc.apply_calibration(map_path, fit, backup_dir=tdp / "b")
            self.assertEqual(map_path.read_text(), before)
            self.assertFalse((tdp / "b").exists())


class EndToEndRecordedTests(unittest.TestCase):
    def _record_synthetic_legs(self, td: str, cfg: dict):
        smap = SimulatorMap(ROOM_CFG)
        b = cfg["robot"]["wheel_base_m"]
        clk = FakeClock(100.0)
        rec = RideRecorder(td, config=cfg, clock=clk, flush_interval_s=0.01, batch_size=4)
        rec.start_run(name="synthetic_cal", source="test", meta={"note": "unit"})
        # Forward leg: duty 140/140 for 4 s.
        start_f = Pose(3.0, 5.0, 0.0)
        vL, vR = 0.324, 0.316  # -> true kL/kR = .00405/.00395 at eff duty 80
        end_f = arc_endpoint(start_f, vL, vR, b, 4.0)
        raw_f0 = make_raw_scan(smap, start_f)
        raw_f1 = make_raw_scan(smap, end_f)
        clk.t = 100.0
        rec.begin_leg("fwd", direction="forward", scan=raw_f0, pose=start_f)
        rec.log_command(140, 140, pose=start_f, dt=4.0)
        clk.t = 104.0
        rec.end_leg("ok", scan=raw_f1, pose=end_f)
        # Reverse leg: duty -140/-140 for 3 s with synthetic kL=.00430 kR=.00400.
        start_r = Pose(8.0, 7.0, 0.0)
        vLr, vRr = -0.00430 * 80.0, -0.00400 * 80.0
        end_r = arc_endpoint(start_r, vLr, vRr, b, 3.0)
        raw_r0 = make_raw_scan(smap, start_r)
        raw_r1 = make_raw_scan(smap, end_r)
        clk.t = 110.0
        rec.begin_leg("rev", direction="reverse", scan=raw_r0, pose=start_r)
        rec.log_command(-140, -140, pose=start_r, dt=3.0)
        clk.t = 113.0
        rec.end_leg("ok", scan=raw_r1, pose=end_r)
        rec.finish_run("ok")
        rec.close()

    def test_recorded_jsonl_recalibrates_forward_and_reverse(self):
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            cfg = load_config()
            map_path = tdp / "tour_map.json"
            map_path.write_text(json.dumps(cfg, indent=2) + "\n")
            rides = tdp / "rides"
            rides.mkdir()
            self._record_synthetic_legs(str(rides), cfg)
            result = rc.run_recalibration(
                rides_dir=rides, manifests=[], tour_map_path=map_path,
                apply=False, dry_run=True,
            )
            self.assertEqual(len(result["legs"]), 2)
            self.assertTrue(all(l["accepted"] for l in result["legs"]), result["legs"])
            fit = result["fit"]
            self.assertAlmostEqual(fit["forward"]["k_left"], 0.00405, delta=5e-5)
            self.assertAlmostEqual(fit["forward"]["k_right"], 0.00395, delta=5e-5)
            self.assertAlmostEqual(fit["reverse"]["k_left"], 0.00430, delta=8e-5)
            self.assertAlmostEqual(fit["reverse"]["k_right"], 0.00400, delta=8e-5)
            # Apply with backup, then rollback.
            applied = rc.run_recalibration(
                rides_dir=rides, manifests=[], tour_map_path=map_path,
                apply=True, dry_run=False, backup_dir=tdp / "b",
            )
            self.assertIsNone(applied["error"])
            new = json.loads(map_path.read_text())
            self.assertEqual(new["calibration_version"], cfg["calibration_version"] + 1)
            rc.rollback_map(map_path, backup_dir=tdp / "b")
            self.assertEqual(json.loads(map_path.read_text()), cfg)

    def test_manifest_cli_report_and_apply_dry_run(self):
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            cfg = load_config()
            map_path = tdp / "tour_map.json"
            map_path.write_text(json.dumps(cfg, indent=2) + "\n")
            smap = SimulatorMap(ROOM_CFG)
            b = cfg["robot"]["wheel_base_m"]
            start = Pose(3.0, 5.0, 0.0)
            end = arc_endpoint(start, 0.324, 0.316, b, 4.0)
            legs = [
                {"name": "fwd", "direction": "forward", "duration_s": 4.0,
                 "pairs": [{"share": 1.0, "left": 140, "right": 140}],
                 "scan_start": {"points": make_raw_scan(smap, start)},
                 "scan_end": {"points": make_raw_scan(smap, end)}},
                {"name": "rev", "direction": "reverse", "duration_s": 3.0,
                 "pairs": [{"share": 1.0, "left": 140, "right": 140}],
                 "scan_start": {"points": make_raw_scan(smap, Pose(8.0, 7.0, 0.0))},
                 "scan_end": {"points": make_raw_scan(
                     smap, arc_endpoint(Pose(8.0, 7.0, 0.0), -0.344, -0.320, b, 3.0))}},
            ]
            manifest = tdp / "manifest.json"
            manifest.write_text(json.dumps({"legs": legs}))
            out = io.StringIO()
            with redirect_stdout(out):
                code = rc.main(["report", "--rides-dir", "", "--manifest", str(manifest),
                                "--tour-map", str(map_path), "--json"])
            self.assertEqual(code, 0)
            data = json.loads(out.getvalue())
            self.assertEqual(data["fit"]["forward"]["n_legs"], 1)
            self.assertEqual(data["fit"]["reverse"]["n_legs"], 1)
            before = map_path.read_text()
            out = io.StringIO()
            with redirect_stdout(out):
                code = rc.main(["apply", "--rides-dir", "", "--manifest", str(manifest),
                                "--tour-map", str(map_path), "--dry-run"])
            self.assertEqual(code, 0)
            self.assertEqual(map_path.read_text(), before)
            self.assertIn("dry_run=True", out.getvalue())


if __name__ == "__main__":
    unittest.main(verbosity=2)
