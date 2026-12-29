#!/usr/bin/env python3
"""Headless tests for nav_core.match_pose (LiDAR scan-matching localization)."""

from __future__ import annotations

import contextlib
import io
import math
import random
import unittest

from nav_core import LidarScan, OccupancyGrid, Pose, match_pose
from simulator import SimulatorMap


def room_cfg() -> dict:
    return {
        "grid": {"width_m": 10, "height_m": 8, "resolution_m": 0.1},
        "known_obstacles": [
            {"name": "bottom_wall", "x1": 0, "y1": 0, "x2": 10, "y2": 0.3},
            {"name": "top_wall", "x1": 0, "y1": 7.7, "x2": 10, "y2": 8.0},
            {"name": "left_wall", "x1": 0, "y1": 0, "x2": 0.3, "y2": 8},
            {"name": "right_wall", "x1": 9.7, "y1": 0, "x2": 10, "y2": 8},
            {"name": "interior", "x1": 4, "y1": 3.5, "x2": 6, "y2": 3.8},
        ],
    }


def room_grid() -> OccupancyGrid:
    grid = OccupancyGrid(10, 8, 0.1)
    for obs in room_cfg()["known_obstacles"]:
        grid.add_rect_obstacle(obs["x1"], obs["y1"], obs["x2"], obs["y2"])
    return grid


def scan_from(true_pose: Pose) -> LidarScan:
    cfg = {
        **room_cfg(),
        "destinations": {},
        "start_pose": {"x": true_pose.x, "y": true_pose.y, "theta": true_pose.theta},
    }
    sim_map = SimulatorMap(cfg)
    readings = []
    for i in range(120):
        angle_rel = -math.pi + i * math.radians(3)
        dist = sim_map.raycast(true_pose.x, true_pose.y, true_pose.theta + angle_rel, 8.0)
        readings.append((angle_rel, dist, dist < 8.0))
    return LidarScan(readings)


def scan_from_single_wall(true_pose: Pose) -> LidarScan:
    """Hand-built scan against only the bottom wall rect (0,0)-(10,0.3).

    Rays are intersected directly with that rect (slab method); rays that
    miss it are invalid/no-return, so no other wall can disambiguate x.
    """
    x1, y1, x2, y2 = 0.0, 0.0, 10.0, 0.3
    readings = []
    for i in range(360):
        angle_rel = -math.pi + i * math.radians(1)
        world = true_pose.theta + angle_rel
        dx, dy = math.cos(world), math.sin(world)
        tmin, tmax = -math.inf, math.inf
        hit = True
        for origin, direction, lo, hi in (
            (true_pose.x, dx, x1, x2),
            (true_pose.y, dy, y1, y2),
        ):
            if abs(direction) < 1e-12:
                if origin < lo or origin > hi:
                    hit = False
                    break
            else:
                ta = (lo - origin) / direction
                tb = (hi - origin) / direction
                if ta > tb:
                    ta, tb = tb, ta
                tmin = max(tmin, ta)
                tmax = min(tmax, tb)
        dist = tmin if (hit and tmax >= tmin and tmin > 0) else 8.0
        readings.append((angle_rel, dist, hit and tmax >= tmin and 0 < dist < 8.0))
    return LidarScan(readings)


class TestMatchPose(unittest.TestCase):
    def test_recovers_perturbed_pose(self):
        true = Pose(3.0, 4.0, 0.5)
        est = Pose(true.x + 0.25, true.y - 0.2, true.theta + 0.08)
        corrected, info = match_pose(room_grid(), est, scan_from(true))
        self.assertIsNotNone(info)
        self.assertLess(math.hypot(corrected.x - true.x, corrected.y - true.y), 0.12)
        self.assertLess(abs(corrected.theta - true.theta), 0.05)
        self.assertGreater(info["score_after"], info["score_before"])
        self.assertGreaterEqual(info["n_points"], 40)

    def test_already_correct_pose_is_noop(self):
        true = Pose(3.0, 4.0, 0.5)
        corrected, info = match_pose(room_grid(), true, scan_from(true))
        self.assertIsNone(info)  # improvement gate: nothing to gain

    def test_too_few_points_no_correction(self):
        scan = LidarScan([(0.0, 2.0, True)] * 5)
        corrected, info = match_pose(room_grid(), Pose(3, 4, 0), scan)
        self.assertIsNone(info)

    def test_single_wall_ambiguity_no_correction(self):
        # Only a bottom wall rect in an otherwise empty 10x8 grid: sliding
        # along x scores equally -> margin gate must reject every offset.
        g = OccupancyGrid(10, 8, 0.1)
        g.add_rect_obstacle(0, 0, 10, 0.3)
        true = Pose(5.0, 3.0, -math.pi / 2)  # facing the wall
        est = Pose(5.3, 3.1, -math.pi / 2)
        scan = scan_from_single_wall(true)
        est_before = (est.x, est.y, est.theta)
        readings_before = list(scan.readings)
        cells_before = [[g.get(cx, cy) for cx in range(g.cols)] for cy in range(g.rows)]
        corrected, info = match_pose(g, est, scan)
        self.assertIsNone(info)
        # match_pose must not mutate its inputs.
        self.assertEqual((est.x, est.y, est.theta), est_before)
        self.assertEqual(scan.readings, readings_before)
        self.assertEqual(
            [[g.get(cx, cy) for cx in range(g.cols)] for cy in range(g.rows)],
            cells_before,
        )

    def test_blocked_candidate_never_selected(self):
        # Estimate inside/next to the interior rect wall of room_grid():
        # an accepted correction must never land the robot cell on an
        # OCCUPIED cell; with no correction the pose is returned unchanged.
        grid = room_grid()
        est = Pose(5.0, 3.65, 0.0)  # inside interior rect y 3.5..3.8
        corrected, info = match_pose(grid, est, scan_from(Pose(3, 4, 0.5)))
        if info is not None:
            cx, cy = grid.world_to_cell(corrected.x, corrected.y)
            self.assertNotEqual(grid.get(cx, cy), OccupancyGrid.OCCUPIED)
        else:
            self.assertEqual(corrected, est)
        # Accepted-correction path: estimate inside the rect near its west
        # end, true pose just north of the rect within reach (dy=+0.3).
        est2 = Pose(4.2, 3.65, 0.5)
        corrected2, info2 = match_pose(grid, est2, scan_from(Pose(4.2, 3.95, 0.5)))
        self.assertIsNotNone(info2)
        cx, cy = grid.world_to_cell(corrected2.x, corrected2.y)
        self.assertNotEqual(grid.get(cx, cy), OccupancyGrid.OCCUPIED)

    def test_systematic_rotation_beyond_search_no_correction(self):
        # Controller ruling 2026-12-29 (Task 2 review): at +0.20 rad systematic
        # rotation the verbatim gates accept a PARTIAL edge correction
        # (dtheta +0.12, successive 1 Hz matches converge) — pin that accepted
        # behavior; rejection is pinned at +0.24 where no candidate passes.
        # (Review Focus #3)
        shifted20 = Pose(3.0, 4.0, 0.5 + 0.20)
        corrected, info = match_pose(room_grid(), Pose(3.0, 4.0, 0.5), scan_from(shifted20))
        self.assertIsNotNone(info)
        self.assertAlmostEqual(info["dtheta"], 0.12, places=6)
        self.assertGreater(info["score_after"], info["score_before"])
        shifted24 = Pose(3.0, 4.0, 0.5 + 0.24)
        corrected, info = match_pose(room_grid(), Pose(3.0, 4.0, 0.5), scan_from(shifted24))
        self.assertIsNone(info)

    def test_diluted_scan_no_correction(self):
        # 80% random points + 20% true wall points: below min_hit_frac lift.
        rng = random.Random(7)
        pts = [(rng.uniform(-math.pi, math.pi), rng.uniform(0.5, 7.5), True) for _ in range(80)]
        pts += [r for r in scan_from(Pose(3, 4, 0.5)).readings if r[2]][:20]
        corrected, info = match_pose(room_grid(), Pose(3.25, 3.8, 0.58), LidarScan(pts))
        self.assertIsNone(info)


class TestScanMatchConfig(unittest.TestCase):
    def test_match_grid_is_uninflated(self):
        from tour_gui import build_match_grid, build_grid, load_config

        cfg = load_config()  # tour_gui.load_config, pi/tour_map.json
        mg, bg = build_match_grid(cfg), build_grid(cfg)
        # a cell 0.2 m beyond a wall rect: blocked in inflated base, free in match grid
        # (midpoint of the rect: rect["x1"]==0.0 is inside wall_left, so that
        # corner cell is legitimately occupied in both grids)
        rect = cfg["known_obstacles"][0]
        cx, cy = mg.world_to_cell((rect["x1"] + rect["x2"]) / 2, rect["y2"] + 0.2)
        self.assertTrue(bg.is_blocked_cell(cx, cy))
        self.assertFalse(mg.is_blocked_cell(cx, cy))

    def test_scan_match_disabled_by_default(self):
        from tour_gui import TourNavigator, SimHardware, load_config

        cfg = load_config()
        hw = SimHardware(cfg)
        nav = TourNavigator(cfg, hw, hw)
        self.assertFalse(nav._scan_match_cfg["enabled"])
        snap = nav.snapshot()
        self.assertIn("loc_score", snap)
        self.assertIsNone(snap["loc_score"])
        self.assertIn("loc_correction", snap)
        self.assertIsNone(snap["loc_correction"])

    def test_scan_match_defaults_when_section_absent(self):
        import copy

        from tour_gui import TourNavigator, SimHardware, load_config

        cfg = copy.deepcopy(load_config())
        cfg.get("navigation", {}).pop("scan_match", None)
        hw = SimHardware(cfg)
        nav = TourNavigator(cfg, hw, hw)
        self.assertFalse(nav._scan_match_cfg["enabled"])
        self.assertEqual(nav._scan_match_cfg["period_s"], 1.0)
        self.assertEqual(nav._scan_match_cfg["max_range"], 8.0)
        self.assertEqual(nav._scan_match_cfg["search_xy_m"], 0.3)
        self.assertEqual(nav._scan_match_cfg["search_theta_rad"], 0.12)
        self.assertEqual(nav._scan_match_cfg["xy_step_m"], 0.1)
        self.assertEqual(nav._scan_match_cfg["theta_step_rad"], 0.04)
        self.assertEqual(nav._scan_match_cfg["min_hit_frac"], 0.35)
        self.assertEqual(nav._scan_match_cfg["min_improve"], 0.10)
        self.assertEqual(nav._scan_match_cfg["min_margin"], 0.05)
        self.assertEqual(nav._last_match_t, 0.0)

    def test_scan_match_max_range_precedence(self):
        # Whitelist precedence: navigation.scan_match.max_range wins over
        # grid.lidar_max_range_m (which wins over the 8.0 default).
        import copy

        from tour_gui import TourNavigator, SimHardware, load_config

        cfg = copy.deepcopy(load_config())
        cfg.setdefault("navigation", {}).setdefault("scan_match", {})["max_range"] = 5.5
        cfg.setdefault("grid", {})["lidar_max_range_m"] = 6.5
        hw = SimHardware(cfg)
        nav = TourNavigator(cfg, hw, hw)
        self.assertEqual(nav._scan_match_cfg["max_range"], 5.5)
        # Grid-fallback leg: scan_match.max_range absent -> grid value,
        # distinguished from the 8.0 default.
        cfg2 = copy.deepcopy(load_config())
        cfg2.setdefault("navigation", {}).setdefault("scan_match", {}).pop(
            "max_range", None
        )
        cfg2.setdefault("grid", {})["lidar_max_range_m"] = 6.5
        hw2 = SimHardware(cfg2)
        nav2 = TourNavigator(cfg2, hw2, hw2)
        self.assertEqual(nav2._scan_match_cfg["max_range"], 6.5)

    def test_parse_scan_match_cfg_enabled_strictness(self):
        from tour_gui import parse_scan_match_cfg

        def enabled(value):
            cfg = {"navigation": {"scan_match": {"enabled": value}}, "grid": {}}
            return parse_scan_match_cfg(cfg)["enabled"]

        self.assertFalse(enabled("false"))
        self.assertFalse(enabled("true"))
        self.assertFalse(enabled("off"))
        self.assertFalse(enabled(None))
        self.assertFalse(enabled(False))
        self.assertFalse(enabled(0))
        self.assertFalse(enabled(2))
        self.assertTrue(enabled(True))
        self.assertTrue(enabled(1))

    def test_parse_scan_match_cfg_rejects_bad_numerics(self):
        from tour_gui import parse_scan_match_cfg

        def parsed(overrides, grid=None):
            cfg = {
                "navigation": {"scan_match": dict(overrides)},
                "grid": grid or {},
            }
            return parse_scan_match_cfg(cfg)

        # null / non-numeric string / numeric string -> spec defaults
        for bad in (None, "abc", "0.2"):
            with self.subTest(bad=bad):
                out = parsed(
                    {
                        "period_s": bad,
                        "xy_step_m": bad,
                        "theta_step_rad": bad,
                        "search_xy_m": bad,
                        "search_theta_rad": bad,
                        "min_hit_frac": bad,
                        "min_improve": bad,
                        "min_margin": bad,
                        "max_range": bad,
                    }
                )
                self.assertEqual(out["period_s"], 1.0)
                self.assertEqual(out["xy_step_m"], 0.1)
                self.assertEqual(out["theta_step_rad"], 0.04)
                self.assertEqual(out["search_xy_m"], 0.3)
                self.assertEqual(out["search_theta_rad"], 0.12)
                self.assertEqual(out["min_hit_frac"], 0.35)
                self.assertEqual(out["min_improve"], 0.10)
                self.assertEqual(out["min_margin"], 0.05)
                self.assertEqual(out["max_range"], 8.0)
        # bool-for-numeric must not coerce (float(True) == 1.0)
        out = parsed(
            {
                "period_s": False,
                "xy_step_m": True,
                "theta_step_rad": True,
                "max_range": True,
            }
        )
        self.assertEqual(out["period_s"], 1.0)
        self.assertEqual(out["xy_step_m"], 0.1)
        self.assertEqual(out["theta_step_rad"], 0.04)
        self.assertEqual(out["max_range"], 8.0)
        # non-finite -> spec defaults
        for bad in (math.nan, math.inf, -math.inf):
            with self.subTest(bad=bad):
                out = parsed({"xy_step_m": bad, "period_s": bad, "max_range": bad})
                self.assertEqual(out["xy_step_m"], 0.1)
                self.assertEqual(out["period_s"], 1.0)
                self.assertEqual(out["max_range"], 8.0)
        # invalid max_range falls through to the grid leg of the precedence
        out = parsed({"max_range": "abc"}, grid={"lidar_max_range_m": 6.5})
        self.assertEqual(out["max_range"], 6.5)
        out = parsed(
            {"max_range": None}, grid={"lidar_max_range_m": "abc"}
        )
        self.assertEqual(out["max_range"], 8.0)
        # valid int numerics are accepted (coerced to float)
        out = parsed({"period_s": 2, "xy_step_m": 1})
        self.assertEqual(out["period_s"], 2.0)
        self.assertEqual(out["xy_step_m"], 1.0)

    def test_parse_scan_match_cfg_range_validation(self):
        from tour_gui import parse_scan_match_cfg

        def parsed(overrides):
            cfg = {"navigation": {"scan_match": dict(overrides)}, "grid": {}}
            return parse_scan_match_cfg(cfg)

        # steps must be > 0: zero/negative -> default
        for bad in (0, 0.0, -0.1, -1):
            with self.subTest(bad=bad):
                out = parsed({"xy_step_m": bad, "theta_step_rad": bad})
                self.assertEqual(out["xy_step_m"], 0.1)
                self.assertEqual(out["theta_step_rad"], 0.04)
        # search/period must be >= 0: negative -> default, zero is valid
        out = parsed(
            {"search_xy_m": -0.1, "search_theta_rad": -0.1, "period_s": -1}
        )
        self.assertEqual(out["search_xy_m"], 0.3)
        self.assertEqual(out["search_theta_rad"], 0.12)
        self.assertEqual(out["period_s"], 1.0)
        out = parsed({"search_xy_m": 0, "search_theta_rad": 0.0, "period_s": 0})
        self.assertEqual(out["search_xy_m"], 0.0)
        self.assertEqual(out["search_theta_rad"], 0.0)
        self.assertEqual(out["period_s"], 0.0)

    def test_navigator_bad_config_does_not_raise_when_disabled(self):
        import copy

        from tour_gui import SimHardware, TourNavigator, load_config

        cfg = copy.deepcopy(load_config())
        cfg["navigation"]["scan_match"] = {
            "enabled": False,
            "period_s": "abc",
            "xy_step_m": None,
            "theta_step_rad": float("nan"),
            "search_xy_m": True,
        }
        hw = SimHardware(cfg)
        nav = TourNavigator(cfg, hw, hw)  # must not raise
        self.assertFalse(nav._scan_match_cfg["enabled"])
        self.assertEqual(nav._scan_match_cfg["period_s"], 1.0)
        self.assertEqual(nav._scan_match_cfg["xy_step_m"], 0.1)
        self.assertEqual(nav._scan_match_cfg["theta_step_rad"], 0.04)
        self.assertEqual(nav._scan_match_cfg["search_xy_m"], 0.3)


class _FakeRover:  # not SimHardware -> matching eligible
    connected = True

    def stop(self):  # noqa: D102
        pass


class _FakeLidar:
    def __init__(self, true_pose: Pose):
        self._true_pose = true_pose

    def latest_scan(self) -> LidarScan:
        return scan_from(self._true_pose)


def _nav_with(overrides: dict, true_pose: Pose, use_sim: bool = False):
    """TourNavigator on the synthetic room map (so scan_from() aligns with
    match_grid), with scan_match config merged from overrides."""
    import copy

    from tour_gui import SimHardware, TourNavigator, load_config

    cfg = copy.deepcopy(load_config())
    cfg["grid"] = dict(room_cfg()["grid"])
    cfg["known_obstacles"] = copy.deepcopy(room_cfg()["known_obstacles"])
    scan_match = {
        "enabled": True,
        "period_s": 1.0,
        "search_xy_m": 0.3,
        "search_theta_rad": 0.12,
        "xy_step_m": 0.1,
        "theta_step_rad": 0.04,
        "min_hit_frac": 0.35,
        "min_improve": 0.10,
        "min_margin": 0.05,
    }
    scan_match.update(overrides)
    cfg.setdefault("navigation", {})["scan_match"] = scan_match
    cfg["start_pose"] = {"x": true_pose.x, "y": true_pose.y, "theta": true_pose.theta}
    if use_sim:
        hw = SimHardware(cfg)
        return TourNavigator(cfg, hw, hw)
    return TourNavigator(cfg, _FakeRover(), _FakeLidar(true_pose))


def _perturbed(true: Pose) -> Pose:
    return Pose(true.x + 0.25, true.y - 0.2, true.theta + 0.08)


class TestMaybeScanMatch(unittest.TestCase):
    def test_maybe_scan_match_corrects_pose(self):
        true = Pose(3.0, 4.0, 0.5)
        nav = _nav_with({"enabled": True, "period_s": 0.0}, true)
        nav.pose = _perturbed(true)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            result = nav._maybe_scan_match(scan_from(true), now=100.0)
        self.assertTrue(result)
        self.assertLess(math.hypot(nav.pose.x - true.x, nav.pose.y - true.y), 0.12)
        snap = nav.snapshot()
        self.assertIsNotNone(snap["loc_score"])
        self.assertIsNotNone(snap["loc_correction"])
        self.assertEqual(len(snap["loc_correction"]), 3)
        self.assertEqual(snap["pose"], (nav.pose.x, nav.pose.y, nav.pose.theta))
        self.assertIn("SCANMATCH", out.getvalue())
        self.assertEqual(nav._last_match_t, 100.0)
        cx, cy = nav.match_grid.world_to_cell(nav.pose.x, nav.pose.y)
        self.assertNotEqual(nav.match_grid.get(cx, cy), OccupancyGrid.OCCUPIED)

    def test_maybe_scan_match_invalid_params_keeps_pose_warns_once(self):
        # ValueError from match_pose must not abort the drive: keep the
        # dead-reckoned pose, return False, warn once. _last_match_t is
        # stamped before the call, so the attempt still throttles.
        true = Pose(3.0, 4.0, 0.5)
        nav = _nav_with({"enabled": True, "period_s": 0.0}, true)
        nav.pose = _perturbed(true)
        nav._scan_match_cfg["xy_step_m"] = 0.0  # invalid post-init params
        before = (nav.pose.x, nav.pose.y, nav.pose.theta)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertFalse(nav._maybe_scan_match(scan_from(true), now=100.0))
            self.assertEqual((nav.pose.x, nav.pose.y, nav.pose.theta), before)
            self.assertEqual(nav._last_match_t, 100.0)
            # Second attempt (period elapsed) warns no further.
            self.assertFalse(nav._maybe_scan_match(scan_from(true), now=200.0))
            self.assertEqual((nav.pose.x, nav.pose.y, nav.pose.theta), before)
            self.assertEqual(nav._last_match_t, 200.0)
        self.assertEqual(out.getvalue().count("SCANMATCH"), 1)

    def test_maybe_scan_match_throttle(self):
        true = Pose(3.0, 4.0, 0.5)
        nav = _nav_with({"enabled": True, "period_s": 10.0}, true)
        nav.pose = _perturbed(true)
        self.assertTrue(nav._maybe_scan_match(scan_from(true), now=100.0))
        # Re-perturb: a call 1 s later (inside the 10 s period) is a no-op.
        nav.pose = _perturbed(true)
        before = (nav.pose.x, nav.pose.y, nav.pose.theta)
        self.assertFalse(nav._maybe_scan_match(scan_from(true), now=101.0))
        self.assertEqual((nav.pose.x, nav.pose.y, nav.pose.theta), before)
        self.assertEqual(nav._last_match_t, 100.0)
        # Once the period has elapsed the match applies again.
        self.assertTrue(nav._maybe_scan_match(scan_from(true), now=110.0))
        self.assertEqual(nav._last_match_t, 110.0)

    def test_maybe_scan_match_attempt_throttles_even_when_rejected(self):
        # A gates-rejected attempt still stamps _last_match_t, so the next
        # call inside the period is throttled even with a correctable pose.
        true = Pose(3.0, 4.0, 0.5)
        nav = _nav_with({"enabled": True, "period_s": 10.0}, true)
        nav.pose = Pose(true.x, true.y, true.theta)
        self.assertFalse(nav._maybe_scan_match(scan_from(true), now=100.0))
        self.assertEqual(nav._last_match_t, 100.0)
        nav.pose = _perturbed(true)
        before = (nav.pose.x, nav.pose.y, nav.pose.theta)
        self.assertFalse(nav._maybe_scan_match(scan_from(true), now=101.0))
        self.assertEqual((nav.pose.x, nav.pose.y, nav.pose.theta), before)

    def test_maybe_scan_match_disabled(self):
        true = Pose(3.0, 4.0, 0.5)
        nav = _nav_with({"enabled": False, "period_s": 0.0}, true)
        nav.pose = _perturbed(true)
        before = (nav.pose.x, nav.pose.y, nav.pose.theta)
        self.assertFalse(nav._maybe_scan_match(scan_from(true), now=100.0))
        self.assertEqual((nav.pose.x, nav.pose.y, nav.pose.theta), before)
        self.assertEqual(nav._last_match_t, 0.0)
        self.assertIsNone(nav.snapshot()["loc_score"])

    def test_maybe_scan_match_skips_simhardware(self):
        true = Pose(3.0, 4.0, 0.5)
        nav = _nav_with({"enabled": True, "period_s": 0.0}, true, use_sim=True)
        nav.pose = _perturbed(true)
        before = (nav.pose.x, nav.pose.y, nav.pose.theta)
        self.assertFalse(nav._maybe_scan_match(scan_from(true), now=100.0))
        self.assertEqual((nav.pose.x, nav.pose.y, nav.pose.theta), before)
        self.assertEqual(nav._last_match_t, 0.0)
        self.assertIsNone(nav.snapshot()["loc_score"])


class TestHarnessSelftest(unittest.TestCase):
    def test_harness_selftest(self):
        import subprocess, sys
        r = subprocess.run([sys.executable, "pi/scanmatch_check.py", "--selftest"],
                           capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("score", r.stdout)


if __name__ == "__main__":
    unittest.main()
