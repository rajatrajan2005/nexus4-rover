#!/usr/bin/env python3
"""Headless tests for nav_core.match_pose (LiDAR scan-matching localization)."""

from __future__ import annotations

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


if __name__ == "__main__":
    unittest.main()
