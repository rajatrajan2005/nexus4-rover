#!/usr/bin/env python3
"""Headless tests for nav_core.match_pose (LiDAR scan-matching localization)."""

from __future__ import annotations

import math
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


if __name__ == "__main__":
    unittest.main()
