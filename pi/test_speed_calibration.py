#!/usr/bin/env python3
"""Speed-calibration tests: measured ground speed model.

Measured on the real rover 2026-12-30 (tape-measured, charged battery):
  duty 135 -> ~0.25 m in 3.0 s  (~0.083 m/s)
  duty 90  -> ~0.10 m in 3.0 s  (~0.033 m/s)
Fit: v = 0.00111 * (pwm - 60)  => deadband 60, slope*255 = 0.283 m/s.
Run with:  python3 test_speed_calibration.py   (from repo root: python3 pi/test_speed_calibration.py)
"""
import unittest

from nav_core import Pose, PurePursuit, apply_deadband
from simulator import DifferentialDriveSim
from tour_gui import SimHardware, TourNavigator, load_config


class DeadbandHelperTests(unittest.TestCase):
    def test_apply_deadband(self):
        self.assertEqual(apply_deadband(50, 60), 0)
        self.assertEqual(apply_deadband(60, 60), 0)
        self.assertEqual(apply_deadband(61, 60), 1)
        self.assertEqual(apply_deadband(135, 60), 75)
        self.assertEqual(apply_deadband(-135, 60), -75)
        self.assertEqual(apply_deadband(90, 0), 90)

    def test_speed_to_pwm_adds_deadband(self):
        pp = PurePursuit(max_linear_speed_mps=0.28, deadband_pwm=60)
        self.assertEqual(pp._speed_to_pwm(0.0), 0)
        self.assertTrue(186 <= pp._speed_to_pwm(0.14) <= 190)
        self.assertTrue(-190 <= pp._speed_to_pwm(-0.14) <= -186)
        self.assertEqual(pp._speed_to_pwm(5.0), 255)


class ConfigTests(unittest.TestCase):
    def test_tour_map_calibration_values(self):
        cfg = load_config()
        r = cfg["robot"]
        self.assertAlmostEqual(r["max_linear_speed_mps"], 0.28, places=2)
        self.assertEqual(r["deadband_pwm"], 60)
        self.assertLessEqual(r["cruise_speed_mps"], 0.2)
        self.assertLessEqual(r["slow_speed_mps"], 0.1)


class DeadReckoningTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.hw = SimHardware(self.cfg)
        self.nav = TourNavigator(self.cfg, self.hw, self.hw)

    def test_update_pose_matches_tape_measurements(self):
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        self.nav._update_pose(135, 135, 3.0)
        self.assertAlmostEqual(self.nav.pose.x - 1.2, 0.25, places=2)
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        self.nav._update_pose(90, 90, 3.0)
        self.assertAlmostEqual(self.nav.pose.x - 1.2, 0.10, places=2)

    def test_below_deadband_no_motion(self):
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        self.nav._update_pose(50, 50, 1.0)
        self.assertEqual((self.nav.pose.x, self.nav.pose.y), (1.2, 1.2))

    def test_sim_hardware_same_model(self):
        self.hw.pose = Pose(1.2, 1.2, 0.0)
        self.hw.set_motors(90, 90, dt=3.0)
        self.assertAlmostEqual(self.hw.pose.x - 1.2, 0.10, places=2)

    def test_simulator_pwm_to_speed(self):
        sim = DifferentialDriveSim(self.cfg)
        self.assertAlmostEqual(sim.pwm_to_speed(135), 0.082, places=3)
        self.assertEqual(sim.pwm_to_speed(50), 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
