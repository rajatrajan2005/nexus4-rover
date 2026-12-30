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

    def test_speed_to_pwm_per_side(self):
        # Fitted per-side model (Sim03 refit): L k=0.000780 d=42, R k=0.001419 d=69
        pp = PurePursuit(max_linear_speed_mps=0.17, deadband_pwm=60,
                         left_k_mps_per_duty=0.000780, right_k_mps_per_duty=0.001419,
                         deadband_left_pwm=42, deadband_right_pwm=69)
        self.assertEqual(pp._speed_to_pwm(0.0, "L"), 0)
        self.assertEqual(pp._speed_to_pwm(0.0, "R"), 0)
        # L: 42 + 0.12/0.00078 = 196; R: 69 + 0.12/0.001419 = 154
        self.assertTrue(193 <= pp._speed_to_pwm(0.12, "L") <= 199)
        self.assertTrue(151 <= pp._speed_to_pwm(0.12, "R") <= 157)
        self.assertEqual(pp._speed_to_pwm(5.0, "L"), 255)
        self.assertEqual(pp._speed_to_pwm(-5.0, "R"), -255)


class ConfigTests(unittest.TestCase):
    def test_tour_map_calibration_values(self):
        # INTERIM symmetric block (wheel-sync audit): all earlier per-side
        # fits were collected with one left wheel running backwards, so
        # kL/kR/deadbands are contaminated and discarded. This symmetric
        # centre-tape fit (v = 0.00111*(pwm-60)) is only a starting model
        # until post-rewire tape runs refit each side; tours stay gated
        # off (wheel_sync_verified=false) until the lifted sync test passes.
        cfg = load_config()
        r = cfg["robot"]
        self.assertAlmostEqual(r["left_k_mps_per_duty"], 0.00111, places=6)
        self.assertAlmostEqual(r["right_k_mps_per_duty"], 0.00111, places=6)
        self.assertEqual(r["deadband_left_pwm"], 60)
        self.assertEqual(r["deadband_right_pwm"], 60)
        self.assertIs(r["wheel_sync_verified"], False)
        self.assertAlmostEqual(r["max_linear_speed_mps"], 0.12, places=2)
        self.assertLessEqual(r["cruise_speed_mps"], 0.15)
        self.assertLessEqual(r["slow_speed_mps"], 0.1)


class DeadReckoningTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.hw = SimHardware(self.cfg)
        self.nav = TourNavigator(self.cfg, self.hw, self.hw)

    def test_update_pose_matches_tape_measurements(self):
        # Interim symmetric model: centre distance matches the original
        # tape runs and (by construction) predicts no veer - the earlier
        # veer-predicting per-side block was fitted on a reversed wheel.
        # Step at control rate (20 Hz) like the real loop.
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        for _ in range(60):
            self.nav._update_pose(135, 135, 0.05)
        # (135-60)*0.00111*3 ≈ 0.250 m (tape: ~0.25 m), straight ahead.
        self.assertTrue(0.24 <= self.nav.pose.x - 1.2 <= 0.26)
        self.assertAlmostEqual(self.nav.pose.y, 1.2)
        self.assertAlmostEqual(self.nav.pose.theta, 0.0)
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        for _ in range(60):
            self.nav._update_pose(90, 90, 0.05)
        self.assertTrue(0.09 <= self.nav.pose.x - 1.2 <= 0.11)

    def test_below_deadband_no_motion(self):
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        self.nav._update_pose(30, 30, 1.0)  # below both deadbands (60)
        self.assertEqual((self.nav.pose.x, self.nav.pose.y), (1.2, 1.2))

    def test_sim_hardware_same_model(self):
        self.hw.pose = Pose(1.2, 1.2, 0.0)
        self.hw.set_motors(90, 90, dt=3.0)
        self.assertAlmostEqual(self.hw.pose.x - 1.2, 0.10, places=1)

    def test_simulator_pwm_to_speed(self):
        sim = DifferentialDriveSim(self.cfg)
        # Interim symmetric block: (135-60)*0.00111 = 0.0833 m/s both sides.
        self.assertAlmostEqual(sim.pwm_to_speed(135, "L"), 0.0833, places=3)
        self.assertAlmostEqual(sim.pwm_to_speed(135, "R"), 0.0833, places=3)
        self.assertEqual(sim.pwm_to_speed(30, "L"), 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
