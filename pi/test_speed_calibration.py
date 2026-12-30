#!/usr/bin/env python3
"""Speed-calibration tests: measured ground speed model.

Post-rewire 3 m rerun (2026-12-30, duty 135, 10.99 s commanded / 11.07 s
wall, config leftReverse=true/rightReverse=true, trims 1.0/1.0):
  raw LiDAR scan ICP (start->end, 79/102 start inliers <10 cm, start scan
  partial) measured 3.296 m displacement with ~4.1 deg right heading drift.
  => v(135) = 3.296 / 10.99 = 0.2999 m/s (0.2977 m/s using 11.07 s wall).
Fit: v = 0.003999 * (pwm - 60) => v(135) = 0.299925 m/s; 3 m takes
10.00 s, 6 ft (1.8288 m) takes 6.10 s, 7 ft (2.1336 m) takes 7.11 s.
Uncertainty: single duty-135 point; deadband 60 and symmetric per-side
split are inherited assumptions, not re-measured. Supersedes the earlier
rough "6 ft ran ~6 m" anchor (k 0.003641, v 0.2731 m/s).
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
        # Post-rewire 3 m ICP anchor: 3.296 m in 10.99 s at duty 135 =>
        # v(135) ~= 0.2999 m/s. With inherited deadband 60,
        # k = 0.2999/75 = 0.0039988 -> stored rounded 0.003999. Only the
        # duty-135 point was measured; deadband/per-side split assumed.
        # Tours stay gated off (wheel_sync_verified=false) until the lifted
        # sync test passes.
        cfg = load_config()
        r = cfg["robot"]
        self.assertAlmostEqual(r["left_k_mps_per_duty"], 0.003999, places=6)
        self.assertAlmostEqual(r["right_k_mps_per_duty"], 0.003999, places=6)
        self.assertEqual(r["deadband_left_pwm"], 60)
        self.assertEqual(r["deadband_right_pwm"], 60)
        self.assertIs(r["wheel_sync_verified"], False)
        self.assertAlmostEqual(r["max_linear_speed_mps"], 0.12, places=2)
        self.assertLessEqual(r["cruise_speed_mps"], 0.15)
        self.assertLessEqual(r["slow_speed_mps"], 0.1)

    def test_distance_to_duration_matches_post_rewire_measurement(self):
        # A requested distance d at duty 135 takes d / v(135) seconds.
        cfg = load_config()
        r = cfg["robot"]
        v135 = apply_deadband(135, r["deadband_left_pwm"]) * r["left_k_mps_per_duty"]
        self.assertAlmostEqual(v135, 0.2999, places=3)
        # The 3 m rerun commanded 10.99 s and went 3.296 m (ICP).
        self.assertAlmostEqual(v135 * 10.99, 3.296, delta=0.02)
        # 3 m, 6 ft and 7 ft requests now produce ~10.00, 6.10, 7.11 s.
        dur_3m = 3.0 / v135
        dur_6ft = (6.0 * 0.3048) / v135
        dur_7ft = (7.0 * 0.3048) / v135
        self.assertAlmostEqual(dur_3m, 10.00, delta=0.03)
        self.assertAlmostEqual(dur_6ft, 6.10, delta=0.03)
        self.assertAlmostEqual(dur_7ft, 7.11, delta=0.03)


class DeadReckoningTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.hw = SimHardware(self.cfg)
        self.nav = TourNavigator(self.cfg, self.hw, self.hw)

    def test_update_pose_matches_measured_speed_model(self):
        # Post-rewire symmetric model: v(135) = 0.2999 m/s; symmetric so no
        # predicted veer. Step at control rate (20 Hz) like the real loop.
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        for _ in range(60):
            self.nav._update_pose(135, 135, 0.05)
        # (135-60)*0.003999*3 ≈ 0.900 m in 3 s at duty 135.
        self.assertTrue(0.88 <= self.nav.pose.x - 1.2 <= 0.92)
        self.assertAlmostEqual(self.nav.pose.y, 1.2)
        self.assertAlmostEqual(self.nav.pose.theta, 0.0)
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        for _ in range(60):
            self.nav._update_pose(90, 90, 0.05)
        # (90-60)*0.003999*3 ≈ 0.360 m (model prediction; duty 90 not re-taped).
        self.assertTrue(0.35 <= self.nav.pose.x - 1.2 <= 0.37)

    def test_below_deadband_no_motion(self):
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        self.nav._update_pose(30, 30, 1.0)  # below both deadbands (60)
        self.assertEqual((self.nav.pose.x, self.nav.pose.y), (1.2, 1.2))

    def test_sim_hardware_same_model(self):
        self.hw.pose = Pose(1.2, 1.2, 0.0)
        self.hw.set_motors(90, 90, dt=3.0)
        # (90-60)*0.003999*3 ≈ 0.360 m.
        self.assertAlmostEqual(self.hw.pose.x - 1.2, 0.360, places=2)

    def test_simulator_pwm_to_speed(self):
        sim = DifferentialDriveSim(self.cfg)
        # Post-rewire model: (135-60)*0.003999 = 0.2999 m/s both sides.
        self.assertAlmostEqual(sim.pwm_to_speed(135, "L"), 0.2999, places=3)
        self.assertAlmostEqual(sim.pwm_to_speed(135, "R"), 0.2999, places=3)
        self.assertEqual(sim.pwm_to_speed(30, "L"), 0.0)



class TinyNonzeroPwmTests(unittest.TestCase):
    def test_nonzero_speed_never_maps_to_exact_deadband(self):
        pp = PurePursuit(
            max_linear_speed_mps=0.12, deadband_pwm=60,
            left_k_mps_per_duty=0.003999, right_k_mps_per_duty=0.003999,
            deadband_left_pwm=60, deadband_right_pwm=60,
        )
        for side, db in (("L", 60), ("R", 60)):
            for desired in (1e-6, -1e-6, 0.00001, -0.00001):
                pwm = pp._speed_to_pwm(desired, side)
                self.assertNotEqual(apply_deadband(pwm, db), 0,
                                    f"{side} {desired} -> pwm {pwm} stalls")


class ManualOdometryTests(unittest.TestCase):
    def test_pose_integrates_while_command_is_active_including_stop_event(self):
        import calibrate
        cfg = load_config()
        odo = calibrate.ManualOdometry(Pose(1.2, 1.2, 0.0), cfg)
        odo.tick(0.0)
        odo.set_command(90, 90, 0.0)
        odo.tick(3.0)
        # (90-60)*0.003999*3 ≈ 0.360 m.
        self.assertAlmostEqual(odo.pose.x - 1.2, 0.360, places=2)
        # Time between the last key event and STOP must count, and pose after
        # stop must stay frozen even if the next event arrives much later.
        odo.stop(4.0)
        # (90-60)*0.003999*4 ≈ 0.480 m.
        self.assertAlmostEqual(odo.pose.x - 1.2, 0.480, places=2)
        frozen = odo.pose.x
        odo.tick(60.0)
        odo.stop(120.0)
        self.assertAlmostEqual(odo.pose.x, frozen, places=9)
        self.assertAlmostEqual(odo.pose.theta, 0.0, places=9)

    def test_drive_key_straight_commands_are_equal(self):
        import calibrate
        speed = 90
        self.assertEqual(calibrate.drive_key(None, "w", speed), (speed, speed))
        self.assertEqual(calibrate.drive_key(None, "s", speed), (-speed, -speed))
        self.assertEqual(calibrate.drive_key(None, "a", speed), (-speed, speed))
        self.assertEqual(calibrate.drive_key(None, "d", speed), (speed, -speed))


if __name__ == "__main__":
    unittest.main(verbosity=2)
