#!/usr/bin/env python3
"""Speed/geometry calibration tests: measured ground-speed model.

Post-rewire runs (2026-12-30, duty 135, deadband 60 inherited, config
leftReverse=true/rightReverse=true, trims 1.0/1.0). Displacement/heading
from robust trimmed 2D LiDAR scan matching (points <0.25 m body-shadow
removed, reciprocal/composed transforms agree to ~1 cm / 0.3 deg):

  forward 3 m run  (10.99 s): chord 3.304 m, yaw -3.98 deg (right)
                             path 3.305 m, v(135)=0.3007 m/s,
                             kappa=-0.0210 rad/m, sagitta 0.115 m
  forward 7 ft leg ( 7.11 s): chord 2.012 m, yaw -2.48 deg (right)
                             path 2.012 m, v(135)=0.2830 m/s,
                             kappa=-0.0215 rad/m, sagitta 0.044 m
  reverse 3.3 m run(11.00 s): chord 3.436 m, yaw +26.76 deg left while
                             reversing; path 3.467 m, v(135)=0.3152 m/s,
                             kappa=+0.1347 rad/m
  reverse 7 ft leg ( 7.11 s): chord 2.248 m, yaw +19.26 deg left while
                             reversing; path 2.259 m, v(135)=0.3177 m/s,
                             kappa=+0.1488 rad/m
  5 m forward dither run (16.01 s, 2026-12-30 22:18): forward ~4.79 m,
                             ~6 deg right yaw / ~0.21 m right lateral.
                             Root cause: ESP /drive t/r is same-parity only;
                             (144,145) rounded to (144,144), erasing the
                             +/-1 PWM dither and reproducing the raw 0.9%
                             left-faster forward arc. Forward slopes were
                             therefore confirmed, not at fault.
  5 m reverse dither run (16.18 s, 22:24): reverse ~4.7 m, ~17.7 deg left
                             yaw while reversing / ~0.88 m right offset;
                             old reverse split under-compensated (even after
                             accounting for 137/142 -> 138/142 rounding).

Recalibrated 2026-12-30 from all six LiDAR-scanned straight legs with
pi/recalibrate.py (actual post-parity commands; equal-weight normalised
least squares): forward kL=0.003873, kR=0.003838 (ratio 1.0092, rms_rel
0.019); reverse kLr=0.004260, kRr=0.003977 (ratio 1.0712, rms_rel
0.027); deadband 60 fixed/inherited (insufficient duty diversity);
v(135) fwd=0.2892 m/s, rev=0.3089 m/s (rev/fwd=1.068). The 7 ft out-and-back
with old symmetric k travelled only 2.01 m out and 2.26 m back (0.25 m =
~10 in extra return path, 19 deg reverse arc, 0.33-0.39 m endpoint
error); the same run's reverse leg explains the earlier 5 in return
overshoot (~0.16 m on the 3.3 m reverse run).

Geometry (user-measured): wheel diameter 72 mm (0.072 m), motor axle to
front body 40 mm (0.040 m). wheel_base_m=0.42 is inherited/unverified.
Uncertainty: single duty-135 point, deadband 60 unverified at other duties,
wheel_base assumption affects only the per-side split (not reverse/fwd).
Tours stay gated off (wheel_sync_verified=false) until the lifted sync test
passes; right-side intermittent drop-out is a hardware caveat not tuned out.

Run: python3 pi/test_speed_calibration.py (or from pi/: python3 test_speed_calibration.py)
"""
import math
import unittest

from nav_core import (
    Pose,
    PurePursuit,
    apply_deadband,
    choose_straight_pairs,
    front_body_point,
    wheel_speed_from_pwm,
)
from simulator import DifferentialDriveSim
from tour_gui import SimHardware, TourNavigator, load_config, make_controller
from wifi_link import encode_drive_pair

SEVEN_FT_M = 7.0 * 0.3048  # 2.1336 m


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
        # Historical per-side fit test (kept as a generic model check):
        # L k=0.000780 d=42, R k=0.001419 d=69.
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

    def test_speed_to_pwm_reverse_uses_reverse_slope(self):
        pp = PurePursuit(
            max_linear_speed_mps=0.12, deadband_pwm=60,
            left_k_mps_per_duty=0.003934, right_k_mps_per_duty=0.003899,
            left_reverse_k_mps_per_duty=0.004340,
            right_reverse_k_mps_per_duty=0.004092,
            deadband_left_pwm=60, deadband_right_pwm=60,
        )
        # Reverse slopes are larger -> less duty magnitude is needed.
        self.assertEqual(pp._speed_to_pwm(-0.20, "L"), -106)  # 60+46.08
        self.assertEqual(pp._speed_to_pwm(-0.20, "R"), -109)  # 60+48.88
        self.assertGreater(pp._speed_to_pwm(0.20, "L"), 100)
        self.assertGreater(pp._speed_to_pwm(0.20, "R"), 100)

    def test_reverse_factor_fallback_when_no_reverse_keys(self):
        pp = PurePursuit(
            max_linear_speed_mps=0.12, deadband_pwm=60,
            left_k_mps_per_duty=0.003934, right_k_mps_per_duty=0.003899,
            reverse_speed_factor=1.0764,
            deadband_left_pwm=60, deadband_right_pwm=60,
        )
        self.assertAlmostEqual(
            pp.left_reverse_k_mps_per_duty, 0.003934 * 1.0764, places=9
        )
        self.assertAlmostEqual(
            pp.right_reverse_k_mps_per_duty, 0.003899 * 1.0764, places=9
        )


class ConfigTests(unittest.TestCase):
    def test_tour_map_calibration_and_geometry_values(self):
        cfg = load_config()
        r = cfg["robot"]
        self.assertAlmostEqual(r["wheel_base_m"], 0.42, places=3)
        self.assertAlmostEqual(r["wheel_diameter_m"], 0.072, places=6)
        self.assertAlmostEqual(r["motor_to_front_body_m"], 0.040, places=6)
        self.assertAlmostEqual(r["left_k_mps_per_duty"], 0.003873, places=6)
        self.assertAlmostEqual(r["right_k_mps_per_duty"], 0.003838, places=6)
        self.assertAlmostEqual(r["left_reverse_k_mps_per_duty"], 0.004260, places=6)
        self.assertAlmostEqual(r["right_reverse_k_mps_per_duty"], 0.003977, places=6)
        self.assertEqual(load_config().get("calibration_version"), 3)
        log_cfg = load_config().get("logging", {})
        self.assertTrue(log_cfg.get("enabled"))
        self.assertIn("rides_dir", log_cfg)
        self.assertGreater(int(log_cfg.get("queue_max", 0)), 0)
        self.assertEqual(r["deadband_left_pwm"], 60)
        self.assertEqual(r["deadband_right_pwm"], 60)
        self.assertIs(r["wheel_sync_verified"], False)
        self.assertAlmostEqual(r["max_linear_speed_mps"], 0.12, places=2)
        self.assertLessEqual(r["cruise_speed_mps"], 0.15)
        self.assertLessEqual(r["slow_speed_mps"], 0.1)

    def test_forward_reverse_speed_anchors_and_durations(self):
        cfg = load_config()
        r = cfg["robot"]
        vf = 0.5 * (
            wheel_speed_from_pwm(135, "L", r) + wheel_speed_from_pwm(135, "R", r)
        )
        vr = -0.5 * (
            wheel_speed_from_pwm(-135, "L", r) + wheel_speed_from_pwm(-135, "R", r)
        )
        self.assertAlmostEqual(vf, 0.28916, places=4)
        self.assertAlmostEqual(vr, 0.30889, places=4)
        self.assertAlmostEqual(vr / vf, 1.0682, delta=0.003)
        # Model reproduces measured legs within their run-to-run scatter
        # (battery/surface/right-drag scatter ~4-6%).
        self.assertLess(abs(vf * 10.99 - 3.305) / 3.305, 0.05)
        self.assertLess(abs(vf * 7.11 - 2.012) / 2.012, 0.05)
        self.assertLess(abs(vf * 16.01 - 4.823) / 4.823, 0.05)
        self.assertLess(abs(vr * 11.00 - 3.491) / 3.491, 0.05)
        self.assertLess(abs(vr * 7.11 - 2.261) / 2.261, 0.05)
        self.assertLess(abs(vr * 16.04 - 4.662) / 4.662, 0.08)
        # 3 m / 6 ft / 7 ft durations at duty 135 (fwd and reverse).
        self.assertAlmostEqual(3.0 / vf, 10.37, delta=0.03)
        self.assertAlmostEqual((6.0 * 0.3048) / vf, 6.32, delta=0.03)
        self.assertAlmostEqual(SEVEN_FT_M / vf, 7.38, delta=0.03)
        self.assertAlmostEqual(3.0 / vr, 9.71, delta=0.03)
        self.assertAlmostEqual(SEVEN_FT_M / vr, 6.91, delta=0.03)

    def test_per_side_slopes_match_measured_arc_curvature(self):
        r = load_config()["robot"]
        b = r["wheel_base_m"]
        delta_f = (r["left_k_mps_per_duty"] - r["right_k_mps_per_duty"]) / (
            r["left_k_mps_per_duty"] + r["right_k_mps_per_duty"]
        )
        delta_r = (
            r["left_reverse_k_mps_per_duty"] - r["right_reverse_k_mps_per_duty"]
        ) / (
            r["left_reverse_k_mps_per_duty"] + r["right_reverse_k_mps_per_duty"]
        )
        self.assertAlmostEqual(delta_f, 0.00454, delta=0.0003)
        self.assertAlmostEqual(delta_r, 0.03436, delta=0.0015)
        # Forward right arc, reverse left arc (both mean left side faster).
        kappa_f = -2.0 * delta_f / b
        kappa_r = +2.0 * delta_r / b
        self.assertAlmostEqual(kappa_f, -0.0216, delta=0.0010)
        self.assertAlmostEqual(kappa_r, 0.1636, delta=0.0080)

    def test_geometry_consumers_wheel_rpm_and_front_body_point(self):
        cfg = load_config()
        r = cfg["robot"]
        pp = make_controller(cfg)
        self.assertAlmostEqual(pp.wheel_diameter_m, 0.072, places=6)
        self.assertAlmostEqual(pp.motor_to_front_body_m, 0.040, places=6)
        # 72 mm wheel circumference = pi*0.072; 1 rev/s = 60 rpm.
        self.assertAlmostEqual(pp.wheel_rpm(math.pi * 0.072), 60.0, places=6)
        self.assertAlmostEqual(pp.wheel_rpm(0.0), 0.0, places=9)

        pose = Pose(1.0, 2.0, 0.0)
        self.assertAlmostEqual(front_body_point(pose, r)[0], 1.040, places=6)
        self.assertAlmostEqual(front_body_point(pose, r)[1], 2.000, places=6)
        pose_north = Pose(1.0, 2.0, math.pi / 2)
        fx, fy = front_body_point(pose_north, r)
        self.assertAlmostEqual(fx, 1.0, places=6)
        self.assertAlmostEqual(fy, 2.040, places=6)

        sim = DifferentialDriveSim(cfg)
        self.assertAlmostEqual(sim.wheel_diameter, 0.072, places=6)
        self.assertAlmostEqual(sim.motor_to_front_body_m, 0.040, places=6)
        self.assertAlmostEqual(sim.wheel_rpm(math.pi * 0.072), 60.0, places=6)
        self.assertAlmostEqual(sim.front_body_point(pose)[0], 1.040, places=6)

        # Both ESP firmware sources carry the same measured wheel geometry.
        from pathlib import Path
        root = Path(__file__).resolve().parent.parent
        for rel in (
            "esp32/nexus_wifi/nexus_wifi.ino",
            "esp32/espcode/espcode.ino",
        ):
            src = (root / rel).read_text(encoding="utf-8")
            self.assertIn("WHEEL_DIA_M   = 0.072f", src)
            self.assertIn("MOTOR_TO_FRONT_BODY_M = 0.040f", src)
            self.assertNotIn("WHEEL_DIA_M   = 0.125f", src)


class DeadReckoningTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.hw = SimHardware(self.cfg)
        self.nav = TourNavigator(self.cfg, self.hw, self.hw)

    def test_update_pose_matches_forward_speed_and_asymmetry_model(self):
        # Forward duty 135: v_avg=(vL+vR)/2 = 0.29374 m/s; right slower so
        # the model predicts a slight right arc (theta negative).
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        for _ in range(60):
            self.nav._update_pose(135, 135, 0.05)
        self.assertAlmostEqual(self.nav.pose.x - 1.2, 0.8674, delta=0.01)
        self.assertAlmostEqual(self.nav.pose.theta, -0.01875, delta=0.001)
        self.assertAlmostEqual(self.nav.pose.y - 1.2, -0.0080, delta=0.002)

        # Forward duty 90: effective duty 30, avg speed 0.1175 m/s.
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        for _ in range(60):
            self.nav._update_pose(90, 90, 0.05)
        self.assertAlmostEqual(self.nav.pose.x - 1.2, 0.3525, delta=0.01)
        self.assertAlmostEqual(self.nav.pose.theta, -0.0075, delta=0.001)

    def test_update_pose_reverse_uses_reverse_slopes(self):
        # Reverse duty -135: avg |v|=0.3162 m/s, left side faster while
        # reversing -> theta positive (left arc) and pose moves backward.
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        for _ in range(60):
            self.nav._update_pose(-135, -135, 0.05)
        self.assertAlmostEqual(self.nav.pose.x - 1.2, -0.9232, delta=0.01)
        self.assertAlmostEqual(self.nav.pose.theta, 0.1516, delta=0.005)
        self.assertAlmostEqual(self.nav.pose.y - 1.2, -0.0689, delta=0.005)

    def test_below_deadband_no_motion(self):
        self.nav.pose = Pose(1.2, 1.2, 0.0)
        self.nav._update_pose(30, 30, 1.0)  # below both deadbands (60)
        self.assertEqual((self.nav.pose.x, self.nav.pose.y), (1.2, 1.2))
        self.nav._update_pose(-30, -30, 1.0)
        self.assertEqual((self.nav.pose.x, self.nav.pose.y), (1.2, 1.2))

    def test_sim_hardware_same_model(self):
        self.hw.pose = Pose(1.2, 1.2, 0.0)
        self.hw.set_motors(90, 90, dt=3.0)
        # (90-60)*(kL+kR)/2*3 = 0.3525 m, slight right arc.
        self.assertAlmostEqual(self.hw.pose.x - 1.2, 0.347, places=2)
        self.assertAlmostEqual(self.hw.pose.theta, -0.0075, places=3)

    def test_simulator_pwm_to_speed(self):
        sim = DifferentialDriveSim(self.cfg)
        self.assertAlmostEqual(sim.pwm_to_speed(135, "L"), 0.290475, places=4)
        self.assertAlmostEqual(sim.pwm_to_speed(135, "R"), 0.28785, places=4)
        self.assertAlmostEqual(sim.pwm_to_speed(-135, "L"), -0.3195, places=4)
        self.assertAlmostEqual(sim.pwm_to_speed(-135, "R"), -0.298275, places=4)
        self.assertEqual(sim.pwm_to_speed(30, "L"), 0.0)
        self.assertEqual(sim.pwm_to_speed(-30, "R"), 0.0)

    def test_all_dead_reckoning_consumers_agree(self):
        import calibrate

        r = self.cfg["robot"]
        p_nav = Pose(1.2, 1.2, 0.0)
        nav = TourNavigator(self.cfg, self.hw, self.hw)
        nav.pose = p_nav.copy()
        for _ in range(10):
            nav._update_pose(135, 135, 0.1)
        p_hw = Pose(1.2, 1.2, 0.0)
        hw = SimHardware(self.cfg)
        hw.pose = p_hw.copy()
        for _ in range(10):
            hw.set_motors(135, 135, dt=0.1)
        p_cal = Pose(1.2, 1.2, 0.0)
        for _ in range(10):
            calibrate.update_pose(p_cal, 135, 135, 0.1, self.cfg)
        sim = DifferentialDriveSim(self.cfg, noise_scale=0, heading_noise=0)
        p_sim = Pose(1.2, 1.2, 0.0)
        for _ in range(10):
            p_sim = sim.step(p_sim, 135, 135, 0.1)
        for p in (hw.pose, p_cal, p_sim):
            self.assertAlmostEqual(p.x, nav.pose.x, places=9)
            self.assertAlmostEqual(p.y, nav.pose.y, places=9)
            self.assertAlmostEqual(p.theta, nav.pose.theta, places=9)
        # Reverse consumer agreement as well.
        p_cal = Pose(1.2, 1.2, 0.0)
        calibrate.update_pose(p_cal, -135, -135, 1.0, self.cfg)
        sim = DifferentialDriveSim(self.cfg, noise_scale=0, heading_noise=0)
        p_sim = sim.step(Pose(1.2, 1.2, 0.0), -135, -135, 1.0)
        self.assertAlmostEqual(p_cal.x, p_sim.x, places=9)
        self.assertAlmostEqual(p_cal.y, p_sim.y, places=9)
        self.assertAlmostEqual(p_cal.theta, p_sim.theta, places=9)
        # Shared helper matches per-side config slopes.
        self.assertAlmostEqual(
            wheel_speed_from_pwm(135, "L", r), 75 * r["left_k_mps_per_duty"]
        )
        self.assertAlmostEqual(
            wheel_speed_from_pwm(-135, "R", r), -75 * r["right_reverse_k_mps_per_duty"]
        )


class PairCompensationTests(unittest.TestCase):
    def test_straight_target_pairs_compensate_side_asymmetry(self):
        cfg = load_config()
        r = cfg["robot"]
        pp = make_controller(cfg)
        for target in (0.28, -0.28, -0.3162):
            left_pwm, right_pwm = pp._speed_pair_to_pwm(target, target)
            vl = wheel_speed_from_pwm(left_pwm, "L", r)
            vr = wheel_speed_from_pwm(right_pwm, "R", r)
            mismatch = abs(vr - vl) / max(abs((vr + vl) / 2.0), 1e-9)
            # Integer-PWM quantisation floor is ~1 step of effective duty;
            # pair rounding keeps straight-target mismatch < 1% here.
            self.assertLess(mismatch, 0.01, (target, left_pwm, right_pwm, vl, vr))
            self.assertLess(abs((vl + vr) / 2.0 - target), 0.02)
            if target < 0:
                # Reverse compensation must be asymmetric for equal speeds.
                self.assertNotEqual(left_pwm, right_pwm)

    def test_esp_drive_encoding_is_exact_only_for_same_parity_pairs(self):
        # /drive?t&r reconstructs mixL=t+r, mixR=t-r. Same-parity pairs
        # must round-trip exactly; odd-difference pairs must not collapse
        # to equal duty or flip the sign of the requested differential.
        for left, right in [(144, 146), (129, 133), (-141, -145), (120, 120), (-80, -80)]:
            t, r = encode_drive_pair(left, right)
            self.assertEqual((t + r, t - r), (left, right))
        for left, right in [(144, 145), (137, 136), (-137, -142), (136, 137)]:
            t, r = encode_drive_pair(left, right)
            out_l, out_r = t + r, t - r
            self.assertLessEqual(abs(out_l - left), 1)
            self.assertLessEqual(abs(out_r - right), 1)
            self.assertNotEqual(out_l, out_r, (left, right, out_l, out_r))
            if right > left:
                self.assertGreater(out_r - out_l, 0, (left, right, out_l, out_r))
            elif right < left:
                self.assertLess(out_r - out_l, 0, (left, right, out_l, out_r))

    def test_choose_straight_pairs_uses_representable_pairs_and_cancels_bias(self):
        cfg = load_config()
        r = cfg["robot"]
        for reverse in (False, True):
            sched = choose_straight_pairs(r, 0.30, reverse=reverse)
            sign = -1 if reverse else 1
            pa = tuple(sign * x for x in sched["pair_a"])
            pb = tuple(sign * x for x in sched["pair_b"])
            for pair in (pa, pb):
                self.assertEqual((pair[1] - pair[0]) % 2, 0, pair)
                t, tr = encode_drive_pair(*pair)
                self.assertEqual((t + tr, t - tr), pair)
            fa, fb = sched["share_a"], sched["share_b"]
            self.assertAlmostEqual(fa + fb, 1.0, places=12)
            vla = wheel_speed_from_pwm(pa[0], "L", r)
            vra = wheel_speed_from_pwm(pa[1], "R", r)
            vlb = wheel_speed_from_pwm(pb[0], "L", r)
            vrb = wheel_speed_from_pwm(pb[1], "R", r)
            weighted_diff = fa * (vra - vla) + fb * (vrb - vlb)
            self.assertLess(abs(weighted_diff), 1e-12)
            self.assertAlmostEqual(abs(sched["avg_speed_mps"]), 0.30, delta=0.03)

    def test_forward_5m_dither_sim_returns_without_right_bias(self):
        # Reproduces the 5 m dither run using only ESP-representable pairs:
        # old odd-parity compensation collapsed and gave ~0.2 m / 6 deg
        # right bias; the representable schedule stays straight.
        cfg = load_config()
        r = cfg["robot"]
        sim = DifferentialDriveSim(cfg, noise_scale=0.0, heading_noise=0.0)
        sched = choose_straight_pairs(r, 0.30, reverse=False)
        pa, pb = sched["pair_a"], sched["pair_b"]
        fa, fb = sched["share_a"], sched["share_b"]
        avg_v = sched["avg_speed_mps"]
        duration = 5.0 / avg_v
        dt = 0.15
        n = int(duration / dt)
        acc_b = 0.0
        pose = Pose(0.0, 0.0, 0.0)
        for _ in range(n):
            acc_b += fb
            pair = pb if acc_b >= 0.5 else pa
            if acc_b >= 0.5:
                acc_b -= 1.0
            t, tr = encode_drive_pair(*pair)
            l_out, r_out = t + tr, t - tr
            pose = sim.step(pose, l_out, r_out, dt)
        self.assertAlmostEqual(pose.x, 5.0, delta=0.15)
        self.assertLess(abs(pose.y), 0.03)
        self.assertLess(abs(pose.theta), math.radians(1.5))

    def test_cruise_straight_pwms_do_not_veer_worse_than_quantisation(self):
        cfg = load_config()
        r = cfg["robot"]
        pp = make_controller(cfg)
        left_pwm, right_pwm = pp._speed_pair_to_pwm(0.10, 0.10)
        vl = wheel_speed_from_pwm(left_pwm, "L", r)
        vr = wheel_speed_from_pwm(right_pwm, "R", r)
        self.assertLess(abs(vr - vl) / abs((vr + vl) / 2.0), 0.01)
        self.assertGreater((vl + vr) / 2.0, 0.09)
        self.assertLess((vl + vr) / 2.0, 0.11)


class SevenFootOutAndBackTests(unittest.TestCase):
    def test_seven_foot_out_and_back_returns_to_start_and_stays_straight(self):
        cfg = load_config()
        sim = DifferentialDriveSim(cfg, noise_scale=0.0, heading_noise=0.0)
        pp = make_controller(cfg)

        def drive(pose, left_pwm, right_pwm, duration_s, steps=400):
            dt = duration_s / steps
            for _ in range(steps):
                pose = sim.step(pose, left_pwm, right_pwm, dt)
            return pose

        # Calibrated straight-target pair near 0.28 m/s (same ~131-132
        # duty regime as the 7 ft tape run, with integer compensation).
        out_pwm = pp._speed_pair_to_pwm(0.28, 0.28)
        out_v = (sim.pwm_to_speed(out_pwm[0], "L") + sim.pwm_to_speed(out_pwm[1], "R")) / 2
        pose = drive(Pose(0.0, 0.0, 0.0), out_pwm[0], out_pwm[1], SEVEN_FT_M / out_v)
        self.assertAlmostEqual(pose.x, SEVEN_FT_M, delta=0.01)
        self.assertLess(abs(pose.y), 0.04)
        self.assertLess(abs(pose.theta), math.radians(2.0))

        rev_pwm = pp._speed_pair_to_pwm(-0.28, -0.28)
        rev_v = (sim.pwm_to_speed(rev_pwm[0], "L") + sim.pwm_to_speed(rev_pwm[1], "R")) / 2
        pose = drive(pose, rev_pwm[0], rev_pwm[1], SEVEN_FT_M / abs(rev_v))
        self.assertLess(math.hypot(pose.x, pose.y), 0.03)
        self.assertLess(abs(pose.theta), math.radians(2.0))

    def test_cruise_speed_out_and_back_returns_within_quantisation_tolerance(self):
        cfg = load_config()
        sim = DifferentialDriveSim(cfg, noise_scale=0.0, heading_noise=0.0)
        pp = make_controller(cfg)

        def drive(pose, left_pwm, right_pwm, duration_s, steps=400):
            dt = duration_s / steps
            for _ in range(steps):
                pose = sim.step(pose, left_pwm, right_pwm, dt)
            return pose

        out_pwm = pp._speed_pair_to_pwm(0.10, 0.10)
        out_v = (sim.pwm_to_speed(out_pwm[0], "L") + sim.pwm_to_speed(out_pwm[1], "R")) / 2
        pose = drive(Pose(0.0, 0.0, 0.0), out_pwm[0], out_pwm[1], SEVEN_FT_M / out_v)
        rev_pwm = pp._speed_pair_to_pwm(-0.10, -0.10)
        rev_v = (sim.pwm_to_speed(rev_pwm[0], "L") + sim.pwm_to_speed(rev_pwm[1], "R")) / 2
        pose = drive(pose, rev_pwm[0], rev_pwm[1], SEVEN_FT_M / abs(rev_v))
        self.assertLess(math.hypot(pose.x, pose.y), 0.15)
        # At cruise 0.10 m/s effective duty is only ~25, so 1 PWM step is ~4%.
        self.assertLess(abs(pose.theta), math.radians(8.0))

    def test_uncompensated_equal_pwm_reproduces_observed_arc_and_overshoot(self):
        # Regression guard: raw equal 135/-135 for the old 7.11 s each leg
        # must reproduce the measured scale of the failure (~0.33 m and
        # 15 deg endpoint error), proving the calibration fixes it.
        cfg = load_config()
        sim = DifferentialDriveSim(cfg, noise_scale=0.0, heading_noise=0.0)
        pose = Pose(0.0, 0.0, 0.0)
        for _ in range(300):
            pose = sim.step(pose, 135, 135, 7.11 / 300)
        self.assertLess(pose.x, SEVEN_FT_M)  # outbound leg short
        self.assertLess(pose.theta, 0.0)     # slight right arc
        for _ in range(300):
            pose = sim.step(pose, -135, -135, 7.11 / 300)
        self.assertGreater(math.hypot(pose.x, pose.y), 0.25)
        self.assertGreater(pose.theta, math.radians(10.0))


class TinyNonzeroPwmTests(unittest.TestCase):
    def test_nonzero_speed_never_maps_to_exact_deadband(self):
        pp = PurePursuit(
            max_linear_speed_mps=0.12, deadband_pwm=60,
            left_k_mps_per_duty=0.003934, right_k_mps_per_duty=0.003899,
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
        # (90-60)*(kL+kR)/2*3 ≈ 0.3525 m (per-side model, slight arc).
        self.assertAlmostEqual(odo.pose.x - 1.2, 0.347, places=2)
        self.assertAlmostEqual(odo.pose.theta, -0.0075, places=3)
        # Time between the last key event and STOP must count, and pose after
        # stop must stay frozen even if the next event arrives much later.
        moving_x, moving_y, moving_th = odo.pose.x, odo.pose.y, odo.pose.theta
        odo.stop(4.0)
        # Fourth second adds the same 1 s model displacement.
        self.assertGreater(odo.pose.x, moving_x)
        self.assertAlmostEqual(odo.pose.x - 1.2, 0.462, places=2)
        frozen = (odo.pose.x, odo.pose.y, odo.pose.theta)
        odo.tick(60.0)
        odo.stop(120.0)
        self.assertEqual((odo.pose.x, odo.pose.y, odo.pose.theta), frozen)

    def test_drive_key_straight_commands_are_equal(self):
        import calibrate
        speed = 90
        self.assertEqual(calibrate.drive_key(None, "w", speed), (speed, speed))
        self.assertEqual(calibrate.drive_key(None, "s", speed), (-speed, -speed))
        self.assertEqual(calibrate.drive_key(None, "a", speed), (-speed, speed))
        self.assertEqual(calibrate.drive_key(None, "d", speed), (speed, -speed))


if __name__ == "__main__":
    unittest.main(verbosity=2)
