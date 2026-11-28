#!/usr/bin/env python3
"""
Unit tests for MoveToPointController algorithm.
Tests state transitions, heading normalization, degree-to-radian conversion,
and closed-loop trajectory convergence.
"""
import math
import os
import sys
import unittest

_pkg_src = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if os.path.isdir(_pkg_src) and _pkg_src not in sys.path:
    sys.path.insert(0, _pkg_src)

from amr_navigation.move_to_point import normalize_angle, deg_to_rad, MoveToPointController


class MoveToPointControllerTests(unittest.TestCase):
    def setUp(self):
        self.ctrl = MoveToPointController.__new__(MoveToPointController)
        self.ctrl.gx = 2.0
        self.ctrl.gy = 0.0
        self.ctrl.goal_yaw = 0.0
        self.ctrl.pos_tolerance = 0.10
        self.ctrl.yaw_tolerance = 0.05
        self.ctrl.heading_align_threshold = 0.20
        self.ctrl.max_linear = 0.25
        self.ctrl.min_linear = 0.04
        self.ctrl.max_angular = 0.65
        self.ctrl.min_angular = 0.42
        self.ctrl.wheel_offset_x = 0.0
        self.ctrl.state = MoveToPointController.STATE_ALIGN_TO_GOAL

    def test_angle_normalization(self):
        self.assertAlmostEqual(normalize_angle(0.0), 0.0)
        self.assertAlmostEqual(normalize_angle(3.0 * math.pi), math.pi, places=5)
        self.assertAlmostEqual(normalize_angle(-3.0 * math.pi), -math.pi, places=5)
        self.assertAlmostEqual(normalize_angle(math.pi / 2), math.pi / 2, places=5)

    def test_deg_to_rad_conversion(self):
        self.assertAlmostEqual(deg_to_rad(0.0), 0.0)
        self.assertAlmostEqual(deg_to_rad(90.0), math.pi / 2, places=5)
        self.assertAlmostEqual(deg_to_rad(-90.0), -math.pi / 2, places=5)
        self.assertAlmostEqual(abs(deg_to_rad(180.0)), math.pi, places=5)
        self.assertAlmostEqual(deg_to_rad(360.0), 0.0, places=5)

    def test_phase1_in_place_rotation_when_facing_away(self):
        linear, angular, dist, active_err, yaw_err = self.ctrl.compute_step(0.0, 0.0, math.pi / 2)
        self.assertEqual(linear, 0.0)
        self.assertLess(angular, 0.0)
        self.assertEqual(self.ctrl.state, MoveToPointController.STATE_ALIGN_TO_GOAL)

    def test_already_at_goal_transitions_to_phase3(self):
        self.ctrl.state = MoveToPointController.STATE_ALIGN_TO_GOAL
        self.ctrl.goal_yaw = math.pi / 2
        linear, angular, dist, active_err, yaw_err = self.ctrl.compute_step(2.0, 0.0, 0.0)
        self.assertEqual(self.ctrl.state, MoveToPointController.STATE_ALIGN_FINAL_YAW)
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)

    def test_transition_to_phase2_when_heading_aligned(self):
        self.ctrl.compute_step(0.0, 0.0, 0.05)
        self.assertEqual(self.ctrl.state, MoveToPointController.STATE_DRIVE_TO_GOAL)
        linear, angular, dist, active_err, yaw_err = self.ctrl.compute_step(0.0, 0.0, 0.05)
        self.assertGreater(linear, 0.0)

    def test_transition_to_phase3_and_docking_alignment(self):
        self.ctrl.state = MoveToPointController.STATE_DRIVE_TO_GOAL
        self.ctrl.goal_yaw = math.pi / 2
        self.ctrl.compute_step(1.95, 0.0, 0.0)
        self.assertEqual(self.ctrl.state, MoveToPointController.STATE_ALIGN_FINAL_YAW)
        linear, angular, dist, active_err, yaw_err = self.ctrl.compute_step(1.95, 0.0, 0.0)
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)

    def test_full_convergence_simulation(self):
        self.ctrl.gx = 2.0
        self.ctrl.gy = 1.0
        self.ctrl.goal_yaw = -math.pi / 2
        self.ctrl.state = MoveToPointController.STATE_ALIGN_TO_GOAL

        x, y, yaw = 0.0, 0.0, math.pi / 4
        dt = 0.05

        for step in range(3000):
            linear, angular, dist, active_err, yaw_err = self.ctrl.compute_step(x, y, yaw)
            if self.ctrl.state == MoveToPointController.STATE_ARRIVED:
                break
            x += linear * math.cos(yaw) * dt
            y += linear * math.sin(yaw) * dt
            yaw = normalize_angle(yaw + angular * dt)

        self.assertEqual(self.ctrl.state, MoveToPointController.STATE_ARRIVED)
        final_dist = math.hypot(self.ctrl.gx - x, self.ctrl.gy - y)
        final_yaw_err = abs(normalize_angle(self.ctrl.goal_yaw - yaw))
        self.assertLessEqual(final_dist, self.ctrl.pos_tolerance)
        self.assertLessEqual(final_yaw_err, self.ctrl.yaw_tolerance)


class AngularRampTests(unittest.TestCase):
    """Brief #7: ~angular_accel ramp (default 0 = today's step command) and the mini turn params."""

    def build(self, params):
        from unittest import mock
        from amr_navigation import move_to_point as mtp
        get = lambda name, default=None: params.get(name.lstrip("~"), default)
        with mock.patch.object(mtp.rospy, "get_param", side_effect=get),                 mock.patch.object(mtp.rospy, "has_param", return_value=False),                 mock.patch.object(mtp.rospy, "Publisher"), mock.patch.object(mtp.rospy, "Subscriber"),                 mock.patch.object(mtp.rospy, "on_shutdown"):
            return MoveToPointController(max_linear=0.45, max_angular=0.65)

    def test_defaults_unchanged(self):
        c = self.build({})
        self.assertEqual((c.max_angular, c.min_angular, c.angular_accel), (0.65, 0.42, 0.0))
        # accel 0: the command passes unchanged (step), as before brief #7
        self.assertEqual(c.ramp_angular(0.65, 0.0, 0.05), 0.65)
        self.assertEqual(c.ramp_angular(-0.42, 0.3, 0.05), -0.42)

    def test_ramp_limits_rise_only(self):
        c = self.build({"angular_accel": 0.5})
        self.assertAlmostEqual(c.ramp_angular(0.3, 0.0, 0.05), 0.025)
        self.assertAlmostEqual(c.ramp_angular(-0.3, -0.1, 0.05), -0.125)
        self.assertAlmostEqual(c.ramp_angular(0.12, 0.3, 0.05), 0.12)      # slowing down: not limited
        self.assertAlmostEqual(c.ramp_angular(-0.3, 0.2, 0.05), -0.025)    # reversal starts from rest

    def test_mini_turn_params(self):
        import yaml
        cfg_dir = os.path.join(os.path.dirname(__file__), "..", "config")
        with open(os.path.join(cfg_dir, "mission_mini.yaml")) as f:
            mini = yaml.safe_load(f)
        c = self.build(mini)
        self.assertLessEqual(c.max_angular, 0.35)       # Unity #6: <= 0.35 rad/s keeps a 180 deg turn < 0.4 deg
        # (the gyro EKF run raises it to 0.5 in config/mission_mini_imu.yaml: tests/test_ekf_mini.py)
        self.assertLess(c.min_angular, c.max_angular)   # else the floor overrides the limit
        self.assertGreater(c.angular_accel, 0.0)
        # simulate a 180 deg in-place turn at 20 Hz: ramped start, tapered finish, arrives
        c.gx, c.gy, c.goal_yaw = 0.0, 0.0, math.pi
        c.pos_tolerance, c.yaw_tolerance = 0.08, math.radians(4.0)
        c.state = MoveToPointController.STATE_ALIGN_TO_GOAL
        yaw, prev, dt, peak = 0.0, 0.0, 0.05, 0.0
        for i in range(2000):
            _, w, _, _, _ = c.compute_step(0.0, 0.0, yaw)
            if c.state == MoveToPointController.STATE_ARRIVED:
                break
            w = c.ramp_angular(w, prev, dt)
            self.assertLessEqual(abs(w) - abs(prev), c.angular_accel * dt + 1e-9)
            peak = max(peak, abs(w))
            prev = w
            yaw = normalize_angle(yaw + w * dt)
        self.assertEqual(c.state, MoveToPointController.STATE_ARRIVED)
        self.assertAlmostEqual(peak, c.max_angular, places=6)
        self.assertLess(abs(prev), 0.2)                 # stops from the taper, not from max_angular


if __name__ == "__main__":
    unittest.main()
