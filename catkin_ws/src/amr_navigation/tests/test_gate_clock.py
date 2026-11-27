#!/usr/bin/env python3
"""velocity_gate /clock startup race (mini-arena6 R5): exit when sim time never starts, respawn from the launch file.
Needs the ROS python env (rospy, roslaunch); no roscore."""
import importlib.util
import os
import unittest

import roslaunch

PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def load_gate_script():
    spec = importlib.util.spec_from_file_location("velocity_gate_script", os.path.join(PKG, "scripts", "velocity_gate.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class FakeWall:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


class WaitForClock(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.gate = load_gate_script()

    def test_no_clock_gives_up_after_timeout(self):
        wall = FakeWall()
        ok = self.gate.wait_for_clock(10.0, lambda: False, wall=wall, sleep=wall.sleep, shutdown=lambda: False)
        self.assertFalse(ok)
        self.assertGreaterEqual(wall.t, 10.0)
        self.assertLess(wall.t, 10.3)

    def test_clock_arriving_late_is_accepted(self):
        wall = FakeWall()
        ok = self.gate.wait_for_clock(10.0, lambda: wall.t >= 4.0, wall=wall, sleep=wall.sleep, shutdown=lambda: False)
        self.assertTrue(ok)
        self.assertLess(wall.t, 4.2)

    def test_clock_already_running_returns_at_once(self):
        wall = FakeWall()
        self.assertTrue(self.gate.wait_for_clock(10.0, lambda: True, wall=wall, sleep=wall.sleep, shutdown=lambda: False))
        self.assertEqual(wall.t, 0.0)

    def test_shutdown_does_not_report_a_missing_clock(self):
        wall = FakeWall()
        self.assertTrue(self.gate.wait_for_clock(10.0, lambda: False, wall=wall, sleep=wall.sleep, shutdown=lambda: True))


class GateRespawn(unittest.TestCase):
    def test_gate_respawns_in_every_profile(self):
        for profile in ("xstack", "legacy", "mini"):
            with self.subTest(profile=profile):
                config = roslaunch.ROSLaunchConfig()
                roslaunch.xmlloader.XmlLoader().load(os.path.join(PKG, "launch", "warehouse_navigation.launch"), config,
                                                     argv=["robot_profile:=" + profile], verbose=False)
                gate = [n for n in config.nodes if n.name == "velocity_gate"][0]
                self.assertTrue(gate.respawn)
                self.assertAlmostEqual(gate.respawn_delay, 2.0)


if __name__ == "__main__":
    unittest.main()
