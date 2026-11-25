#!/usr/bin/env python3
"""Params that replaced hardcoded constants (mini profile) keep today's defaults; lift /lift_state wait.
Pure Python: no roscore."""
import inspect
import os
import sys
import unittest

import yaml

_pkg_src = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if os.path.isdir(_pkg_src) and _pkg_src not in sys.path:
    sys.path.insert(0, _pkg_src)

from amr_navigation import locations
from amr_navigation.gate_logic import DEFAULTS as GATE_DEFAULTS
from amr_navigation.lift import LIFT_STATE_TOL, lift_state_reached, wait_for_lift_state
from amr_navigation.pallet_detect import (AGREE_PARAMS, LOAD_FACE_PARAMS, RACK_LEG_PARAMS, STATION_PARAMS,
                                         aggregate_detections, detect_load_face, detect_rack_legs, detect_station,
                                         detector_kwargs)

CONFIG = os.path.join(os.path.dirname(__file__), "..", "config")


def load_cfg(name):
    with open(os.path.join(CONFIG, name)) as f:
        return yaml.safe_load(f)


def signature_defaults(fn):
    return {k: p.default for k, p in inspect.signature(fn).parameters.items() if p.default is not p.empty}


class DetectorParamDefaults(unittest.TestCase):
    def test_param_tables_equal_function_defaults(self):
        for table, fn in [(LOAD_FACE_PARAMS, detect_load_face), (RACK_LEG_PARAMS, detect_rack_legs),
                          (STATION_PARAMS, detect_station)]:
            defaults = signature_defaults(fn)
            if fn is detect_station:   # detect_station passes the face-fit settings on to detect_load_face
                defaults = dict(signature_defaults(detect_load_face), **defaults)
            for key, value in table.items():
                self.assertEqual(defaults[key], value, "%s.%s" % (fn.__name__, key))

    def test_today_values(self):
        self.assertEqual(LOAD_FACE_PARAMS, dict(min_gap=0.03, roi_lateral=0.30, roi_depth=0.20, max_rms=0.01,
                                                outlier=0.015, width_tol=0.05, min_points=10))
        self.assertEqual(RACK_LEG_PARAMS, dict(span=0.42, leg_width=0.08, leg_offset=0.19, min_gap=0.03,
                                               front_band=0.012, width_tol=0.03, min_points=4, face_median=0.0))
        self.assertEqual(STATION_PARAMS, dict(width=0.60, face_offset=0.40, outlier=0.015, max_rms=0.01))
        # the mission's old hardcoded agreement rule: 5 scans, >= 3 found, 5 mm / 1 deg
        self.assertEqual(AGREE_PARAMS, dict(scans=5, min_found=3, max_spread=0.005, max_spread_yaw=1.0))

    def test_detector_kwargs_defaults_and_override(self):
        self.assertEqual(detector_kwargs(lambda name, default: default, "~rack_legs/", RACK_LEG_PARAMS),
                         RACK_LEG_PARAMS)
        server = {"~rack_legs/span": "0.25", "~rack_legs/leg_width": 0.03}
        kw = detector_kwargs(lambda name, default: server.get(name, default), "~rack_legs/", RACK_LEG_PARAMS)
        self.assertEqual(kw, dict(RACK_LEG_PARAMS, span=0.25, leg_width=0.03))

    def test_aggregate_detections(self):
        found = [(1.000, 2.000, 90.0), (1.002, 2.001, 90.4), (0.999, 1.999, 89.8)]
        pose, why = aggregate_detections(found, **{k: v for k, v in AGREE_PARAMS.items() if k != "scans"})
        self.assertIsNone(why)
        self.assertAlmostEqual(pose[0], 1.000333, places=5)
        self.assertAlmostEqual(pose[2], 90.066667, places=5)
        self.assertIsNone(aggregate_detections(found[:2], 3)[0])                          # too few
        self.assertIsNone(aggregate_detections(found + [(1.010, 2.0, 90.0)], 3)[0])      # > 5 mm off the mean
        self.assertIsNone(aggregate_detections(found + [(1.0, 2.0, 92.0)], 3)[0])        # > 1 deg off the mean
        self.assertIsNotNone(aggregate_detections(found + [(1.0, 2.0, 92.0)], 3, 0.04, 10.0)[0])

    def test_face_median_is_off_by_default_and_unbiased(self):
        """face_median 0 = today's rack-leg face; 1 takes the median depth (noise-robust, mini)."""
        self.assertEqual(signature_defaults(detect_rack_legs)["face_median"], 0.0)
        step = 0.005
        lat = lambda a, b: [a + i * step for i in range(int(round((b - a) / step)) + 1)]
        pts = [(-l, 0.10) for s in (-1, 1) for l in lat(s * 0.125 - 0.015, s * 0.125 + 0.015)]
        # one noisy point 25 mm in front of each post: the default face follows it, the median does not
        pts += [(-s * 0.125, 0.125) for s in (-1, 1)]
        kw = dict(span=0.25, leg_width=0.03, leg_offset=0.10, min_gap=0.015, front_band=0.03, min_points=3)
        biased, _ = detect_rack_legs(pts, 0.0, 0.0, 90.0, **kw)
        robust, _ = detect_rack_legs(pts, 0.0, 0.0, 90.0, face_median=1, **kw)
        self.assertGreater(biased[1], 0.0025)          # depth (+y) pulled toward the robot (25 mm / 8 points)
        self.assertAlmostEqual(robust[1], 0.0, places=4)

    def test_mini_rack_legs_need_the_small_gap(self):
        """Mini rack at the scan plane (test 6): 30 mm posts at lateral +-0.125, front faces 0.10 in front of the
        pallet centre, and the tier-1 load face (0.175 wide) 0.075 in front, only 22.5 mm beside each post."""
        step = 0.005
        lat = lambda a, b: [a + i * step for i in range(int(round((b - a) / step)) + 1)]
        # expected pallet at the origin, dock yaw 90 deg: lateral axis = -x, depth axis = +y
        pts = [(-l, 0.10) for s in (-1, 1) for l in lat(s * 0.125 - 0.015, s * 0.125 + 0.015)]
        pts += [(-l, 0.075) for l in lat(-0.0875, 0.0875)]
        mini = {k: v for k, v in load_cfg("mission_mini.yaml")["rack_legs"].items()}
        pose, why = detect_rack_legs(pts, 0.0, 0.0, 90.0, **mini)
        self.assertIsNotNone(pose, why)
        self.assertAlmostEqual(pose[0], 0.0, places=3)
        self.assertAlmostEqual(pose[1], 0.0, places=3)
        mini["min_gap"] = RACK_LEG_PARAMS["min_gap"]            # the full-size default merges post + load
        self.assertIsNone(detect_rack_legs(pts, 0.0, 0.0, 90.0, **mini)[0])

    def test_mini_yaml_detector_keys_exist(self):
        mission = load_cfg("mission_mini.yaml")
        for section, table in [("load_face", LOAD_FACE_PARAMS), ("rack_legs", RACK_LEG_PARAMS),
                               ("detect_agree", AGREE_PARAMS),
                               ("station_detect", STATION_PARAMS)]:
            self.assertLessEqual(set(mission[section]), set(table), section)


class LocationThresholds(unittest.TestCase):
    TABLE = {"low": {"x": 1.0, "y": 2.0, "yaw": 0.0, "height": 0.020},
             "high": {"x": 1.0, "y": 2.0, "yaw": 0.0, "height": 0.200}}

    def test_defaults_unchanged(self):
        self.assertEqual(locations.FLOOR_MAX_HEIGHT, 0.18)
        self.assertEqual(locations.STACK_MAX_STEP, 0.30)
        self.assertEqual(inspect.signature(locations.pick_unit).parameters["max_step"].default, 0.30)

    def test_max_step_param(self):
        self.assertEqual(locations.pick_unit(self.TABLE, "low"), ["low", "high"])      # 0.18 < 0.30: stacked
        self.assertEqual(locations.pick_unit(self.TABLE, "low", max_step=0.15), ["low"])  # mini: separate tiers


class GateMiniYaml(unittest.TestCase):
    def test_every_key_is_a_gate_param(self):
        extra = {"half_width", "side_margin"}  # read by velocity_gate.py itself
        self.assertLessEqual(set(load_cfg("gate_mini.yaml")) - extra, set(GATE_DEFAULTS))


class FakeLift:
    """Fake /lift_state: the measured height follows the command at `speed` m/s on a fake clock."""

    def __init__(self, start=0.0, speed=0.02, publishes=True):
        self.t, self.h, self.speed, self.publishes = 0.0, start, speed, publishes
        self.target = start
        self.msg = None   # last /lift_state "callback" value, None = nothing received

    def now(self):
        return self.t

    def sleep(self, dt):
        self.t += dt
        step = self.speed * dt
        self.h += max(-step, min(step, self.target - self.h))
        if self.publishes:
            self.msg = self.h   # what LiftController._on_state would store


class LiftStateWait(unittest.TestCase):
    def test_reached(self):
        self.assertEqual(LIFT_STATE_TOL, 0.003)
        self.assertFalse(lift_state_reached(None, 0.1))
        self.assertTrue(lift_state_reached(0.098, 0.1))
        self.assertFalse(lift_state_reached(0.096, 0.1))

    def test_waits_for_slow_lift(self):
        lift = FakeLift(speed=0.02)
        lift.target = 0.10
        ok = wait_for_lift_state(lambda: lift.msg, 0.10, 0.003, timeout=15.0, now=lift.now, sleep=lift.sleep)
        self.assertTrue(ok)
        self.assertAlmostEqual(lift.t, (0.10 - 0.003) / 0.02, delta=0.1)   # ~4.85 s at 20 mm/s

    def test_times_out_when_lift_stalls_or_is_silent(self):
        stalled = FakeLift(speed=0.0)
        stalled.target = 0.10
        self.assertFalse(wait_for_lift_state(lambda: stalled.msg, 0.10, 0.003, 2.0, stalled.now, stalled.sleep))
        self.assertAlmostEqual(stalled.t, 2.0, delta=0.06)
        silent = FakeLift(publishes=False)
        silent.target = 0.05
        self.assertFalse(wait_for_lift_state(lambda: silent.msg, 0.05, 0.003, 1.0, silent.now, silent.sleep))

    def test_shutdown_stops_waiting(self):
        lift = FakeLift(speed=0.0)
        self.assertFalse(wait_for_lift_state(lambda: lift.msg, 0.1, 0.003, 100.0, lift.now, lift.sleep,
                                             is_shutdown=lambda: lift.t > 0.5))
        self.assertLess(lift.t, 1.0)


if __name__ == "__main__":
    unittest.main()
