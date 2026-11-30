#!/usr/bin/env python3
"""scan_match.icp_2d: recovers a known odometry yaw error over a 180 deg in-place turn (brief #7). Pure Python."""
import math
import os
import random
import sys
import unittest

_pkg_src = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if os.path.isdir(_pkg_src) and _pkg_src not in sys.path:
    sys.path.insert(0, _pkg_src)

from amr_navigation.scan_match import (MAP_ICP_PARAMS, TURN_MATCH_PARAMS, apply_to_pose, average_ranges, compose,
                                      icp_2d, invert, map_correction, occupancy_face_points, transform_points,
                                      turn_correction)


def ray_room(px, py, yaw, rng, sigma, fov_deg=212.0, n=455, walls=None):
    """Points (world frame) a lidar at (px, py, yaw) sees in a room of axis-aligned segments, front field only."""
    walls = walls or [((-0.5, -1.1), (3.3, -1.1)), ((3.3, -1.1), (3.3, 1.1)), ((3.3, 1.1), (-0.5, 1.1)),
                      ((-0.5, 1.1), (-0.5, -1.1)), ((1.2, -0.6), (1.2, -0.3)), ((2.0, 0.8), (2.6, 0.8)),
                      ((0.6, 0.5), (0.9, 0.5)), ((2.9, -0.7), (2.9, -0.2))]
    pts = []
    for i in range(n):
        a = yaw + math.radians(-fov_deg / 2.0 + fov_deg * i / (n - 1))
        dx, dy = math.cos(a), math.sin(a)
        best = None
        for (x1, y1), (x2, y2) in walls:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((x1 - px) * ey - (y1 - py) * ex) / den
            u = ((x1 - px) * dy - (y1 - py) * dx) / den
            if t > 0.05 and 0.0 <= u <= 1.0 and (best is None or t < best):
                best = t
        if best is not None and best < 12.0:
            r = best + rng.gauss(0.0, sigma)
            pts.append((px + r * dx, py + r * dy))
    return pts


class IcpTurnTests(unittest.TestCase):
    def test_transform_helpers(self):
        t = (0.3, -0.2, 0.4)
        self.assertTrue(all(abs(v) < 1e-12 for v in compose(t, invert(t))))
        x, y, yaw = apply_to_pose(t, 1.0, 0.0, 10.0)
        self.assertAlmostEqual(x, 0.3 + math.cos(0.4))
        self.assertAlmostEqual(yaw, 10.0 + math.degrees(0.4))

    def test_recovers_turn_yaw_error(self):
        robot = (1.9, 0.36)
        # per-beam average of TURN_MATCH_PARAMS["scans"] scans at 1 cm range noise
        sigma = 0.01 / math.sqrt(TURN_MATCH_PARAMS["scans"])
        for seed, err_deg in enumerate((1.2, -0.8, 2.0, -1.5)):
            with self.subTest(err=err_deg):
                rng = random.Random(seed)
                before = ray_room(robot[0], robot[1], 0.0, rng, sigma)
                after_true = ray_room(robot[0], robot[1], math.pi, rng, sigma)
                # odom over-read the turn by err: everything seen after the turn lands rotated by err about the robot
                e = math.radians(err_deg)
                after_odom = transform_points(transform_points(after_true, -robot[0], -robot[1], 0.0),
                                              robot[0], robot[1], e)
                t, n, rms, why = turn_correction(before, after_odom, robot, **TURN_MATCH_PARAMS)
                self.assertIsNotNone(t, why)
                self.assertAlmostEqual(math.degrees(t[2]), -err_deg, delta=0.2)   # target: < 0.4 deg
                # the correction maps a pallet seen before the turn into the drifted odom frame
                px, py, pyaw = apply_to_pose(invert(t), 2.55, 0.36, 180.0)
                exp = transform_points(transform_points([(2.55, 0.36)], -robot[0], -robot[1], 0.0),
                                       robot[0], robot[1], e)[0]
                self.assertAlmostEqual(px, exp[0], delta=0.002)
                self.assertAlmostEqual(py, exp[1], delta=0.002)
                self.assertAlmostEqual(pyaw, 180.0 + err_deg, delta=0.2)

    def test_two_halves_chain(self):
        """The mission's turn_matched: 0 -> 90 -> 180 deg, each half matched to the previous scan, corrections
        chained with compose(total, step) - the total is the whole turn's odometry error."""
        robot = (1.9, 0.36)
        sigma = 0.01 / math.sqrt(TURN_MATCH_PARAMS["scans"])
        rng = random.Random(11)
        e1, e2 = math.radians(0.9), math.radians(-0.4)
        drift = 0.0
        prev = ray_room(robot[0], robot[1], 0.0, rng, sigma)
        total = (0.0, 0.0, 0.0)
        for heading, e in ((math.pi / 2, e1), (math.pi, e2)):
            drift += e
            seen = ray_room(robot[0], robot[1], heading, rng, sigma)
            odom = transform_points(transform_points(seen, -robot[0], -robot[1], 0.0), robot[0], robot[1], drift)
            t, n, rms, why = turn_correction(prev, odom, robot, **TURN_MATCH_PARAMS)
            self.assertIsNotNone(t, why)
            self.assertGreater(n, 100)              # 90 deg halves share most of the field
            total = compose(total, t)
            prev = odom
        self.assertAlmostEqual(math.degrees(total[2]), -math.degrees(e1 + e2), delta=0.2)

    def test_rejects_large_correction(self):
        robot = (1.9, 0.36)
        rng = random.Random(1)
        before = ray_room(robot[0], robot[1], 0.0, rng, 0.0)
        after = transform_points(transform_points(ray_room(robot[0], robot[1], math.pi, rng, 0.0),
                                                  -robot[0], -robot[1], 0.0), robot[0], robot[1], math.radians(2.5))
        t, n, rms, why = turn_correction(before, after, robot, **dict(TURN_MATCH_PARAMS, max_corr_deg=1.0))
        self.assertIsNone(t)
        self.assertIn("correction", why)

    def test_average_ranges(self):
        nan, inf = float("nan"), float("inf")
        out = average_ranges([[1.0, nan, inf, 2.0], [3.0, nan, 5.0, nan], [2.0, 1.0, inf, nan]])
        self.assertAlmostEqual(out[0], 2.0)
        self.assertTrue(math.isnan(out[1]))     # 1 of 3 valid
        self.assertTrue(math.isnan(out[2]))
        self.assertTrue(math.isnan(out[3]))
        self.assertEqual(average_ranges([[1.0, 2.0], [1.0, nan]], min_valid=0.5), [1.0, 2.0])

    def test_full_rigid_mode(self):
        rng = random.Random(3)
        before = ray_room(1.0, -0.2, 0.3, rng, 0.0)
        t_true = (0.02, -0.015, math.radians(1.5))
        after = transform_points(before, *invert(t_true))
        t, n, rms = icp_2d(after, before)
        self.assertAlmostEqual(math.degrees(t[2]), 1.5, delta=0.05)
        self.assertAlmostEqual(t[0], 0.02, delta=0.003)
        self.assertAlmostEqual(t[1], -0.015, delta=0.003)

    def test_mission_turn_match_off_by_default(self):
        """xstack / legacy keep today's behaviour: only config/mission_mini.yaml enables the correction."""
        here = os.path.dirname(__file__)
        with open(os.path.join(here, "..", "scripts", "milestone2_mission.py")) as f:
            src = f.read()
        self.assertIn('rospy.get_param("~turn_match", False)', src)
        import yaml
        with open(os.path.join(here, "..", "config", "mission_mini.yaml")) as f:
            self.assertIs(yaml.safe_load(f)["turn_match"], True)

    def test_turncheck_params_default_to_today(self):
        """Task mini-speed-turncheck: settle 0.5 s, 20 scans and the station match stay the defaults (xstack /
        legacy); only config/mission_mini.yaml changes them."""
        here = os.path.dirname(__file__)
        with open(os.path.join(here, "..", "scripts", "milestone2_mission.py")) as f:
            src = f.read()
        self.assertEqual(TURN_MATCH_PARAMS["scans"], 20)
        self.assertIn('rospy.get_param("~turn_match_settle", 0.5)', src)
        self.assertIn('rospy.get_param("~turn_match_scans", tm["scans"])', src)
        self.assertIn('rospy.get_param("~turn_match_station", True)', src)
        self.assertIn("if turn_match and turn_match_station:", src)
        self.assertNotIn("rospy.sleep(0.5)\n    after = scan_odom_points", src)
        import yaml
        with open(os.path.join(here, "..", "config", "mission_mini.yaml")) as f:
            cfg = yaml.safe_load(f)
        self.assertEqual((cfg["turn_match_scans"], cfg["turn_match_settle"], cfg["turn_match_station"]),
                         (10, 0.5, False))
        self.assertIsInstance(cfg["turn_match"], bool)  # a bool: no turn_match/<k> key beside it

    def test_two_halves_chain_10_scans(self):
        """The mini's 10 averaged scans (sqrt 2 more noise per beam) still recover both halves' error."""
        robot = (1.9, 0.36)
        sigma = 0.01 / math.sqrt(10)
        for seed in (5, 6, 7):
            with self.subTest(seed=seed):
                rng = random.Random(seed)
                drift, total = 0.0, (0.0, 0.0, 0.0)
                prev = ray_room(robot[0], robot[1], 0.0, rng, sigma)
                for heading, e in ((math.pi / 2, math.radians(0.7)), (math.pi, math.radians(-1.0))):
                    drift += e
                    seen = ray_room(robot[0], robot[1], heading, rng, sigma)
                    odom = transform_points(transform_points(seen, -robot[0], -robot[1], 0.0),
                                            robot[0], robot[1], drift)
                    t, n, rms, why = turn_correction(prev, odom, robot, **dict(TURN_MATCH_PARAMS, scans=10))
                    self.assertIsNotNone(t, why)
                    total = compose(total, t)
                    prev = odom
                self.assertAlmostEqual(math.degrees(total[2]), -math.degrees(drift), delta=0.2)

    def test_too_few_pairs(self):
        t, n, rms = icp_2d([(0.0, 0.0)] * 5, [(5.0, 5.0)] * 5, min_pairs=3)
        self.assertIsNone(t)


BOXES = [(-0.55, -0.50, -1.15, 1.15), (3.30, 3.35, -1.15, 1.15), (-0.55, 3.35, -1.15, -1.10), (-0.55, 3.35, 1.10, 1.15),
         (1.20, 1.40, -0.60, -0.30), (2.00, 2.60, 0.80, 0.90), (0.15, 0.45, 0.90, 1.10)]   # solids, on the 25 mm grid


def box_grid(res=0.025, origin=(-1.0, -1.5), width=200, height=120):
    data = [0] * (width * height)
    for j in range(height):
        for i in range(width):
            x, y = origin[0] + (i + 0.5) * res, origin[1] + (j + 0.5) * res
            if any(x0 < x < x1 and y0 < y < y1 for x0, x1, y0, y1 in BOXES):
                data[j * width + i] = 100
    return data, width, height, res, origin


def box_segments():
    segs = []
    for x0, x1, y0, y1 in BOXES:
        segs += [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]
    return segs


class MapIcpTests(unittest.TestCase):
    """Task station-lineup 2b fallback B: scan-to-map ICP of the AMCL map->odom snapshot."""

    @classmethod
    def setUpClass(cls):
        cls.grid = box_grid()

    def faces(self, center, radius=2.5):
        data, w, h, res, origin = self.grid
        return occupancy_face_points(data, w, h, res, origin, center, radius)

    def test_face_points_sit_on_the_surface(self):
        data = [0] * 9
        data[4] = 100
        pts = sorted(occupancy_face_points(data, 3, 3, 0.1, (0.0, 0.0), (0.15, 0.15), 1.0))
        want = sorted([(0.20, 0.15), (0.15, 0.20), (0.10, 0.15), (0.15, 0.10)])
        for p, q in zip(pts, want):
            self.assertAlmostEqual(p[0], q[0])
            self.assertAlmostEqual(p[1], q[1])
        self.assertEqual(len(pts), 4)
        for x, y in self.faces((0.3, 0.6)):     # every face point is on a box edge
            self.assertTrue(any(min(abs(x - a) for a in (x0, x1)) < 1e-9 or min(abs(y - b) for b in (y0, y1)) < 1e-9
                                for x0, x1, y0, y1 in BOXES), (x, y))

    def test_corrects_an_amcl_offset(self):
        """Station pre-stage (faces the station, as the mission uses it): AMCL 3-9 cm / up to 1.5 deg off -> corrected
        odom<-map within 3 mm / 0.1 deg."""
        rng = random.Random(4)
        t_true = (0.40, -0.20, math.radians(5.0))
        for (px, py, yaw), err in (((0.30, 0.45, 90.0), (0.03, -0.02, 0.8)), ((0.32, 0.42, 92.0), (-0.06, 0.07, -1.5)),
                                   ((0.80, 0.10, 30.0), (0.09, 0.0, 0.0))):
            seen = ray_room(px, py, math.radians(yaw), rng, 0.003, walls=box_segments())
            odom_pts = transform_points(seen, *t_true)
            t_bel = compose(t_true, (err[0], err[1], math.radians(err[2])))
            p = dict(MAP_ICP_PARAMS)
            p.pop("scans"), p.pop("radius")
            fixed, corr, n, rms, why = map_correction(odom_pts, t_bel, self.faces((px, py)), **p)
            self.assertIsNotNone(corr, why)
            self.assertLess(math.hypot(fixed[0] - t_true[0], fixed[1] - t_true[1]), 0.003, (px, py, err, fixed))
            self.assertLess(abs(math.degrees(fixed[2] - t_true[2])), 0.1, (px, py, err))
            self.assertLess(rms, 0.005)

    def test_not_trusted_keeps_the_snapshot(self):
        rng = random.Random(5)
        t_true = (0.0, 0.0, 0.0)
        seen = ray_room(0.30, 0.45, math.radians(90.0), rng, 0.003, walls=box_segments())
        p = dict(MAP_ICP_PARAMS)
        p.pop("scans"), p.pop("radius")
        t_bel = (0.35, 0.0, 0.0)                 # far beyond max_dist / max_corr
        fixed, corr, n, rms, why = map_correction(seen, t_bel, self.faces((0.30, 0.45)), **p)
        self.assertIsNone(corr)
        self.assertEqual(fixed, t_bel)
        self.assertTrue(why)
        fixed, corr, n, rms, why = map_correction(seen[:10], t_true, self.faces((0.30, 0.45)), **p)
        self.assertIsNone(corr)
        self.assertIn("too few", why)

    def test_param_default_off_mini_on(self):
        nav = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
        with open(os.path.join(nav, "scripts", "milestone2_mission.py")) as f:
            src = f.read()
        self.assertIn('rospy.get_param("~station_map_icp", False)', src)
        self.assertIn("    if station_map_icp:\n        T = map_icp_snapshot(", src)
        import yaml
        with open(os.path.join(nav, "config", "mission_mini.yaml")) as f:
            mini = yaml.safe_load(f)
        self.assertIs(mini["station_map_icp"], True)


if __name__ == "__main__":
    unittest.main()
