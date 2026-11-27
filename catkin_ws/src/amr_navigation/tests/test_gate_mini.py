#!/usr/bin/env python3
"""velocity_gate with the XStack Mini params (config/gate_mini.yaml): synthetic ray-cast scans, pure Python, no roscore.

R4 (mini-arena6): T2 271.5 s false HOLD [crossing] in front of Rack A while the robot was stopped at a goal.
"""
import math
import os
import sys
import unittest

import yaml

_pkg_src = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if os.path.isdir(_pkg_src) and _pkg_src not in sys.path:
    sys.path.insert(0, _pkg_src)

from amr_navigation.gate_logic import DEFAULTS, FREE, GateLogic, band_health, global_stretch, path_remaining

CONFIG = os.path.join(os.path.dirname(__file__), "..", "config")


def mini_params(**overrides):
    """gate_mini.yaml as GateLogic kwargs (half_w = half_width + side_margin, as velocity_gate.py builds it)."""
    with open(os.path.join(CONFIG, "gate_mini.yaml")) as f:
        cfg = yaml.safe_load(f)
    cfg["half_w"] = cfg.pop("half_width") + cfg.pop("side_margin")
    cfg.update(overrides)
    return cfg


# ---- tiny 2D ray caster: axis-aligned boxes (x0, x1, y0, y1) in the robot's start frame -----------------------------
def _ray(ox, oy, a, boxes, r_max=12.0):
    dx, dy = math.cos(a), math.sin(a)
    best = r_max
    for x0, x1, y0, y1 in boxes:
        tmin, tmax = -1e9, 1e9
        for o, d, lo, hi in ((ox, dx, x0, x1), (oy, dy, y0, y1)):
            if abs(d) < 1e-12:
                if not lo <= o <= hi:
                    tmin = 1e9
                continue
            t1, t2 = (lo - o) / d, (hi - o) / d
            tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
        if tmin <= tmax and 0.0 < tmin < best:
            best = tmin
    return best


def c1_scan(robot_x, boxes, laser_x):
    """RPLIDAR C1 as in the mini sim: 500 rays / 360 deg, rear arc |a| > 1.85 rad masked, 0.05-12 m.
    Robot at (robot_x, 0) facing +x; returns drive_center-frame points in scan order (as velocity_gate.on_scan)."""
    pts = []
    for i in range(500):
        a = -math.pi + i * 2.0 * math.pi / 500
        if abs(a) > 1.85:
            continue
        r = _ray(robot_x + laser_x, 0.0, a, boxes)
        if 0.05 < r < 12.0:
            pts.append((laser_x + r * math.cos(a), r * math.sin(a)))
    return pts


# Rack A in the T2 run (old 1.8 x 3 m arena), relative to the 271.23 s goal stop (GT 2.115, -0.040, yaw 0): front posts 30 mm at 0.25 m
# pitch (post front face 0.335 m ahead of drive_center), tier-1 load boxes (bottom 0.07 m, scan plane 0.0775 m)
# 25 mm behind the post face, back posts and the wall behind the rack.
RACK_POSTS = [(0.335, 0.365, 0.01, 0.04), (0.335, 0.365, 0.26, 0.29), (0.335, 0.365, 0.51, 0.54),
              (0.535, 0.565, 0.01, 0.04), (0.535, 0.565, 0.26, 0.29), (0.57, 0.60, -1.0, 1.0)]
LOAD_BOXES = [(0.36, 0.51, 0.0625, 0.2375), (0.36, 0.51, 0.3125, 0.4875)]


class MiniRackStopNoFalseCrossing(unittest.TestCase):
    """R4. Mechanism: the tier-1 load box sits only 7.5 mm under the scan plane, so the chassis pitch of a hard stop
    drops it from a few scans. When it vanishes (or comes back), the greedy track association hands its track to the
    neighbouring rack post (0.137 m away, inside cross_assoc_gap 0.15) or the reverse; the track keeps its 0.4 s
    history, so the centroid jump reads as vy ~ -0.2..-0.35 m/s for the whole window -> HOLD [crossing] while still."""

    def drive_and_stop(self, gate, dropout):
        """Decelerate 0.20 -> 0 m/s toward Rack A, stop at gap ~0.15 m, then scans `dropout` lose the load boxes."""
        x, v, holds = -0.30, 0.20, []
        for k in range(60):
            boxes = RACK_POSTS + ([] if k in dropout else LOAD_BOXES)
            pts = [(px - x, py) for px, py in c1_scan(x, boxes, gate.p["laser_x"])]
            t = 0.1 * k
            gate.update_scan(pts, t, vw=(v, 0.0))
            gate.step(v, 0.0, t)
            if gate.crossing:
                holds.append((round(t, 1), gate.crossing_obs))
            x += v * 0.1
            v = max(0.0, v - 0.0067)
        return holds

    def test_static_rack_no_crossing(self):
        gate = GateLogic(**mini_params())
        self.assertEqual(self.drive_and_stop(gate, dropout=()), [])
        self.assertAlmostEqual(gate.gap, 0.15, delta=0.01)   # same stop as T2 (fwd_gap 0.15 m)
        self.assertEqual(gate.state, FREE)

    def test_load_box_dropout_after_stop_no_crossing(self):
        for dropout in (range(30, 36), range(0, 30), range(30, 60, 2)):
            with self.subTest(dropout=dropout):
                gate = GateLogic(**mini_params())
                self.assertEqual(self.drive_and_stop(gate, dropout=dropout), [])
                self.assertEqual(gate.state, FREE)

    def test_dropout_still_false_crossing_with_reshape_reset_off(self):
        """The mechanism itself (cross_reshape 0 = today's xstack logic): the swap does trigger a crossing."""
        gate = GateLogic(**mini_params(cross_reshape=0.0))
        holds = self.drive_and_stop(gate, dropout=range(30, 36))
        self.assertTrue(holds)
        self.assertTrue(all(abs(obs[2]) >= gate.p["cross_v_min"] for _, obs in holds))

    def test_reshape_reset_default_off(self):
        self.assertEqual(DEFAULTS["cross_reshape"], 0.0)

    def test_mini_walker_still_yields(self):
        """Mini dynamic obstacle (0.10 m box, 0.30 m/s) crossing 0.35 m ahead of the nose, robot stopped: HOLD in < 1.2 s."""
        p = mini_params()
        gate = GateLogic(**p)
        cx = p["nose_x"] + 0.35
        seen = None
        for k in range(20):
            y = 0.60 - 0.03 * k
            boxes = [(cx - 0.05, cx + 0.05, y - 0.05, y + 0.05), (1.50, 1.53, -2.0, 2.0)]
            gate.update_scan(c1_scan(0.0, boxes, p["laser_x"]), 0.1 * k, vw=(0.0, 0.0))
            gate.step(0.0, 0.0, 0.1 * k)
            if gate.crossing:
                seen = 0.1 * k
                break
        self.assertIsNotNone(seen)
        self.assertLessEqual(seen, 1.2)
        self.assertEqual(gate.reason, "crossing")


def polyline(*corners, step=0.025):
    """Corner points resampled every `step` m (navfn on the 0.025 m mini map / a TEB band)."""
    out = [corners[0]]
    for (ax, ay), (bx, by) in zip(corners[:-1], corners[1:]):
        n = max(1, int(round(math.hypot(bx - ax, by - ay) / step)))
        out += [(ax + (bx - ax) * i / n, ay + (by - ay) * i / n) for i in range(1, n + 1)]
    return out


def arc(cx, cy, r, a0, a1, n=24):
    return [(cx + r * math.cos(a0 + (a1 - a0) * i / n), cy + r * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]


# 1 m aisle, 90 deg left turn 0.6 m ahead; plan on the centreline. TEB cuts the corner as far as the inner wall corner
# (0.1, 0.5) allows: footprint half 0.115 + min_obstacle_dist 0.12 = 0.235 -> apex (0.266, 0.334), bulge 0.334 m.
TURN90_PLAN = polyline((0.0, 0.0), (0.6, 0.0), (0.6, 1.6))
TURN90_BAND = polyline((0.0, 0.0), (0.266, 0.334), (0.6, 1.0), (0.6, 1.6), step=0.06)
STRAIGHT_PLAN = polyline((0.0, 0.0), (2.0, 0.0))


class MiniBandMonitor(unittest.TestCase):
    """R7b. T2: 30 `teb reinit` in 300 s (16 bulge 0.27-0.51 m, 6 cusp, 8 override end), bulges right after each new
    goal and then every ~3.3 s (= cooldown + confirm): TEB re-optimises to the same corner-cutting band (viapoints off),
    the 0.25 m mini bulge flags it again, and every reinit stops the robot for 0.4-0.6 s."""

    def setUp(self):
        self.p = dict(DEFAULTS, **mini_params())

    def test_turn90_corner_cut_was_flagged_by_bulge_alone(self):
        """The mechanism: with today's logic (reinit_bulge_ratio 0) a normal 1 m aisle turn is a 'bad band'."""
        bad, why = band_health(TURN90_BAND, TURN90_PLAN, dict(self.p, reinit_bulge_ratio=0.0))
        self.assertTrue(bad)
        self.assertTrue(why.startswith("bulge 0.3"), why)

    def test_turn90_in_1m_aisle_is_good(self):
        self.assertEqual(band_health(TURN90_BAND, TURN90_PLAN, self.p), (False, ""))

    def test_turn90_through_gate_no_reinit(self):
        gate = GateLogic(**mini_params())
        for k in range(40):
            gate.band_update(TURN90_BAND, TURN90_PLAN, 0.1 * k)
            gate.step(0.2, 0.3, 0.1 * k, heading_err=0.3)
        self.assertEqual(gate.reinit_count, 0)

    def test_sideways_loop_mini_scale_triggers(self):
        """TestBandHealth's xstack sideways loop (0.70 m out) scaled by robot length 0.44 / 0.91."""
        band = polyline((0.0, 0.0), (0.24, 0.34), (0.48, 0.34), (0.72, 0.0), step=0.06)
        bad, why = band_health(band, STRAIGHT_PLAN, self.p)
        self.assertTrue(bad)
        self.assertTrue(why.startswith("bulge"), why)

    def test_full_loop_mini_scale_triggers(self):
        """Band loops once (r 0.17 m, 0.34 m out to the side) 0.2 m ahead, then rejoins the straight plan."""
        band = polyline((0.0, 0.0), (0.2, 0.0), step=0.06)[:-1] + arc(0.2, 0.17, 0.17, -math.pi / 2, 1.5 * math.pi) \
            + polyline((0.2, 0.0), (1.5, 0.0), step=0.06)[1:]
        bad, why = band_health(band, STRAIGHT_PLAN, self.p)
        self.assertTrue(bad)
        self.assertTrue(why.startswith("bulge 0.34"), why)

    def test_full_loop_through_gate_requests_reinit(self):
        band = polyline((0.0, 0.0), (0.2, 0.0), step=0.06)[:-1] + arc(0.2, 0.17, 0.17, -math.pi / 2, 1.5 * math.pi) \
            + polyline((0.2, 0.0), (1.5, 0.0), step=0.06)[1:]
        gate = GateLogic(**mini_params())
        for k in range(3):
            gate.band_update(band, STRAIGHT_PLAN, 0.1 * k)
        self.assertEqual(gate.reinit_count, 1)
        self.assertTrue(gate.reinit_reason.startswith("bulge"))

    def test_turn180_spins_first_and_detector_stays_quiet(self):
        """Goal behind the robot in a 1 m aisle: navfn plan goes straight back, TEB (no reversing) bands a U-turn
        (r 0.25 m). Spin-first turns in place (the detector is off while spinning); the band rebuild after the spin is
        the designed `override end` reinit, the detector itself must not fire."""
        p = mini_params()
        gate = GateLogic(**p)
        back = polyline((0.0, 0.0), (-1.5, 0.0))
        uturn = arc(0.0, 0.25, 0.25, -math.pi / 2, math.pi / 2) + polyline((0.0, 0.5), (-1.0, 0.5), step=0.06)[1:]
        t, yaw = 0.0, 0.0
        while t < 15.0:
            herr = math.atan2(math.sin(math.pi - yaw), math.cos(math.pi - yaw))
            # robot frame: the plan behind rotates with the robot; the stale U-turn band stays until the spin ends
            c, s = math.cos(yaw), math.sin(yaw)
            plan = [(c * x + s * y, -s * x + c * y) for x, y in back]
            gate.update_scan([], t)   # open aisle ahead: no scan returns in the shields
            gate.band_update(uturn if gate.spinning or t == 0.0 else plan[:40], plan, t)
            v, w = gate.step(0.0, 0.0, t, heading_err=herr)
            self.assertEqual(gate.state, FREE)
            yaw += w * 0.1
            t = round(t + 0.1, 1)
        self.assertLess(abs(math.pi - yaw), p.get("spin_exit", DEFAULTS["spin_exit"]) + 0.05)
        self.assertEqual(gate.reinit_count, 1)
        self.assertEqual(gate.reinit_reason, "override end")

    def test_xstack_band_defaults_unchanged(self):
        for key, value in (("reinit_bulge_ratio", 0.0), ("reinit_min_len", 0.80), ("reinit_min_glen", 0.30),
                           ("reinit_bulge", 0.50), ("reinit_ratio", 1.60)):
            self.assertEqual(DEFAULTS[key], value, key)


class MiniBandGlobalStretch(unittest.TestCase):
    """B2: live capture (reinit_capture.py, base2): 14 of 22 bulges were a constant ~0.50 m on STRAIGHT bands.
    velocity_gate fed the monitor glob[i:i + 120] poses; NavFn's mini poses are ~0.0125 m apart, so that is 1.49 m,
    while TEB's local plan is 2.0 m (max_global_plan_lookahead_dist): its last 0.5 m hung past the end of the stretch."""

    PLAN = [(0.0125 * k, 0.0) for k in range(320)]          # 4 m straight NavFn plan, live pose spacing
    BAND = polyline((0.0, 0.0), (1.98, 0.09), step=0.08)   # straight 2.0 m TEB band (captured shape)

    def setUp(self):
        self.p = dict(DEFAULTS, **mini_params())

    def test_120_poses_reproduce_the_constant_bulge(self):
        g = global_stretch(self.PLAN, 0, dict(self.p, band_global_len=0.0))
        self.assertEqual(len(g), 120)
        bad, why = band_health(self.BAND, g, self.p)
        self.assertTrue(bad)
        self.assertTrue(why.startswith("bulge 0.5"), why)

    def test_length_stretch_covers_the_band(self):
        g = global_stretch(self.PLAN, 0, self.p)
        self.assertGreaterEqual(path_remaining((0.0, 0.0, 0.0), g), self.p["band_global_len"] - 0.02)
        self.assertEqual(band_health(self.BAND, g, self.p), (False, ""))

    def test_stretch_starts_at_index_and_stops_at_plan_end(self):
        g = global_stretch(self.PLAN, 100, self.p)
        self.assertEqual(g[0], self.PLAN[100])
        self.assertEqual(global_stretch(self.PLAN, 300, self.p), self.PLAN[300:])

    def test_default_is_todays_120_poses(self):
        self.assertEqual(DEFAULTS["band_global_len"], 0.0)
        self.assertEqual(global_stretch(self.PLAN, 7, DEFAULTS), self.PLAN[7:127])
        self.assertGreaterEqual(mini_params()["band_global_len"], 2.0 + 0.5)   # > TEB lookahead + margin


if __name__ == "__main__":
    unittest.main()
