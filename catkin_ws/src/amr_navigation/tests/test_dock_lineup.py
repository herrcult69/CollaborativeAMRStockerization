#!/usr/bin/env python3
"""
Task dock-lineup: dock_reverse pre-align (fix 1), tilt clamp + inner gain after the entry check (fix 2).

The real PalletDockingController.dock_reverse runs against a kinematic unicycle (first-order w lag) through a fake
rospy: rate.sleep() advances the plant by dt, publish() sets the command. Dock line = +x axis through (0, 0), the
robot faces yaw 0 and reverses toward -x (forks behind it).
"""
import inspect
import math
import sys
import time
import types
import unittest
from pathlib import Path

import yaml

NAV = Path(__file__).resolve().parents[1]
for p in (NAV / "src",):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from amr_navigation import docking  # noqa: E402
from amr_navigation.docking import (DOCK_PATH_DEFAULTS, PalletDockingController, dock_path_params,  # noqa: E402
                                    pre_align_command, reverse_line_command)


def cfg(name):
    return yaml.safe_load((NAV / "config" / name).read_text())


class Plant:
    """Unicycle + fake rospy clock; records (t, x, y, yaw, phase) and the log lines."""

    def __init__(self, x, y, yaw_deg, dt=0.05, w_lag=0.1):
        self.x, self.y, self.yaw, self.w = x, y, math.radians(yaw_deg), 0.0
        self.t, self.dt, self.w_lag = 100.0, dt, w_lag
        self.cmd = (0.0, 0.0)
        self.trace, self.logs = [], []
        self.phase = "start"

    def publish(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)

    def step(self):
        v, wc = self.cmd
        self.w += (wc - self.w) * self.dt / self.w_lag
        self.x += v * math.cos(self.yaw) * self.dt
        self.y += v * math.sin(self.yaw) * self.dt
        self.yaw += self.w * self.dt
        self.t += self.dt
        self.trace.append((self.t, self.x, self.y, self.yaw, self.phase, v))
        self.ctl.sample = (self.x, self.y, self.yaw, time.monotonic(), self.t)

    def log(self, fmt, *a, **k):
        s = fmt % a if a else fmt
        self.logs.append((self.t, s))
        if "PRE-ALIGN" in s:
            self.phase = "reverse"
        elif "Entry check passed" in s:
            self.phase = "inner"
        elif "Entry check failed" in s:
            self.phase = "retry"

    def run(self, **kwargs):
        fake = types.SimpleNamespace(
            Rate=lambda hz: types.SimpleNamespace(sleep=self.step), is_shutdown=lambda: self.t > 400.0,
            get_time=lambda: self.t,
            Time=types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_sec=lambda: self.t)),
            loginfo=self.log, logwarn=self.log, logerr=self.log, loginfo_throttle=lambda *a, **k: None)
        real_rospy, real_time = docking.rospy, docking.time
        docking.rospy = fake
        docking.time = types.SimpleNamespace(monotonic=time.monotonic, sleep=lambda s: None)
        try:
            ctl = PalletDockingController.__new__(PalletDockingController)
            ctl.lock = docking.threading.Lock()
            ctl.receipt_timeout, ctl.clock_skew_tolerance = 1.5, 1.0
            ctl.default_dock_speed, ctl.default_tolerance = 0.05, 0.01
            ctl.pub = self
            self.ctl = ctl
            ctl.sample = (self.x, self.y, self.yaw, time.monotonic(), self.t)
            if kwargs.get("pre_align_tol", 0.0) <= 0.0:
                self.phase = "reverse"
            return ctl.dock_reverse(0.0, 0.0, dock_yaw=0.0, **kwargs)
        finally:
            docking.rospy, docking.time = real_rospy, real_time

    def tip_lat(self, row, fork_tip):
        return row[2] - fork_tip * math.sin(row[3])


def mini_kwargs(m, **over):
    """dock_reverse arguments as milestone2_mission passes them, from mission_mini.yaml."""
    k = dict(speed=m["dock_speed"], pos_tolerance=m["dock_pos_tolerance"], entry_lat_tol=m["entry_lat_tol"],
             entry_along=m["entry_along"], fork_tip=m["fork_tip"], k_lat=m["lat_gain"], retry_speed=m["undock_speed"],
             max_tilt_deg=m["dock_max_tilt"], k_lat_inner=m["lat_gain_inner"], pre_align_tol=m["pre_align_tol"],
             pre_align_yaw=m["pre_align_yaw"], pre_align_max=m["pre_align_max"])
    k.update(over)
    return k


OFF = dict(max_tilt_deg=10.0, k_lat_inner=-1.0, pre_align_tol=0.0)   # today's controller


class DefaultsOff(unittest.TestCase):
    def test_new_defaults_are_off(self):
        for k, v in dict(pre_align_tol=0.0, pre_align_yaw=2.0, pre_align_max=0.30, dock_max_tilt=10.0,
                         lat_gain_inner=-1.0).items():
            self.assertEqual(DOCK_PATH_DEFAULTS[k], v, k)
        sig = inspect.signature(PalletDockingController.dock_reverse).parameters
        self.assertEqual(sig["max_tilt_deg"].default, DOCK_PATH_DEFAULTS["dock_max_tilt"])
        self.assertEqual(sig["k_lat_inner"].default, DOCK_PATH_DEFAULTS["lat_gain_inner"])
        self.assertEqual(sig["pre_align_tol"].default, DOCK_PATH_DEFAULTS["pre_align_tol"])
        self.assertEqual(sig["pre_align_yaw"].default, DOCK_PATH_DEFAULTS["pre_align_yaw"])
        self.assertEqual(sig["pre_align_max"].default, DOCK_PATH_DEFAULTS["pre_align_max"])
        self.assertEqual(inspect.signature(reverse_line_command).parameters["max_tilt"].default, math.radians(10.0))
        self.assertEqual(dock_path_params(lambda name, default: default), DOCK_PATH_DEFAULTS)

    def test_defaults_command_today_law(self):
        """xstack params (no new args): every command equals reverse_line_command(k_lat) and no forward move."""
        for lat0, yaw0 in ((0.03, -4.0), (-0.01, 2.0)):
            p = Plant(0.6, lat0, yaw0)
            sent = []
            real = p.publish

            def publish(msg, p=p, real=real):
                x, y, yaw = p.x, p.y, p.yaw
                sent.append(((msg.linear.x, msg.angular.z), reverse_line_command(x, y, yaw, 0.0, 0.0, 0.0, 0.05,
                                                                                  k_lat=2.5)[:2]))
                real(msg)
            p.publish = publish
            p.run(entry_lat_tol=None, k_lat=2.5)
            moving = [s for s in sent if s[0] != (0.0, 0.0)]
            self.assertGreater(len(moving), 50)
            for got, want in moving:
                self.assertAlmostEqual(got[0], want[0], places=12)
                self.assertAlmostEqual(got[1], want[1], places=12)
                self.assertLess(got[0], 0.0)
            self.assertFalse(any("PRE-ALIGN" in s for _, s in p.logs))

    def test_pre_align_command_is_forward_and_turns_away_from_the_offset(self):
        v, w, e_lat, e_yaw = pre_align_command(0.3, 0.02, 0.0, 0.0, 0.0, 0.0, 0.05, 16.0)
        self.assertGreater(v, 0.0)
        self.assertLess(w, 0.0)          # left of the line, driving +x: turn right
        self.assertAlmostEqual(e_lat, 0.02)


class MiniLineup(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = cfg("mission_mini.yaml")

    def station_case(self, lat0, yaw0, **over):
        m = self.m
        p = Plant(m["standoff"], lat0, yaw0)
        ok = p.run(**mini_kwargs(m, **over))
        return p, ok

    def test_far_start_passes_the_entry_check_first_time(self):
        """30 mm / -4 deg off at the reverse start (diag station worst case): pre-align, then the entry check
        passes on the first attempt and the heading stays within 3 deg during the reverse."""
        tol = self.m["pre_align_tol"]
        for lat0, yaw0 in ((0.030, -4.0), (-0.030, 4.0), (0.017, 0.0), (0.0, 3.0), (tol - 1e-4, 1.9),
                           (-(tol - 1e-4), -1.9)):
            p, ok = self.station_case(lat0, yaw0)
            self.assertTrue(ok, (lat0, yaw0))
            self.assertFalse(any("Entry check failed" in s for _, s in p.logs), (lat0, yaw0, p.logs))
            if abs(lat0) > tol or abs(yaw0) > self.m["pre_align_yaw"]:
                self.assertTrue(any("PRE-ALIGN" in s for _, s in p.logs))
            rev = [r for r in p.trace if r[4] in ("reverse", "inner") and r[5] < 0.0]
            yaw_max = max(abs(math.degrees(r[3])) for r in rev)
            self.assertLess(yaw_max, 3.0, (lat0, yaw0))
            fwd = [r for r in p.trace if r[4] == "start"] or p.trace[:1]
            self.assertLessEqual(math.hypot(fwd[-1][1] - p.trace[0][1], fwd[-1][2] - p.trace[0][2]),
                                 self.m["pre_align_max"] + 0.01)

    def test_today_fails_the_far_start(self):
        """Documents the problem: today's controller (lat_gain 16, tilt 10, no pre-align) swings > 3 deg."""
        p, ok = self.station_case(0.030, -4.0, **OFF)
        rev = [r for r in p.trace if r[5] < 0.0]
        self.assertGreater(max(abs(math.degrees(r[3])) for r in rev), 3.0)

    def test_small_start_skips_pre_align(self):
        p, ok = self.station_case(0.002, 0.5)
        self.assertTrue(ok)
        self.assertFalse(any("PRE-ALIGN" in s for _, s in p.logs))

    def inner_case(self, **over):
        """Start just before the entry check, drive_center +3.9 mm, heading +0.5 deg (tips +1.6 mm): the
        check passes, then the tips must stay in the 5 mm pocket clearance to the stop."""
        m = self.m
        p = Plant(m["entry_along"] + 0.005, 0.0039, 0.5)
        ok = p.run(**mini_kwargs(m, **over))
        inner = [r for r in p.trace if r[4] == "inner"]
        return ok, inner, max(abs(p.tip_lat(r, m["fork_tip"])) for r in inner)

    def test_inner_gain_keeps_the_tips_in_the_pocket(self):
        ok, inner, worst = self.inner_case()
        self.assertTrue(ok)
        self.assertGreater(len(inner), 20)
        self.assertLessEqual(worst, 0.005)
        ok, inner, today = self.inner_case(k_lat_inner=-1.0, max_tilt_deg=10.0)
        self.assertGreater(today, 0.005)

    def test_mini_values(self):
        m = self.m
        self.assertEqual(m["pre_align_tol"], 0.010)       # task dock-backonly R2 (was 0.004)
        self.assertEqual(m["dock_max_tilt"], 5.0)
        self.assertGreater(m["lat_gain_inner"], 0.0)
        self.assertLess(m["lat_gain_inner"], m["lat_gain"])
        self.assertLessEqual(m["pre_align_max"], 0.30)


class PreAlignFreeSpace(unittest.TestCase):
    """The forward pre-align from every mini stage pose (rack and station) stays clear of every arena solid."""

    @staticmethod
    def free_forward(geo, x, y, yaw, front=0.185, back=-0.28, half=0.125, step=0.01, limit=1.0):
        c, s = math.cos(yaw), math.sin(yaw)
        solids = [b["box"] for k in ("walls", "racks", "boxes", "pallets") for b in (geo.get(k) or [])]
        st = geo.get("station")
        solids += [b["box"] for b in (st if isinstance(st, list) else [st] if st else [])]
        pts = []
        for b in solids:
            nx, ny = max(2, int((b[1] - b[0]) / 0.01) + 1), max(2, int((b[3] - b[2]) / 0.01) + 1)
            pts += [(b[0] + (b[1] - b[0]) * i / (nx - 1), b[2] + (b[3] - b[2]) * j / (ny - 1))
                    for i in range(nx) for j in range(ny)]
        local = [((px - x) * c + (py - y) * s, -(px - x) * s + (py - y) * c) for px, py in pts]
        beside = [lx for lx, ly in local if abs(ly) <= half and lx >= back]
        start_hit = [lx for lx in beside if lx <= front]
        if start_hit:
            return 0.0
        ahead = [lx - front for lx in beside]
        return min(min(ahead), limit) if ahead else limit

    def test_free_space_in_front_of_the_stage_poses(self):
        m = cfg("mission_mini.yaml")
        geo = cfg("arena_mini_geometry.yaml")
        loc = cfg("locations_mini_arena.yaml")
        for group, offset, standoff in (("packages", m["pallet_dock_offset"], m["rack_standoff"]),
                                        ("stations", m["station_dock_offset"], m["standoff"])):
            for name, e in loc[group].items():
                yaw = math.radians(e["yaw"])
                d = offset + standoff
                sx, sy = e["x"] + d * math.cos(yaw), e["y"] + d * math.sin(yaw)
                free = self.free_forward(geo, sx, sy, yaw)
                self.assertGreaterEqual(free, m["pre_align_max"], (name, round(free, 3)))


def bounded_kwargs(m, **over):
    """mini_kwargs plus task dock-bounded: forward_limit = standoff + approach (station), pre_align_speed."""
    k = mini_kwargs(m, forward_limit=docking.pre_stage_limit(m["standoff"], m["approach"], m["bound_pre_stage"]),
                    pre_align_speed=m["pre_align_speed"])
    k.update(over)
    return k


class DockBounded(unittest.TestCase):
    """Task dock-bounded: no forward move inside dock_reverse passes the pre-stage point."""

    @classmethod
    def setUpClass(cls):
        cls.m = cfg("mission_mini.yaml")
        cls.limit = docking.pre_stage_limit(cls.m["standoff"], cls.m["approach"], cls.m["bound_pre_stage"])

    def case(self, along0, lat0, yaw0, **over):
        p = Plant(along0, lat0, yaw0)
        ok = p.run(**bounded_kwargs(self.m, **over))
        return p, ok, max(r[1] for r in p.trace)

    def assert_bounded(self, p, max_along, what):
        """Along the line = x. Every forward step stops at limit - margin; one 20 Hz step of overshoot allowed."""
        fwd = [r[1] for r in p.trace if r[5] > 0.0]
        self.assertTrue(fwd, what)
        self.assertLessEqual(max_along, self.limit, (what, max_along))
        self.assertLessEqual(max(fwd), self.limit - docking.FORWARD_LIMIT_MARGIN + 0.08 * 0.05 + 1e-9, what)

    def test_limit_is_never_passed(self):
        """43 mm / -2.3 deg (lineup t2r2), start 0.05 m from the limit, and forced entry failures (all retries)."""
        for along0, lat0, yaw0, over, what in (
                (self.m["standoff"], 0.043, -2.3, {}, "t2r2 start"),
                (self.limit - 0.05, 0.030, -2.0, {}, "0.05 m from the limit"),
                (self.m["standoff"], 0.043, -2.3, dict(entry_lat_tol=-1.0), "forced entry failures"),
                (self.limit - 0.05, 0.030, -2.0, dict(entry_lat_tol=-1.0), "forced failures near the limit")):
            p, ok, max_along = self.case(along0, lat0, yaw0, **over)
            self.assert_bounded(p, max_along, what)
            if "forced" in what:
                self.assertFalse(ok, what)
                self.assertEqual(sum("RETRY PULL-OUT" in s for _, s in p.logs), self.m.get("retries", 2), what)
            else:
                self.assertTrue(ok, (what, p.logs[-1]))

    def test_t2r2_start_lines_up_first_time(self):
        p, ok, _ = self.case(self.m["standoff"], 0.043, -2.3)
        self.assertTrue(ok)
        self.assertFalse(any("Entry check failed" in s for _, s in p.logs), p.logs)

    def test_near_the_limit_with_a_big_offset(self):
        """No room to line up: stops at the limit still off, then the reverse / retries correct it or it fails
        cleanly - no exception, never past the limit."""
        p, ok, max_along = self.case(self.limit - 0.03, 0.040, -3.0)
        self.assertTrue(any("FORWARD LIMIT reached" in s for _, s in p.logs), p.logs)
        self.assert_bounded(p, max_along, "big offset near the limit")
        self.assertIn(ok, (True, False))
        self.assertTrue(any("PALLET DOCK COMPLETE" in s or "Entry check failed" in s for _, s in p.logs))

    def test_start_past_the_limit_does_not_move_forward(self):
        p, ok, max_along = self.case(self.limit - 0.01, 0.030, -2.0)
        self.assertTrue(any("FORWARD LIMIT reached" in s for _, s in p.logs))
        self.assertLessEqual(max_along, self.limit - 0.01 + 1e-9)

    def test_pre_align_speed(self):
        p, ok, _ = self.case(self.m["standoff"], 0.043, -2.3)
        fwd = {round(r[5], 6) for r in p.trace if r[5] > 0.0}
        self.assertEqual(fwd, {self.m["pre_align_speed"]})
        self.assertTrue(all(r[5] >= -self.m["dock_speed"] - 1e-9 for r in p.trace))   # reverse speed unchanged

    def test_limit_off_is_today(self):
        """forward_limit 0 / pre_align_speed None (xstack, legacy) give the same trace as before the task."""
        runs = []
        for over in (dict(), dict(forward_limit=0.0, pre_align_speed=None), dict(pre_align_speed=-1.0)):
            p = Plant(self.m["standoff"], 0.043, -2.3)
            ok = p.run(**mini_kwargs(self.m, entry_lat_tol=-1.0, **over))
            runs.append(([r[1:4] for r in p.trace], ok, [s for _, s in p.logs]))
        self.assertEqual(runs[0], runs[1])
        self.assertEqual(runs[0], runs[2])
        self.assertTrue(any("Retry Pull-out" in s for s in runs[0][2]))        # undock() pull-out, as today
        self.assertFalse(any("RETRY PULL-OUT" in s or "FORWARD LIMIT" in s for s in runs[0][2]))
        sig = inspect.signature(PalletDockingController.dock_reverse).parameters
        self.assertEqual(sig["forward_limit"].default, 0.0)
        self.assertIsNone(sig["pre_align_speed"].default)
        self.assertEqual(docking.pre_stage_limit(1.2, 0.6, DOCK_PATH_DEFAULTS["bound_pre_stage"]), 0.0)

    def test_mission_limit_is_the_pre_stage(self):
        """forward_limit comes from the same standoff + approach that build pre_rack / pre_station."""
        m = self.m
        for standoff in (m["rack_standoff"], m["standoff"]):
            yaw = 37.0
            sx, sy = standoff * math.cos(math.radians(yaw)), standoff * math.sin(math.radians(yaw))
            pre = docking.compute_prestage_pose(sx, sy, yaw, m["approach"])
            self.assertAlmostEqual(math.hypot(pre[0], pre[1]), docking.pre_stage_limit(standoff, m["approach"], 1.0))
        src = (NAV / "scripts" / "milestone2_mission.py").read_text()
        self.assertIn('pre_rack = compute_prestage_pose(stage_rack_x, stage_rack_y, dock_yaw, approach)', src)
        self.assertIn('pre_station = compute_prestage_pose(stage_station_x, stage_station_y, station_yaw, approach)',
                      src)
        self.assertIn('forward_limit=pre_stage_limit(rack_standoff, approach, dp["bound_pre_stage"])', src)
        self.assertIn('forward_limit=pre_stage_limit(standoff, approach, dp["bound_pre_stage"])', src)
        self.assertEqual(src.count('pre_align_speed=dp["pre_align_speed"]'), 2)
        tdr = (NAV / "scripts" / "test_dock_reverse.py").read_text()
        self.assertIn('forward_limit=pre_stage_limit(standoff, approach, dp["bound_pre_stage"])', tdr)
        self.assertEqual((m["bound_pre_stage"], m["pre_align_speed"]), (1.0, 0.05))


class DockBackonly(unittest.TestCase):
    """Task dock-backonly: forward only when needed, only as far as needed (R1-R5)."""

    @classmethod
    def setUpClass(cls):
        cls.m = cfg("mission_mini.yaml")
        cls.src = (NAV / "scripts" / "milestone2_mission.py").read_text()

    def kw(self, **over):
        m = self.m
        k = bounded_kwargs(m, pre_align_stop=m["pre_align_stop"], pre_align_need=m["pre_align_need"] > 0.0,
                           retry_runway=m["retry_runway"])
        k.update(over)
        return k

    def run_case(self, along0, lat0, yaw0, **over):
        p = Plant(along0, lat0, yaw0)
        ok = p.run(**self.kw(**over))
        fwd = sum(r[5] * p.dt for r in p.trace if r[5] > 0.0)
        return p, ok, fwd

    def test_defaults_are_today(self):
        for k in ("pre_align_stop", "pre_align_need", "undock_dist", "retry_runway"):
            self.assertIn(k, DOCK_PATH_DEFAULTS)
        self.assertEqual((DOCK_PATH_DEFAULTS["pre_align_stop"], DOCK_PATH_DEFAULTS["pre_align_need"],
                          DOCK_PATH_DEFAULTS["undock_dist"], DOCK_PATH_DEFAULTS["retry_runway"]), (-1.0, 0.0, 0.0, 0.0))
        sig = inspect.signature(PalletDockingController.dock_reverse).parameters
        self.assertEqual((sig["pre_align_stop"].default, sig["pre_align_need"].default, sig["retry_runway"].default),
                         (-1.0, False, 0.0))
        for want in ('rospy.get_param("~turn_yaw_tol", 0.0)', 'rospy.get_param("~station_online_drive", True)',
                     'rospy.get_param("~lift_during_turn", False)', 'if dp["undock_dist"] <= 0.0:'):
            self.assertIn(want, self.src)

    def test_mini_values(self):
        m = self.m
        self.assertEqual((m["turn_yaw_tol"], m["pre_align_tol"], m["pre_align_stop"], m["pre_align_need"]),
                         (1.0, 0.010, 0.004, 1.0))
        self.assertEqual((m["station_online_drive"], m["lift_during_turn"], m["undock_dist"], m["retry_runway"]),
                         (False, True, 0.24, 0.20))

    def test_small_offset_reverses_without_pre_align(self):
        """R1 + R2: after a 1 deg turn and up to pre_align_tol lateral (the rack's ~10 mm AMCL offset), no forward
        move at all; the entry check passes first time and the tips stay inside the 5 mm pocket clearance."""
        tol = self.m["pre_align_tol"]
        for lat0, yaw0 in ((tol, 1.0), (-tol, -1.0), (tol, -1.0), (0.006, 0.0)):
            p, ok, fwd = self.run_case(self.m["standoff"], lat0, yaw0)
            self.assertTrue(ok, (lat0, yaw0, p.logs[-1]))
            self.assertFalse(any("PRE-ALIGN" in s for _, s in p.logs), (lat0, yaw0))
            self.assertFalse(any("Entry check failed" in s for _, s in p.logs), (lat0, yaw0))
            self.assertEqual(fwd, 0.0)
            inner = [r for r in p.trace if r[4] == "inner"]
            self.assertLessEqual(max(abs(p.tip_lat(r, self.m["fork_tip"])) for r in inner), 0.005, (lat0, yaw0))

    def test_big_offset_pre_aligns_only_as_far_as_needed(self):
        """R2: 20 / 28 mm starts pre-align, forward travel <= |lateral| / tan(10 deg) + 0.03 m."""
        for lat0, yaw0 in ((0.020, 0.5), (-0.028, -1.0)):
            p, ok, fwd = self.run_case(self.m["standoff"], lat0, yaw0)
            self.assertTrue(ok, (lat0, p.logs[-1]))
            self.assertTrue(any("PRE-ALIGN" in s for _, s in p.logs))
            need = abs(lat0) / math.tan(docking.PRE_ALIGN_TILT) + docking.PRE_ALIGN_NEED_MARGIN
            self.assertLessEqual(fwd, need + 0.05 * 0.05 + 1e-9, (lat0, fwd, need))
            # today (no cap, stop at tol / 2): further
            p2, ok2, fwd2 = self.run_case(self.m["standoff"], lat0, yaw0, pre_align_need=False, pre_align_stop=-1.0,
                                          pre_align_tol=0.004)
            self.assertGreater(fwd2, fwd, lat0)

    def test_retry_pull_out_stops_at_the_runway(self):
        """R5: forced entry failures from a start at along 0.60: each pull-out ends near entry_along + runway,
        not back at 0.60 (today)."""
        m = self.m
        want = m["entry_along"] + m["retry_runway"]
        for runway, limit_along in ((m["retry_runway"], want), (0.0, 0.60)):
            p, ok, _ = self.run_case(0.60, 0.0, 0.0, entry_lat_tol=-1.0, retry_runway=runway)
            self.assertFalse(ok)
            outs = [t for t, s in p.logs if "RETRY PULL-OUT" in s]
            self.assertEqual(len(outs), 2)
            after = [r for r in p.trace if r[0] > p.logs[[s for _, s in p.logs].index(
                next(s for _, s in p.logs if "Entry check failed" in s))][0]]
            fwd_max = max(r[1] for r in after if r[5] > 0.0)
            self.assertLessEqual(fwd_max, limit_along + 0.01, runway)
            self.assertGreaterEqual(fwd_max, limit_along - 0.01, runway)


class StationLineup(unittest.TestCase):
    """Task station-lineup P1: the station dock gets its own pre_align_tol / entry_lat_tol; the rack keeps the shared."""

    @classmethod
    def setUpClass(cls):
        cls.m = cfg("mission_mini.yaml")
        cls.src = (NAV / "scripts" / "milestone2_mission.py").read_text()

    def station_kw(self, **over):
        m = self.m
        k = bounded_kwargs(m, pre_align_stop=m["pre_align_stop"], pre_align_need=m["pre_align_need"] > 0.0,
                           retry_runway=m["retry_runway"], pre_align_tol=m["station_pre_align_tol"],
                           entry_lat_tol=m["station_entry_lat_tol"])
        k.update(over)
        return k

    def test_defaults_are_today(self):
        self.assertEqual((DOCK_PATH_DEFAULTS["station_pre_align_tol"], DOCK_PATH_DEFAULTS["station_entry_lat_tol"]),
                         (-1.0, -1.0))
        import importlib.util
        spec = importlib.util.spec_from_file_location("m2", str(NAV / "scripts" / "milestone2_mission.py"))
        m2 = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(m2)
        dp = dict(DOCK_PATH_DEFAULTS, pre_align_tol=0.01, entry_lat_tol=0.004)
        self.assertEqual(m2.station_or_shared(dp, "pre_align_tol"), 0.01)
        self.assertEqual(m2.station_or_shared(dp, "entry_lat_tol"), 0.004)
        dp.update(station_pre_align_tol=0.04, station_entry_lat_tol=0.0)
        self.assertEqual(m2.station_or_shared(dp, "pre_align_tol"), 0.04)
        self.assertEqual(m2.station_or_shared(dp, "entry_lat_tol"), 0.0)

    def test_mini_values(self):
        self.assertEqual((self.m["station_pre_align_tol"], self.m["station_entry_lat_tol"]), (0.040, 0.030))
        self.assertEqual((self.m["pre_align_tol"], self.m["entry_lat_tol"]), (0.010, 0.004))   # rack: unchanged

    def test_station_call_uses_station_values_rack_the_shared(self):
        calls = self.src.split("dock.dock_reverse(")[1:]
        self.assertEqual(len(calls), 2)
        rack_call, station_call = (c[:c.index("label=")] for c in calls)
        self.assertIn('pre_align_tol=dp["pre_align_tol"]', rack_call)
        self.assertIn('entry_lat_tol=dp["entry_lat_tol"]', rack_call)
        self.assertNotIn("station_or_shared", rack_call)
        self.assertIn('pre_align_tol=station_or_shared(dp, "pre_align_tol")', station_call)
        self.assertIn('entry_lat_tol=station_or_shared(dp, "entry_lat_tol") if use_station_detection else None',
                      station_call)

    def test_station_40mm_off_reverses_without_pre_align(self):
        """Station start up to 40 mm (AMCL offset) off, 1.5 deg: no forward move, entry check passes first time,
        docked <= 20 mm off the line (station room +-50 mm)."""
        for lat0, yaw0 in ((0.040, 1.5), (0.040, -1.5), (-0.040, 0.0), (-0.035, -1.0), (0.025, 0.5)):
            p = Plant(self.m["standoff"], lat0, yaw0)
            ok = p.run(**self.station_kw())
            self.assertTrue(ok, (lat0, p.logs[-1]))
            self.assertFalse(any("PRE-ALIGN" in s for _, s in p.logs), lat0)
            self.assertFalse(any("Entry check failed" in s for _, s in p.logs), lat0)
            self.assertFalse([r for r in p.trace if r[5] > 0.0], lat0)
            entry = [r for r in p.trace if r[1] <= self.m["entry_along"]][0]
            self.assertLessEqual(abs(entry[2]), self.m["station_entry_lat_tol"], (lat0, entry[2]))
            self.assertLessEqual(abs(p.y), 0.020, (lat0, p.y))


if __name__ == "__main__":
    unittest.main()
