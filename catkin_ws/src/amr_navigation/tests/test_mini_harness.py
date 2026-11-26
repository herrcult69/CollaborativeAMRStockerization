#!/usr/bin/env python3
"""Mini follow-ups (brief #2): dock-path params, use_sim_time arg, mini gmapping, dock test launches,
spawn-frame placeholder map, sim harness helpers. Loads configuration only; starts no nodes."""
import inspect
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path

import roslaunch
import rospkg
import yaml

NAV = Path(rospkg.RosPack().get_path("amr_navigation"))
for p in (NAV / "src", NAV / "tools" / "mini_sim"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from amr_navigation.docking import (DOCK_PATH_DEFAULTS, PalletDockingController, dock_path_params,  # noqa: E402
                                    reverse_line_command)
import make_placeholder_map  # noqa: E402
import dock_trial  # noqa: E402
import gt_json  # noqa: E402


def load(filename, profile=None, extra=()):
    config = roslaunch.ROSLaunchConfig()
    args = ([] if profile is None else ["robot_profile:=" + profile]) + list(extra)
    roslaunch.xmlloader.XmlLoader().load(str(NAV / "launch" / filename), config, argv=args, verbose=False)
    return config.params


def cfg(name):
    return yaml.safe_load((NAV / "config" / name).read_text())


class DockPathParams(unittest.TestCase):
    def test_defaults_are_the_old_hardcoded_values(self):
        self.assertEqual(DOCK_PATH_DEFAULTS, dict(
            dock_pos_tolerance=0.04, entry_lat_tol=0.008, entry_along=0.50, fork_tip=0.54, undock_speed=0.10,
            undock_tolerance=0.05, stage_tolerance=0.05, entry_lift_speed=0.06, fine_lift_speed=0.04,
            handover_radius=0.50, lat_gain=2.5))
        sig = inspect.signature(PalletDockingController.dock_reverse).parameters
        self.assertEqual(sig["entry_along"].default, DOCK_PATH_DEFAULTS["entry_along"])
        self.assertEqual(sig["fork_tip"].default, DOCK_PATH_DEFAULTS["fork_tip"])
        self.assertEqual(sig["k_lat"].default, DOCK_PATH_DEFAULTS["lat_gain"])
        self.assertEqual(inspect.signature(reverse_line_command).parameters["k_lat"].default, 2.5)
        self.assertEqual(dock_path_params(lambda name, default: default), DOCK_PATH_DEFAULTS)

    def test_retry_pull_out_uses_the_retry_speed(self):
        """dock_reverse's pull-out before a retry used undock()'s hardcoded 0.10 m/s; it now takes retry_speed
        (default 0.10, so xstack is unchanged; the mission passes the dock-path undock_speed, mini 0.05)."""
        import time
        import types
        from amr_navigation import docking
        self.assertEqual(inspect.signature(PalletDockingController.dock_reverse).parameters["retry_speed"].default,
                         DOCK_PATH_DEFAULTS["undock_speed"])
        stamp = 100.0
        fake = types.SimpleNamespace(
            Rate=lambda hz: types.SimpleNamespace(sleep=lambda: None), is_shutdown=lambda: False,
            get_time=lambda: stamp, Time=types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_sec=lambda: stamp)),
            loginfo=lambda *a, **k: None, logwarn=lambda *a, **k: None, logerr=lambda *a, **k: None,
            loginfo_throttle=lambda *a, **k: None)
        real = docking.rospy
        docking.rospy = fake
        try:
            for kwargs, expected in [(dict(), 0.10), (dict(retry_speed=0.05), 0.05)]:
                ctl = PalletDockingController.__new__(PalletDockingController)
                ctl.lock = docking.threading.Lock()
                ctl.receipt_timeout, ctl.clock_skew_tolerance = 1.5, 1.0
                ctl.default_dock_speed, ctl.default_tolerance = 0.05, 0.01
                ctl.pub = types.SimpleNamespace(publish=lambda msg: None)
                # 0.3 m in front of the stop on the dock line (yaw 0), 50 mm to the side: the entry check fails
                ctl.sample = (0.3, 0.05, 0.0, time.monotonic(), stamp)
                calls = []
                ctl.undock = lambda *a, **k: calls.append(k) or False
                ok = ctl.dock_reverse(0.0, 0.0, dock_yaw=0.0, entry_lat_tol=0.004, entry_along=0.5, **kwargs)
                self.assertFalse(ok)
                self.assertEqual(len(calls), 1)
                self.assertEqual(calls[0]["speed"], expected)
        finally:
            docking.rospy = real

    @staticmethod
    def simulate_reverse(lat0, yaw0_deg, k_lat, run, v=0.05, dt=0.05, w_lag=0.1):
        """Kinematic unicycle reversing along +x (line yaw 0, target behind) with reverse_line_command; the
        commanded w reaches the robot through a first-order lag w_lag (s). Returns (e_lat, e_yaw) after `run` m."""
        x, y, yaw, w = 0.0, lat0, math.radians(yaw0_deg), 0.0
        start = x
        while start - x < run:
            vc, wc, _, _, _ = reverse_line_command(x, y, yaw, -10.0, 0.0, 0.0, v, k_lat=k_lat)
            w += (wc - w) * dt / w_lag
            x += vc * math.cos(yaw) * dt
            y += vc * math.sin(yaw) * dt
            yaw += w * dt
        return y, yaw

    def test_mini_lat_gain_corrects_the_offsets_before_the_entry_check(self):
        """Test 5 / 6: with k_lat 2.5, 10-15 mm starts were still > 4 mm off when the entry check ran 0.20 m later."""
        m = cfg("mission_mini.yaml")
        run = m["standoff"] - m["entry_along"]
        for lat0 in (0.010, -0.015):
            weak = abs(self.simulate_reverse(lat0, 0.0, 2.5, run)[0])
            e_lat, e_yaw = self.simulate_reverse(lat0, 0.0, m["lat_gain"], run)
            tip = abs(e_lat - m["fork_tip"] * math.sin(e_yaw))
            self.assertGreater(weak, m["entry_lat_tol"], lat0)
            self.assertLess(max(abs(e_lat), tip), m["entry_lat_tol"], lat0)
        # no overshoot / oscillation over a full approach with the mini gain
        lats = []
        y = 0.015
        for _ in range(9):
            y, yaw = self.simulate_reverse(y, 0.0 if not lats else math.degrees(yaw), m["lat_gain"], 0.05)
            lats.append(y)
        self.assertTrue(all(v > -0.001 for v in lats), lats)

    def test_mini_values(self):
        m = cfg("mission_mini.yaml")
        self.assertLessEqual(set(DOCK_PATH_DEFAULTS), set(m))
        self.assertLess(m["entry_lat_tol"], 0.005)          # 5 mm fork-to-pocket clearance per side
        self.assertEqual(m["fork_tip"], 0.268)              # xstack_mini.urdf: tips at drive_center -0.268
        # entry check before the tips reach the pocket (tips + pallet half depth - dock offset)
        self.assertGreater(m["entry_along"], m["fork_tip"] + 0.0875 - m["pallet_dock_offset"])
        self.assertLess(m["entry_along"], m["standoff"])
        self.assertEqual((m["lift_min"], m["lift_max"]), (0.0, 0.17))
        # Unity finding 1: the pallet starts to rise at q = base + 0.015; pick = entry + pick_rise must lift it
        # ~10 mm (tier 1 q 0.045, tier 2 q 0.153) and stay inside the travel
        for base in (0.020, 0.128):
            q = base - m["entry_below_base"] + m["pick_rise"]
            self.assertAlmostEqual(q - (base + 0.015), 0.010)
            self.assertLessEqual(q, m["lift_max"])

    def test_dock_offsets_keep_the_carriage_out(self):
        m = cfg("mission_mini.yaml")
        carriage, mast, tip = 0.0805, 0.060, m["fork_tip"]     # behind drive_center (xstack_mini.urdf)
        half_pallet, rack_face = 0.0875, 0.10                    # rack posts / tier-2 shelf: 0.10 ahead of centre
        o = m["pallet_dock_offset"]
        self.assertGreater(o - carriage, rack_face)              # carriage outside the rack
        self.assertGreater(tip - o, half_pallet - 0.02)          # forks at least 155 mm into the 175 mm pallet...
        self.assertLess(tip - o, half_pallet)                    # ...tips not past its back
        self.assertGreater(m["entry_along"], tip + half_pallet - o)
        s = m["station_dock_offset"]                             # station 0.20 deep: faces +-0.10 from its centre
        self.assertGreater(s - carriage, 0.10)                   # carriage outside the station
        self.assertGreater(s - mast, 0.10)
        self.assertGreater(s - tip, -0.10)                       # tips not past the station back
        carried = s - o                                          # pallet centre vs station centre after the deposit
        self.assertLessEqual(abs(carried) + half_pallet, 0.10)   # whole pallet on the station top
        for key in ("transit_lift_height", "deposit_lift_height"):
            self.assertLessEqual(m[key], m["lift_max"])
        for key in ("entry_lift_speed", "fine_lift_speed", "lift_speed"):
            self.assertLessEqual(m[key], 0.02)               # lead screw ~20 mm/s

    def test_mission_params_reach_the_mission_node_only_for_mini(self):
        extra = ("launch_mission:=true",)
        mini = load("warehouse_autonav.launch", "mini", extra)
        self.assertEqual(mini["/milestone2_mission/lift_max"].value, 0.17)
        self.assertEqual(mini["/milestone2_mission/entry_lat_tol"].value, 0.004)
        self.assertEqual(mini["/milestone2_mission/max_angular"].value, 0.3)
        self.assertEqual(mini["/milestone2_mission/angular_accel"].value, 0.5)
        self.assertIs(mini["/milestone2_mission/turn_match"].value, True)
        x = load("warehouse_autonav.launch", "xstack", extra)
        for key in list(DOCK_PATH_DEFAULTS) + ["lift_max", "lift_min", "max_angular", "min_angular", "angular_accel",
                                                    "turn_match"]:
            self.assertNotIn("/milestone2_mission/" + key, x)


class LaunchArgs(unittest.TestCase):
    def test_use_sim_time_arg(self):
        for f in ("warehouse_localization.launch", "warehouse_navigation.launch", "warehouse_mapping.launch",
                  "warehouse_autonav.launch"):
            with self.subTest(launch=f):
                self.assertIs(load(f, "xstack")["/use_sim_time"].value, True)
                self.assertIs(load(f, "mini", ("use_sim_time:=false",))["/use_sim_time"].value, False)
        self.assertIs(load("mini_bringup.launch", None, ("sim:=false",))["/use_sim_time"].value, False)

    def test_amcl_mini_model_only_for_mini(self):
        x, mini = load("warehouse_localization.launch", "xstack"), load("warehouse_localization.launch", "mini")
        for key, xv, mv in [("odom_model_type", "diff", "diff-corrected"), ("laser_max_beams", 60, 90),
                            ("update_min_d", 0.1, 0.05), ("update_min_a", 0.1, 0.1)]:
            self.assertEqual(x["/amcl/" + key].value, xv, key)
            self.assertEqual(mini["/amcl/" + key].value, mv, key)
        for key, value in cfg("amcl_mini.yaml").items():
            self.assertEqual(mini["/amcl/" + key].value, value, key)
            self.assertNotIn("/amcl/" + key, x)

    def test_teb_keeps_out_of_the_gate_hold_zone(self):
        teb, gate = cfg("teb_mini.yaml"), cfg("gate_mini.yaml")
        self.assertGreater(teb["min_obstacle_dist"], max(gate["d_inner"], gate["d_hold_static"]))

    def test_gmapping_mini_overrides(self):
        mini, x = load("warehouse_mapping.launch", "mini"), load("warehouse_mapping.launch", "xstack")
        for key, m, xv in [("maxRange", 12.0, 10.01), ("maxUrange", 8.0, 9.8), ("delta", 0.025, 0.05),
                           ("linearUpdate", 0.05, 0.2), ("angularUpdate", 0.05, 0.1), ("xmin", -5.0, -20.0),
                           ("ymax", 5.0, 20.0)]:
            self.assertEqual(mini["/slam_gmapping/" + key].value, m, key)
            self.assertEqual(x["/slam_gmapping/" + key].value, xv, key)

    def test_dock_test_launches_take_the_mini_profile(self):
        for f, node in [("test_dock_reverse.launch", "test_dock_reverse"),
                        ("test_undock_reverse.launch", "test_undock_reverse"), ("docking.launch", "docking_node")]:
            with self.subTest(launch=f):
                mini, x = load(f, "mini"), load(f, "xstack")
                self.assertEqual(mini["/%s/dock_speed" % node].value, 0.05)     # mission_mini.yaml wins
                self.assertEqual(x["/%s/dock_speed" % node].value, 0.12)
                self.assertNotIn("/%s/entry_lat_tol" % node, x)
        mini = load("test_dock_reverse.launch", "mini", ("skip_staging:=true", "stop_after_insert:=true"))
        self.assertIn("/test_dock_reverse/packages/package_3/x", mini)        # locations_mini_dorm.yaml
        self.assertIs(mini["/test_dock_reverse/skip_staging"].value, True)
        self.assertNotIn("/test_dock_reverse/skip_staging", load("test_dock_reverse.launch", "xstack"))
        self.assertEqual(load("test_undock_reverse.launch", "mini")["/test_undock_reverse/station"].value, "station_1")


class PlaceholderMap(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        meta = yaml.safe_load((NAV / "maps/mini_dorm_01.yaml").read_text())
        data = (NAV / "maps" / meta["image"]).read_bytes()
        lines = data.split(b"\n", 4)
        cls.w, cls.h = map(int, lines[2].split())
        cls.px = lines[4]
        cls.res, cls.origin = meta["resolution"], meta["origin"]

    def cell(self, x, y):
        c = int((x - self.origin[0]) / self.res)
        r = self.h - 1 - int((y - self.origin[1]) / self.res)
        return self.px[r * self.w + c]

    def test_generator_reproduces_the_saved_map(self):
        with tempfile.TemporaryDirectory() as d:
            argv = sys.argv
            try:
                sys.argv = ["make_placeholder_map.py", d]
                make_placeholder_map.main()
            finally:
                sys.argv = argv
            for name in ("mini_dorm_01.pgm", "mini_dorm_01.yaml"):
                self.assertEqual((Path(d) / name).read_bytes(), (NAV / "maps" / name).read_bytes(), name)

    def test_spawn_frame_matches_the_exported_locations(self):
        self.assertEqual(self.res, 0.025)
        self.assertEqual(self.origin[2], 0.0)                  # map_server ignores yaw: axes drawn directly
        self.assertEqual(self.cell(0.0, 0.0), 254)              # spawn is free
        loc = yaml.safe_load((NAV / "config/locations_mini_dorm.yaml").read_text())
        st = loc["stations"]["station_1"]
        self.assertEqual(self.cell(st["x"], st["y"]), 0)        # station drawn
        offset = cfg("mission_mini.yaml")["pallet_dock_offset"]
        tier1 = [(q["x"], q["y"]) for q in loc["packages"].values() if q["height"] < 0.09]
        for name, p in loc["packages"].items():
            # tier-1 load boxes are drawn (in the scan plane; unmapped they pulled AMCL a bay in test 4), so a bay's
            # centre is occupied iff it holds a tier-1 pallet; tier-2 loads are above the scan plane
            has_t1 = any(math.hypot(p["x"] - a, p["y"] - b) < 0.01 for a, b in tier1)
            self.assertEqual(self.cell(p["x"], p["y"]), 0 if has_t1 else 254, name)
            # the robot can stand at the dock stop (pallet centre + offset along yaw)
            yaw = math.radians(p["yaw"])
            self.assertEqual(self.cell(p["x"] + offset * math.cos(yaw), p["y"] + offset * math.sin(yaw)), 254, name)
            # rack posts 0.125 m to each side of a pallet, 0.085 m towards the aisle
            for s in (-1, 1):
                px = p["x"] + 0.085 * math.cos(yaw) - s * 0.125 * math.sin(yaw)
                py = p["y"] + 0.085 * math.sin(yaw) + s * 0.125 * math.cos(yaw)
                self.assertEqual(self.cell(px, py), 0, "%s post %d" % (name, s))

    def test_sweep_goals_are_free(self):
        goals = yaml.safe_load((NAV / "tools/mini_sim/goals_mini_dorm.yaml").read_text())["goals"]
        occupied = [(self.origin[0] + (c + 0.5) * self.res, self.origin[1] + (self.h - 1 - r + 0.5) * self.res)
                    for r in range(self.h) for c in range(self.w) if self.px[r * self.w + c] == 0]
        for x, y, _ in goals:
            # turning clearance: footprint turn radius 0.293 m (tail 0.27, half width 0.115) + margin. A goal at
            # 0.22 m wedged the tail on the static box while turning (test 4).
            clearance = min(math.hypot(a - x, b - y) for a, b in occupied)
            self.assertGreaterEqual(clearance, 0.36, (x, y))


class NoiseRobustDetection(unittest.TestCase):
    """mission_mini.yaml detector + agreement values on synthetic noisy C1 scans (tools/mini_sim/detect_noise_eval.py):
    the brief #5 target at sigma 0.01 (>= 95 % detected, pose well inside the 5 mm fork clearance)."""

    def test_sigma_1cm(self):
        import detect_noise_eval as ev
        mission = cfg("mission_mini.yaml")
        loc = cfg("locations_mini_dorm.yaml")
        subset = {"stations": loc["stations"],
                  "packages": {k: loc["packages"][k] for k in ("package_3", "package_1")}}   # tier 1, tier 2
        agree = mission["detect_agree"]
        for mode in ("rack_legs", "station"):
            cases = ev.build_cases(mission, subset, [0.0, 20.0], [0.0], mode)
            r = ev.evaluate(cases, mission, mode, {}, agree, 0.01, 8, 0.02, 1.0, seed=3)
            self.assertGreaterEqual(r["rate"], 0.95, (mode, r))
            self.assertLess(r["fork"], 0.004, (mode, r))
            self.assertLess(r["depth"], 0.006, (mode, r))      # carriage clearance to the rack: 9.5 mm
        # the old values fail it: that is what live test 6 saw (1/5 scans)
        old = dict(mission, rack_legs={k: v for k, v in mission["rack_legs"].items()
                                       if k in ("span", "leg_width", "leg_offset", "min_gap")})
        cases = ev.build_cases(old, subset, [0.0], [0.0], "rack_legs")
        self.assertLess(ev.evaluate(cases, old, "rack_legs", {}, {}, 0.01, 8, 0.02, 1.0, seed=3)["rate"], 0.5)


class DockTrialStartPose(unittest.TestCase):
    def test_stage_pose_and_offsets(self):
        x, y, yaw, loc, m = dock_trial.start_pose("package_3", 0.0, 0.0)   # Rack A bay 1, dock heading 180
        d = m["pallet_dock_offset"] + m["standoff"]
        self.assertAlmostEqual(x, loc["x"] - d)
        self.assertAlmostEqual(y, loc["y"])
        self.assertEqual(yaw, 180.0)
        x2, y2, yaw2, _, _ = dock_trial.start_pose("package_3", 10.0, -2.0)
        self.assertAlmostEqual(y2 - y, -0.010)    # heading 180: left of the axis is -y
        self.assertAlmostEqual(x2, x)
        self.assertEqual(yaw2, 178.0)


class GtJson(unittest.TestCase):
    """Unity Mini_Dorm ground-truth JSON (examples from .agents/report-sonnet-unity-3.md)."""
    PALLETS = ('{"Mini_Pallet_A1_T1": [2.55, 0.11, 0.02, 180.0], "Mini_Pallet_A2_T1": [2.55, 0.36, 0.02, 180.0], '
               '"Mini_Pallet_B1_T1": [1.5402, -0.8001, 0.02, 89.99]}')
    CONTACTS0 = '{"stamp": 3.0, "max_impulse": 0.0, "active": []}'
    CONTACTS1 = ('{"stamp": 22.7, "max_impulse": 0.0817, "active": [], '
                 '"left_fork_link|Mini_Pallet_A2_T1/Runner_C": 7, "right_fork_link|Mini_Pallet_A2_T1/Runner_R": 7}')

    def test_unity_key_matches_every_location(self):
        loc = cfg("locations_mini_dorm.yaml")["packages"]
        self.assertEqual(gt_json.unity_key(loc["package_3"]), "Mini_Pallet_A1_T1")
        for name, entry in loc.items():
            self.assertTrue(gt_json.unity_key(entry).startswith("Mini_Pallet_"), name)

    def test_parse(self):
        p = gt_json.parse_pallets(self.PALLETS)
        self.assertEqual(p["Mini_Pallet_A2_T1"], (2.55, 0.36, 0.02, 180.0))
        c = gt_json.parse_contacts(self.CONTACTS1)
        self.assertEqual(c["counts"], {"left_fork_link|Mini_Pallet_A2_T1/Runner_C": 7,
                                       "right_fork_link|Mini_Pallet_A2_T1/Runner_R": 7})
        self.assertEqual((c["max_impulse"], c["stamp"], c["active"]), (0.0817, 22.7, []))
        self.assertEqual(gt_json.parse_contacts(self.CONTACTS0)["counts"], {})

    def test_new_and_bad_contacts(self):
        before = {"left_fork_link|Mini_Pallet_A2_T1/Runner_C": 2, "base_link|Wall_Near_0": 1}
        after = gt_json.parse_contacts(self.CONTACTS1)["counts"]
        new = gt_json.new_contacts(before, after)
        self.assertEqual(new, {"left_fork_link|Mini_Pallet_A2_T1/Runner_C": 5,
                               "right_fork_link|Mini_Pallet_A2_T1/Runner_R": 7})
        self.assertEqual(gt_json.bad_contacts(new), new)                     # runner hits fail the insertion
        cases = {
            "left_fork_link|Mini_Pallet_A2_T1/Runner_L": (True, True),
            "right_fork_link|Mini_Rack3_A/Tier1Runner_1L": (True, True),     # rack floor runner
            "base_link|Mini_Pallet_A2_T1/LoadBox": (True, True),
            "mast_link|Mini_Rack3_A/Tier2Shelf": (True, True),
            "fork_carriage_link|Mini_Rack3_A/Tier2Shelf": (True, True),
            "left_wheel_link|Mini_Rack3_A/Post_F1": (True, True),
            "left_fork_link|Mini_Pallet_A2_T1/TopDeck": (False, False),      # the pick itself
            "base_link|Wall_Near_0": (False, False),                          # reported only
        }
        for pair, (bad_insert, bad_lift) in cases.items():
            self.assertEqual(bool(gt_json.bad_contacts({pair: 1}, "insert")), bad_insert, pair)
            self.assertEqual(bool(gt_json.bad_contacts({pair: 1}, "lift")), bad_lift, pair)
        self.assertEqual(gt_json.format_pairs(new), "left_fork_link|Mini_Pallet_A2_T1/Runner_C:5;"
                                                    "right_fork_link|Mini_Pallet_A2_T1/Runner_R:7")
        self.assertEqual(gt_json.format_pairs({}), "")

    def test_insertion_windows(self):
        """mission_check: contacts during the rack / station insertions are judged, the rest only reported."""
        w = gt_json.InsertionWindows()
        runner = "left_fork_link|Mini_Pallet_A3_T2/Runner_C"
        deck = "left_fork_link|Mini_Pallet_A3_T2/TopDeck"
        walker = "base_link|Mini_Obstacle"
        w.feed(">>> [LEG 1] move_base -> Rack Pre-Stage", {walker: 1})
        w.feed(">>> STARTING PALLET REVERSE DOCKING: Rack Insertion", {walker: 2})
        w.feed("[Rack Insertion] Remaining: 0.2m", {walker: 2})
        w.feed(">>> PALLET DOCK COMPLETE: Rack Insertion at (2.36, 0.61)", {walker: 2, runner: 1})
        w.feed("[LiftController] Moving lift", {walker: 2, runner: 1, deck: 1})              # lift: not judged
        w.feed(">>> STARTING PALLET REVERSE DOCKING: Station Reverse Docking", {walker: 5, runner: 3, deck: 1})
        self.assertEqual([x[0] for x in w.windows], ["Rack Insertion"])
        w.close({walker: 5, runner: 3, deck: 2})                                              # left open: closed at the end
        self.assertEqual([x[0] for x in w.windows], ["Rack Insertion", "Station Reverse Docking"])
        self.assertEqual(w.new(), {runner: 1, deck: 1})
        self.assertEqual(w.bad(), {runner: 1})                                                 # the runner hit fails it
        clean = gt_json.InsertionWindows()
        clean.feed(">>> STARTING PALLET REVERSE DOCKING: Rack Insertion", {})
        clean.feed(">>> PALLET DOCK FAILED (stalled): Rack Insertion", {walker: 4})
        self.assertEqual(clean.bad(), {})                                                      # walker: reported only
        none = gt_json.InsertionWindows()
        none.feed(">>> STARTING PALLET REVERSE DOCKING: x", None)                              # no contact topic
        none.close(None)
        self.assertEqual(none.windows, [])

    def test_station_deposit_window_rules(self):
        """Unity finding 3: during the deposit the carried pallet rides on the forks (its runners / deck brush them):
        expected. Robot contacts with Mini_Station are not; the rack window keeps the insert rules."""
        carried = "Mini_Pallet_A2_T1"
        w = gt_json.InsertionWindows(carried=carried)
        w.feed(">>> STARTING PALLET REVERSE DOCKING: Rack Insertion", {})
        w.feed(">>> PALLET DOCK COMPLETE: Rack Insertion", {})
        w.feed(">>> STARTING PALLET REVERSE DOCKING: Station Reverse Docking", {})
        w.feed(">>> PALLET DOCK COMPLETE: Station Reverse Docking", {
            "left_fork_link|Mini_Pallet_A2_T1/Runner_C": 3, "right_fork_link|Mini_Pallet_A2_T1/Runner_R": 2,
            "fork_carriage_link|Mini_Pallet_A2_T1/LoadBox": 1, "left_fork_link|Mini_Pallet_A2_T1/TopDeck": 4})
        self.assertEqual(w.bad(), {})                                  # all on the carried pallet: fine
        w.feed(">>> STARTING PALLET REVERSE DOCKING: Station Reverse Docking", {})
        w.feed(">>> PALLET DOCK COMPLETE: Station Reverse Docking", {
            "right_fork_link|Mini_Station": 1, "base_link|Mini_Station": 1,
            "left_fork_link|Mini_Pallet_A1_T1/Runner_L": 1})         # another pallet: still bad
        self.assertEqual(w.bad(), {"right_fork_link|Mini_Station": 1, "base_link|Mini_Station": 1,
                                   "left_fork_link|Mini_Pallet_A1_T1/Runner_L": 1})
        rack = gt_json.InsertionWindows(carried=carried)              # the pick itself: runner hits stay bad
        rack.feed(">>> STARTING PALLET REVERSE DOCKING: Rack Insertion", {})
        rack.feed(">>> PALLET DOCK COMPLETE: Rack Insertion", {"left_fork_link|Mini_Pallet_A2_T1/Runner_C": 1})
        self.assertEqual(rack.bad(), {"left_fork_link|Mini_Pallet_A2_T1/Runner_C": 1})

    def test_pushed_threshold(self):
        a = (2.55, 0.36, 0.02, 180.0)
        # Unity finding 3: the +3 cm offset trial pushed the pallet 12.5 mm
        d = gt_json.pallet_delta(a, (2.5625, 0.3626, 0.02, 179.98))
        self.assertAlmostEqual(d[0], 0.0125)
        self.assertAlmostEqual(d[3], -0.02)
        self.assertTrue(gt_json.pallet_pushed(d))
        self.assertFalse(gt_json.pallet_pushed(gt_json.pallet_delta(a, (2.552, 0.362, 0.02, 180.9))))
        self.assertTrue(gt_json.pallet_pushed(gt_json.pallet_delta(a, (2.55, 0.36, 0.02, 181.1))))   # > 1 deg
        self.assertTrue(gt_json.pallet_pushed(gt_json.pallet_delta(a, (2.5535, 0.36, 0.02, 180.0))))  # > 3 mm
        # yaw wraps: 359.5 -> 0.4 is +0.9 deg, not -359.1
        self.assertAlmostEqual(gt_json.pallet_delta((0, 0, 0, 359.5), (0, 0, 0, 0.4))[3], 0.9)

    def test_deposit_check(self):
        st = cfg("locations_mini_dorm.yaml")["stations"]["station_1"]
        xy, dz, ok = gt_json.deposit_check((st["x"] + 0.01, st["y"], st["height"] + 0.002, 270.0), st)
        self.assertTrue(ok)
        self.assertAlmostEqual(xy, 0.01)
        self.assertFalse(gt_json.deposit_check((st["x"], st["y"] + 0.05, st["height"], 270.0), st)[2])
        self.assertFalse(gt_json.deposit_check((st["x"], st["y"], 0.02, 270.0), st)[2])   # still on the floor

    def test_pick_height(self):
        m = cfg("mission_mini.yaml")
        loc = cfg("locations_mini_dorm.yaml")["packages"]
        self.assertAlmostEqual(dock_trial.pick_height(loc["package_3"], m), 0.045)   # tier 1
        self.assertAlmostEqual(dock_trial.pick_height(loc["package_4"], m), 0.153)   # tier 2


if __name__ == "__main__":
    unittest.main()
