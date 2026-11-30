#!/usr/bin/env python3
"""Mini follow-ups (brief #2): dock-path params, use_sim_time arg, mini gmapping, dock test launches,
arena reference maps + sweep goals, sim harness helpers. Loads configuration only; starts no nodes."""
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
import turn_metrics  # noqa: E402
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
            handover_radius=0.50, lat_gain=2.5, pre_align_tol=0.0, pre_align_yaw=2.0, pre_align_max=0.30,
            dock_max_tilt=10.0, lat_gain_inner=-1.0, pre_align_speed=-1.0, bound_pre_stage=0.0,
            pre_align_stop=-1.0, pre_align_need=0.0, undock_dist=0.0, retry_runway=0.0,
            station_pre_align_tol=-1.0, station_entry_lat_tol=-1.0))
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
        self.assertEqual(mini["/milestone2_mission/turn_match_scans"].value, 10)
        self.assertIs(mini["/milestone2_mission/turn_match_station"].value, False)
        x = load("warehouse_autonav.launch", "xstack", extra)
        for key in list(DOCK_PATH_DEFAULTS) + ["lift_max", "lift_min", "max_angular", "min_angular", "angular_accel",
                                                    "turn_match", "turn_match_scans", "turn_match_settle",
                                                    "turn_match_station"]:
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
                           ("linearUpdate", 0.05, 0.2), ("angularUpdate", 0.05, 0.1), ("xmin", -1.5, -20.0), ("xmax", 6.5, 20.0),
                           ("ymin", -2.5, -20.0), ("ymax", 2.5, 20.0)]:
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
        self.assertIn("/test_dock_reverse/packages/package_3/x", mini)        # locations_mini_arena.yaml
        self.assertIs(mini["/test_dock_reverse/skip_staging"].value, True)
        self.assertNotIn("/test_dock_reverse/skip_staging", load("test_dock_reverse.launch", "xstack"))
        self.assertEqual(load("test_undock_reverse.launch", "mini")["/test_undock_reverse/station"].value, "station_1")


def read_map(name):
    meta = yaml.safe_load((NAV / "maps" / (name + ".yaml")).read_text())
    lines = (NAV / "maps" / meta["image"]).read_bytes().split(b"\n", 4)
    w, h = map(int, lines[2].split())
    return meta, w, h, lines[4]


class ArenaReferenceMaps(unittest.TestCase):
    """mini-arena6 R2a: maps/mini_arena_ref{,_pallets} drawn from config/arena_mini_geometry.yaml."""

    @classmethod
    def setUpClass(cls):
        cls.geo = cfg("arena_mini_geometry.yaml")
        cls.maps = {}
        for name in make_placeholder_map.MAPS:
            meta, w, h, px = read_map(name)
            cls.maps[name] = (meta["resolution"], meta["origin"], w, h, px)

    def cell(self, name, x, y):
        res, origin, w, h, px = self.maps[name]
        c = int((x - origin[0]) / res)
        r = h - 1 - int((y - origin[1]) / res)
        return px[r * w + c]

    def test_generator_reproduces_the_saved_maps(self):
        with tempfile.TemporaryDirectory() as d:
            argv = sys.argv
            try:
                sys.argv = ["make_placeholder_map.py", d]
                make_placeholder_map.main()
            finally:
                sys.argv = argv
            for name in make_placeholder_map.MAPS:
                for ext in (".pgm", ".yaml"):
                    self.assertEqual((Path(d) / (name + ext)).read_bytes(), (NAV / "maps" / (name + ext)).read_bytes(),
                                     name + ext)

    def test_frame_and_resolution(self):
        for name, (res, origin, w, h, px) in self.maps.items():
            self.assertEqual(res, 0.025, name)
            self.assertEqual(origin[2], 0.0, name)            # map_server ignores yaw: axes drawn directly
            self.assertEqual(len(px), w * h, name)
            self.assertEqual(self.cell(name, 0.0, 0.0), 254)  # spawn is free

    def test_every_in_scan_solid_is_drawn_and_nothing_else(self):
        a = self.geo["arena"]
        for name, pallets in make_placeholder_map.MAPS.items():
            groups = ("walls", "racks", "station", "boxes") + (("pallets",) if pallets else ())
            for g in groups:
                for s in self.geo[g]:
                    x0, x1, y0, y1 = s["box"][:4]
                    if not s["in_scan"] or x1 - x0 < 0.02 or y1 - y0 < 0.02:
                        continue                               # walls: checked at the faces below
                    self.assertEqual(self.cell(name, (x0 + x1) / 2, (y0 + y1) / 2), 0, (name, s["obj"], s["part"]))
            # off-scan parts (tier-2 loads, shelves, runners) and, in mini_arena_ref, the pallets are not drawn
            # (a tier-2 load right above a drawn tier-1 load shares its cells: skip those)
            drawn = make_placeholder_map.solids(self.geo, pallets)
            for s in self.geo["pallets"]:
                if s["part"] == "LoadBox" and (not s["in_scan"] or not pallets):
                    x0, x1, y0, y1 = s["box"][:4]
                    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
                    if any(b[0] <= cx <= b[1] and b[2] <= cy <= b[3] for b in drawn):
                        continue
                    self.assertEqual(self.cell(name, cx, cy), 254, (name, s["obj"]))
            # inner wall faces are exact: the last cell inside is free, the first cell outside occupied
            e = 0.0125
            for x, y, free in ((a["x_min"] + e, 0.0, True), (a["x_min"] - e, 0.0, False),
                               (a["x_max"] - e, 1.0, True), (a["x_max"] + e, 1.0, False),
                               (1.0, a["y_min"] + e, True), (1.0, a["y_min"] - e, False),
                               (1.0, a["y_max"] - e, True), (1.0, a["y_max"] + e, False)):
                self.assertEqual(self.cell(name, x, y), 254 if free else 0, (name, x, y))

    def test_locations_on_the_maps(self):
        loc = cfg("locations_mini_arena.yaml")
        st = loc["stations"]["station_1"]
        offset = cfg("mission_mini.yaml")["pallet_dock_offset"]
        tier1 = [(q["x"], q["y"]) for q in loc["packages"].values() if q["height"] < 0.09]
        for name, pallets in make_placeholder_map.MAPS.items():
            self.assertEqual(self.cell(name, st["x"], st["y"]), 0)          # station drawn
            for pkg, p in loc["packages"].items():
                has_t1 = any(math.hypot(p["x"] - a, p["y"] - b) < 0.01 for a, b in tier1)
                self.assertEqual(self.cell(name, p["x"], p["y"]), 0 if (pallets and has_t1) else 254, (name, pkg))
                yaw = math.radians(p["yaw"])                                 # the robot can stand at the dock stop
                self.assertEqual(self.cell(name, p["x"] + offset * math.cos(yaw), p["y"] + offset * math.sin(yaw)),
                                 254, (name, pkg))
                for s in (-1, 1):                                            # front posts 0.125 m to each side
                    px = p["x"] + 0.085 * math.cos(yaw) - s * 0.125 * math.sin(yaw)
                    py = p["y"] + 0.085 * math.sin(yaw) + s * 0.125 * math.cos(yaw)
                    self.assertEqual(self.cell(name, px, py), 0, "%s %s post %d" % (name, pkg, s))

    def test_sweep_goals_have_turning_clearance(self):
        """>= 10 goals in the open band x 0..4.4, y -1..1, each >= 0.36 m (footprint turn radius 0.293 + margin) from
        every solid of any height and from the walker lane (test 4: a goal at 0.22 m wedged the tail on a box)."""
        goals = yaml.safe_load((NAV / "tools/mini_sim/goals_mini_arena.yaml").read_text())["goals"]
        self.assertGreaterEqual(len(goals), 10)
        a, wk = self.geo["arena"], self.geo["walker"]
        solids = [s["box"][:4] for g in ("walls", "racks", "station", "boxes", "pallets") for s in self.geo[g]]
        lane = (wk["x"] - wk["diameter"] / 2, wk["x"] + wk["diameter"] / 2, wk["y_end"], wk["y_start"])

        def dist(x, y, b):
            return math.hypot(max(b[0] - x, 0.0, x - b[1]), max(b[2] - y, 0.0, y - b[3]))

        route = yaml.safe_load((NAV / "tools/mini_sim/route_mini_arena_racks.yaml").read_text())["goals"]
        turns = yaml.safe_load((NAV / "tools/mini_sim/goals_mini_turns.yaml").read_text())["goals"]
        self.assertEqual({g[3] for g in turns} >= {"turn90_box1", "s_curve", "turn180"}, True)
        for g in goals + route + turns:    # the R3 route / B2 turn cases may leave the band but keep clearance
            x, y = g[0], g[1]
            if g in goals:
                self.assertTrue(0.0 <= x <= 4.4 and -1.0 <= y <= 1.0, (x, y))
            walls = min(x - a["x_min"], a["x_max"] - x, y - a["y_min"], a["y_max"] - y)
            self.assertGreaterEqual(min([walls] + [dist(x, y, b) for b in solids]), 0.36, (x, y))
            self.assertGreaterEqual(dist(x, y, lane), 0.36, (x, y, "walker lane"))


class TurnMetricsMath(unittest.TestCase):
    """tools/mini_sim/turn_metrics.py pure math (B2)."""

    def test_path_ratio_and_lateral_deviation(self):
        plan = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
        gt = [(0.0, 0.0), (1.0, 0.1), (2.0, 0.0)]
        ratio, lat, turn = turn_metrics.shape_metrics(gt, plan, (0.0, 0.0), (2.0, 0.0))
        self.assertAlmostEqual(ratio, 2 * math.hypot(1.0, 0.1) / 2.0)
        self.assertAlmostEqual(lat, 0.1)
        self.assertTrue(math.isnan(turn))                       # straight plan: no turn segments

    def test_turn_deviation_only_counts_points_at_the_corner(self):
        plan = [(i * 0.05, 0.0) for i in range(21)] + [(1.0, i * 0.05) for i in range(1, 21)]   # 90 deg left at (1, 0)
        mask = turn_metrics.turn_mask(plan)
        corner = [i for i, m in enumerate(mask) if m]
        self.assertTrue(corner)
        self.assertTrue(all(abs(plan[i][0] - 1.0) < 0.35 and plan[i][1] < 0.35 for i in corner))
        self.assertFalse(mask[0] or mask[-1])
        # wide turn: cuts the corner by 0.2 m (diagonal) and drifts 0.05 m on the straight start
        gt = [(0.0, 0.0), (0.4, 0.05), (0.8, 0.2), (1.0, 0.5), (1.0, 1.0)]
        _, lat, turn = turn_metrics.shape_metrics(gt, plan, (0.0, 0.0), (1.0, 1.0))
        self.assertAlmostEqual(turn, 0.2, places=6)              # (0.8, 0.2): 0.2 from both legs
        self.assertAlmostEqual(lat, 0.2, places=6)
        self.assertTrue(math.isnan(turn_metrics.shape_metrics(gt, plan, (0, 0), (0.01, 0))[0]))   # no straight line

    def test_sign_flips(self):
        self.assertEqual(turn_metrics.sign_flips([0.1, 0.0, 0.1, -0.1, -0.2, 0.005, 0.1], 0.01), 2)
        self.assertEqual(turn_metrics.sign_flips([0.2, 0.0, 0.0, 0.2], 0.01), 0)    # a pause is not a flip
        self.assertEqual(turn_metrics.sign_flips([], 0.01), 0)

    def test_scan_clearance(self):
        nose, fp = turn_metrics.scan_clearance([(0.275, 0.0), (0.0, 0.215), (0.5, 0.5)])
        self.assertAlmostEqual(nose, 0.10)                        # 0.10 ahead of the 0.175 nose
        self.assertAlmostEqual(fp, 0.10)                          # side point 0.10 off the 0.115 half width
        nose, _ = turn_metrics.scan_clearance([(0.3, 0.2)])      # beside the nose line: not "ahead"
        self.assertEqual(nose, float("inf"))

    def test_classify_log(self):
        c = turn_metrics.classify_log
        self.assertEqual(c("[gate] teb reinit (bulge 0.31m)"), "reinit_bulge")
        self.assertEqual(c("[gate] teb reinit (override end)"), "reinit_override")
        self.assertEqual(c("[gate] teb reinit (detour x1.9)"), "reinit_detour")
        self.assertEqual(c("[gate] teb reinit (cusp)"), "reinit_cusp")
        self.assertIsNone(c("[gate] teb reinit end"))
        self.assertEqual(c("TebLocalPlannerROS: trajectory is not feasible. Resetting planner..."), "not_feasible")
        self.assertEqual(c("Control loop missed its desired rate of 10.0000Hz... the loop actually took 0.1 s"),
                         "loop_miss")


class NoiseRobustDetection(unittest.TestCase):
    """mission_mini.yaml detector + agreement values on synthetic noisy C1 scans (tools/mini_sim/detect_noise_eval.py):
    the brief #5 target at sigma 0.01 (>= 95 % detected, pose well inside the 5 mm fork clearance)."""

    def test_sigma_1cm(self):
        import detect_noise_eval as ev
        mission = cfg("mission_mini.yaml")
        loc = cfg("locations_mini_arena.yaml")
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
    """Unity Mini_Arena ground-truth JSON (format from .agents/report-sonnet-unity-3.md, arena pallet poses)."""
    PALLETS = ('{"Mini_Pallet_A1_T1": [5.40, -0.25, 0.02, 180.0], "Mini_Pallet_A2_T1": [5.40, 0.00, 0.02, 180.0], '
               '"Mini_Pallet_B1_T1": [3.9752, -1.4001, 0.02, 89.99]}')
    CONTACTS0 = '{"stamp": 3.0, "max_impulse": 0.0, "active": []}'
    CONTACTS1 = ('{"stamp": 22.7, "max_impulse": 0.0817, "active": [], '
                 '"left_fork_link|Mini_Pallet_A2_T1/Runner_C": 7, "right_fork_link|Mini_Pallet_A2_T1/Runner_R": 7}')

    def test_unity_key_matches_every_location(self):
        loc = cfg("locations_mini_arena.yaml")["packages"]
        self.assertEqual(gt_json.unity_key(loc["package_3"]), "Mini_Pallet_A1_T1")
        for name, entry in loc.items():
            self.assertTrue(gt_json.unity_key(entry).startswith("Mini_Pallet_"), name)

    def test_parse(self):
        p = gt_json.parse_pallets(self.PALLETS)
        self.assertEqual(p["Mini_Pallet_A2_T1"], (5.40, 0.00, 0.02, 180.0))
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
        w.feed(">>> PALLET DOCK COMPLETE: Rack Insertion at (4.76, 0.25)", {walker: 2, runner: 1})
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
        a = (5.40, 0.00, 0.02, 180.0)
        # Unity finding 3: the +3 cm offset trial pushed the pallet 12.5 mm
        d = gt_json.pallet_delta(a, (5.4125, 0.0026, 0.02, 179.98))
        self.assertAlmostEqual(d[0], 0.0125)
        self.assertAlmostEqual(d[3], -0.02)
        self.assertTrue(gt_json.pallet_pushed(d))
        self.assertFalse(gt_json.pallet_pushed(gt_json.pallet_delta(a, (5.402, 0.002, 0.02, 180.9))))
        self.assertTrue(gt_json.pallet_pushed(gt_json.pallet_delta(a, (5.40, 0.00, 0.02, 181.1))))   # > 1 deg
        self.assertTrue(gt_json.pallet_pushed(gt_json.pallet_delta(a, (5.4035, 0.00, 0.02, 180.0))))  # > 3 mm
        # yaw wraps: 359.5 -> 0.4 is +0.9 deg, not -359.1
        self.assertAlmostEqual(gt_json.pallet_delta((0, 0, 0, 359.5), (0, 0, 0, 0.4))[3], 0.9)

    def test_deposit_check(self):
        st = cfg("locations_mini_arena.yaml")["stations"]["station_1"]
        xy, dz, ok = gt_json.deposit_check((st["x"] + 0.01, st["y"], st["height"] + 0.002, 270.0), st)
        self.assertTrue(ok)
        self.assertAlmostEqual(xy, 0.01)
        self.assertFalse(gt_json.deposit_check((st["x"], st["y"] + 0.05, st["height"], 270.0), st)[2])
        self.assertFalse(gt_json.deposit_check((st["x"], st["y"], 0.02, 270.0), st)[2])   # still on the floor

    def test_pick_height(self):
        m = cfg("mission_mini.yaml")
        loc = cfg("locations_mini_arena.yaml")["packages"]
        self.assertAlmostEqual(dock_trial.pick_height(loc["package_3"], m), 0.045)   # tier 1
        self.assertAlmostEqual(dock_trial.pick_height(loc["package_4"], m), 0.153)   # tier 2


if __name__ == "__main__":
    unittest.main()
