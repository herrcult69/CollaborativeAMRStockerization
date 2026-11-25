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

from amr_navigation.docking import DOCK_PATH_DEFAULTS, PalletDockingController, dock_path_params  # noqa: E402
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
            handover_radius=0.50))
        sig = inspect.signature(PalletDockingController.dock_reverse).parameters
        self.assertEqual(sig["entry_along"].default, DOCK_PATH_DEFAULTS["entry_along"])
        self.assertEqual(sig["fork_tip"].default, DOCK_PATH_DEFAULTS["fork_tip"])
        self.assertEqual(dock_path_params(lambda name, default: default), DOCK_PATH_DEFAULTS)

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
        self.assertEqual(mini["/milestone2_mission/max_angular"].value, 0.5)
        x = load("warehouse_autonav.launch", "xstack", extra)
        for key in list(DOCK_PATH_DEFAULTS) + ["lift_max", "lift_min", "max_angular"]:
            self.assertNotIn("/milestone2_mission/" + key, x)


class LaunchArgs(unittest.TestCase):
    def test_use_sim_time_arg(self):
        for f in ("warehouse_localization.launch", "warehouse_navigation.launch", "warehouse_mapping.launch",
                  "warehouse_autonav.launch"):
            with self.subTest(launch=f):
                self.assertIs(load(f, "xstack")["/use_sim_time"].value, True)
                self.assertIs(load(f, "mini", ("use_sim_time:=false",))["/use_sim_time"].value, False)
        self.assertIs(load("mini_bringup.launch", None, ("sim:=false",))["/use_sim_time"].value, False)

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
        for name, p in loc["packages"].items():
            # pallets are not drawn, and the robot can stand at the dock stop (pallet centre + offset along yaw)
            self.assertEqual(self.cell(p["x"], p["y"]), 254, name)
            yaw = math.radians(p["yaw"])
            self.assertEqual(self.cell(p["x"] + offset * math.cos(yaw), p["y"] + offset * math.sin(yaw)), 254, name)
            # rack posts 0.125 m to each side of a pallet, 0.085 m towards the aisle
            for s in (-1, 1):
                px = p["x"] + 0.085 * math.cos(yaw) - s * 0.125 * math.sin(yaw)
                py = p["y"] + 0.085 * math.sin(yaw) + s * 0.125 * math.cos(yaw)
                self.assertEqual(self.cell(px, py), 0, "%s post %d" % (name, s))

    def test_sweep_goals_are_free(self):
        goals = yaml.safe_load((NAV / "tools/mini_sim/goals_mini_dorm.yaml").read_text())["goals"]
        for x, y, _ in goals:
            for dx in (-0.12, 0.0, 0.12):
                for dy in (-0.12, 0.0, 0.12):
                    self.assertEqual(self.cell(x + dx, y + dy), 254, (x, y))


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
