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
        for name, p in loc["packages"].items():
            # pallets are not drawn, and the robot can stand at the dock stop (pallet centre + 0.171 along yaw)
            self.assertEqual(self.cell(p["x"], p["y"]), 254, name)
            yaw = math.radians(p["yaw"])
            self.assertEqual(self.cell(p["x"] + 0.171 * math.cos(yaw), p["y"] + 0.171 * math.sin(yaw)), 254, name)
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


if __name__ == "__main__":
    unittest.main()
