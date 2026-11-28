#!/usr/bin/env python3
"""Task mini-speed-imu B5: gyro + wheel EKF config and launch contract (mini + use_imu only). Loads configuration
only; starts no nodes."""
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import roslaunch
import rospkg
import yaml

NAV = Path(rospkg.RosPack().get_path("amr_navigation"))
DESC = Path(rospkg.RosPack().get_path("amr_description"))
STATES = ["x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "vroll", "vpitch", "vyaw", "ax", "ay", "az"]


def load(filename, *argv):
    config = roslaunch.ROSLaunchConfig()
    roslaunch.xmlloader.XmlLoader().load(str(NAV / "launch" / filename), config, argv=list(argv), verbose=False)
    return config


def node(config, name):
    found = [n for n in config.nodes if n.name == name]
    return found[0] if found else None


class EkfConfig(unittest.TestCase):
    def setUp(self):
        self.c = yaml.safe_load((NAV / "config" / "ekf_mini.yaml").read_text())

    def fused(self, key):
        return [STATES[i] for i, on in enumerate(self.c[key]) if on]

    def test_frames_and_mode(self):
        self.assertIs(self.c["two_d_mode"], True)
        self.assertIs(self.c["publish_tf"], True)
        self.assertEqual((self.c["world_frame"], self.c["odom_frame"], self.c["base_link_frame"], self.c["map_frame"]),
                         ("odom", "odom", "drive_center", "map"))
        self.assertEqual(self.c["frequency"], 50)

    def test_sensors(self):
        self.assertEqual(self.c["odom0"], "/wheel_odom")
        self.assertEqual(self.c["imu0"], "/imu")
        self.assertEqual(self.fused("imu0_config"), ["vyaw"])          # gyro yaw rate only
        self.assertEqual(self.fused("odom0_config"), ["vx", "vy"])     # wheels: speed (+ diff-drive vy 0)
        self.assertIs(self.c["odom0_differential"], False)
        self.assertIs(self.c["imu0_differential"], False)
        for k in ("odom1", "imu1", "pose0", "twist0"):     # no other sensor
            self.assertNotIn(k, self.c)

    def test_urdf_imu_link_on_drive_center(self):
        root = ET.parse(str(DESC / "urdf" / "xstack_mini.urdf")).getroot()
        j = [j for j in root.findall("joint") if j.find("child").get("link") == "imu_link"]
        self.assertEqual(len(j), 1)
        self.assertEqual(j[0].get("type"), "fixed")
        self.assertEqual(j[0].find("parent").get("link"), "drive_center")
        self.assertEqual(j[0].find("origin").get("xyz"), "0 0 0")
        self.assertEqual(j[0].find("origin").get("rpy"), "0 0 0")
        for name in ("xstack_amr.urdf", "stacker_amr.urdf"):
            self.assertNotIn("imu_link", (DESC / "urdf" / name).read_text())


class EkfLaunch(unittest.TestCase):
    def check_ekf(self, config, mount):
        ekf = node(config, "ekf_mini")
        self.assertIsNotNone(ekf)
        self.assertEqual((ekf.package, ekf.type), ("robot_localization", "ekf_localization_node"))
        self.assertIn(["odometry/filtered", "/odom"], [list(r) for r in ekf.remap_args])
        self.assertIs(config.params["/ekf_mini/two_d_mode"].value, True)
        self.assertEqual(config.params["/ekf_mini/imu0"].value, "/imu")
        self.assertEqual(node(config, "imu_mount_tf") is not None, mount)

    def test_mini_bringup_use_imu(self):
        self.check_ekf(load("mini_bringup.launch", "use_imu:=true"), mount=True)

    def test_autonav_mini_use_imu(self):
        # robot_state_publisher has imu_link from the URDF: no second static mount
        self.check_ekf(load("warehouse_autonav.launch", "robot_profile:=mini", "use_imu:=true"), mount=False)

    def test_off_by_default_and_mini_only(self):
        for f, argv in (("mini_bringup.launch", ()), ("mini_bringup.launch", ("use_imu:=false",)),
                        ("warehouse_autonav.launch", ("robot_profile:=mini",)),
                        ("warehouse_autonav.launch", ("robot_profile:=xstack", "use_imu:=true")),
                        ("warehouse_autonav.launch", ("robot_profile:=legacy", "use_imu:=true"))):
            with self.subTest(f=f, argv=argv):
                c = load(f, *argv)
                self.assertIsNone(node(c, "ekf_mini"))
                self.assertIsNone(node(c, "imu_mount_tf"))
                self.assertFalse([k for k in c.params if k.startswith("/ekf_mini/")])

    def test_use_imu_false_is_the_default(self):
        for f, argv in (("mini_bringup.launch", ()), ("warehouse_autonav.launch", ("robot_profile:=mini",))):
            with self.subTest(f=f):
                a, b = load(f, *argv), load(f, *(argv + ("use_imu:=false",)))
                self.assertEqual({k: v.value for k, v in a.params.items()}, {k: v.value for k, v in b.params.items()})
                self.assertEqual(sorted(n.name for n in a.nodes), sorted(n.name for n in b.nodes))


class ImuMissionOverrides(unittest.TestCase):
    """Option B: config/mission_mini.yaml stays wheel-safe; config/mission_mini_imu.yaml (gyro values) loads on top
    only for robot_profile:=mini use_imu:=true."""
    NODES = {"warehouse_autonav.launch": ("milestone2_mission", ("launch_mission:=true",)),
             "docking.launch": (None, ()), "test_dock_reverse.launch": (None, ()),
             "test_undock_reverse.launch": (None, ())}

    def values(self, f, *argv):
        params = load(f, "robot_profile:=mini", *(self.NODES[f][1] + argv)).params
        def get(key):
            hits = [v.value for k, v in params.items() if k.endswith("/" + key)]
            self.assertEqual(len(hits), 1, (f, key, hits))
            return hits[0]
        return get("turn_match"), get("max_angular")

    def test_overlay_keys_only(self):
        c = yaml.safe_load((NAV / "config" / "mission_mini_imu.yaml").read_text())
        self.assertEqual(c, {"turn_match": False, "max_angular": 0.5, "angular_accel": 1.0})
        base = yaml.safe_load((NAV / "config" / "mission_mini.yaml").read_text())
        self.assertEqual((base["turn_match"], base["max_angular"]), (True, 0.3))

    def test_use_imu_loads_overrides_mini_only(self):
        for f in self.NODES:
            with self.subTest(f=f):
                self.assertEqual(self.values(f), (True, 0.3))
                self.assertEqual(self.values(f, "use_imu:=false"), (True, 0.3))
                self.assertEqual(self.values(f, "use_imu:=true"), (False, 0.5))

    def test_xstack_never_loads_it(self):
        for f in self.NODES:
            with self.subTest(f=f):
                c = load(f, "robot_profile:=xstack", "use_imu:=true", *self.NODES[f][1])
                self.assertFalse([k for k in c.params if k.endswith("/turn_match")])


if __name__ == "__main__":
    unittest.main()
