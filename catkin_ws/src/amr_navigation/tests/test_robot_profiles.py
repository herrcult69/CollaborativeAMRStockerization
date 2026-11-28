"""ROS launch/URDF contract tests. Loads configuration only; starts no nodes."""
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import roslaunch
import rospkg
import yaml


class RobotProfileTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        packages = rospkg.RosPack()
        cls.nav = Path(packages.get_path("amr_navigation"))
        cls.description = Path(packages.get_path("amr_description"))

    def load(self, filename, profile=None, extra=()):
        config = roslaunch.ROSLaunchConfig()
        args = ([] if profile is None else ["robot_profile:=" + profile]) + list(extra)
        roslaunch.xmlloader.XmlLoader().load(str(self.nav / "launch" / filename), config, argv=args, verbose=False)
        return config

    def test_navigation_profiles_match_odom_reference(self):
        for profile, frame in [("legacy", "base_footprint"), ("xstack", "drive_center")]:
            for launch in ("warehouse_navigation.launch", "costmap_preview.launch", "move_base.launch"):
                with self.subTest(profile=profile, launch=launch):
                    config = self.load(launch, profile)
                    base_params = [p.value for k, p in config.params.items() if k.endswith("/robot_base_frame")]
                    self.assertEqual(base_params, [frame, frame])
                    footprints = [p.value for k, p in config.params.items() if k.endswith("/footprint")]
                    self.assertEqual(len(footprints), 2)
                    self.assertEqual(footprints[0], footprints[1])
                    self.assertEqual(len(footprints[0]), 4)

    def test_localization_mapping_and_controller_use_same_frame(self):
        for profile, frame in [("legacy", "base_footprint"), ("xstack", "drive_center"), ("mini", "drive_center")]:
            for filename, key, extra in [
                ("warehouse_mapping.launch", "/slam_gmapping/base_frame", ()),
                ("warehouse_localization.launch", "/amcl/base_frame_id", ("map_file:=/tmp/parse-only.yaml",)),
                ("go_to_point.launch", "/go_to_point/base_frame", ())]:
                with self.subTest(profile=profile, filename=filename):
                    self.assertEqual(self.load(filename, profile, extra).params[key].value, frame)

    def test_new_profile_is_default(self):
        config = self.load("warehouse_navigation.launch")
        self.assertEqual(config.params["/move_base/local_costmap/robot_base_frame"].value, "drive_center")

    def test_unknown_profile_rejected(self):
        with self.assertRaises(Exception):
            self.load("warehouse_navigation.launch", "typo")

    def test_localization_selects_measured_map_and_allows_override(self):
        for profile, filename in [("xstack", "new_map_noobs_03.yaml"), ("legacy", "warehouse_training_01.yaml")]:
            config = self.load("warehouse_localization.launch", profile)
            server = next(n for n in config.nodes if n.type == "map_server")
            self.assertIn(filename, server.args)
            self.assertTrue((self.nav / "maps" / filename).is_file())
            metadata = yaml.safe_load((self.nav / "maps" / filename).read_text())
            self.assertTrue((self.nav / "maps" / metadata['image']).is_file())
        config = self.load("warehouse_localization.launch", "xstack", ("map_file:=/tmp/explicit-map.yaml",))
        self.assertIn("/tmp/explicit-map.yaml", next(n for n in config.nodes if n.type == "map_server").args)

    def test_warehouse_autonav_launch_loads(self):
        config = self.load("warehouse_autonav.launch", "xstack")
        self.assertEqual(config.params["/move_base/local_costmap/robot_base_frame"].value, "drive_center")
        self.assertEqual(config.params["/amcl/base_frame_id"].value, "drive_center")
        self.assertEqual(config.params["/amcl/initial_pose_x"].value, 0.0)

        config_m = self.load("warehouse_autonav.launch", "xstack", extra=("launch_mission:=true",))
        self.assertEqual(config_m.params["/milestone2_mission/rack_standoff"].value, 1.2)
        self.assertEqual(config_m.params["/milestone2_mission/station"].value, "station_2")
        self.assertEqual(config_m.params["/milestone2_mission/stations/station_2/x"].value, 13.44)

    def test_standalone_description_profiles_resolve(self):
        for profile, name in [("xstack", "xstack_amr"), ("legacy", "reverse_stacker_amr"), ("mini", "xstack_mini")]:
            config = roslaunch.ROSLaunchConfig()
            roslaunch.xmlloader.XmlLoader().load(str(self.description / "launch/display.launch"), config,
                argv=["robot_profile:=" + profile], verbose=False)
            model = ET.fromstring(config.params['/robot_description'].value)
            self.assertEqual(model.attrib['name'], name)

    def test_mounts_match_description_and_have_one_parent(self):
        for profile, filename, root in [("legacy", "stacker_amr.urdf", "base_footprint"),
                                        ("xstack", "xstack_amr.urdf", "drive_center"),
                                        ("mini", "xstack_mini.urdf", "drive_center")]:
            with self.subTest(profile=profile):
                model = ET.parse(self.description / "urdf" / filename).getroot()
                links = {link.attrib["name"] for link in model.findall("link")}
                parents = {}
                joints = {}
                for joint in model.findall("joint"):
                    parent, child = joint.find("parent").attrib["link"], joint.find("child").attrib["link"]
                    self.assertNotIn(child, parents)
                    self.assertIn(parent, links)
                    self.assertIn(child, links)
                    parents[child] = parent
                    joints[(parent, child)] = joint
                self.assertEqual(links - set(parents), {root})
                for link in links:
                    seen = set()
                    while link in parents:
                        self.assertNotIn(link, seen)
                        seen.add(link)
                        link = parents[link]
                    self.assertEqual(link, root)
                for node in self.load("laser_tf.launch", profile).nodes:
                    args = node.args.split()
                    parent, child = args[-2:]
                    xyz = [float(v) for v in args[:3]]
                    origin = joints[(parent, child)].find("origin")
                    self.assertEqual(xyz, [float(v) for v in origin.attrib["xyz"].split()])

    # ---------------- XStack Mini ----------------
    def yaml_cfg(self, name):
        return yaml.safe_load((self.nav / "config" / name).read_text())

    def node(self, config, name):
        return next(n for n in config.nodes if n.name == name)

    def remaps(self, config, name):
        return [tuple(r) for r in self.node(config, name).remap_args]

    def test_mini_navigation_frames_footprints_and_overrides(self):
        robot, teb = self.yaml_cfg("robot_mini.yaml"), self.yaml_cfg("teb_mini.yaml")
        self.assertEqual(robot["footprint"], teb["footprint_model"]["vertices"])
        for launch in ("warehouse_navigation.launch", "move_base.launch", "costmap_preview.launch"):
            with self.subTest(launch=launch):
                params = self.load(launch, "mini").params
                ns = "/costmap_preview" if launch == "costmap_preview.launch" else "/move_base"
                for costmap in ("global_costmap", "local_costmap"):
                    c = ns + "/" + costmap + "/"
                    self.assertEqual(params[c + "robot_base_frame"].value, "drive_center")
                    self.assertEqual(params[c + "footprint"].value, robot["footprint"])
                    self.assertEqual(params[c + "footprint_padding"].value, 0.01)
                    self.assertEqual(params[c + "resolution"].value, 0.025)
                    self.assertEqual(params[c + "inflation_layer/inflation_radius"].value, 0.20)
                    self.assertEqual(params[c + "obstacle_layer/laser/topic"].value, "/scan_filtered")
                    # mini loads after perf_*.yaml, so its ranges win
                    self.assertEqual(params[c + "obstacle_layer/laser/obstacle_range"].value, 2.0)
        params = self.load("warehouse_navigation.launch", "mini").params
        teb_ns = "/move_base/TebLocalPlannerROS/"
        self.assertEqual(params[teb_ns + "footprint_model/vertices"].value, robot["footprint"])
        for key in ("max_vel_x", "max_vel_x_backwards", "max_vel_theta", "acc_lim_x", "penalty_epsilon"):
            self.assertEqual(params[teb_ns + key].value, teb[key], key)
        self.assertGreater(teb["max_vel_x_backwards"], teb["penalty_epsilon"])
        for key, value in self.yaml_cfg("gate_mini.yaml").items():
            self.assertEqual(params["/velocity_gate/" + key].value, value, key)

    def test_mini_scan_consumers_use_filtered_scan(self):
        nav = self.load("warehouse_navigation.launch", "mini")
        self.assertIn(("/scan", "/scan_filtered"), self.remaps(nav, "velocity_gate"))
        loc = self.load("warehouse_localization.launch", "mini")
        self.assertEqual(self.remaps(loc, "amcl"), [("scan", "/scan_filtered")])
        gm = self.load("warehouse_mapping.launch", "mini")
        self.assertEqual(self.remaps(gm, "slam_gmapping"), [("scan", "/scan_filtered")])
        self.assertEqual(gm.params["/slam_gmapping/delta"].value, 0.025)
        auto = self.load("warehouse_autonav.launch", "mini")
        self.assertIn("scan_filter", [n.name for n in auto.nodes])

    def test_mini_yamls_only_loaded_for_mini(self):
        for profile in ("xstack", "legacy"):
            with self.subTest(profile=profile):
                nav = self.load("warehouse_navigation.launch", profile)
                self.assertNotIn("/velocity_gate/nose_x", nav.params)
                self.assertEqual(self.remaps(nav, "velocity_gate"), [])
                self.assertEqual(nav.params["/move_base/local_costmap/resolution"].value, 0.05)
                self.assertEqual(nav.params["/move_base/local_costmap/obstacle_layer/laser/topic"].value, "/scan")
                self.assertEqual(nav.params["/move_base/TebLocalPlannerROS/max_vel_x"].value, 0.35)
                loc = self.load("warehouse_localization.launch", profile)
                self.assertEqual(self.remaps(loc, "amcl"), [("scan", "/scan")])
                gm = self.load("warehouse_mapping.launch", profile)
                self.assertEqual(self.remaps(gm, "slam_gmapping"), [("scan", "/scan")])
                self.assertEqual(gm.params["/slam_gmapping/delta"].value, 0.05)
                auto = self.load("warehouse_autonav.launch", profile, ("launch_mission:=true",))
                self.assertNotIn("scan_filter", [n.name for n in auto.nodes])
                self.assertNotIn("/milestone2_mission/wait_for_state", auto.params)
                self.assertNotIn("/milestone2_mission/rack_legs/span", auto.params)

    def test_mini_mission_params_and_locations_default(self):
        extra = ("launch_mission:=true", "locations_file:=" + str(self.nav / "config/locations_milestone_3.yaml"))
        params = self.load("warehouse_autonav.launch", "mini", extra).params
        mission = self.yaml_cfg("mission_mini.yaml")
        self.assertEqual(params["/milestone2_mission/rack_standoff"].value, mission["rack_standoff"])
        self.assertEqual(params["/milestone2_mission/rack_legs/span"].value, 0.25)
        self.assertEqual(params["/milestone2_mission/floor_max_height"].value, 0.09)
        self.assertEqual(params["/milestone2_mission/stack_max_step"].value, 0.10)
        # Mini_Arena bay A1 holds tier 1 (0.020) and tier 2 (0.128): separate pallets, not a stack.
        from amr_navigation.locations import pick_unit
        table = self.yaml_cfg("locations_mini_arena.yaml")["packages"]
        self.assertEqual(pick_unit(table, "package_3", max_step=mission["stack_max_step"]), ["package_3"])
        # A pallet stacked directly on a tier-1 load (+0.090, bay A2 has no tier-2 pallet) is carried with it.
        stacked = dict(table, extra={"x": table["package_2"]["x"], "y": table["package_2"]["y"],
                                     "yaw": 180.0, "height": 0.110})
        self.assertEqual(pick_unit(stacked, "package_2", max_step=mission["stack_max_step"]),
                         ["package_2", "extra"])
        self.assertTrue(params["/milestone2_mission/wait_for_state"].value)
        # lift heights stay inside the mini travel (xstack_mini.urdf lift_joint 0..0.170)
        for key in ("transit_lift_height", "deposit_lift_height"):
            self.assertTrue(0.0 <= mission[key] <= 0.170, key)
        # the mini locations_file default is the Unity Mini_Arena export (one station: station_1)
        self.assertIn("locations_mini_arena", (self.nav / "launch/warehouse_autonav.launch").read_text())
        if (self.nav / "config/locations_mini_arena.yaml").is_file():
            params = self.load("warehouse_autonav.launch", "mini", ("launch_mission:=true",)).params
            self.assertEqual(params["/milestone2_mission/station"].value, "station_1")
            self.assertIn("/milestone2_mission/stations/station_1/x", params)

    def test_mini_localization_selects_placeholder_map(self):
        server = next(n for n in self.load("warehouse_localization.launch", "mini").nodes if n.type == "map_server")
        self.assertIn("mini_arena_ref_pallets.yaml", server.args)
        metadata = yaml.safe_load((self.nav / "maps" / "mini_arena_ref_pallets.yaml").read_text())
        self.assertEqual(metadata["resolution"], 0.025)
        self.assertTrue((self.nav / "maps" / metadata["image"]).is_file())

    def test_mini_urdf_has_xstack_tree_and_mini_limits(self):
        def tree(filename):
            model = ET.parse(self.description / "urdf" / filename).getroot()
            return model, ({l.attrib["name"] for l in model.findall("link")},
                           {(j.attrib["name"], j.attrib["type"], j.find("parent").attrib["link"],
                             j.find("child").attrib["link"]) for j in model.findall("joint")})
        mini, mini_tree = tree("xstack_mini.urdf")
        # the mini's only extra: imu_link on drive_center (task mini-speed-imu, the gyro for config/ekf_mini.yaml)
        imu = ({"imu_link"}, {("imu_joint", "fixed", "drive_center", "imu_link")})
        self.assertTrue(imu[0] <= mini_tree[0] and imu[1] <= mini_tree[1])
        self.assertEqual((mini_tree[0] - imu[0], mini_tree[1] - imu[1]), tree("xstack_amr.urdf")[1])
        mass = sum(float(l.find("inertial/mass").attrib["value"]) for l in mini.findall("link")
                   if l.find("inertial") is not None)
        self.assertTrue(1.8 <= mass <= 2.1, mass)
        lift = next(j for j in mini.findall("joint") if j.attrib["name"] == "lift_joint").find("limit")
        self.assertEqual((float(lift.attrib["lower"]), float(lift.attrib["upper"])), (0.0, 0.170))
        wheel = next(j for j in mini.findall("joint") if j.attrib["name"] == "left_wheel_joint")
        self.assertEqual(float(wheel.find("origin").attrib["xyz"].split()[2]), 0.0325)

    def test_mini_bringup_parses_sim_and_real(self):
        for sim, expected in [("true", {"unity_endpoint"}), ("false", {"hardware_base", "sllidar_node"})]:
            with self.subTest(sim=sim):
                config = self.load("mini_bringup.launch", None, ("sim:=" + sim,))
                names = {n.name for n in config.nodes}
                self.assertTrue(expected <= names, names)
                self.assertTrue({"scan_filter", "lesson_base_mount_tf", "lesson_laser_mount_tf"} <= names)
                self.assertEqual(config.params["/use_sim_time"].value, sim == "true")

    def test_mini_scan_filter_masks_rear_arc(self):
        chain = {f["name"]: f for f in self.yaml_cfg("scan_filter_mini.yaml")["scan_filter_chain"]}
        left, right = chain["rear_arc_left"]["params"], chain["rear_arc_right"]["params"]
        self.assertAlmostEqual(left["lower_angle"], -right["upper_angle"])
        # front standoffs shadow +-106.6..111.6 deg (test 3): the mask starts just before them
        self.assertLess(math.degrees(left["lower_angle"]), 106.6)
        self.assertGreater(math.degrees(left["lower_angle"]), 105.0)
        self.assertGreaterEqual(left["upper_angle"], math.pi)
        self.assertLessEqual(right["lower_angle"], -math.pi)
        rng = chain["self_hits"]["params"]
        # brief #6: the minimum range must not hide velocity_gate's hold zone (nose + d_inner, measured from the C1)
        gate = self.yaml_cfg("gate_mini.yaml")
        # (the C1 minimum 0.05 m is 2.2 cm ahead of the nose: everything from 2.5 cm ahead of the nose stays visible)
        self.assertLessEqual(rng["lower_threshold"], gate["nose_x"] - gate["laser_x"] + 0.025)
        # masked rays (range_max + 1 = 13 m) become NaN: obstacles behind are not cleared through the blind arc
        self.assertTrue(12.0 < rng["upper_threshold"] < 13.0)
        self.assertTrue(math.isnan(rng["upper_replacement_value"]))

    def test_mini_rviz_configs(self):
        def load_rviz(name):
            raw = (self.nav / "rviz" / name).read_bytes()
            self.assertNotIn(b"\r\n", raw, name)
            return yaml.safe_load(raw)["Visualization Manager"]["Displays"]

        demo = load_rviz("mini_demo.rviz")
        debug = load_rviz("mini_debug.rviz")
        for name, displays in (("mini_demo.rviz", demo), ("mini_debug.rviz", debug)):
            with self.subTest(config=name):
                scans = [d for d in displays if d["Class"] == "rviz/LaserScan"
                         and d["Topic"] == "/scan_filtered" and d["Enabled"]]
                self.assertEqual(len(scans), 1)
        for d in demo:
            self.assertFalse(d["Class"] == "rviz/Map" and "costmap" in d.get("Topic", ""), d["Name"])
        self.assertFalse([d for d in demo if d["Class"] in ("rviz/PoseArray", "rviz/TF")])
        robot = [d for d in demo if d["Class"] == "rviz/RobotModel"]
        self.assertEqual(len(robot), 1)
        self.assertTrue(robot[0]["Enabled"])

    def test_xstack_profile_values_unchanged(self):
        params = self.load("warehouse_navigation.launch", "xstack").params
        footprint = [[0.37, 0.23], [-0.54, 0.23], [-0.54, -0.23], [0.37, -0.23]]
        for costmap in ("global_costmap", "local_costmap"):
            c = "/move_base/" + costmap + "/"
            self.assertEqual(params[c + "robot_base_frame"].value, "drive_center")
            self.assertEqual(params[c + "footprint"].value, footprint)
            self.assertEqual(params[c + "footprint_padding"].value, 0.02)
            self.assertEqual(params[c + "inflation_layer/inflation_radius"].value, 0.45)
        teb = "/move_base/TebLocalPlannerROS/"
        self.assertEqual(params[teb + "footprint_model/vertices"].value, footprint)
        expected = dict(max_vel_x=0.35, max_vel_x_backwards=0.10, max_vel_theta=0.45, acc_lim_x=0.5,
                        acc_lim_theta=1.0, penalty_epsilon=0.05, min_obstacle_dist=0.15, xy_goal_tolerance=0.25)
        for key, value in expected.items():
            self.assertEqual(params[teb + key].value, value, key)
        self.assertEqual(params["/velocity_gate/base_frame"].value, "drive_center")
        mounts = [n.args.split() for n in self.load("laser_tf.launch", "xstack").nodes]
        self.assertEqual(sorted(a[:3] + a[-2:] for a in mounts),
                         [["0.1", "0", "0.05", "drive_center", "base_link"],
                          ["0.23", "0.0", "0.08", "base_link", "laser_link"]])


if __name__ == "__main__":
    unittest.main()
