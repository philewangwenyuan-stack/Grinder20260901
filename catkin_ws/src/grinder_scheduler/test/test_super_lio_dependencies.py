"""Offline ROS graph and config checks. No catkin, ROS master or devices."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml

PKG = Path(__file__).resolve().parents[1]
WS = PKG.parents[1]
SIM = PKG.parent / "grinder_gazebo"
NAV = PKG.parent / "2-dnavigation-package" / "2dnavigation" / "teb_local_planner_tutorials"


class SuperLioDependencies(unittest.TestCase):
    def test_current_build_and_launch_inputs(self):
        for package in (PKG, SIM):
            for path in [package / "package.xml", package / "CMakeLists.txt", *package.glob("launch/*.launch")]:
                with self.subTest(path=path.name):
                    source = path.read_text(encoding="utf-8")
                    self.assertNotIn("slamware", source.lower())
                    self.assertNotIn("aurora", source.lower())
                    if path.suffix in (".xml", ".launch"):
                        ET.fromstring(source)
        for name in ("build_grinder_platform.sh", "scripts/grinder_release.py",
                     "start_grinder_stack.sh", "start_grinder_super_lio_base.sh", "scripts/remote_sim.sh"):
            source = (WS / name).read_text(encoding="utf-8").lower()
            for obsolete in ("slamware_ros_sdk", "aurora_remote_public", "aurora_ip", "build_aurora_pkg"):
                self.assertNotIn(obsolete, source, name)

    def test_board_and_simulation_use_matching_inputs(self):
        expected = {"map_topic": "/map", "odom_topic": "/lio/odom"}
        for path in (PKG / "config/scheduler.yaml", SIM / "config/scheduler_sim_overrides.yaml"):
            config = yaml.safe_load(path.read_text(encoding="utf-8"))
            self.assertEqual(expected, {key: config[key] for key in expected})
            self.assertFalse(any(key.startswith(("aurora_", "stcm_", "radar_")) for key in config))
        for name in ("grinder_system.launch", "scheduler.launch"):
            root = ET.parse(PKG / "launch" / name)
            params = {arg.get("name"): arg.get("default") for arg in root.findall("./arg")}
            self.assertEqual(expected, {key: params[key] for key in expected})

    def test_board_and_simulation_only_pass_declared_launch_arguments(self):
        for parent, child in (
            (PKG / "launch/grinder_system.launch", PKG / "launch/scheduler.launch"),
            (PKG / "launch/grinder_system.launch", NAV / "launch/robot_diff_drive.launch"),
            (SIM / "launch/grinder_sim.launch", NAV / "launch/robot_diff_drive.launch"),
        ):
            with self.subTest(parent=parent.name, child=child.name):
                includes = [node for node in ET.parse(parent).iter("include")
                            if node.get("file", "").endswith("/" + child.name)]
                self.assertTrue(includes)
                declared = {arg.get("name") for arg in ET.parse(child).findall("./arg")}
                for node in includes:
                    self.assertFalse({arg.get("name") for arg in node.findall("./arg")} - declared)
