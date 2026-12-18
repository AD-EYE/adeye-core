"""Check the isolated ROS test wiring locally, without pretending to run ROS."""
import ast
import os
import re
import unittest
import xml.etree.ElementTree as ET

PACKAGE = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
PREFIX = "/cyclist_validation/"


class IntegrationWiringTests(unittest.TestCase):
    def setUp(self):
        self.root = ET.parse(os.path.join(PACKAGE, "tests", "cyclist_lifecycle.test")).getroot()
        self.group = self.root.find("group")
        self.remaps = {r.get("from"): r.get("to") for r in self.group.findall("remap")}
        self.nodes = {n.get("name"): n for n in self.group.findall("node")}

    def params(self, name):
        return {p.get("name"): p.get("value") for p in self.nodes[name].findall("param")}

    def read(self, name):
        with open(os.path.join(PACKAGE, name), encoding="utf-8") as source:
            return source.read()

    def test_only_real_scenario_controller_and_proxy_no_hardware_or_manager(self):
        self.assertEqual(self.group.get("ns"), "cyclist_validation")
        self.assertEqual({name: node.get("type") for name, node in self.nodes.items()}, dict(
            controller="vehicle_controller", baseline="vehicle_controller",
            proxy="recorded_acceleration_fault_proxy", scenario="cyclist_preview_node.py"))
        self.assertTrue(all(node.get("pkg") == "adeye" for node in self.nodes.values()))
        self.assertEqual(list(self.root.iter("include")), [])
        self.assertEqual(self.params("controller")["enable_cyclist_control"], "true")
        self.assertNotIn("enable_cyclist_control", self.params("baseline"))

    def test_all_input_output_params_and_saved_state_stay_on_test_names(self):
        for node in self.nodes.values():
            for param in node.findall("param"):
                if param.get("name").endswith("_topic") or param.get("name").startswith("topic_"):
                    self.assertTrue(param.get("value").startswith(PREFIX), ET.tostring(param))
        for target in self.remaps.values():
            self.assertTrue(target.startswith(PREFIX), target)
        self.assertEqual(self.remaps["/adeye/cyclist_control/retained"], PREFIX + "retained")
        self.assertEqual(list(self.root.iter("rosparam")), [])
        self.assertTrue(all(not p.get("name").startswith("/") for p in self.root.iter("param")))

    def test_controller_proxy_and_scenario_form_one_chain(self):
        controller, proxy, scenario = (self.params(key) for key in ("controller", "proxy", "scenario"))
        self.assertEqual(controller["topic_acceleration_request"], proxy["input_topic"])
        self.assertEqual(proxy["output_topic"], self.remaps["/acceleration_requested_phy"])
        self.assertEqual(scenario["measured_speed_topic"], controller["topic_velocity_current"])
        self.assertEqual(scenario["target_speed_topic"], self.remaps["TwistS"])
        self.assertEqual(controller["enable_internal_acceleration_faults"], "false")
        self.assertEqual(proxy["enable_fault_timeout"], "false")
        self.assertEqual(proxy["enable_goal_stop_priority"], "true")

    def test_every_scenario_interface_is_remapped_including_services(self):
        for component, suffixes in (
            ("cyclist_control", ("controller_request", "controller_status", "request", "reply", "status",
                                 "events", "markers", "reference_path", "activate", "clear", "retained")),
            ("cyclist_preview", ("request", "reply", "status", "markers", "reference_path", "predicted_path",
                                 "start", "pause", "resume", "reset"))):
            for suffix in suffixes:
                self.assertIn("/adeye/" + component + "/" + suffix, self.remaps)
        missing = []
        for source in ("src/vehicle_controller.cpp", "include/recovery_gate.h", "include/cyclist_speed_control.h",
                       "include/goal_stop_release_ack.h", "include/fault_availability.h",
                       "src/recorded_acceleration_fault_proxy.cpp", "src/fault_injections/FaultInjectionManager.py"):
            names = re.findall(r'"(/[^"\n]+)"', self.read(source))
            for name in names:
                if name.startswith(("/adeye/", "/vehicle_", "/move_base_simple/", "/switch_", "/fault_log")):
                    if name not in self.remaps:
                        missing.append((source, name))
        self.assertEqual(missing, [], "Connections missing test-only names: %r" % missing)

    def test_recovery_release_and_availability_connections_have_separate_test_names(self):
        expected = {
            "/adeye/vehicle_recovery_probe": PREFIX + "recovery_probe",
            "/adeye/goal_stop_release_request": PREFIX + "goal_release_request",
            "/adeye/goal_stop_release_ack": PREFIX + "goal_release_ack",
            "/adeye/goal_stop_consumer_status": PREFIX + "goal_consumer_status",
            "/adeye/fault_availability_control": PREFIX + "availability_control",
            "/adeye/fault_availability_state": PREFIX + "availability_state",
        }
        self.assertEqual({name: self.remaps.get(name) for name in expected}, expected)
        self.assertEqual(len(set(self.remaps.values())), len(self.remaps))

    def test_test_restart_behavior_is_not_added_to_live_launches(self):
        self.assertEqual(self.nodes["controller"].get("respawn"), "true")
        self.assertEqual(self.nodes["scenario"].get("respawn"), "true")
        live = ET.parse(os.path.join(PACKAGE, "launch", "manager_real_world.launch")).getroot()
        self.assertEqual(live.find("node[@type='vehicle_controller']").get("respawn"), "false")
        self.assertEqual(live.find("arg[@name='enable_cyclist_control']").get("default"), "false")

    def test_ros_tests_are_registered_with_real_binary_dependencies(self):
        cmake = self.read("CMakeLists.txt")
        self.assertIn("tests/cyclist_lifecycle_rostest.py", cmake)
        self.assertIn("add_rostest(tests/cyclist_lifecycle.test DEPENDENCIES vehicle_controller recorded_acceleration_fault_proxy)", cmake)
        self.assertIn("tests/cyclist_lifecycle.test", cmake)
        self.assertIn("cyclist_test_fault_logger.py COPYONLY", cmake)
        self.assertIn("RENAME cyclist_test_fault_logger.py", cmake)
        self.assertEqual(self.group.find("test").get("type"), "cyclist_lifecycle_rostest.py")

    def test_runtime_test_includes_variants_restarts_logging_and_output_checks(self):
        source = self.read("tests/cyclist_lifecycle_rostest.py")
        ast.parse(source)
        for expected in ("test_normal_early_late_chain_zero_latch_and_writable_event_log",
                         "test_component_and_controller_restart_retain_limit_without_resuming",
                         "test_missing_saved_state_withholds_controller_output_until_disengaged_clear",
                         "test_preview_controls_new_goal_and_missing_updates_do_not_clear_live_limit",
                         "test_selected_cyclist_and_jaywalker_scenarios_reach_the_controller_and_proxy",
                         "test_jaywalker_public_preview_both_directions_never_commands_live_controller",
                         "test_proxy_override_is_reported_and_goal_stop_keeps_its_priority"):
            self.assertIn("def " + expected, source)
        for expected in ("FaultInjectionManager(None)", "CYCLIST:activated", "baseline_acceleration",
                         "rosnode.kill_nodes", 'rospy.delete_param(PREFIX + "retained")'):
            self.assertIn(expected, source)

    def test_scenario_replies_logs_and_controller_requests_are_observed_on_isolated_topics(self):
        source = self.read("tests/cyclist_lifecycle_rostest.py")
        for key in ("preview_request", "preview_reply", "controller_request"):
            self.assertIn('"' + key + '"', source)
        self.assertIn('activated[0]["scenario"]', source)
        self.assertIn('activated[0]["response"]["selected_start_route_m"]', source)
        self.assertIn('len(self.history("controller_request")), before', source)

    def test_gain_parsing_happens_after_ros_initialization(self):
        # Kinetic's ros::init removes ROS arguments from argc/argv already.
        source = self.read("src/vehicle_controller.cpp")
        self.assertLess(source.index('ros::init(argc, argv, "vehicle_controller")'), source.index("if (argc > 3"))
        self.assertEqual(self.nodes["controller"].get("args"), None)
        self.assertEqual(self.nodes["baseline"].get("args"), None)


if __name__ == "__main__":
    unittest.main()
