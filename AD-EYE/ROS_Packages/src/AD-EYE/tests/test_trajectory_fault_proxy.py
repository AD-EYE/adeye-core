"""Check the pass-through path and launch wiring without ROS or car hardware."""
import ast
import copy
import importlib.util
import os
import sys
import types
import unittest
from unittest import mock
import xml.etree.ElementTree as ET


PACKAGE = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(PACKAGE, "src"))


def load_source(name, filename):
    spec = importlib.util.spec_from_file_location(name, os.path.join(PACKAGE, "src", filename))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class PassThroughTests(unittest.TestCase):
    def setUp(self):
        self.ros = mock.Mock()
        self.ros.get_param.side_effect = lambda name, default: default
        self.ros.resolve_name.side_effect = lambda name: name
        self.ros.get_name.return_value = "/trajectory_fault_proxy"
        self.ros.Time.now.return_value = 123.0
        self.graph = mock.Mock()
        messages = types.ModuleType("autoware_msgs.msg")
        messages.Lane = type("Lane", (), {})
        string_messages = types.ModuleType("std_msgs.msg")
        string_messages.String = type("String", (), {"__init__": lambda self, data="": setattr(self, "data", data)})
        geometry_messages = types.ModuleType("geometry_msgs.msg")
        geometry_messages.PoseStamped = type("PoseStamped", (), {})
        nav_messages = types.ModuleType("nav_msgs.msg")
        nav_messages.Path = lambda: types.SimpleNamespace(header=types.SimpleNamespace())
        self.publishers = {}
        def publisher(topic, *args, **kwargs):
            self.publishers[topic] = mock.Mock()
            return self.publishers[topic]
        self.ros.Publisher.side_effect = publisher
        self.modules = mock.patch.dict(sys.modules, {
            "rospy": self.ros, "rosgraph": self.graph, "tf": mock.Mock(),
            "std_msgs": types.ModuleType("std_msgs"), "std_msgs.msg": string_messages,
            "geometry_msgs": types.ModuleType("geometry_msgs"), "geometry_msgs.msg": geometry_messages,
            "nav_msgs": types.ModuleType("nav_msgs"), "nav_msgs.msg": nav_messages,
            "autoware_msgs": types.ModuleType("autoware_msgs"),
            "autoware_msgs.msg": messages})
        self.modules.start()
        self.addCleanup(self.modules.stop)
        self.module = load_source("trajectory_proxy_test", "trajectory_fault_proxy.py")
        thread_patch = mock.patch.object(self.module.threading, "Thread")
        self.thread = thread_patch.start()
        self.addCleanup(thread_patch.stop)

    def test_latched_output_and_small_queues(self):
        proxy = self.module.TrajectoryFaultProxy()
        self.ros.Publisher.assert_any_call(
            "/final_waypoints", mock.ANY, queue_size=1, latch=True)
        self.ros.Subscriber.assert_any_call(
            "/nominal/final_waypoints", mock.ANY, proxy.trajectory_callback, queue_size=1)
        proxy.publisher.publish.assert_not_called()
        self.assertNotIn("Timer", [call[0] for call in self.ros.mock_calls])

    def test_forwards_every_message_without_changing_fields(self):
        proxy = self.module.TrajectoryFaultProxy()
        message = {"header": {"frame_id": "", "stamp": 123}, "lane_id": 9,
                   "waypoints": [{"position": [1, 2, 3], "orientation": [0, 0, 0, 1],
                                  "speed": 2.5, "gid": 19}], "is_blocked": True}
        original = copy.deepcopy(message)
        proxy.trajectory_callback(message)
        proxy.trajectory_callback(message)
        self.assertEqual(message, original)
        self.assertEqual(proxy.publisher.publish.call_count, 2)
        self.assertIs(proxy.publisher.publish.call_args[0][0], message)

    def test_empty_path_is_also_forwarded_not_replaced(self):
        proxy = self.module.TrajectoryFaultProxy()
        message = {"waypoints": []}
        proxy.trajectory_callback(message)
        proxy.publisher.publish.assert_called_once_with(message)

    def test_topic_loop_is_rejected_after_resolving_names(self):
        self.ros.resolve_name.side_effect = lambda name: "/same_resolved_topic"
        with self.assertRaises(ValueError):
            self.module.TrajectoryFaultProxy()
        self.ros.Publisher.assert_not_called()
        self.ros.Subscriber.assert_not_called()

    def test_no_republishing_or_commands_when_source_is_silent(self):
        proxy = self.module.TrajectoryFaultProxy()
        self.assertEqual(set(self.publishers), {"/final_waypoints", "/adeye/trajectory_fault_status", "/adeye/trajectory_fault_reply",
            "/adeye/trajectory_fault_events", "/adeye/trajectory_fault/original_path", "/adeye/trajectory_fault/output_path"})
        proxy.publisher.publish.assert_not_called()
        self.assertNotIn("Service", [call[0] for call in self.ros.mock_calls])


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        PassThroughTests.setUp(self)
        self.ros.get_param.side_effect = lambda name, default: True if name == "/adeye/enable_manual_recovery" else default
        self.proxy = self.module.TrajectoryFaultProxy()
        self.proxy.Lane = lambda: types.SimpleNamespace(header=types.SimpleNamespace(frame_id=""), waypoints=[])

    def control(self, action, token="aabb"):
        self.proxy.recovery_callback(types.SimpleNamespace(data=action + ":" + token))

    def test_support_probe_is_non_mutating(self):
        self.control("CHECK")
        self.assertFalse(self.proxy.recovery_hold)
        self.proxy.publisher.publish.assert_not_called()
        import json
        ack = json.loads(self.proxy.recovery_ack.publish.call_args[0][0].data)
        self.assertEqual(ack["phase"], "capable")
        self.assertEqual(ack["component"], "/trajectory_fault_proxy")

    def test_prepare_clears_old_path_and_release_requires_new_goal_and_new_input(self):
        proxy = self.proxy
        proxy.session.state = "ACTIVE"
        old_token = proxy.activation_token
        self.control("PREPARE")
        self.assertEqual(proxy.session.state, "INACTIVE")
        self.assertIsNone(proxy.session.nominal)
        self.assertNotEqual(proxy.activation_token, old_token)
        self.assertEqual(proxy.publisher.publish.call_args[0][0].waypoints, [])
        proxy.publisher.publish.reset_mock()
        proxy.trajectory_callback({"old": True})
        self.control("RELEASE", "wrong")
        self.assertTrue(proxy.recovery_hold)
        self.control("RELEASE")
        proxy.trajectory_callback({"old": True})
        proxy.publisher.publish.assert_not_called()
        proxy.goal_callback(None)
        self.control("RELEASE")  # A repeated acknowledgement must not re-arm the goal wait.
        self.assertFalse(proxy.recovery_waiting_goal)
        message = {"new": True}
        proxy.trajectory_callback(message)
        proxy.publisher.publish.assert_called_once_with(message)

    def test_abort_keeps_trajectory_held_and_cannot_activate_a_shift(self):
        self.control("PREPARE")
        self.control("ABORT")
        self.assertTrue(self.proxy.recovery_hold)
        self.proxy.goal_callback(None)
        self.assertTrue(self.proxy.recovery_hold)
        self.proxy.request_callback(types.SimpleNamespace(data="{}"))
        import json
        reply = json.loads(self.proxy.reply_pub.publish.call_args[0][0].data)
        self.assertFalse(reply["accepted"])
        self.assertIn("Manual recovery", reply["detail"])

    def test_restarted_proxy_clears_cache_even_when_parameter_already_has_this_token(self):
        self.proxy.recovery_token = "aabb"
        self.proxy.recovery_hold = True
        self.control("PREPARE")
        self.proxy.publisher.publish.assert_called_once()
        self.control("PREPARE")
        self.proxy.publisher.publish.assert_called_once()


class PublisherCheckTests(unittest.TestCase):
    def setUp(self):
        PassThroughTests.setUp(self)
        self.proxy = self.module.TrajectoryFaultProxy()

    def graph_state(self, input_nodes, output_nodes):
        self.graph.Master.return_value.getSystemState.return_value = ([
            ["/nominal/final_waypoints", input_nodes],
            ["/final_waypoints", output_nodes]], [], [])

    def test_normal_publishers_are_quiet(self):
        self.graph_state(["/op_behavior_selector"], ["/trajectory_fault_proxy"])
        self.proxy.check_publishers()
        self.ros.logwarn.assert_not_called()

    def test_competing_output_warns_once_and_names_nodes(self):
        self.graph_state(["/op_behavior_selector"], ["/trajectory_fault_proxy", "/play_123"])
        self.proxy.check_publishers()
        self.proxy.check_publishers()
        self.ros.logwarn.assert_called_once()
        self.assertIn("/final_waypoints", self.ros.logwarn.call_args.args)
        self.assertIn("/play_123", self.ros.logwarn.call_args.args[2])
        message = {"waypoints": [1, 2]}
        self.proxy.trajectory_callback(message)
        self.proxy.publisher.publish.assert_called_once_with(message)

    def test_multiple_inputs_also_warn(self):
        self.graph_state(["/op_behavior_selector", "/extra_planner"], ["/trajectory_fault_proxy"])
        self.proxy.check_publishers()
        self.assertEqual(self.proxy.publisher_warnings,
                         {"/nominal/final_waypoints": ("/extra_planner", "/op_behavior_selector")})

    def test_output_warning_does_not_depend_on_own_master_registration(self):
        self.graph_state([], ["/other_publisher"])
        self.proxy.check_publishers()
        self.ros.logwarn.assert_called_once()

    def test_reordered_or_duplicate_node_names_do_not_repeat_warning(self):
        self.graph_state([], ["/play_123", "/trajectory_fault_proxy"])
        self.proxy.check_publishers()
        self.graph_state([], ["/trajectory_fault_proxy", "/play_123", "/play_123"])
        self.proxy.check_publishers()
        self.assertEqual(self.ros.logwarn.call_count, 1)

    def test_new_competitor_and_clear_are_reported_once(self):
        self.graph_state([], ["/trajectory_fault_proxy", "/play_123"])
        self.proxy.check_publishers()
        self.graph_state([], ["/trajectory_fault_proxy", "/extra_planner"])
        self.proxy.check_publishers()
        self.assertEqual(self.ros.logwarn.call_count, 2)
        self.graph_state([], ["/trajectory_fault_proxy"])
        self.ros.loginfo.reset_mock()
        self.proxy.check_publishers()
        self.proxy.check_publishers()
        self.ros.loginfo.assert_called_once_with(
            "Competing trajectory publishers no longer reported on %s", "/final_waypoints")

    def test_master_failure_warns_once_and_never_changes_forwarding(self):
        master = self.graph.Master.return_value
        master.getSystemState.side_effect = RuntimeError("master unavailable")
        self.proxy.check_publishers()
        self.proxy.check_publishers()
        self.assertEqual(self.ros.logwarn.call_count, 1)
        message = {"waypoints": []}
        self.proxy.trajectory_callback(message)
        self.proxy.publisher.publish.assert_called_once_with(message)
        master.getSystemState.side_effect = None
        self.graph_state([], ["/trajectory_fault_proxy"])
        self.proxy.check_publishers()
        self.assertFalse(self.proxy.graph_unavailable)

    def test_silent_source_does_not_cause_a_warning_or_command(self):
        self.graph_state([], ["/trajectory_fault_proxy"])
        self.proxy.check_publishers()
        self.ros.logwarn.assert_not_called()
        self.proxy.publisher.publish.assert_not_called()

    def test_worker_stops_at_shutdown(self):
        self.thread.assert_called_once_with(target=self.proxy.check_publishers_loop)
        self.assertTrue(self.proxy.worker.daemon)
        self.proxy.worker.start.assert_called_once_with()
        self.ros.on_shutdown.assert_called_once_with(self.proxy.stop)
        self.proxy.stop()
        self.assertTrue(self.proxy.stop_event.is_set())
        self.proxy.check_publishers_loop()
        self.graph.Master.return_value.getSystemState.assert_not_called()


class LaunchTests(unittest.TestCase):
    def read(self, relative):
        return ET.parse(os.path.join(PACKAGE, relative)).getroot()

    def test_only_behavior_selector_is_inside_remap_scope(self):
        for filename in ("launch/my_motion_planning.launch",
                         "template_launch_files/rp_my_motion_planning.launch"):
            root = self.read(filename)
            self.assertEqual(root.find("arg[@name='enable_trajectory_proxy']").get("default"), "false")
            self.assertEqual(root.findall("remap"), [])
            groups = [g for g in root.findall("group") if g.find("remap[@from='/final_waypoints']") is not None]
            self.assertEqual(len(groups), 1)
            group = groups[0]
            self.assertEqual([i.get("file") for i in group.findall("include")],
                             ["$(find op_local_planner)/launch/op_behavior_selector.launch"])
            self.assertEqual(group.findall("node"), [])
            expression = group.find("remap").get("to")[7:-1]
            for enabled, expected in ((False, "/final_waypoints"), (True, "/nominal/final_waypoints")):
                self.assertEqual(eval(expression, {"__builtins__": {}, "arg": lambda name: enabled}), expected)
            follower = root.find("node[@name='pure_pursuit']")
            self.assertEqual(follower.findall("remap"), [])
            include = root.find("include[@file='$(find adeye)/launch/fault_injection/trajectory_fault_proxy.launch']")
            self.assertEqual(include.get("if"), "$(arg enable_trajectory_proxy)")

    def test_proxy_has_one_output_and_no_restart_loop(self):
        root = self.read("launch/fault_injection/trajectory_fault_proxy.launch")
        self.assertEqual(len(root.findall("node")), 1)
        node = root.find("node")
        self.assertEqual(node.get("type"), "trajectory_fault_proxy.py")
        self.assertNotEqual(node.get("respawn"), "true")
        self.assertEqual({p.get("name"): p.get("value") for p in node.findall("param")},
                         {"input_topic": "/nominal/final_waypoints", "output_topic": "/final_waypoints"})

    def test_flag_is_forwarded_through_supported_wrappers(self):
        targets = {
            "manager_real_world_configured.launch": "manager_real_world.launch",
            "manager_real_world_sensor_faults.launch": "manager_real_world.launch",
            "manager_real_world_steering_acceleration_faults.launch": "manager_real_world.launch",
            "manager_real_world_all_faults.launch": "fault_injection/manager_real_world_sensor_faults.launch",
            "manager_offline_replay.launch": "fault_injection/offline_replay_processing.launch",
            "offline_replay_processing.launch": "my_motion_planning.launch"}
        for filename, target in targets.items():
            root = self.read("launch/fault_injection/" + filename)
            self.assertEqual(root.find("arg[@name='enable_trajectory_proxy']").get("default"), "false")
            include = next(i for i in root.iter("include") if i.get("file") == "$(find adeye)/launch/" + target)
            self.assertEqual(include.find("arg[@name='enable_trajectory_proxy']").get("value"),
                             "$(arg enable_trajectory_proxy)")

    def test_manager_gets_private_startup_flag_and_node_is_installed(self):
        root = self.read("launch/manager_real_world.launch")
        self.assertEqual(root.find("arg[@name='enable_trajectory_proxy']").get("default"), "false")
        self.assertEqual(root.find("node[@name='manager']/param[@name='enable_trajectory_proxy']").get("value"),
                         "$(arg enable_trajectory_proxy)")
        with open(os.path.join(PACKAGE, "CMakeLists.txt")) as source:
            self.assertIn("catkin_install_python(PROGRAMS\n  src/trajectory_fault_proxy.py", source.read())


class ManagerStartupTests(unittest.TestCase):
    def test_only_motion_planning_gets_optional_argument(self):
        with open(os.path.join(PACKAGE, "src", "manager.py")) as source:
            tree = ast.parse(source.read())
        tree.body = [node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "Feature"]
        for enabled in (False, True):
            factory = mock.Mock()
            namespace = {"FeatureControl": factory,
                         "rospy": types.SimpleNamespace(get_param=lambda name, default: enabled)}
            exec(compile(tree, "manager.py", "exec"), namespace)
            for name in ("Motion_Planning", "Localization", "SSMP"):
                factory.reset_mock()
                namespace["Feature"](name, "test.launch", 0, 5).createFeatureControl()
                if name == "Motion_Planning" and enabled:
                    factory.assert_called_once_with("test.launch", name, 0, 5,
                                                    launch_args=["enable_trajectory_proxy:=true"])
                else:
                    factory.assert_called_once_with("test.launch", name, 0, 5)

    def test_launch_arguments_survive_feature_restart(self):
        roslaunch = mock.Mock()
        roslaunch.rlutil.get_or_generate_uuid.return_value = "test_uuid"
        with mock.patch.dict(sys.modules, {"roslaunch": roslaunch, "rospy": mock.Mock()}):
            module = load_source("feature_control_proxy_test", "FeatureControl.py")
            for arguments in (None, ["enable_trajectory_proxy:=true"]):
                roslaunch.parent.ROSLaunchParent.reset_mock()
                feature = module.FeatureControl("test.launch", "Motion_Planning", 0, 0,
                                                launch_args=arguments)
                feature.start()
                feature.stop()
                feature.start()
                self.assertEqual(roslaunch.parent.ROSLaunchParent.call_count, 3)
                for call in roslaunch.parent.ROSLaunchParent.call_args_list:
                    if not arguments:
                        self.assertEqual(call.args, ("test_uuid", ["test.launch"]))
                        self.assertEqual(call.kwargs, {})
                    else:
                        self.assertEqual(call.args, ("test_uuid", []))
                        wrappers = call.kwargs["roslaunch_strs"]
                        self.assertEqual(len(wrappers), 1)
                        include = ET.fromstring(wrappers[0]).find("include")
                        self.assertEqual(include.get("file"), "test.launch")
                        self.assertEqual({arg.get("name"): arg.get("value") for arg in include.findall("arg")},
                                         {"enable_trajectory_proxy": "true"})

    def test_kinetic_filename_loading_and_xml_wrapper_survive_stop_and_start(self):
        loaded, parents = [], []
        class KineticParent:
            def __init__(self, run_id, roslaunch_files, roslaunch_strs=None):
                self.files = roslaunch_files
                self.xml = roslaunch_strs or []
                self.stopped = False
                parents.append(self)

            def start(self):
                for filename in self.files:
                    # This is the Kinetic formatting step that failed on the PX2.
                    "loading config file %s" % filename
                    loaded.append((filename, {}))
                for wrapper in self.xml:
                    include = ET.fromstring(wrapper).find("include")
                    loaded.append((include.get("file"),
                                   {arg.get("name"): arg.get("value") for arg in include.findall("arg")}))

            def shutdown(self):
                self.stopped = True

        roslaunch = mock.Mock()
        roslaunch.parent.ROSLaunchParent = KineticParent
        roslaunch.rlutil.get_or_generate_uuid.return_value = "test_uuid"
        with mock.patch.dict(sys.modules, {"roslaunch": roslaunch, "rospy": mock.Mock()}):
            module = load_source("feature_control_kinetic_test", "FeatureControl.py")
            for enabled in (False, True):
                for filename in (os.path.join(PACKAGE, "launch", "my_motion_planning.launch"),
                                 os.path.join(PACKAGE, "template_launch_files", "rp_my_motion_planning.launch")):
                    feature = module.FeatureControl(filename, "Motion_Planning", 0, 0,
                        launch_args=["enable_trajectory_proxy:=true"] if enabled else None)
                    feature.start()
                    first = feature.Launch
                    feature.stop()
                    self.assertTrue(first.stopped)
                    feature.start()
                    self.assertIsNot(feature.Launch, first)
                    for selected, arguments in loaded[-2:]:
                        self.assertEqual(selected, filename)
                        root = ET.parse(selected).getroot()
                        default = root.find("arg[@name='enable_trajectory_proxy']").get("default")
                        self.assertEqual(arguments.get("enable_trajectory_proxy", default), "true" if enabled else "false")
                        remap = next(group.find("remap") for group in root.findall("group")
                                     if group.find("remap[@from='/final_waypoints']") is not None)
                        target = eval(remap.get("to")[7:-1], {"__builtins__": {}, "arg": lambda name: enabled})
                        self.assertEqual(target, "/nominal/final_waypoints" if enabled else "/final_waypoints")
                        self.assertEqual(root.find("node[@name='pure_pursuit']").findall("remap"), [])
        self.assertTrue(all(isinstance(filename, str) for instance in parents for filename in instance.files))

    def test_wrapper_keeps_paths_and_argument_values_with_spaces_or_xml_characters(self):
        roslaunch = mock.Mock()
        filename = '/custom launch/plans & tests/"route".launch'
        arguments = ["enable_trajectory_proxy:=true", 'label:=left & right "test"', "empty:=", "expression:=a:=b"]
        with mock.patch.dict(sys.modules, {"roslaunch": roslaunch, "rospy": mock.Mock()}):
            module = load_source("feature_control_xml_test", "FeatureControl.py")
            module.FeatureControl(filename, "Motion_Planning", launch_args=arguments)
            call = roslaunch.parent.ROSLaunchParent.call_args
            self.assertEqual(call.args[1], [])
            include = ET.fromstring(call.kwargs["roslaunch_strs"][0]).find("include")
            self.assertEqual(include.get("file"), filename)
            self.assertEqual({arg.get("name"): arg.get("value") for arg in include.findall("arg")},
                             dict(item.split(":=", 1) for item in arguments))

    def test_bad_launch_arguments_are_reported_before_starting_a_parent(self):
        roslaunch = mock.Mock()
        with mock.patch.dict(sys.modules, {"roslaunch": roslaunch, "rospy": mock.Mock()}):
            module = load_source("feature_control_bad_argument_test", "FeatureControl.py")
            for argument in ("enable_trajectory_proxy", ":=true"):
                with self.assertRaisesRegex(ValueError, "name:=value"):
                    module.FeatureControl("test.launch", "Motion_Planning", launch_args=[argument])
            roslaunch.parent.ROSLaunchParent.assert_not_called()


if __name__ == "__main__":
    unittest.main()
