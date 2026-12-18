"""Check GNSS launch ownership and Kinetic's two-argument warning calls."""
import ast
import os
import threading
import types
import unittest
import xml.etree.ElementTree as ET
from unittest import mock


PACKAGE = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def tree(relative):
    with open(os.path.join(PACKAGE, relative)) as source:
        return ast.parse(source.read())


def load_class(relative, name, namespace):
    owner = next(node for node in tree(relative).body if isinstance(node, ast.ClassDef) and node.name == name)
    exec(compile(ast.Module(body=[owner], type_ignores=[]), relative, "exec"), namespace)
    return namespace[name]


def launch(relative):
    return ET.parse(os.path.join(PACKAGE, "launch", relative)).getroot()


def included_argument(root, target, name):
    include = next(item for item in root.iter("include") if item.get("file", "").endswith("/" + target))
    return next(item.get("value") for item in include.findall("arg") if item.get("name") == name)


def resolve(value, arguments):
    if value.startswith("$(arg "):
        return arguments[value[6:-1]]
    if value.startswith("$(eval "):
        return eval(value[7:-1], {"__builtins__": {}}, {"arg": arguments.__getitem__})
    return value


class GnssStartupTests(unittest.TestCase):
    def test_sensing_and_its_template_each_own_one_broadcaster(self):
        for relative in ["launch/my_sensing.launch", "template_launch_files/rp_my_sensing.launch"]:
            root = ET.parse(os.path.join(PACKAGE, relative)).getroot()
            includes = [item for item in root.iter("include")
                        if item.get("file", "").endswith("/gnss_broadcaster.launch")]
            self.assertEqual(len(includes), 1)
        nodes = launch("gnss_broadcaster.launch").findall("node")
        self.assertEqual(len(nodes), 1)
        self.assertEqual(nodes[0].get("name"), "gnss_broadcaster")
        with open(os.path.join(PACKAGE, "src", "manager.py")) as source:
            manager = source.read()
        self.assertLess(manager.index('features["Map"] ='), manager.index('features["Sensing"] ='))

    def test_base_managers_reset_the_selected_input_to_normal_by_default(self):
        for filename in ["manager_real_world.launch", "manager_simulation.launch"]:
            root = launch(filename)
            argument = root.find("arg[@name='gnss_broadcaster_input_topic']")
            self.assertEqual(argument.get("default"), "/fix")
            setting = root.find("param[@name='/gnss_broadcaster/input_topic']")
            self.assertEqual(setting.get("value"), "$(arg gnss_broadcaster_input_topic)")
            self.assertFalse(any(item.get("file", "").endswith("/gnss_broadcaster.launch")
                                 for item in root.iter("include")))

    def test_configured_manager_selects_the_matching_input_without_starting_another_node(self):
        root = launch("fault_injection/manager_real_world_configured.launch")
        value = included_argument(root, "manager_real_world.launch", "gnss_broadcaster_input_topic")
        output = root.find("node[@name='sensor_fault_injection_manager']/param[@name='gnss_output_topic']").get("value")
        self.assertEqual(resolve(value, {"enable_gnss_path": True}), output)
        self.assertEqual(resolve(value, {"enable_gnss_path": False}), "/fix")
        self.assertFalse(any(item.get("file", "").endswith("/gnss_broadcaster.launch") for item in root.iter("include")))

    def test_sensor_modules_follow_custom_fault_output_names(self):
        for filename, node_name in [("manager_real_world_gnss_faults.launch", "gnss_fault_injection_manager"),
                                    ("manager_real_world_sensor_faults.launch", "sensor_fault_injection_manager")]:
            root = launch("fault_injection/" + filename)
            value = included_argument(root, "manager_real_world.launch", "gnss_broadcaster_input_topic")
            output = root.find("node[@name='%s']/param[@name='gnss_output_topic']" % node_name).get("value")
            for topic in ["/adeye/fault_injection/fix", "/custom/faulted_fix"]:
                settings = {"faulted_gnss_topic": topic}
                self.assertEqual(resolve(value, settings), resolve(output, settings))
            self.assertFalse(any(item.get("file", "").endswith("/gnss_broadcaster.launch") for item in root.iter("include")))

    def test_simulation_uses_the_same_single_owner_and_optional_fault_route(self):
        root = launch("fault_injection/manager_simulation_sensor_faults.launch")
        value = included_argument(root, "manager_simulation.launch", "gnss_broadcaster_input_topic")
        self.assertEqual(resolve(value, {"enable_gnss_broadcaster": True}), "/adeye/fault_injection/fix")
        self.assertEqual(resolve(value, {"enable_gnss_broadcaster": False}), "/fix")
        self.assertFalse(any(item.get("file", "").endswith("/gnss_broadcaster.launch") for item in root.iter("include")))

    def test_standalone_adapter_keeps_its_remapping_after_previous_manager_settings(self):
        root = launch("fault_injection/sensor_fault_injection_adapters.launch")
        self.assertEqual(root.find("param[@name='/gnss_broadcaster/input_topic']").get("value"), "/fix")
        group = next(group for group in root.findall("group") if group.find("include") is not None)
        self.assertEqual(group.find("remap").get("from"), "/fix")
        self.assertEqual(group.find("remap").get("to"), "/adeye/fault_injection/fix")

    def test_broadcaster_subscribes_only_to_the_chosen_input(self):
        for params, expected in [({}, "/fix"), ({"~input_topic": "/adeye/fault_injection/fix"}, "/adeye/fault_injection/fix"),
                                 ({"~input_topic": "/custom/fix"}, "/custom/fix")]:
            subscriptions, publications = [], []
            ros = types.SimpleNamespace(get_param=lambda name, default=None: params.get(name, default),
                Subscriber=lambda topic, *args: subscriptions.append(topic),
                Publisher=lambda topic, *args, **kwargs: publications.append(topic))
            namespace = dict(rospy=ros, PoseStamped=types.SimpleNamespace, NavSatFix=object,
                             PoseWithCovarianceStamped=object,
                             tf=types.SimpleNamespace(TransformListener=lambda: object()))
            broadcaster = load_class("src/gnss_broadcaster.py", "GnssBroadcaster", namespace)(59.36, [18.06, 59.36])
            self.assertEqual(subscriptions, [expected])
            self.assertEqual(publications, ["/gnss_pose", "/initialpose"])
            self.assertEqual(broadcaster.standard_parallel, 59.36)
            self.assertEqual(broadcaster.map_origin, [18.06, 59.36])


class KineticLoggingTests(unittest.TestCase):
    def test_all_throttled_logging_calls_in_fault_backends_use_two_arguments(self):
        filenames = ["fault_injections/SensorFaultInjectionManager.py", "fault_injections/FaultInjectionManager.py",
                     "trajectory_fault_proxy.py", "cyclist_preview_node.py", "cyclist_live_control.py"]
        calls = 0
        for filename in filenames:
            for node in ast.walk(tree("src/" + filename)):
                if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr.endswith("_throttle"):
                    calls += 1
                    self.assertEqual(len(node.args), 2, "%s:%d" % (filename, node.lineno))
                    self.assertEqual(node.keywords, [])
        self.assertEqual(calls, 8)

    def test_missing_and_stale_sensor_inputs_only_produce_compatible_warnings(self):
        warnings = []
        ros = types.SimpleNamespace(logwarn_throttle=lambda period, message: warnings.append((period, message)))
        namespace = dict(rospy=ros, time=types.SimpleNamespace(time=lambda: 100))
        manager = load_class("src/fault_injections/SensorFaultInjectionManager.py", "SensorFaultInjectionManager", namespace)
        node = manager.__new__(manager)
        node._lock = threading.RLock()
        node.availability = None
        node.fault_deadline = node.active_fault = None
        node.enable_gnss = node.enable_lidar = True
        node.sensor_input_timeout_s = 2
        node.last_gnss_input_time = node.last_lidar_input_time = 90
        node._clear_sensor_faults = mock.Mock()
        node._publish_status = mock.Mock()
        for seen in [False, True]:
            node.gnss_input_seen = node.lidar_input_seen = seen
            node.health_watchdog_callback(None)
            expected = "not updated" if seen else "not arrived"
            self.assertIn("GNSS data has %s for 10.0 s" % expected, warnings[-2][1])
            self.assertIn("LiDAR data has %s for 10.0 s" % expected, warnings[-1][1])
        node.enable_gnss = node.enable_lidar = False
        node.health_watchdog_callback(None)
        self.assertEqual(len(warnings), 4)
        node._clear_sensor_faults.assert_not_called()
        node._publish_status.assert_not_called()
        self.assertIsNone(node.active_fault)

    def test_trajectory_event_failure_is_warning_only(self):
        warnings = []
        namespace = dict(json=__import__("json"), time=types.SimpleNamespace(time=lambda: 100))
        proxy = load_class("src/trajectory_fault_proxy.py", "TrajectoryFaultProxy", namespace)
        node = proxy.__new__(proxy)
        node.rospy = types.SimpleNamespace(logwarn_throttle=lambda period, message: warnings.append((period, message)))
        node.String = lambda **kwargs: types.SimpleNamespace(**kwargs)
        node.event_number = 0
        node.boot_id, node.active_request_id = "boot", "request"
        node.session = types.SimpleNamespace(engine=None, state="IDLE", vehicle_state="ENABLED")
        node.event_pub = mock.Mock()
        node.event_pub.publish.side_effect = RuntimeError("event connection closed")
        node.record_event("test", "Testing error reporting")
        self.assertEqual(warnings, [(10.0, "Could not publish trajectory event: event connection closed")])
        self.assertEqual(node.session.state, "IDLE")

    def test_preview_error_reporting_does_not_kill_its_update_loop(self):
        warnings, ticks = [], []
        namespace = {}
        preview = load_class("src/cyclist_preview_node.py", "CyclistPreviewNode", namespace)
        node = preview.__new__(preview)
        node.ros = types.SimpleNamespace(logwarn_throttle=lambda period, message: warnings.append((period, message)))
        stopped = []
        node.stop_event = types.SimpleNamespace(is_set=lambda: bool(stopped), wait=lambda seconds: stopped.append(True))
        def fail_tick():
            ticks.append(True)
            raise RuntimeError("preview update failed")
        node.tick = fail_tick
        node.run()
        self.assertEqual(ticks, [True])
        self.assertEqual(warnings, [(5.0, "Cyclist preview update failed: preview update failed")])


if __name__ == "__main__":
    unittest.main()
