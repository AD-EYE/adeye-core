"""Run whole synthetic test sessions through the proxy, RViz copies and file logger."""
import copy
import json
import os
import types
import unittest
import xml.etree.ElementTree as ET
from unittest import mock

import test_fault_logger as logger_fixtures
import test_trajectory_fault_proxy as proxy_fixtures
import test_trajectory_shift_session as session_fixtures
from test_trajectory_shift import lane, positions


class LifecycleTests(unittest.TestCase):
    def setUp(self):
        proxy_fixtures.PassThroughTests.setUp(self)
        self.proxy = self.module.TrajectoryFaultProxy()
        logger = logger_fixtures.FaultLoggerTests()
        self.addCleanup(logger.doCleanups)
        logger.setUp()
        self.logger = logger
        self.proxy.event_pub.publish.side_effect = logger.node.trajectoryFaultEventCallback

    ad = session_fixtures.AdapterTests.ad
    ready = session_fixtures.AdapterTests.ready
    request = session_fixtures.AdapterTests.request

    def events(self):
        return [json.loads(call.args[0].data) for call in self.proxy.event_pub.publish.call_args_list]

    def run_rolling_lifecycle(self, shift):
        self.ready()
        initial = self.request(shift_m=shift)
        self.assertTrue(self.proxy.last_request["accepted"])
        for start in range(1, 81):
            source = session_fixtures.straight(start, start + 31)
            untouched = copy.deepcopy(source)
            self.proxy.trajectory_callback(source)
            output = self.proxy.publisher.publish.call_args.args[0]
            self.assertEqual(source, untouched)
            for original, changed in zip(source.waypoints, output.waypoints):
                x = original.pose.pose.position.x
                fraction = max(0.0, min(1.0, (x - 2.0) / 10.0))
                expected = shift * fraction ** 3 * (10 - 15 * fraction + 6 * fraction ** 2)
                self.assertAlmostEqual(changed.pose.pose.position.y, expected)
                self.assertEqual(changed.pose.pose.position.x, x)
                self.assertEqual(changed.twist, original.twist)
                self.assertEqual(changed.gid, original.gid)
                self.assertEqual(changed.lane_id, original.lane_id)
                q = changed.pose.pose.orientation
                self.assertAlmostEqual(sum(getattr(q, k) ** 2 for k in ("x", "y", "z", "w")), 1.0)
            displayed = self.proxy.output_path_pub.publish.call_args.args[0]
            self.assertEqual([(p.pose.position.x, p.pose.position.y) for p in displayed.poses], positions(output))
        last_nominal = copy.deepcopy(self.proxy.session.last_good_nominal)
        self.ad("FAULT", 2, brake_interrupt=1)
        self.assertEqual(self.proxy.session.state, "TAKEN_OVER")
        self.assertEqual(self.proxy.publisher.publish.call_args.args[0], last_nominal)
        self.ros.set_param.assert_called_with(self.proxy.marker_param, False)
        count = self.proxy.publisher.publish.call_count
        self.ad("ENGAGED", 3)
        self.proxy.request_callback(types.SimpleNamespace(data=json.dumps(initial)))
        self.assertEqual(self.proxy.publisher.publish.call_count, count)
        self.assertEqual(self.proxy.session.state, "TAKEN_OVER")
        events = self.events()
        self.assertEqual([e["event"] for e in events], ["activated", "test_ended"])
        self.assertEqual(events[-1]["shift_m"], shift)
        with open(self.logger.node.fault_log_path) as saved:
            text = saved.read()
        self.assertIn("TRAJECTORY:activated", text)
        self.assertIn("TRAJECTORY:test_ended", text)
        self.assertEqual(len(self.logger.published), 4)

    def test_left_shift_complete_lifecycle(self):
        self.run_rolling_lifecycle(0.8)

    def test_right_shift_complete_lifecycle(self):
        self.run_rolling_lifecycle(-0.8)

    def test_invalid_update_holds_last_display_then_resumes_same_test(self):
        self.ready()
        self.request()
        shown = self.proxy.output_path_pub.publish.call_args.args[0]
        count = self.proxy.publisher.publish.call_count
        for _ in range(20):
            self.proxy.trajectory_callback(lane([]))
        self.assertEqual(self.proxy.publisher.publish.call_count, count)
        self.assertIs(self.proxy.output_path_pub.publish.call_args.args[0], shown)
        self.assertEqual([e["event"] for e in self.events()].count("update_rejected"), 1)
        self.proxy.trajectory_callback(session_fixtures.straight(1, 32))
        self.assertEqual(self.proxy.session.state, "ACTIVE")
        self.assertEqual(positions(self.proxy.publisher.publish.call_args.args[0])[-1][1], 2.0)
        self.assertEqual([e["event"] for e in self.events()].count("updates_resumed"), 1)

    def test_silence_and_paused_clock_never_generate_commands(self):
        self.ready()
        self.request()
        count = self.proxy.publisher.publish.call_count
        self.proxy.input_received = 10
        with mock.patch.object(self.module.time, "time", return_value=1000):
            for _ in range(30):
                self.proxy.check_input_information()
                self.proxy.publish_status()
        self.assertEqual(self.proxy.publisher.publish.call_count, count)
        self.assertEqual(self.proxy.session.state, "ACTIVE")
        self.assertEqual([e["event"] for e in self.events()].count("input_missing"), 1)
        self.proxy.trajectory_callback(session_fixtures.straight(1, 32))
        self.proxy.check_input_information()
        self.assertEqual([e["event"] for e in self.events()].count("input_resumed"), 1)

    def test_new_goal_does_not_remove_active_shift_and_cannot_reuse_old_token(self):
        self.ready()
        old_token = self.proxy.activation_token
        self.proxy.goal_callback(None)
        self.request(activation_token=old_token)
        self.assertFalse(self.proxy.last_request["accepted"])
        self.request(request_id="b" * 32)
        self.assertTrue(self.proxy.last_request["accepted"])
        self.proxy.goal_callback(None)
        self.proxy.trajectory_callback(session_fixtures.straight(1, 32))
        self.assertEqual(self.proxy.session.state, "ACTIVE")
        self.assertEqual(positions(self.proxy.publisher.publish.call_args.args[0])[-1][1], 2.0)

    def test_logger_failure_does_not_change_takeover_or_forwarding(self):
        self.logger.node.fault_log.close()
        with mock.patch.object(self.logger.node, "_open_new_fault_log", side_effect=IOError("disk full")):
            self.ready()
            self.request()
            self.assertEqual(self.proxy.session.state, "ACTIVE")
            self.ad("FAULT", 2)
        self.assertEqual(self.proxy.session.state, "TAKEN_OVER")
        self.assertEqual(positions(self.proxy.publisher.publish.call_args.args[0])[-1][1], 0)
        self.assertTrue(self.logger.warnings)
        self.assertEqual(len(self.logger.published), 4)

    def test_custom_restart_marker_does_not_touch_real_test_flag(self):
        marker = "/trajectory_validation/active_marker"
        self.ros.get_param.side_effect = lambda name, default: (
            marker if name == "~active_marker_param" else True if name == marker else default)
        proxy = self.module.TrajectoryFaultProxy()
        proxy.trajectory_callback(session_fixtures.straight())
        proxy.publisher.publish.assert_not_called()
        proxy.ad_callback(types.SimpleNamespace(data=json.dumps(dict(
            source="ros2can", state="FAULT", ad_mode_state=0, wall_time_s=2))))
        self.ros.set_param.assert_called_with(marker, False)
        proxy.trajectory_callback(session_fixtures.straight())
        self.assertEqual(proxy.session.state, "TAKEN_OVER")
        proxy.publisher.publish.assert_called_once()


class RosTestIsolationTests(unittest.TestCase):
    def test_ros_test_remaps_all_fault_and_vehicle_topics(self):
        package = os.path.join(os.path.dirname(__file__), "..")
        root = ET.parse(os.path.join(package, "tests", "trajectory_fault_proxy.test")).getroot()
        nodes = root.findall(".//node")
        self.assertEqual(len(nodes), 1)
        node = nodes[0]
        self.assertEqual(node.get("type"), "trajectory_fault_proxy.py")
        params = {p.get("name"): p.get("value") for p in node.findall("param")}
        self.assertTrue(all(value.startswith("/trajectory_validation/") for value in params.values()))
        remaps = {r.get("from"): r.get("to") for r in node.findall("remap")}
        expected = {"/current_pose", "/adeye/vehicle_fault_status", "/move_base_simple/goal",
                    "/adeye/trajectory_fault_request", "/adeye/trajectory_fault_status",
                    "/adeye/trajectory_fault_reply", "/adeye/trajectory_fault_events",
                    "/adeye/trajectory_fault/original_path", "/adeye/trajectory_fault/output_path"}
        self.assertEqual(set(remaps), expected)
        self.assertTrue(all(value.startswith("/trajectory_validation/") for value in remaps.values()))


if __name__ == "__main__":
    unittest.main()
