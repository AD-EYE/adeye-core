"""RViz and event logging must not change the command path."""
import copy
import json
import unittest
from unittest import mock

import test_trajectory_fault_proxy as fixtures
from test_trajectory_shift import lane


class VisualizationTests(unittest.TestCase):
    def setUp(self):
        fixtures.PassThroughTests.setUp(self)
        self.proxy = self.module.TrajectoryFaultProxy()

    def test_visual_copies_use_map_and_do_not_change_lane(self):
        message = lane([(0, 0), (1, 0), (2, 0)], frame="")
        original = copy.deepcopy(message)
        self.proxy.trajectory_callback(message)
        self.assertEqual(message, original)
        self.proxy.publisher.publish.assert_called_once_with(message)
        for publisher in (self.proxy.original_path_pub, self.proxy.output_path_pub):
            path = publisher.publish.call_args[0][0]
            self.assertEqual(path.header.frame_id, "map")
            self.assertEqual(len(path.poses), 3)
            self.assertEqual(path.poses[1].pose.position.x, 1)
            self.assertEqual(path.poses[1].header.frame_id, "map")

    def test_bad_visual_data_does_not_stop_pass_through(self):
        message = lane([(0, 0), (float("nan"), 0)])
        self.proxy.trajectory_callback(message)
        self.proxy.publisher.publish.assert_called_once_with(message)
        self.assertIn("original", self.proxy.visual_errors)
        self.assertEqual(self.proxy.original_path_pub.publish.call_args[0][0].poses, [])
        self.proxy.output_path_pub.publish.assert_not_called()

    def test_missing_input_logs_once_without_sending_commands(self):
        with mock.patch.object(self.module.time, "time", return_value=self.proxy.started_at + 3):
            for _ in range(10):
                self.proxy.check_input_information()
        self.assertEqual(self.proxy.event_pub.publish.call_count, 1)
        self.proxy.publisher.publish.assert_not_called()
        event = json.loads(self.proxy.event_pub.publish.call_args[0][0].data)
        self.assertEqual(event["event"], "input_missing")
        self.proxy.input_received = self.proxy.started_at + 3
        with mock.patch.object(self.module.time, "time", return_value=self.proxy.started_at + 3):
            self.proxy.check_input_information()
            self.proxy.check_input_information()
        self.assertEqual(self.proxy.event_pub.publish.call_count, 2)

    def test_event_publish_failure_does_not_stop_lane(self):
        self.proxy.event_pub.publish.side_effect = RuntimeError("connection lost")
        self.proxy.record_event("example", "example")
        message = lane([(0, 0), (1, 0)])
        self.proxy.trajectory_callback(message)
        self.proxy.publisher.publish.assert_called_once_with(message)

    def test_event_ids_are_unique_and_include_settings(self):
        self.proxy.session.engine = mock.Mock(shift_m=2.0, transition_length_m=8.0)
        self.proxy.record_event("activated", "test")
        self.proxy.record_event("test_ended", "left ENGAGED")
        events = [json.loads(call.args[0].data) for call in self.proxy.event_pub.publish.call_args_list]
        self.assertNotEqual(events[0]["event_id"], events[1]["event_id"])
        self.assertEqual(events[0]["shift_m"], 2.0)
        self.assertEqual(events[1]["transition_length_m"], 8.0)


if __name__ == "__main__":
    unittest.main()
