"""Simulate activation, rolling planner messages and takeover without a car."""
import copy
import json
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from trajectory_shift_session import TrajectoryShiftSession
from test_trajectory_shift import lane, positions
import test_trajectory_fault_proxy as proxy_tests


def straight(start=0, stop=21):
    return lane([(float(x), 0.0) for x in range(start, stop)])


class SessionTests(unittest.TestCase):
    def ready(self):
        session = TrajectoryShiftSession()
        session.trajectory(straight())
        session.set_pose(2.0, 0.0)
        session.observe_ad("ENGAGED")
        return session

    def activate(self, session):
        return session.commit_activation(session.prepare_activation(2.0, 10.0))

    def test_requires_engagement_pose_and_path(self):
        for missing in ("ad", "pose", "path"):
            session = self.ready()
            if missing == "ad": session.observe_ad("ENABLED")
            if missing == "pose": session.pose = None
            if missing == "path": session.nominal = None
            with self.assertRaises(ValueError):
                session.prepare_activation(2, 10)
            self.assertEqual(session.state, "INACTIVE")

    def test_prepare_does_not_activate_until_committed(self):
        session = self.ready()
        prepared = session.prepare_activation(2, 10)
        self.assertEqual(session.state, "INACTIVE")
        session.commit_activation(prepared)
        self.assertEqual(session.state, "ACTIVE")

    def test_activation_anchors_transition_at_car_position(self):
        session = self.ready()
        result = self.activate(session)
        self.assertEqual(positions(result)[2], (2, 0))
        self.assertEqual(positions(result)[7], (7, 1))
        self.assertEqual(positions(result)[12], (12, 2))

    def test_rolling_paths_do_not_restart_transition_or_accumulate_shift(self):
        session = self.ready()
        first = self.activate(session)
        for start in range(1, 41):
            source = straight(start, start + 21)
            result = session.trajectory(source)
            self.assertIsNotNone(result)
            self.assertEqual(positions(source)[0][1], 0)
            expected = 0 if start <= 2 else 2 if start >= 12 else None
            if expected is not None:
                self.assertEqual(positions(result)[0][1], expected)
            if start < 21:
                self.assertAlmostEqual(positions(result)[0][1], positions(first)[start][1])

    def test_same_full_path_republication_does_not_drift(self):
        session = self.ready()
        first = self.activate(session)
        for _ in range(10):
            self.assertEqual(session.trajectory(straight()), first)

    def test_small_backwards_changes_do_not_move_anchor(self):
        session = self.ready()
        self.activate(session)
        for start in (1.0, 0.75, 1.0, 0.75, 1.0, 2.0):
            result = session.trajectory(lane([(start + x, 0.0) for x in range(21)]))
            self.assertIsNotNone(result)
            self.assertAlmostEqual(session.start_distance, start - 2.0)

    def test_second_activation_is_rejected(self):
        session = self.ready()
        self.activate(session)
        with self.assertRaises(ValueError):
            session.prepare_activation(-2, 5)
        self.assertEqual(session.engine.shift_m, 2)

    def test_invalid_update_rejected_without_state_or_anchor_reset(self):
        session = self.ready()
        self.activate(session)
        anchor = session.start_distance
        self.assertIsNone(session.trajectory(lane([])))
        self.assertEqual(session.state, "ACTIVE")
        self.assertEqual(session.start_distance, anchor)
        self.assertIn("driver takeover required", session.reason)
        self.assertIsNotNone(session.trajectory(straight(1, 22)))

    def test_unmatched_and_reversed_updates_rejected(self):
        for points in ([(0, 20), (10, 20)], [(10, 0), (0, 0)]):
            session = self.ready()
            self.activate(session)
            self.assertIsNone(session.trajectory(lane(points)))
            self.assertEqual(session.state, "ACTIVE")

    def test_takeover_releases_only_last_good_nominal(self):
        for state in ("ENABLED", "FAULT", "INITIALIZING"):
            session = self.ready()
            original = copy.deepcopy(session.nominal)
            self.activate(session)
            session.trajectory(lane([]))
            released = session.observe_ad(state)
            self.assertEqual(released, original)
            self.assertEqual(session.state, "TAKEN_OVER")
            self.assertIsNone(session.engine)
            session.observe_ad("ENGAGED")
            self.assertEqual(session.state, "TAKEN_OVER")
            self.assertEqual(session.trajectory(straight()), straight())

    def test_takeover_requires_new_inputs_before_another_test(self):
        session = self.ready()
        self.activate(session)
        session.observe_ad("FAULT")
        session.observe_ad("ENGAGED")
        with self.assertRaises(ValueError):
            session.prepare_activation(2, 10)
        session.trajectory(straight())
        session.set_pose(2, 0)
        self.activate(session)
        self.assertEqual(session.state, "ACTIVE")

    def test_restart_does_not_restore_normal_path_during_engagement(self):
        session = TrajectoryShiftSession(interrupted=True)
        session.observe_ad("ENGAGED")
        self.assertIsNone(session.trajectory(straight()))
        self.assertEqual(session.state, "ACTIVE")
        self.assertIn("RESTARTED", session.reason)
        session.observe_ad("ENABLED")
        self.assertEqual(session.state, "TAKEN_OVER")
        self.assertIsNotNone(session.trajectory(straight()))

    def test_unknown_or_invalid_status_does_not_end_active_test(self):
        session = self.ready()
        self.activate(session)
        session.ad_valid = False
        self.assertIsNotNone(session.trajectory(straight()))
        self.assertEqual(session.state, "ACTIVE")

    def test_zero_shift_and_bad_activation_pose_are_rejected(self):
        session = self.ready()
        with self.assertRaises(ValueError): session.prepare_activation(0, 10)
        session.set_pose(2, 20)
        with self.assertRaises(ValueError): session.prepare_activation(2, 10)


class AdapterTests(unittest.TestCase):
    def setUp(self):
        proxy_tests.PassThroughTests.setUp(self)
        self.proxy = self.module.TrajectoryFaultProxy()

    def ad(self, state="ENGAGED", stamp=1, **fields):
        data = dict(state=state, source="ros2can", wall_time_s=stamp,
                    ad_mode_state=1 if state == "ENGAGED" else 0)
        data.update(fields)
        self.proxy.ad_callback(types.SimpleNamespace(data=json.dumps(data)))

    def ready(self):
        self.proxy.trajectory_callback(straight())
        pose = types.SimpleNamespace(header=types.SimpleNamespace(frame_id="map"),
                                     pose=types.SimpleNamespace(position=types.SimpleNamespace(x=2, y=0)))
        self.proxy.pose_callback(pose)
        self.ad()

    def request(self, **fields):
        data = dict(schema_version=1, request_id="a" * 32, boot_id=self.proxy.boot_id,
                    activation_token=self.proxy.activation_token, action="activate",
                    shift_m=2.0, transition_length_m=10.0)
        data.update(fields)
        self.proxy.request_callback(types.SimpleNamespace(data=json.dumps(data)))
        return data

    def test_manual_request_activates_and_publishes_shift(self):
        self.ready()
        self.request()
        self.assertEqual(self.proxy.session.state, "ACTIVE")
        self.ros.set_param.assert_called_with(self.proxy.marker_param, True)
        self.assertEqual(positions(self.proxy.publisher.publish.call_args.args[0])[12], (12, 2))
        self.assertTrue(self.proxy.last_request["accepted"])

    def test_duplicate_request_never_reactivates_after_takeover(self):
        self.ready()
        data = self.request()
        self.ad("FAULT", 2)
        self.ad("ENGAGED", 3)
        self.proxy.request_callback(types.SimpleNamespace(data=json.dumps(data)))
        self.assertEqual(self.proxy.session.state, "TAKEN_OVER")

    def test_previous_goal_token_and_previous_boot_are_rejected(self):
        for field in ("boot_id", "activation_token"):
            self.ready()
            self.request(**{field: "old"})
            self.assertFalse(self.proxy.last_request["accepted"])
            self.assertEqual(self.proxy.session.state, "INACTIVE")

    def test_new_goal_invalidates_pending_request_but_not_active_shift(self):
        self.ready()
        previous = self.proxy.activation_token
        self.proxy.goal_callback(None)
        self.request(activation_token=previous)
        self.assertEqual(self.proxy.session.state, "INACTIVE")
        self.request(request_id="b" * 32)
        self.proxy.goal_callback(None)
        self.assertEqual(self.proxy.session.state, "ACTIVE")

    def test_invalid_active_update_sends_neither_nominal_nor_stop(self):
        self.ready()
        self.request()
        self.proxy.publisher.publish.reset_mock()
        self.proxy.trajectory_callback(lane([]))
        self.proxy.publisher.publish.assert_not_called()
        self.assertEqual(self.proxy.session.state, "ACTIVE")
        status = json.loads(self.proxy.status_pub.publish.call_args.args[0].data)
        self.assertIn("driver takeover required", status["reason"])

    def test_event_log_covers_activation_rejection_and_takeover_with_settings(self):
        self.ready()
        self.request()
        self.request(request_id="b" * 32)
        self.ad("FAULT", 3, brake_interrupt=1)
        events = [json.loads(call.args[0].data) for call in self.proxy.event_pub.publish.call_args_list]
        events = [event for event in events if event["event"] in
                  ("activated", "activation_rejected", "test_ended")]
        self.assertEqual([event["event"] for event in events],
                         ["activated", "activation_rejected", "test_ended"])
        self.assertEqual(events[0]["shift_m"], events[-1]["shift_m"])
        self.assertEqual(events[-1]["vehicle_state_after"], "FAULT")
        self.assertEqual(events[0]["test_request_id"], events[-1]["test_request_id"])

    def test_intervention_flag_alone_does_not_restore_nominal(self):
        self.ready()
        self.request()
        self.proxy.publisher.publish.reset_mock()
        self.ad("ENGAGED", 2, brake_interrupt=1)
        self.assertEqual(self.proxy.session.state, "ACTIVE")
        self.proxy.publisher.publish.assert_not_called()
        self.ad("FAULT", 3, brake_interrupt=1)
        self.assertEqual(self.proxy.session.state, "TAKEN_OVER")
        self.assertEqual(positions(self.proxy.publisher.publish.call_args.args[0])[12], (12, 0))

    def test_older_and_malformed_status_do_not_end_active_test(self):
        self.ready()
        self.request()
        self.ad("FAULT", 0)
        self.proxy.ad_callback(types.SimpleNamespace(data="not json"))
        self.assertEqual(self.proxy.session.state, "ACTIVE")
        self.assertFalse(self.proxy.session.ad_valid)

    def test_no_activation_without_valid_engagement(self):
        self.proxy.trajectory_callback(straight())
        self.request()
        self.assertFalse(self.proxy.last_request["accepted"])
        self.assertEqual(self.proxy.session.state, "INACTIVE")

    def test_pending_gui_ad_request_is_not_confirmed_engagement(self):
        self.ready()
        self.ad("ENGAGED", 2, ad_mode_state=0)
        self.request()
        self.assertFalse(self.proxy.last_request["accepted"])
        self.assertEqual(self.proxy.session.state, "INACTIVE")

    def test_can_status_alone_does_not_restore_path_before_software_disengages(self):
        self.ready()
        self.request()
        self.proxy.publisher.publish.reset_mock()
        self.ad("ENGAGED", 2, ad_mode_state=0)
        self.assertEqual(self.proxy.session.state, "ACTIVE")
        self.proxy.publisher.publish.assert_not_called()

    def test_request_from_before_engagement_is_not_accepted_later(self):
        self.ready()
        self.ad("ENABLED", 2)
        old_token = self.proxy.activation_token
        self.ad("ENGAGED", 3)
        self.request(activation_token=old_token)
        self.assertEqual(self.proxy.session.state, "INACTIVE")

    def test_marker_write_failure_prevents_activation(self):
        self.ready()
        self.ros.set_param.side_effect = RuntimeError("master unavailable")
        self.request()
        self.assertEqual(self.proxy.session.state, "INACTIVE")
        self.assertFalse(self.proxy.last_request["accepted"])

    def test_cancel_during_engagement_does_not_restore_original(self):
        self.ready()
        self.request()
        self.proxy.publisher.publish.reset_mock()
        self.request(request_id="b" * 32, action="cancel")
        self.assertEqual(self.proxy.session.state, "ACTIVE")
        self.proxy.publisher.publish.assert_not_called()

    def test_latched_request_is_rejected(self):
        self.ready()
        data = dict(schema_version=1, request_id="a" * 32, boot_id=self.proxy.boot_id,
                    activation_token=self.proxy.activation_token, action="activate",
                    shift_m=2, transition_length_m=10)
        self.proxy.request_callback(types.SimpleNamespace(data=json.dumps(data),
                                                         _connection_header={"latching": "1"}))
        self.assertEqual(self.proxy.session.state, "INACTIVE")

    def test_malformed_requests_do_not_crash_or_activate(self):
        self.ready()
        for bad_id in ([], {}, 1, None, "short"):
            self.request(request_id=bad_id)
            self.assertFalse(self.proxy.last_request["accepted"])
            self.assertEqual(self.proxy.session.state, "INACTIVE")
        for text in ("not json", "[]", "null"):
            self.proxy.request_callback(types.SimpleNamespace(data=text))
            self.assertFalse(self.proxy.last_request["accepted"])
            self.assertEqual(self.proxy.session.state, "INACTIVE")

    def test_restart_with_saved_marker_withholds_output_until_disengagement(self):
        self.ros.get_param.side_effect = lambda name, default: True if name == "/adeye/trajectory_shift_active" else default
        proxy = self.module.TrajectoryFaultProxy()
        proxy.trajectory_callback(straight())
        proxy.publisher.publish.assert_not_called()
        proxy.ad_callback(types.SimpleNamespace(data=json.dumps(dict(
            source="ros2can", state="ENGAGED", ad_mode_state=1, wall_time_s=1))))
        proxy.trajectory_callback(straight())
        proxy.publisher.publish.assert_not_called()
        proxy.ad_callback(types.SimpleNamespace(data=json.dumps(dict(
            source="ros2can", state="ENABLED", ad_mode_state=0, wall_time_s=2))))
        proxy.trajectory_callback(straight())
        self.assertEqual(proxy.session.state, "TAKEN_OVER")
        proxy.publisher.publish.assert_called_once()

    def test_missing_status_keeps_forwarding_shifted_updates_without_timeout(self):
        self.ready()
        self.request()
        self.proxy.ad_received = 0
        self.proxy.pose_received = 0
        self.proxy.trajectory_callback(straight(1, 22))
        self.assertEqual(self.proxy.session.state, "ACTIVE")
        self.assertEqual(positions(self.proxy.publisher.publish.call_args.args[0])[-1][1], 2)

    def test_failed_activation_cannot_be_retried_automatically_after_inputs_arrive(self):
        data = self.request()
        self.assertFalse(self.proxy.last_request["accepted"])
        self.ready()
        self.proxy.request_callback(types.SimpleNamespace(data=json.dumps(data)))
        self.assertEqual(self.proxy.session.state, "INACTIVE")

    def test_silence_only_changes_age_information_not_commands(self):
        self.ready()
        self.request()
        self.proxy.publisher.publish.reset_mock()
        self.proxy.input_received = 0
        self.proxy.publish_status()
        self.proxy.publisher.publish.assert_not_called()
        self.assertEqual(self.proxy.session.state, "ACTIVE")


if __name__ == "__main__":
    unittest.main()
