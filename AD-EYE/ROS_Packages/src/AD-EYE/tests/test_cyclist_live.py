"""Exercise the explicit live interface without ROS, CAN or a car."""
import copy
import json
import os
import sys
import types
import unittest
from unittest import mock
import xml.etree.ElementTree as ET

import test_cyclist_preview as preview_tests

PACKAGE = preview_tests.PACKAGE

sys.path.insert(0, os.path.join(PACKAGE, "src"))
from cyclist_live_control import CyclistLiveControl


class LiveTests(unittest.TestCase):
    def setUp(self):
        self.fixture = preview_tests.NodeTests("test_only_visualization_publishers_and_preview_services_exist")
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.p = self.fixture.node
        self.p.ros.logwarn_throttle.side_effect = lambda period, message: None
        self.fixture.ready()
        self.fixture.response_inputs()
        self.live = CyclistLiveControl(self.p)
        self.p.live_control = self.live
        self.status = dict(schema_version=1, source="vehicle_controller", boot_id="c" * 32,
            request_token="d" * 32, state="INACTIVE", reason="Fixture", vehicle_known=True,
            engaged=True, recovery_held=False, last_request_id="", last_success=False,
            record=dict(schema_version=1, active=False, blocked=False, session="", owner="",
                stage="FOLLOWING", limit=0, deceleration=.5, jerk=.5, stopped_speed=.1, sequence=0))
        self.observe()

    def observe(self):
        self.live.controller_callback(types.SimpleNamespace(data=json.dumps(self.status)))

    def commands(self):
        return [json.loads(call.args[0].data) for call in self.live.command_pub.publish.call_args_list]

    def accepted(self):
        request = self.commands()[-1]
        self.status.update(state="ACTIVE", request_token="e" * 32,
            record=copy.deepcopy(request["record"]), last_request_id=request["request_id"], last_success=True)
        self.observe()

    def start(self):
        self.assertTrue(self.live.service("activate").success)
        self.accepted()

    def public_request(self, action="activate", ident="a" * 32, **changes):
        data = dict(schema_version=1, boot_id=self.live.boot, request_token=self.live.token,
                    request_id=ident, action=action)
        if action == "activate":
            data.update(settings=self.p.read_defaults(), response_settings=self.p.read_response_defaults())
        data.update(changes)
        message = types.SimpleNamespace(data=json.dumps(data))
        self.live.request_callback(message)
        return message

    def reply(self):
        return json.loads(self.live.reply_pub.publish.call_args.args[0].data)

    def published_status(self):
        self.live.publish_status(force=True)
        return json.loads(self.live.status_pub.publish.call_args.args[0].data)

    def test_approaching_cyclist_activation_uses_its_own_selection_and_explicit_early_response(self):
        self.public_request(scenario=dict(kind="approaching_cyclist", crossing_direction=None),
                            response_settings=dict(self.p.read_response_defaults(), variant="early"))
        self.assertTrue(self.reply()["success"])
        self.assertFalse(self.reply()["confirmed"])
        self.assertEqual(self.live.phase, "ACTIVATING")
        self.assertEqual(self.live.applied_scenario["kind"], "approaching_cyclist")
        self.assertEqual(self.live.model.sample()["actor_type"], "cyclist")
        self.assertEqual(self.live.response.selected_s, 4)
        self.assertIsNone(self.live.applied_crossing_settings)
        self.accepted()
        self.assertEqual(self.live.phase, "ACTIVE")
        self.assertTrue(self.reply()["confirmed"])

    def test_rejected_scenario_choice_does_not_change_active_live_state(self):
        self.start()
        model, session = self.live.model, self.live.session_id
        self.public_request(scenario=dict(kind="jaywalker", crossing_direction="left_to_right"))
        self.assertFalse(self.reply()["success"])
        self.assertEqual(self.live.phase, "ACTIVE")
        self.assertIs(self.live.model, model)
        self.assertEqual(self.live.session_id, session)
        self.assertEqual(len(self.commands()), 1)

    def test_following_selection_is_reported_but_the_existing_normal_variant_stays(self):
        self.public_request(scenario=dict(kind="following_cyclist", crossing_direction=None))
        status = self.published_status()
        self.assertEqual(status["applied_scenario"], dict(kind="following_cyclist", crossing_direction=None))
        self.assertEqual(status["response"]["settings"]["variant"], "normal")
        self.assertEqual(len(status["scenario_catalog"]["scenarios"]), 3)

    def test_scenario_setting_cannot_be_added_to_a_clear_request(self):
        self.status["engaged"] = False
        self.observe()
        self.public_request("clear", scenario=dict(kind="following_cyclist", crossing_direction=None))
        self.assertFalse(self.reply()["success"])
        self.assertEqual(self.commands(), [])

    def test_jaywalker_preview_does_not_change_an_active_live_cyclist_trial(self):
        self.start()
        session = self.live.session_id
        self.assertTrue(self.p.service("start", scenario=dict(kind="jaywalker", crossing_direction="left_to_right")).success)
        self.assertTrue(self.p.service("pause").success)
        self.live.tick(11)
        self.assertEqual(self.live.phase, "ACTIVE")
        self.assertEqual(self.live.session_id, session)
        self.assertEqual(self.live.applied_scenario["kind"], "following_cyclist")
        self.assertEqual(len(self.commands()), 1)
        self.assertEqual(self.live.markers.publish.call_args.args[0].markers[0].color.r, 1.0)

    def test_crossing_side_settings_are_rejected_for_a_cyclist(self):
        self.public_request(crossing_settings=dict(start_side_distance=3, finish_side_distance=3))
        self.assertFalse(self.reply()["success"])
        self.assertEqual(self.commands(), [])

    def test_jaywalker_activation_captures_direction_sides_and_pedestrian_status(self):
        selection = dict(kind="jaywalker", crossing_direction="right_to_left")
        sides = dict(start_side_distance=2, finish_side_distance=4)
        message = self.public_request(scenario=selection, crossing_settings=sides,
                                     response_settings=dict(self.p.read_response_defaults(), variant="late"))
        self.assertFalse(self.reply()["confirmed"])
        self.assertEqual(self.live.model.sample()["position"], (7, -2, 2))
        self.assertEqual(self.live.response.selected_s, 6)
        sides["finish_side_distance"] = 100
        self.assertEqual(self.live.applied_crossing_settings["finish_side_distance"], 4)
        self.accepted()
        status = self.published_status()
        self.assertEqual(status["applied_scenario"], selection)
        self.assertEqual(status["actor"]["actor_type"], "pedestrian")
        self.assertIsNone(status["cyclist"])
        self.assertTrue(self.reply()["confirmed"])
        self.live.request_callback(message)
        self.assertEqual(len(self.commands()), 1)

    def test_live_scenario_slowing_and_zero_do_not_depend_on_the_actor_finishing(self):
        self.public_request(scenario=dict(kind="jaywalker", crossing_direction="left_to_right"),
                            settings=dict(self.p.read_defaults(), speed=20),
                            response_settings=dict(self.p.read_response_defaults(), variant="late"))
        self.accepted()
        self.fixture.now = 11
        self.live.tick(11)
        self.assertEqual(self.live.model.state, "FINISHED")
        self.assertEqual(self.live.phase, "ACTIVE")
        self.assertEqual(self.live.response.state, "FOLLOWING")
        self.p.pose = (6.2, 0)
        self.live.tick(12)
        self.assertEqual(self.commands()[-1]["stage"], "SLOWING")
        self.assertEqual(self.live.response.actual_start_s, 6.2)
        self.live.tick(12.5)
        self.assertAlmostEqual(self.commands()[-1]["limit"], .9375)
        self.live.tick(20)
        self.assertEqual(self.commands()[-1]["stage"], "ZERO_SPEED_REQUESTED")
        self.assertEqual(self.commands()[-1]["limit"], 0)
        self.p.pose, self.p.target_speed = (2, 0), 20
        self.live.tick(25)
        self.assertEqual(self.commands()[-1]["limit"], 0)
        self.assertFalse(self.live.service("clear").success)
        self.assertNotEqual(self.commands()[-1]["action"], "clear")
        self.status.update(state="INACTIVE", engaged=False)
        self.status["record"]["active"] = False
        self.observe()
        count = len(self.commands())
        self.live.tick(30)
        self.assertEqual(self.live.phase, "ENDED")
        self.assertEqual(self.live.model.sample()["speed_mps"], 0)
        self.assertEqual(self.live.model.state, "INVALIDATED")
        self.assertEqual(len(self.commands()), count)
        self.assertTrue(self.live.service("clear").success)
        self.assertEqual(self.commands()[-1]["action"], "clear")

    def test_new_live_models_do_not_advance_before_controller_confirmation(self):
        self.public_request(scenario=dict(kind="jaywalker", crossing_direction="left_to_right"))
        start = self.live.model.sample()["position"]
        self.live.tick(50)
        self.assertEqual(self.live.model.sample()["position"], start)
        self.assertEqual(self.live.phase, "ACTIVATING")
        self.fixture.now = 50
        self.accepted()
        self.live.tick(51)
        self.assertEqual(self.live.model.elapsed, 1)
        self.assertEqual(self.live.model.sample()["position"], (7, 2, 2))

    def test_bad_crossing_or_response_cannot_send_a_partial_live_activation(self):
        selection = dict(kind="jaywalker", crossing_direction="left_to_right")
        for index, extras in enumerate((dict(crossing_settings=None),
                dict(crossing_settings=dict(start_side_distance=0, finish_side_distance=3)),
                dict(crossing_settings=dict(start_side_distance=3, finish_side_distance=float("nan"))),
                dict(response_settings=dict(self.p.read_response_defaults(), normal_start_distance=100)),
                dict(settings=dict(self.p.read_defaults(), initial_distance=100)))):
            self.public_request(ident="%032x" % (index + 1), scenario=selection, **extras)
            self.assertFalse(self.reply()["success"])
            self.assertIsNone(self.live.model)
            self.assertIsNone(self.live.applied_scenario)
            self.assertEqual(self.commands(), [])

    def test_crossing_sides_cannot_be_added_to_a_disengaged_clear(self):
        self.status["engaged"] = False
        self.observe()
        self.public_request("clear", crossing_settings=dict(start_side_distance=3, finish_side_distance=3))
        self.assertFalse(self.reply()["success"])
        self.assertEqual(self.commands(), [])

    def test_jaywalker_restart_keeps_the_accepted_limit_but_never_resumes_the_script(self):
        self.public_request(scenario=dict(kind="jaywalker", crossing_direction="left_to_right"))
        self.accepted()
        self.status["boot_id"] = "f" * 32
        self.status["state"] = "INTERRUPTED"
        self.observe()
        self.assertEqual(self.live.phase, "INTERRUPTED")
        self.assertEqual(self.live.model.state, "INVALIDATED")
        count = len(self.commands())
        self.live.tick(100)
        self.assertEqual(len(self.commands()), count)
        self.assertEqual(self.status["record"]["limit"], 1)

    def test_event_snapshots_capture_settings_and_separate_script_from_controller_report(self):
        self.public_request(scenario=dict(kind="jaywalker", crossing_direction="right_to_left"),
            crossing_settings=dict(start_side_distance=2, finish_side_distance=4),
            response_settings=dict(self.p.read_response_defaults(), variant="late"))
        self.live.events.publish.assert_not_called()
        self.accepted()
        activated = json.loads(self.live.events.publish.call_args.args[0].data)
        self.assertEqual(activated["scenario"]["kind"], "jaywalker")
        self.assertEqual(activated["crossing_settings"]["finish_side_distance"], 4)
        self.assertEqual(activated["settings"]["initial_distance"], 5)
        self.assertEqual(activated["actor"]["actor_type"], "pedestrian")
        self.assertEqual(activated["response"]["selected_start_route_m"], 6)
        self.assertEqual(activated["accepted_controller"]["session"], self.live.session_id)
        self.assertIn("not CAN acceptance", activated["meaning"])
        self.p.pose = (6.2, 0)
        self.live.tick(11)
        slowing = json.loads(self.live.events.publish.call_args.args[0].data)
        self.assertEqual(slowing["event"], "stage_changed")
        self.assertEqual(slowing["response"]["state"], "SLOWING")
        self.assertEqual(slowing["response"]["actual_start_route_m"], 6.2)
        self.assertEqual(slowing["accepted_controller"]["stage"], "FOLLOWING")
        self.assertNotEqual(slowing["event_id"], activated["event_id"])

    def test_real_scenario_event_is_written_once_to_file_and_both_log_topics(self):
        import test_fault_logger as logger_tests
        logger = logger_tests.FaultLoggerTests("test_cyclist_trial_events_are_written_once")
        logger.setUp()
        self.addCleanup(logger.doCleanups)
        self.public_request(scenario=dict(kind="approaching_cyclist", crossing_direction=None),
                            response_settings=dict(self.p.read_response_defaults(), variant="early"))
        self.accepted()
        event = self.live.events.publish.call_args.args[0]
        logger.node.cyclistFaultEventCallback(event)
        logger.node.cyclistFaultEventCallback(event)
        with open(logger.node.fault_log_path) as source:
            lines = [line for line in source if " | CYCLIST:" in line]
        self.assertEqual(len(lines), 1)
        saved = json.loads(lines[0].split(" | ", 2)[2])
        self.assertEqual(saved["scenario"]["kind"], "approaching_cyclist")
        self.assertEqual(saved["response"]["settings"]["variant"], "early")
        self.assertEqual(saved["response"]["selected_start_route_m"], 4)
        self.assertEqual(saved["accepted_controller"]["limit"], 1)
        self.assertEqual([topic for topic, line in logger.published], ["/adeye/fault_log", "/fault_log"])
        self.assertEqual(logger.warnings, [])
        for now in (10.1, 10.2, 10.3, 10.4, 10.5):
            self.live.tick(now)
            self.live.publish_status(force=True)
        self.assertEqual(self.live.events.publish.call_count, 1)

    def test_event_publish_failure_does_not_change_controller_confirmation_or_live_state(self):
        self.live.events.publish.side_effect = RuntimeError("event connection closed")
        self.public_request(scenario=dict(kind="jaywalker", crossing_direction="left_to_right"))
        self.accepted()
        self.assertEqual(self.live.phase, "ACTIVE")
        self.assertEqual(self.live.model.state, "RUNNING")
        self.assertTrue(self.reply()["success"])
        self.assertTrue(self.reply()["confirmed"])
        self.assertEqual(len(self.commands()), 1)
        self.assertEqual(self.commands()[0]["action"], "start")
        self.p.ros.logwarn_throttle.assert_called_once_with(5.0, "Road-user event could not be published: event connection closed")

    def test_bad_event_snapshot_is_warning_only_and_does_not_clear_or_interrupt(self):
        self.start()
        before = len(self.commands())
        with mock.patch.object(self.live.response, "snapshot", side_effect=ValueError("snapshot unavailable")):
            self.live.event("test", "Diagnostic event")
        self.assertEqual(self.live.phase, "ACTIVE")
        self.assertEqual(len(self.commands()), before)
        self.p.ros.logwarn_throttle.assert_called()

    def test_public_activation_is_queued_then_confirmed_and_duplicates_do_not_restart(self):
        message = self.public_request()
        queued = self.reply()
        self.assertTrue(queued["success"])
        self.assertFalse(queued["confirmed"])
        self.assertEqual(queued["action"], "activate")
        self.assertEqual(queued["controller_request_id"], self.commands()[0]["request_id"])
        self.assertIsNone(self.published_status()["last_confirmed_request"])
        self.accepted()
        confirmed = self.reply()
        self.assertTrue(confirmed["confirmed"])
        self.assertTrue(confirmed["success"])
        self.assertEqual(confirmed["phase"], "ACTIVE")
        self.assertEqual(confirmed["session_id"], self.live.session_id)
        self.assertEqual(confirmed["controller_boot_id"], self.status["boot_id"])
        self.assertEqual(self.published_status()["last_confirmed_request"], confirmed)
        self.live.request_callback(message)
        self.assertEqual(self.reply(), confirmed)
        self.assertEqual(len(self.commands()), 1)

    def test_public_clear_waits_for_matching_controller_acceptance(self):
        self.status.update(state="BLOCKED", engaged=False)
        self.status["record"]["blocked"] = True
        self.observe()
        self.public_request("clear")
        self.assertFalse(self.reply()["confirmed"])
        request = self.commands()[-1]
        self.status.update(state="INACTIVE", last_request_id="f" * 32, last_success=True)
        self.status["record"]["blocked"] = False
        self.observe()
        self.assertFalse(self.reply()["confirmed"])
        self.status["last_request_id"] = request["request_id"]
        self.observe()
        self.assertTrue(self.reply()["confirmed"])
        self.assertTrue(self.reply()["success"])
        self.assertEqual(self.reply()["phase"], "ENDED")
        self.assertIsNone(self.live.pending)

    def test_controller_rejection_gives_a_final_public_result(self):
        self.public_request()
        self.status.update(last_request_id=self.commands()[0]["request_id"], last_success=False,
                           last_error="Controller identity changed")
        self.observe()
        self.assertTrue(self.reply()["confirmed"])
        self.assertFalse(self.reply()["success"])
        self.assertEqual(self.reply()["message"], "Controller identity changed")
        self.assertIsNone(self.live.pending)

    def test_unrelated_bad_requests_do_not_erase_a_lost_final_confirmation(self):
        self.public_request()
        self.accepted()
        confirmed = self.reply()
        self.public_request(ident="b" * 32, boot_id="old")
        self.assertFalse(self.reply()["success"])
        status = self.published_status()
        self.assertNotEqual(status["last_request"], confirmed)
        self.assertEqual(status["last_confirmed_request"], confirmed)

    def test_public_settings_are_atomic_and_status_shows_captured_not_launch_values(self):
        settings = dict(self.p.read_defaults(), speed=1.5)
        response = dict(self.p.read_response_defaults(), variant="late", adjustment=1.5)
        self.public_request(settings=settings, response_settings=response)
        self.assertEqual(self.commands()[0]["record"]["limit"], response["following_speed"])
        captured = self.published_status()
        self.assertEqual(captured["applied_settings"], dict(settings, route_index=0))
        self.assertEqual(captured["response"]["settings"], response)
        self.assertEqual(captured["request_protocol"], 1)
        self.assertTrue(captured["vehicle_control_enabled"])
        self.assertNotEqual(self.p.read_defaults()["speed"], settings["speed"])

    def test_invalid_public_settings_cannot_send_part_of_an_activation(self):
        self.public_request(response_settings=dict(self.p.read_response_defaults(), jerk=0))
        self.assertTrue(self.reply()["confirmed"])
        self.assertFalse(self.reply()["success"])
        self.assertEqual(self.commands(), [])

    def test_controller_restart_does_not_confirm_or_repeat_pending_clear(self):
        self.status["engaged"] = False
        self.observe()
        self.public_request("clear")
        self.status.update(boot_id="f" * 32, last_request_id=self.commands()[-1]["request_id"], last_success=True)
        self.observe()
        self.assertIsNone(self.live.pending)
        self.assertFalse(self.reply()["confirmed"])
        self.live.tick(100)
        self.assertEqual(len(self.commands()), 1)

    def test_reported_blockers_are_read_only_and_input_ages_do_not_block(self):
        self.p.pose_received = self.p.target_received = self.p.speed_received = 0
        self.assertEqual(self.published_status()["activation_blocker"], "")
        self.assertIn("AD mode", self.published_status()["clear_blocker"])
        self.status.update(engaged=False, recovery_held=True)
        self.observe()
        self.assertIn("recovery", self.published_status()["clear_blocker"])
        self.assertFalse(self.live.service("clear").success)
        self.assertEqual(self.commands(), [])

    def test_activation_is_explicit_and_needs_controller_confirmation(self):
        self.assertEqual(self.commands(), [])
        self.assertEqual(self.live.phase, "READY")
        self.assertTrue(self.live.service("activate").success)
        self.assertEqual(self.live.phase, "ACTIVATING")
        self.live.tick(11)
        self.assertEqual([x["action"] for x in self.commands()], ["start"])
        self.accepted()
        self.assertEqual(self.live.phase, "ACTIVE")
        self.assertFalse(self.fixture.ros.set_param.called)

    def test_start_requires_engagement_and_valid_inputs_but_not_freshness_limits(self):
        for field in ("engaged", "vehicle_known"):
            self.status[field] = False
            self.observe()
            self.assertFalse(self.live.service("activate").success)
            self.status[field] = True
        self.observe()
        self.p.pose_received = self.p.target_received = self.p.speed_received = 0
        self.assertTrue(self.live.service("activate").success)
        self.assertEqual(len(self.commands()), 1)

    def test_replay_clock_recovery_and_bad_settings_cannot_activate(self):
        self.fixture.params["/use_sim_time"] = True
        self.assertFalse(self.live.service("activate").success)
        self.fixture.params["/use_sim_time"] = False
        self.status["recovery_held"] = True
        self.observe()
        self.assertFalse(self.live.service("activate").success)
        self.status["recovery_held"] = False
        self.observe()
        bad = dict(self.p.read_response_defaults(), variant="early", adjustment=100)
        self.assertFalse(self.live.service("activate", response=bad).success)
        self.assertEqual(self.commands(), [])

    def test_pose_crossing_sends_lower_limits_and_zero_stays_zero(self):
        self.start()
        self.p.pose = (5.2, 0)
        self.live.tick(11)
        self.assertEqual(self.commands()[-1]["stage"], "SLOWING")
        self.live.tick(12)
        self.assertAlmostEqual(self.commands()[-1]["limit"], .75)
        self.live.tick(20)
        self.assertEqual(self.commands()[-1]["stage"], "ZERO_SPEED_REQUESTED")
        self.assertEqual(self.commands()[-1]["limit"], 0)
        self.p.pose = (2, 0)
        self.p.target_speed = 10
        self.live.tick(21)
        self.assertEqual(self.commands()[-1]["limit"], 0)
        self.assertEqual(self.live.phase, "ACTIVE")

    def test_unchanged_limit_is_repeated_until_controller_confirms_it(self):
        self.start()
        self.p.pose = (5, 0)
        self.live.tick(11)
        self.live.tick(20)
        previous = self.commands()[-1]
        self.live.tick(20)
        self.assertGreater(self.commands()[-1]["sequence"], previous["sequence"])
        self.status["record"].update(limit=0, stage="ZERO_SPEED_REQUESTED", sequence=self.commands()[-1]["sequence"])
        self.observe()
        count = len(self.commands())
        self.live.tick(21)
        self.assertEqual(len(self.commands()), count)

    def test_preview_reset_and_pause_cannot_release_live_control(self):
        self.start()
        self.p.service("start")
        self.p.service("pause")
        self.p.service("reset")
        self.assertEqual(self.live.phase, "ACTIVE")
        self.assertEqual([x["action"] for x in self.commands()], ["start"])
        self.assertFalse(self.live.service("clear").success)

    def test_disengagement_ends_test_and_reengagement_does_not_restart(self):
        self.start()
        self.status.update(state="INACTIVE", engaged=False)
        self.status["record"]["active"] = False
        self.observe()
        self.assertEqual(self.live.phase, "ENDED")
        self.status["engaged"] = True
        self.observe()
        self.live.tick(50)
        self.assertEqual([x["action"] for x in self.commands()], ["start"])

    def test_clear_requires_disengagement_and_reports_controller_confirmation(self):
        self.status.update(state="BLOCKED", engaged=False)
        self.status["record"]["blocked"] = True
        self.observe()
        self.assertTrue(self.live.service("clear").success)
        request = self.commands()[-1]
        self.status.update(state="INACTIVE", last_request_id=request["request_id"], last_success=True)
        self.status["record"]["blocked"] = False
        self.observe()
        self.assertIsNone(self.live.pending)
        self.assertEqual(self.live.phase, "ENDED")

    def test_controller_restart_retains_limit_without_resuming_script(self):
        self.start()
        self.status.update(boot_id="f" * 32, state="INTERRUPTED")
        self.status["record"]["limit"] = .7
        self.observe()
        self.assertEqual(self.live.phase, "INTERRUPTED")
        count = len(self.commands())
        self.live.tick(50)
        self.assertEqual(len(self.commands()), count)
        self.assertEqual(self.live.controller["record"]["limit"], .7)

    def test_component_restart_interrupts_previous_owner_without_new_activation(self):
        self.start()
        fresh = CyclistLiveControl(self.p)
        fresh.controller_callback(types.SimpleNamespace(data=json.dumps(self.status)))
        commands = [json.loads(call.args[0].data) for call in fresh.command_pub.publish.call_args_list]
        self.assertEqual([x["action"] for x in commands], ["interrupt"])
        self.assertEqual(fresh.phase, "INTERRUPTED")
        fresh.tick(100)
        self.assertEqual(len(fresh.command_pub.publish.call_args_list), 1)

    def test_new_goal_interrupts_but_does_not_clear_or_send_zero(self):
        self.start()
        self.p.goal_callback(preview_tests.PoseStamped())
        self.live.tick(100)
        self.assertEqual(self.live.phase, "INTERRUPTED")
        self.assertEqual([x["action"] for x in self.commands()], ["start", "interrupt"])

    def test_missing_data_does_not_release_the_last_limit(self):
        self.start()
        self.p.pose = None
        self.p.target_speed = None
        self.live.tick(20)
        self.assertEqual(self.live.phase, "ACTIVE")
        self.assertEqual([x["action"] for x in self.commands()], ["start"])

    def test_route_changes_are_reported_without_reanchoring_or_clearing(self):
        self.start()
        frozen = self.live.model.route
        self.p.route_callback(self.fixture.route(y=1))
        self.live.tick(11)
        self.assertIn("changed", self.live.route_warning)
        self.assertIs(self.live.model.route, frozen)
        self.assertEqual(self.live.phase, "ACTIVE")
        self.assertEqual([x["action"] for x in self.commands()], ["start"])

    def test_duplicate_latched_and_wrong_boot_requests_do_not_repeat_activation(self):
        data = dict(schema_version=1, boot_id=self.live.boot, request_token=self.live.token,
                    request_id="a" * 32, action="activate", settings=self.p.read_defaults(),
                    response_settings=self.p.read_response_defaults())
        message = types.SimpleNamespace(data=json.dumps(data))
        self.live.request_callback(message)
        self.live.request_callback(message)
        self.assertEqual(len(self.commands()), 1)
        data["request_id"] = "b" * 32
        message = types.SimpleNamespace(data=json.dumps(data), _connection_header={"latching": "1"})
        self.live.request_callback(message)
        self.assertEqual(len(self.commands()), 1)
        data.update(boot_id="old", request_id="c" * 32)
        self.live.request_callback(types.SimpleNamespace(data=json.dumps(data)))
        self.assertEqual(len(self.commands()), 1)


class LiveLaunchTests(unittest.TestCase):
    def test_default_off_and_replay_cannot_enable_actuation(self):
        root = ET.parse(os.path.join(PACKAGE, "launch", "manager_real_world.launch")).getroot()
        self.assertEqual(root.find("arg[@name='enable_cyclist_control']").get("default"), "false")
        controller = root.find("node[@type='vehicle_controller']")
        expression = controller.find("param[@name='enable_cyclist_control']").get("value")[7:-1]
        for enabled in (False, True):
            for steering in (False, True):
                for acceleration in (False, True):
                    values = dict(enable_cyclist_control=enabled, use_recorded_steering=steering, use_recorded_acceleration=acceleration)
                    self.assertEqual(eval(expression, {"__builtins__": {}}, {"arg": values.__getitem__}), enabled and not steering and not acceleration)

    def test_modules_forward_control_flag_and_offline_has_no_live_flag(self):
        for module in ("configured", "base", "proxy_only", "steering_faults", "acceleration_faults", "steering_acceleration_faults", "lidar_faults", "gnss_faults", "sensor_faults", "all_faults"):
            root = ET.parse(os.path.join(PACKAGE, "launch", "fault_injection", "manager_real_world_%s.launch" % module)).getroot()
            self.assertEqual(root.find("arg[@name='enable_cyclist_control']").get("default"), "false")
            self.assertEqual(len(root.findall("include/arg[@name='enable_cyclist_control']")), 1)
        offline = ET.parse(os.path.join(PACKAGE, "launch", "fault_injection", "manager_offline_replay.launch")).getroot()
        self.assertIsNone(offline.find("arg[@name='enable_cyclist_control']"))


if __name__ == "__main__":
    unittest.main()
