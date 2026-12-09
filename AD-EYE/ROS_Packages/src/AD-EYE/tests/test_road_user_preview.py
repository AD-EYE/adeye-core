"""Road-user geometry, replay time rules and the preview-only ROS boundary."""
import copy
import json
import math
import os
import sys
import types
import unittest
import xml.etree.ElementTree as ET

import test_cyclist_preview as preview_tests

sys.path.insert(0, os.path.join(preview_tests.PACKAGE, "src"))
from cyclist_preview_model import CyclistPreview, ReferenceRoute
from road_user_preview_model import JaywalkerPreview, crossing_settings, start_preview, predicted_points


SETTINGS = dict(initial_distance=5, speed=1, cruise_distance=5, deceleration=.5, match_tolerance=3, route_index=-1)


class MovementTests(unittest.TestCase):
    def test_motion_helper_and_crossing_defaults_are_available_after_catkin_build(self):
        with open(os.path.join(preview_tests.PACKAGE, "CMakeLists.txt")) as source:
            cmake = source.read()
        self.assertIn("install(FILES src/road_user_preview_model.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})", cmake)
        self.assertRegex(cmake, r"foreach\(helper\b[^)]*\broad_user_preview_model\b[^)]*\)")
        launch = ET.parse(os.path.join(preview_tests.PACKAGE, "launch", "fault_injection", "cyclist_preview.launch")).getroot()
        defaults = {arg.get("name"): arg.get("default") for arg in launch.findall("arg")}
        node = launch.find("node")
        params = {param.get("name"): param.get("value") for param in node.findall("param")}
        for side in ("start", "finish"):
            name = "crossing_" + side + "_side_distance_m"
            self.assertEqual(defaults[name], "3.0")
            self.assertEqual(params[name], "$(arg " + name + ")")

    def assert_position(self, actual, expected):
        for value, wanted in zip(actual, expected):
            self.assertAlmostEqual(value, wanted)

    def route(self):
        return ReferenceRoute([(0, 0, 0), (50, 0, 0)])

    def start(self, direction="left_to_right", **changes):
        model = JaywalkerPreview()
        model.start(self.route(), (2, 0), 10, crossing_direction=direction, **changes)
        return model

    def test_both_cyclists_use_the_original_same_direction_motion(self):
        original = CyclistPreview()
        original.start(self.route(), (2, 0), 10)
        for kind in ("following_cyclist", "approaching_cyclist"):
            model = start_preview(dict(kind=kind, crossing_direction=None), self.route(), (2, 0), 10, SETTINGS)
            for now in (10, 11, 13, 16, 20):
                expected, actual = original.update(now), model.update(now)
                self.assertEqual(actual["position"], expected["position"])
                self.assertEqual(actual["speed_mps"], expected["cyclist_speed_mps"])
                self.assertEqual(actual["scenario_kind"], kind)
                self.assertEqual(actual["actor_type"], "cyclist")
            original = CyclistPreview()
            original.start(self.route(), (2, 0), 10)

    def test_left_to_right_crosses_from_route_left_to_route_right(self):
        model = self.start()
        self.assert_position(model.sample()["position"], (7, 3, 0))
        self.assert_position(model.update(13)["position"], (7, 0, 0))
        sample = model.update(16)
        self.assert_position(sample["position"], (7, -3, 0))
        self.assertEqual(sample["crossing_progress"], 1)
        self.assertEqual(sample["phase"], "STOPPED")
        self.assertEqual(sample["speed_mps"], 0)
        self.assertEqual(model.state, "FINISHED")
        self.assertAlmostEqual(sample["yaw"], -math.pi / 2)

    def test_right_to_left_is_mirrored_and_distances_are_editable(self):
        model = self.start("right_to_left", start_side_distance=2, finish_side_distance=4, speed=2)
        self.assert_position(model.sample()["position"], (7, -2, 0))
        self.assert_position(model.update(11)["position"], (7, 0, 0))
        self.assert_position(model.update(13)["position"], (7, 4, 0))
        self.assertAlmostEqual(model.sample()["yaw"], math.pi / 2)
        for point, expected in zip(predicted_points(model), [(7, -2, 0), (7, 0, 0), (7, 4, 0)]):
            self.assert_position(point, expected)

    def test_curve_uses_tangent_at_crossing_not_initial_vehicle_heading(self):
        route = ReferenceRoute([(0, 0, 0), (10, 0, 0), (10, 20, 0)])
        model = JaywalkerPreview()
        model.start(route, (2, 0), 0, initial_distance=13)
        self.assertAlmostEqual(model.sample()["position"][0], 7)
        self.assertAlmostEqual(model.sample()["position"][1], 5)
        self.assertAlmostEqual(model.sample()["yaw"], 0)
        self.assertAlmostEqual(model.update(6)["position"][0], 13)
        self.assertAlmostEqual(model.sample()["position"][1], 5)

    def test_pause_resume_and_repeated_time_do_not_move_or_count_paused_time(self):
        model = self.start()
        model.pause(11)
        point = model.sample()["position"]
        self.assertEqual(model.update(100)["position"], point)
        self.assertEqual(model.sample()["speed_mps"], 0)
        model.resume(100)
        self.assert_position(model.update(101)["position"], (7, 1, 0))
        for unused in range(10):
            self.assert_position(model.update(101)["position"], (7, 1, 0))

    def test_forward_seek_advances_and_backward_seek_freezes_until_new_start(self):
        model = self.start()
        self.assert_position(model.update(100)["position"], (7, -3, 0))
        point = model.sample()["position"]
        self.assertEqual(model.update(5)["position"], point)
        self.assertEqual(model.state, "INVALIDATED")
        self.assertEqual(model.update(200)["position"], point)
        with self.assertRaises(ValueError):
            model.resume(200)
        model.start(self.route(), (2, 0), 200)
        self.assert_position(model.sample()["position"], (7, 3, 0))

    def test_zero_speed_is_explicitly_stationary_not_a_completed_crossing(self):
        model = self.start(speed=0)
        self.assert_position(model.update(100)["position"], (7, 3, 0))
        self.assertEqual(model.sample()["phase"], "STATIONARY")
        self.assertEqual(model.sample()["crossing_progress"], 0)
        self.assertIn("Stationary", model.reason)
        self.assertEqual(len(predicted_points(model)), 1)
        self.assert_position(predicted_points(model)[0], (7, 3, 0))

    def test_bad_geometry_and_numbers_do_not_partly_start_a_model(self):
        for changes in (dict(start_side_distance=0), dict(finish_side_distance=-1), dict(speed=-1),
                        dict(speed=float("nan")), dict(initial_distance=100), dict(match_tolerance=0),
                        dict(start_side_distance=True), dict(finish_side_distance=float("inf")),
                        dict(start_side_distance=1e308, finish_side_distance=1e308)):
            model = JaywalkerPreview()
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                model.start(self.route(), (2, 0), 10, **changes)
            self.assertEqual(model.state, "EMPTY")
            self.assertIsNone(model.route)

    def test_start_requires_known_direction_and_running_model_cannot_be_replaced(self):
        with self.assertRaises(ValueError):
            self.start(direction="screen_left")
        model = self.start()
        with self.assertRaises(ValueError):
            model.start(self.route(), (10, 0), 11)
        self.assert_position(model.sample()["position"], (7, 3, 0))

    def test_side_settings_are_strict_and_do_not_change_source_drafts(self):
        settings = dict(start_side_distance=2, finish_side_distance=4)
        checked = crossing_settings(settings)
        checked["start_side_distance"] = 10
        self.assertEqual(settings["start_side_distance"], 2)
        for value in (None, {}, dict(settings, extra=1), dict(settings, start_side_distance="2")):
            with self.assertRaises(ValueError):
                crossing_settings(value)
        with self.assertRaises(ValueError):
            start_preview(dict(kind="approaching_cyclist", crossing_direction=None), self.route(), (2, 0), 10, SETTINGS, settings)


class PreviewNodeTests(unittest.TestCase):
    def setUp(self):
        self.fixture = preview_tests.NodeTests("test_only_visualization_publishers_and_preview_services_exist")
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.fixture.ready()
        self.node = self.fixture.node

    def request(self, kind="jaywalker", direction="left_to_right", **extras):
        data = dict(schema_version=1, request_id="a" * 32, boot_id=self.node.boot_id, request_token=self.node.request_token,
                    action="start", settings=copy.deepcopy(SETTINGS), scenario=dict(kind=kind, crossing_direction=direction))
        data.update(extras)
        self.node.request_callback(types.SimpleNamespace(data=json.dumps(data)))
        return json.loads(self.node.reply_pub.publish.call_args.args[0].data)

    def test_jaywalker_request_captures_actor_sides_path_and_pedestrian_markers_only(self):
        self.assertTrue(self.request(crossing_settings=dict(start_side_distance=2, finish_side_distance=4))["success"])
        status = self.fixture.status()
        self.assertFalse(status["movement_only"])
        self.assertEqual(status["actor"]["actor_type"], "pedestrian")
        self.assertEqual(status["actor"]["position"], [7, 2, 2])
        self.assertIsNone(status["cyclist"])
        self.assertEqual(status["response"]["state"], "WAITING_FOR_INPUTS")
        self.assertTrue(status["response"]["calculation_only"])
        self.assertEqual(status["applied_crossing_settings"], dict(start_side_distance=2, finish_side_distance=4))
        self.assertIn("unused", status["motion_note"])
        path = self.node.predicted_pub.publish.call_args.args[0]
        self.assertEqual([pose.pose.position.y for pose in path.poses], [2, 0, -4])
        markers = self.node.marker_pub.publish.call_args.args[0].markers
        self.assertEqual(len(markers[0].points), 10)
        self.assertIn("Jaywalker", markers[2].text)
        self.assertIn("PREVIEW ONLY", markers[2].text)
        self.assertTrue(all(topic.startswith(self.node.PREFIX) for topic in self.fixture.publishers))
        self.fixture.ros.set_param.assert_not_called()

    def test_cyclist_ahead_uses_bicycle_not_crossing_and_has_vehicle_calculation(self):
        self.assertTrue(self.request("approaching_cyclist", None)["success"])
        status = self.fixture.status()
        self.assertEqual(status["actor"]["actor_type"], "cyclist")
        self.assertEqual(status["cyclist"]["scenario_kind"], "approaching_cyclist")
        self.assertEqual(status["response"]["state"], "WAITING_FOR_INPUTS")
        self.assertTrue(status["response"]["calculation_only"])
        self.assertIsNone(status["applied_crossing_settings"])
        self.assertIn("Cyclist ahead", self.node.marker_pub.publish.call_args.args[0].markers[2].text)

    def test_route_and_pose_updates_do_not_move_the_frozen_crossing_point(self):
        self.assertTrue(self.request()["success"])
        frozen = self.node.model.route
        self.node.route_callback(self.fixture.route(y=2))
        self.node.pose = (15, 0)
        self.fixture.now = 12
        self.node.tick()
        self.assertIs(self.node.model.route, frozen)
        self.assertEqual(self.node.model.sample()["position"], (7, 1, 2))
        self.assertIn("differs", self.fixture.status()["route_error"])

    def test_pause_reset_goal_and_clock_rules_apply_to_jaywalker(self):
        self.assertTrue(self.request()["success"])
        self.fixture.now = 11
        self.assertTrue(self.node.service("pause").success)
        position = self.node.model.sample()["position"]
        self.fixture.now = 100
        self.node.tick()
        self.assertEqual(self.node.model.sample()["position"], position)
        self.assertTrue(self.node.service("resume").success)
        self.node.goal_callback(preview_tests.PoseStamped())
        self.assertEqual(self.node.model.state, "INVALIDATED")
        self.assertTrue(self.node.service("reset").success)
        self.assertIsNone(self.fixture.status()["actor"])
        self.assertIsNone(self.fixture.status()["applied_crossing_settings"])
        self.assertEqual(len(self.node.marker_pub.publish.call_args.args[0].markers), 9)

    def test_invalid_sides_and_response_settings_do_not_partly_start_new_preview(self):
        for index, extras in enumerate((dict(crossing_settings=dict(start_side_distance=0, finish_side_distance=3)),
                                       dict(crossing_settings=None), dict(response_settings=dict(self.node.read_response_defaults(), jerk=0)))):
            reply = self.request(request_id=str(index) * 32, **extras)
            self.assertFalse(reply["success"])
            self.assertEqual(self.node.model.state, "EMPTY")
            self.assertIsNone(self.node.applied_scenario)

    def test_crossing_settings_cannot_be_silently_ignored_for_cyclist_or_reset(self):
        sides = dict(start_side_distance=2, finish_side_distance=4)
        self.assertFalse(self.request("following_cyclist", None, crossing_settings=sides)["success"])
        self.assertFalse(self.request(request_id="b" * 32, action="reset", crossing_settings=sides)["success"])

    def test_invalid_default_sides_can_be_overridden_without_nan_in_status(self):
        self.fixture.params["~crossing_start_side_distance_m"] = float("nan")
        self.assertFalse(self.request()["success"])
        self.assertTrue(self.fixture.status()["crossing_defaults_error"])
        self.assertTrue(self.request(request_id="b" * 32, crossing_settings=dict(start_side_distance=1, finish_side_distance=2))["success"])
        self.assertEqual(self.fixture.status()["applied_crossing_settings"]["start_side_distance"], 1)

    def test_new_preview_clears_an_old_invalidated_vehicle_response_snapshot(self):
        self.assertTrue(self.node.service("start").success)
        self.node.goal_callback(preview_tests.PoseStamped())
        self.fixture.ready()
        self.assertTrue(self.request()["success"])
        response = self.fixture.status()["response"]
        self.assertEqual(response["state"], "WAITING_FOR_INPUTS")
        self.assertIsNone(response["observed_low_speed"])


class ResponseLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.fixture = preview_tests.NodeTests("test_only_visualization_publishers_and_preview_services_exist")
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.fixture.ready()
        self.fixture.response_inputs()
        self.node = self.fixture.node
        self.counter = 0

    def start(self, kind="jaywalker", variant="late", direction="left_to_right", settings=None, **response):
        self.counter += 1
        data = dict(schema_version=1, request_id="%032x" % self.counter, boot_id=self.node.boot_id,
            request_token=self.node.request_token, action="start",
            scenario=dict(kind=kind, crossing_direction=direction if kind == "jaywalker" else None),
            settings=dict(SETTINGS, **(settings or {})),
            response_settings=dict(self.node.read_response_defaults(), variant=variant, **response))
        self.node.request_callback(types.SimpleNamespace(data=json.dumps(data)))
        return json.loads(self.node.reply_pub.publish.call_args.args[0].data)

    def tick(self, now, position, target=2, speed=2):
        self.fixture.now = now
        self.node.pose = position
        self.fixture.response_inputs(target, speed)
        self.node.tick()
        return self.fixture.status()

    def reset(self):
        self.assertTrue(self.node.service("reset").success)
        self.fixture.now = 10
        self.node.pose = (2, 0)
        self.fixture.response_inputs()

    def test_the_three_requested_scenarios_use_early_or_late_with_the_same_slowing_profile(self):
        for kind, variant, selected in (("following_cyclist", "late", 6),
                                        ("approaching_cyclist", "early", 4), ("jaywalker", "late", 6)):
            with self.subTest(kind=kind):
                self.assertTrue(self.start(kind, variant)["success"])
                response = self.fixture.status()["response"]
                self.assertEqual(response["normal_start_route_m"], 5)
                self.assertEqual(response["selected_start_route_m"], selected)
                self.assertEqual(response["state"], "FOLLOWING")
                self.assertEqual(response["scenario_limit_mps"], 1)
                self.assertEqual(self.tick(11, (selected - .1, 0))["response"]["state"], "FOLLOWING")
                response = self.tick(12, (selected + .2, 0))["response"]
                self.assertEqual(response["state"], "SLOWING")
                self.assertAlmostEqual(response["actual_start_route_m"], selected + .2)
                response = self.tick(12.5, (selected + .5, 0))["response"]
                self.assertAlmostEqual(response["scenario_limit_mps"], .9375)
                self.assertTrue(response["calculation_only"])
                self.assertFalse(self.fixture.status()["vehicle_control_enabled"])
                self.reset()

    def test_explicit_response_variants_are_not_replaced_by_scenario_suggestions(self):
        for kind in ("following_cyclist", "approaching_cyclist", "jaywalker"):
            for variant, selected in (("normal", 5), ("early", 4), ("late", 6)):
                self.assertTrue(self.start(kind, variant)["success"])
                response = self.fixture.status()["response"]
                self.assertEqual(response["settings"]["variant"], variant)
                self.assertEqual(response["selected_start_route_m"], selected)
                self.reset()

    def test_no_scenario_raises_the_normal_planner_speed(self):
        for kind in ("following_cyclist", "approaching_cyclist", "jaywalker"):
            self.fixture.response_inputs(target=.4, speed=2)
            self.assertTrue(self.start(kind, following_speed=2)["success"])
            self.assertEqual(self.fixture.status()["response"]["effective_speed_mps"], .4)
            self.tick(11, (6, 0), target=3)
            response = self.tick(12, (7, 0), target=.1)["response"]
            self.assertAlmostEqual(response["scenario_limit_mps"], 1.75)
            self.assertEqual(response["effective_speed_mps"], .1)
            self.reset()

    def test_crossing_direction_distance_and_progress_do_not_choose_the_slowing_point(self):
        for direction, distance, speed in (("left_to_right", 5, 0), ("right_to_left", 20, 10)):
            self.assertTrue(self.start(direction=direction, settings=dict(initial_distance=distance, speed=speed))["success"])
            response = self.fixture.status()["response"]
            self.assertEqual(response["normal_start_route_m"], 5)
            self.assertEqual(response["selected_start_route_m"], 6)
            self.assertEqual(self.tick(11, (5.9, 0))["response"]["state"], "FOLLOWING")
            self.assertEqual(self.tick(12, (6, 0))["response"]["state"], "SLOWING")
            self.reset()

    def test_a_finished_crossing_does_not_clear_the_response_or_the_latched_zero(self):
        self.assertTrue(self.start(settings=dict(speed=20))["success"])
        status = self.tick(11, (2, 0))
        self.assertEqual(status["state"], "FINISHED")
        self.assertEqual(status["actor"]["crossing_progress"], 1)
        self.assertEqual(status["response"]["state"], "FOLLOWING")
        self.assertEqual(self.tick(12, (6, 0))["response"]["state"], "SLOWING")
        self.assertEqual(self.tick(17, (9, 0))["response"]["state"], "ZERO_SPEED_REQUESTED")
        response = self.tick(20, (2, 0), target=20)["response"]
        self.assertEqual(response["scenario_limit_mps"], 0)
        self.assertEqual(response["effective_speed_mps"], 0)
        self.assertFalse(self.node.service("start").success)
        self.assertTrue(self.node.service("reset").success)
        self.assertIsNone(self.fixture.status()["response"])

    def test_pause_resume_freezes_both_scripts_including_after_the_actor_finishes(self):
        for kind, settings in (("approaching_cyclist", {}), ("jaywalker", dict(speed=20))):
            self.assertTrue(self.start(kind, settings=settings)["success"])
            self.tick(11, (6, 0))
            self.fixture.now = 12
            self.assertTrue(self.node.service("pause").success)
            paused = self.fixture.status()
            self.assertTrue(paused["response"]["paused"])
            self.assertEqual(self.tick(100, (8, 0))["response"]["scenario_limit_mps"], .75)
            self.assertEqual(self.node.model.sample()["position"], tuple(paused["actor"]["position"]))
            self.assertTrue(self.node.service("resume").success)
            self.assertAlmostEqual(self.tick(100.5, (8, 0))["response"]["scenario_limit_mps"], .5)
            self.reset()

    def test_missing_speed_waits_and_input_ages_never_add_a_control_action(self):
        self.node.target_speed = self.node.measured_speed = None
        self.assertTrue(self.start()["success"])
        self.assertEqual(self.fixture.status()["response"]["state"], "WAITING_FOR_INPUTS")
        self.assertEqual(self.node.model.state, "RUNNING")
        self.node.pose_received = self.node.target_received = self.node.speed_received = -10000
        self.assertEqual(self.tick(11, (6, 0))["response"]["state"], "SLOWING")
        good = self.tick(12, (7, 0))["response"]["scenario_limit_mps"]
        self.node.target_speed = None
        self.fixture.now = 13
        self.node.tick()
        status = self.fixture.status()
        self.assertEqual(status["response"]["scenario_limit_mps"], good)
        self.assertEqual(status["state"], "RUNNING")
        self.assertTrue(all(topic.startswith(self.node.PREFIX) for topic in self.fixture.publishers))
        self.fixture.ros.set_param.assert_not_called()

    def test_goal_or_backward_clock_invalidates_both_without_auto_resume(self):
        for kind in ("approaching_cyclist", "jaywalker"):
            for cause in ("goal", "clock"):
                self.assertTrue(self.start(kind)["success"])
                self.tick(11, (6, 0))
                if cause == "goal":
                    self.node.goal_callback(preview_tests.PoseStamped())
                else:
                    self.fixture.now = 5
                    self.node.tick()
                status = self.fixture.status()
                self.assertEqual(status["state"], "INVALIDATED")
                self.assertEqual(status["response"]["state"], "INVALIDATED")
                self.assertEqual(self.tick(100, (10, 0))["response"]["state"], "INVALIDATED")
                self.assertFalse(self.node.service("resume").success)
                self.reset()
                self.fixture.ready()

    def test_forward_clock_jump_advances_both_and_zero_stays_latched(self):
        self.assertTrue(self.start()["success"])
        self.tick(11, (6, 0))
        status = self.tick(100, (10, 0))
        self.assertEqual(status["state"], "FINISHED")
        self.assertEqual(status["response"]["state"], "ZERO_SPEED_REQUESTED")
        self.assertEqual(self.tick(101, (2, 0), target=10)["response"]["effective_speed_mps"], 0)

    def test_bad_response_cannot_partly_replace_an_invalidated_preview(self):
        self.assertTrue(self.start("approaching_cyclist", "early")["success"])
        self.node.goal_callback(preview_tests.PoseStamped())
        self.fixture.ready()
        previous = (self.node.model, self.node.response, self.node.preview_id, self.node.applied_scenario)
        for settings in (dict(jerk=0), dict(normal_start_distance=100), dict(normal_start_distance=float("nan"))):
            self.assertFalse(self.start(**settings)["success"])
            self.assertEqual((self.node.model, self.node.response, self.node.preview_id, self.node.applied_scenario), previous)
        self.assertTrue(self.start()["success"])
        self.assertEqual(self.fixture.status()["response"]["state"], "FOLLOWING")
        self.assertIsNone(self.fixture.status()["response"]["observed_low_speed"])

    def test_curved_route_reference_lines_and_observed_low_speed_use_route_distance(self):
        from test_trajectory_shift import lane
        self.node.route_callback(types.SimpleNamespace(lanes=[lane([(0, 0), (4, 0), (4, 50)])]))
        self.assertTrue(self.start()["success"])
        markers = {m.id: m for m in self.node.marker_pub.publish.call_args.args[0].markers}
        self.assertEqual((markers[4].pose.position.x, markers[4].pose.position.y), (4, 1))
        self.assertEqual((markers[5].pose.position.x, markers[5].pose.position.y), (4, 2))
        self.assertIn("calculation only", markers[6].text)
        self.tick(11, (4, 2.2), speed=2)
        status = self.tick(12, (4, 3), speed=.05)
        self.assertAlmostEqual(status["response"]["actual_start_route_m"], 6.2)
        self.assertEqual(status["response"]["observed_low_speed"]["route_distance_m"], 7)
        markers = {m.id: m for m in self.node.marker_pub.publish.call_args.args[0].markers}
        self.assertEqual("CAN speed below threshold here", markers[8].text)

    def test_default_settings_are_used_but_never_overwrite_an_explicit_variant(self):
        self.fixture.params["~response_variant"] = "late"
        self.assertTrue(self.node.service("start", scenario=dict(kind="approaching_cyclist", crossing_direction=None)).success)
        self.assertEqual(self.fixture.status()["response"]["settings"]["variant"], "late")
        self.reset()
        self.assertTrue(self.start("approaching_cyclist", "early")["success"])
        self.assertEqual(self.fixture.status()["response"]["settings"]["variant"], "early")


if __name__ == "__main__":
    unittest.main()
