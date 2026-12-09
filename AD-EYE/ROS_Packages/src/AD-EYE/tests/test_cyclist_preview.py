"""Check cyclist geometry, time handling and the visualization-only ROS boundary."""
import copy
import importlib.util
import json
import math
import os
import sys
import types
import unittest
import xml.etree.ElementTree as ET
from unittest import mock

PACKAGE = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(PACKAGE, "src"))
from cyclist_preview_model import CyclistPreview, ReferenceRoute


class ModelTests(unittest.TestCase):
    def assert_position(self, sample, expected):
        for actual, wanted in zip(sample["position"], expected):
            self.assertAlmostEqual(actual, wanted)

    def route(self):
        return ReferenceRoute([(0, 0, 0), (50, 0, 0)])

    def start(self, **settings):
        model = CyclistPreview()
        model.start(self.route(), (2, 0), 10, **settings)
        return model

    def test_move_slow_and_stop_at_scripted_position(self):
        model = self.start()
        self.assert_position(model.sample(), (7, 0, 0))
        self.assert_position(model.update(13), (10, 0, 0))
        self.assertEqual(model.update(15)["phase"], "SLOWING")
        sample = model.update(16)
        self.assert_position(sample, (12.75, 0, 0))
        self.assertEqual(sample["cyclist_speed_mps"], 0.5)
        self.assert_position(model.update(17), (13, 0, 0))
        self.assertEqual(model.state, "FINISHED")
        self.assert_position(model.update(100), (13, 0, 0))

    def test_distance_follows_a_bend_not_a_straight_line(self):
        route = ReferenceRoute([(0, 0, 0), (10, 0, 1), (10, 20, 3)])
        model = CyclistPreview()
        model.start(route, (2, 0), 0)
        sample = model.update(5)
        self.assertEqual(sample["position"][:2], (10, 2))
        self.assertAlmostEqual(sample["position"][2], 1.2)
        self.assertAlmostEqual(sample["yaw"], math.pi / 2)

    def test_pause_resume_does_not_count_paused_time(self):
        model = self.start()
        model.pause(11)
        self.assertEqual(model.update(100)["position"], (8, 0, 0))
        self.assertEqual(model.sample()["cyclist_speed_mps"], 0)
        model.resume(100)
        self.assertEqual(model.update(101)["position"], (9, 0, 0))

    def test_same_ros_time_does_not_move_cyclist(self):
        model = self.start()
        for _ in range(50):
            self.assert_position(model.update(10), (7, 0, 0))

    def test_forward_jump_advances_without_restarting(self):
        model = self.start()
        self.assertEqual(model.update(1000)["phase"], "STOPPED")
        self.assertEqual(model.state, "FINISHED")

    def test_backward_time_requires_deliberate_new_start(self):
        model = self.start()
        model.update(12)
        previous = model.sample()["position"]
        self.assertEqual(model.update(5)["position"], previous)
        self.assertEqual(model.state, "INVALIDATED")
        model.update(100)
        self.assertEqual(model.sample()["position"], previous)
        with self.assertRaises(ValueError):
            model.resume(100)
        model.start(self.route(), (2, 0), 100)
        self.assertEqual(model.state, "RUNNING")

    def test_stationary_cyclist_does_not_require_unused_cruise_path(self):
        model = self.start(speed=0, cruise_distance=1000)
        self.assertEqual(model.state, "FINISHED")
        self.assert_position(model.sample(), (7, 0, 0))

    def test_invalid_settings_are_rejected_without_new_state(self):
        for settings in (dict(speed=-1), dict(speed=float("nan")), dict(speed=True),
                         dict(deceleration=0), dict(cruise_distance=-1), dict(initial_distance=0),
                         dict(initial_distance=float("inf")), dict(initial_distance=100),
                         dict(match_tolerance=0)):
            model = CyclistPreview()
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                model.start(self.route(), (2, 0), 10, **settings)
            self.assertEqual(model.state, "EMPTY")
            self.assertIsNone(model.route)

    def test_running_preview_cannot_be_replaced(self):
        model = self.start()
        with self.assertRaises(ValueError):
            model.start(self.route(), (20, 0), 11)
        self.assert_position(model.sample(), (7, 0, 0))

    def test_route_validation_and_crossing_ambiguity(self):
        for points in ([], [(1, 0, 0)], [(1, 0, 0), (1, 0, 2)],
                       [(0, 0, 0), (float("inf"), 0, 0)]):
            with self.assertRaises(ValueError):
                ReferenceRoute(points)
        crossing = ReferenceRoute([(-5, -5, 0), (5, 5, 0), (-5, 5, 0), (5, -5, 0)])
        with self.assertRaises(ValueError):
            crossing.project((0, 0), 1)

    def test_route_copies_input_and_interpolates_prediction_endpoints(self):
        points = [[0, 0, 0], [10, 0, 1], [20, 0, 2]]
        route = ReferenceRoute(points)
        points[1][0] = 100
        self.assertEqual(route.between(5, 15), [(5, 0, 0.5), (10, 0, 1), (15, 0, 1.5)])
        with self.assertRaises(ValueError):
            route.project((0, 20), 1)


def point():
    return types.SimpleNamespace(x=0.0, y=0.0, z=0.0)


class PoseStamped:
    def __init__(self):
        self.header = types.SimpleNamespace(frame_id="", stamp=0)
        self.pose = types.SimpleNamespace(position=point(),
            orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0))


class PathMessage:
    def __init__(self):
        self.header = types.SimpleNamespace(frame_id="", stamp=0)
        self.poses = []


class Marker:
    ADD, DELETE, LINE_LIST, SPHERE, TEXT_VIEW_FACING, ARROW = range(6)

    def __init__(self):
        pose = PoseStamped()
        self.header, self.pose = pose.header, pose.pose
        self.points = []
        self.scale = point()
        self.color = types.SimpleNamespace(r=0.0, g=0.0, b=0.0, a=0.0)


class NodeTests(unittest.TestCase):
    def setUp(self):
        self.params, self.publishers, self.callbacks = {}, {}, {}
        self.now = 10.0
        self.ros = mock.Mock()
        self.ros.get_param.side_effect = lambda name, default: self.params.get(name, default)
        self.ros.Time.now.side_effect = lambda: types.SimpleNamespace(to_sec=lambda: self.now)
        self.ros.Publisher.side_effect = self.publisher
        self.ros.Service.side_effect = self.service
        self.tf = mock.Mock()
        modules = {}
        for name, items in {
            "autoware_msgs.msg": dict(LaneArray=object),
            "geometry_msgs.msg": dict(Point=point, PoseStamped=PoseStamped, TwistStamped=object),
            "nav_msgs.msg": dict(Path=PathMessage),
            "std_msgs.msg": dict(String=lambda data: types.SimpleNamespace(data=data), Int32=object, Float64=object),
            "std_srvs.srv": dict(Trigger=object, TriggerResponse=lambda **kw: types.SimpleNamespace(**kw)),
            "visualization_msgs.msg": dict(Marker=Marker, MarkerArray=lambda **kw: types.SimpleNamespace(**kw))
        }.items():
            package = name.split(".")[0]
            modules.setdefault(package, types.ModuleType(package))
            modules[name] = types.ModuleType(name)
            for key, value in items.items():
                setattr(modules[name], key, value)
        modules.update(rospy=self.ros, tf=self.tf)
        patch = mock.patch.dict(sys.modules, modules)
        patch.start()
        self.addCleanup(patch.stop)
        spec = importlib.util.spec_from_file_location("preview_node_test", os.path.join(PACKAGE, "src", "cyclist_preview_node.py"))
        self.module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.module)
        patch = mock.patch.object(self.module.threading, "Thread")
        patch.start()
        self.addCleanup(patch.stop)
        self.node = self.module.CyclistPreviewNode()
        self.addCleanup(self.node.stop)

    def publisher(self, topic, *args, **kwargs):
        self.publishers[topic] = mock.Mock()
        return self.publishers[topic]

    def service(self, name, kind, callback):
        self.callbacks[name] = callback
        return mock.Mock()

    def route(self, y=0, stop=61, frame="map"):
        from test_trajectory_shift import lane
        return types.SimpleNamespace(lanes=[lane([(float(x), y) for x in range(stop)], frame=frame)])

    def ready(self):
        self.node.route_callback(self.route())
        pose = PoseStamped()
        pose.header.frame_id, pose.pose.position.x = "map", 2.0
        self.node.pose_callback(pose)

    def status(self):
        self.node.publish_status(force=True)
        return json.loads(self.node.status_pub.publish.call_args.args[0].data)

    def test_only_visualization_publishers_and_preview_services_exist(self):
        prefix = "/adeye/cyclist_preview/"
        self.assertEqual(set(self.publishers), {prefix + s for s in ("reference_path", "predicted_path", "markers", "status", "reply")})
        self.assertEqual(set(self.callbacks), {prefix + s for s in ("start", "pause", "resume", "reset")})
        self.ready()
        self.node.tick()
        self.assertEqual(self.node.model.state, "EMPTY")
        self.assertFalse(self.status()["vehicle_control_enabled"])

    def test_missing_inputs_and_short_route_rejected_without_start(self):
        self.assertFalse(self.node.service("start").success)
        self.ready()
        self.node.route_callback(self.route(stop=10))
        reply = self.node.service("start")
        self.assertFalse(reply.success)
        self.assertIn("too short", reply.message)
        self.assertEqual(self.node.model.state, "EMPTY")

    def test_start_draws_bike_and_fixed_paths_in_map(self):
        self.ready()
        self.assertTrue(self.node.service("start").success)
        path = self.node.predicted_pub.publish.call_args.args[0]
        self.assertEqual(path.header.frame_id, "map")
        self.assertEqual(path.poses[0].pose.position.x, 7)
        self.assertEqual(path.poses[-1].pose.position.x, 13)
        markers = self.node.marker_pub.publish.call_args.args[0].markers
        self.assertEqual(len(markers), 8)
        self.assertIn("from vehicle pose", markers[2].text)
        self.assertIn("PREVIEW ONLY", markers[2].text)
        self.assertEqual(self.status()["distance_from_vehicle_pose_m"], 5)

    def test_route_updates_and_pose_updates_do_not_move_reference(self):
        self.ready()
        self.node.service("start")
        frozen = self.node.model.route
        path_count = self.node.path_pub.publish.call_count
        self.node.route_callback(self.route(y=20))
        self.node.pose = (4, 0)
        self.now = 11
        self.node.tick()
        self.assertIs(self.node.model.route, frozen)
        self.assertEqual(self.node.model.sample()["position"][:2], (8, 0))
        self.assertEqual(self.status()["distance_from_vehicle_pose_m"], 4)
        self.assertEqual(self.node.path_pub.publish.call_count, path_count)
        self.assertTrue(self.status()["candidate_differs_from_reference"])
        self.assertIn("frozen reference", self.status()["route_error"])

    def test_multiple_routes_need_explicit_index(self):
        self.ready()
        route = self.route()
        route.lanes += self.route(y=1).lanes
        self.node.route_callback(route)
        self.assertFalse(self.node.service("start").success)
        self.params["~route_index"] = 1
        self.assertTrue(self.node.service("start").success)
        self.assertEqual(self.node.model.sample()["position"][1], 1)

    def test_frames_are_checked_and_pose_can_be_transformed(self):
        self.ready()
        self.node.route_callback(self.route(frame="world"))
        self.assertFalse(self.node.service("start").success)
        self.node.route_callback(self.route())
        pose = PoseStamped()
        pose.header.frame_id = "world"
        transformed = PoseStamped()
        transformed.pose.position.x = 2
        self.tf.TransformListener.return_value.transformPose.return_value = transformed
        self.node.pose_callback(pose)
        self.assertTrue(self.node.service("start").success)

    def test_new_goal_invalidates_without_reanchoring_or_auto_restart(self):
        self.ready()
        self.node.service("start")
        frozen = self.node.model.route
        self.node.goal_callback(None)
        self.node.route_callback(self.route(y=1))
        self.now = 20
        self.node.tick()
        self.assertEqual(self.node.model.state, "INVALIDATED")
        self.assertIs(self.node.model.route, frozen)
        self.assertTrue(self.node.service("start").success)
        self.assertEqual(self.node.model.sample()["position"][1], 1)

    def test_paused_clock_freezes_and_backwards_clock_invalidates(self):
        self.ready()
        self.node.service("start")
        count = self.node.marker_pub.publish.call_count
        for _ in range(20):
            self.node.tick()
        self.assertEqual(self.node.marker_pub.publish.call_count, count)
        self.now = 9
        self.node.tick()
        self.assertEqual(self.node.model.state, "INVALIDATED")
        self.now = 100
        self.node.tick()
        self.assertEqual(self.node.model.state, "INVALIDATED")

    def test_services_pause_resume_and_reset_only_preview(self):
        self.ready()
        self.callbacks["/adeye/cyclist_preview/start"](None)
        self.now = 11
        self.assertTrue(self.node.service("pause").success)
        self.now = 100
        self.node.tick()
        self.assertEqual(self.node.model.sample()["position"][0], 8)
        self.assertTrue(self.node.service("resume").success)
        self.assertTrue(self.node.service("reset").success)
        self.assertEqual(self.node.model.state, "EMPTY")
        self.assertEqual(self.node.path_pub.publish.call_args.args[0].poses, [])
        self.assertTrue(all(m.action == Marker.DELETE for m in self.node.marker_pub.publish.call_args.args[0].markers))

    def test_stale_or_invalid_pose_is_information_only(self):
        self.ready()
        self.node.service("start")
        bad_pose = PoseStamped()
        self.node.pose_callback(bad_pose)
        self.now = 11
        self.node.tick()
        status = self.status()
        self.assertEqual(self.node.model.state, "RUNNING")
        self.assertIsNone(status["distance_from_vehicle_pose_m"])
        self.assertTrue(status["pose_error"])

    def test_parameter_changes_do_not_change_current_preview(self):
        self.ready()
        self.node.service("start")
        self.params["~cyclist_speed_mps"] = 100
        self.now = 11
        self.node.tick()
        self.assertEqual(self.node.model.sample()["position"][0], 8)
        self.assertFalse(self.node.service("start").success)

    def test_preview_waits_for_first_replay_clock_before_manual_start(self):
        self.ready()
        self.now = 0
        self.params["/use_sim_time"] = True
        self.assertFalse(self.node.service("start").success)
        self.assertEqual(self.node.model.state, "EMPTY")
        self.now = 100
        self.assertTrue(self.node.service("start").success)

    def test_blank_legacy_route_frames_are_accepted_but_not_modified(self):
        self.ready()
        message = self.route(frame="")
        original = copy.deepcopy(message)
        self.node.route_callback(message)
        self.assertTrue(self.node.service("start").success)
        self.assertEqual(message, original)
        self.assertEqual(self.node.path_pub.publish.call_args.args[0].header.frame_id, "map")

    def test_paused_status_is_not_published_on_every_tick(self):
        self.ready()
        self.node.service("start")
        count = self.node.status_pub.publish.call_count
        for _ in range(20):
            self.node.tick()
        self.assertEqual(self.node.status_pub.publish.call_count, count)

    def test_launcher_starts_no_other_nodes_and_registers_install_helper(self):
        root = ET.parse(os.path.join(PACKAGE, "launch", "fault_injection", "cyclist_preview.launch")).getroot()
        self.assertEqual(len(root.findall("node")), 1)
        self.assertEqual(root.find("node").get("type"), "cyclist_preview_node.py")
        self.assertEqual(root.findall("include"), [])
        with open(os.path.join(PACKAGE, "CMakeLists.txt")) as source:
            cmake = source.read()
        self.assertIn("src/cyclist_preview_node.py", cmake)
        self.assertIn("install(FILES src/cyclist_preview_model.py", cmake)
        self.assertRegex(cmake, r"foreach\(helper\b[^)]*\bcyclist_preview_model\b[^)]*\)")

    def gui_request(self, action="start", **overrides):
        data = dict(schema_version=1, boot_id=self.node.boot_id, request_token=self.node.request_token,
                    request_id="a" * 32, action=action)
        if action == "start":
            data["settings"] = dict(self.node.defaults, initial_distance=2.0, speed=0.5)
        data.update(overrides)
        self.node.request_callback(types.SimpleNamespace(data=json.dumps(data)))
        return data, json.loads(self.node.reply_pub.publish.call_args.args[0].data)

    def test_gui_settings_apply_atomically_without_changing_ros_parameters(self):
        self.ready()
        defaults = copy.deepcopy(self.node.defaults)
        _, reply = self.gui_request()
        self.assertTrue(reply["success"])
        self.assertEqual(self.node.model.sample()["position"][0], 4)
        self.assertEqual(self.node.settings["speed"], 0.5)
        self.assertEqual(self.node.defaults, defaults)
        self.ros.set_param.assert_not_called()
        self.assertEqual(self.status()["last_request"], reply)

    def test_duplicate_start_cannot_restart_a_reset_preview(self):
        self.ready()
        data, _ = self.gui_request()
        self.node.service("reset")
        count = self.node.path_pub.publish.call_count
        self.node.request_callback(types.SimpleNamespace(data=json.dumps(data)))
        self.assertEqual(self.node.model.state, "EMPTY")
        self.assertEqual(self.node.path_pub.publish.call_count, count)

    def test_gui_can_pause_resume_and_reset_with_confirmed_replies(self):
        self.ready()
        self.gui_request()
        for action, expected, ident in (("pause", "PAUSED", "b"), ("resume", "RUNNING", "c"), ("reset", "EMPTY", "d")):
            _, reply = self.gui_request(action, request_id=ident * 32)
            self.assertTrue(reply["success"])
            self.assertEqual(reply["state"], expected)

    def test_old_boot_goal_token_and_latched_requests_are_rejected(self):
        self.ready()
        for changes in (dict(boot_id="old"), dict(request_token="old")):
            _, reply = self.gui_request(request_id="b" * 32, **changes)
            self.assertFalse(reply["success"])
            self.assertEqual(self.node.model.state, "EMPTY")
        message = types.SimpleNamespace(data=json.dumps(dict(schema_version=1, request_id="c" * 32,
            boot_id=self.node.boot_id, request_token=self.node.request_token, action="reset")),
            _connection_header={"latching": "1"})
        self.node.request_callback(message)
        self.assertFalse(json.loads(self.node.reply_pub.publish.call_args.args[0].data)["success"])

    def test_bad_gui_values_never_partly_replace_settings(self):
        self.ready()
        settings = dict(self.node.defaults, speed=0.2, cruise_distance=float("nan"))
        _, reply = self.gui_request(settings=settings)
        self.assertFalse(reply["success"])
        self.assertEqual(self.node.model.state, "EMPTY")
        self.assertIsNone(self.node.settings)
        _, reply = self.gui_request(request_id="b" * 32, settings={"speed": 1})
        self.assertFalse(reply["success"])

    def test_invalid_ros_defaults_do_not_break_status_or_manual_override(self):
        self.ready()
        self.params["~cyclist_speed_mps"] = float("nan")
        self.assertFalse(self.node.service("start").success)
        self.assertTrue(self.status()["defaults_error"])
        _, reply = self.gui_request()
        self.assertTrue(reply["success"])

    def test_malformed_request_ids_do_not_crash_callback(self):
        for ident in ([], {}, 1, None, "short"):
            _, reply = self.gui_request(request_id=ident)
            self.assertFalse(reply["success"])
        for text in ("[]", "null", "not json"):
            self.node.request_callback(types.SimpleNamespace(data=text))
            self.assertFalse(json.loads(self.node.reply_pub.publish.call_args.args[0].data)["success"])


    def response_inputs(self, target=2.0, speed=2.0):
        def message(value):
            return types.SimpleNamespace(twist=types.SimpleNamespace(linear=types.SimpleNamespace(x=value)))
        self.node.target_callback(message(target))
        self.node.speed_callback(message(speed))

    def test_response_waits_for_inputs_without_stopping_or_sending_commands(self):
        self.ready()
        self.assertTrue(self.node.service("start").success)
        self.assertEqual(self.status()["response"]["state"], "WAITING_FOR_INPUTS")
        self.response_inputs()
        self.node.tick()
        status = self.status()
        self.assertEqual(status["response"]["effective_speed_mps"], 1)
        self.assertEqual(status["target_speed_topic"], "/TwistS")
        self.assertEqual(status["measured_speed_topic"], "/current_velocity")
        self.assertTrue(all(topic.startswith(self.node.PREFIX) for topic in self.publishers))
        self.ros.set_param.assert_not_called()

    def test_response_continues_after_cyclist_stops_and_keeps_zero(self):
        self.ready()
        self.response_inputs()
        self.params["~response_variant"] = "late"
        self.params["~response_normal_start_distance"] = 15.0
        self.assertTrue(self.node.service("start").success)
        self.now = 20
        self.node.tick()
        self.assertEqual(self.node.model.state, "FINISHED")
        self.assertEqual(self.status()["response"]["state"], "FOLLOWING")
        self.node.pose = (18.2, 0)
        self.now = 21
        self.node.tick()
        self.assertEqual(self.status()["response"]["state"], "SLOWING")
        self.now = 30
        self.node.tick()
        self.assertEqual(self.status()["response"]["effective_speed_mps"], 0)
        self.response_inputs(target=10)
        self.node.pose = (2, 0)
        self.node.tick()
        self.assertEqual(self.status()["response"]["state"], "ZERO_SPEED_REQUESTED")
        self.assertFalse(self.node.service("start").success)

    def test_response_pause_resume_works_after_cyclist_is_finished(self):
        self.ready()
        self.response_inputs()
        self.node.service("start")
        self.now = 20
        self.node.tick()
        self.assertTrue(self.node.service("pause").success)
        elapsed = self.status()["response"]["elapsed_s"]
        self.now = 100
        self.node.pose = (6, 0)
        self.node.tick()
        self.assertEqual(self.status()["response"]["elapsed_s"], elapsed)
        self.assertEqual(self.status()["response"]["state"], "FOLLOWING")
        self.assertTrue(self.node.service("resume").success)
        self.assertEqual(self.status()["response"]["state"], "SLOWING")
        self.assertTrue(self.node.service("reset").success)
        self.assertIsNone(self.status()["response"])

    def test_response_bad_start_does_not_partly_replace_the_animation(self):
        self.ready()
        self.params["~response_variant"] = "early"
        self.params["~response_adjustment"] = 4
        self.assertFalse(self.node.service("start").success)
        self.assertEqual(self.node.model.state, "EMPTY")
        self.assertIsNone(self.node.response)
        self.params["~response_variant"] = "normal"
        self.params["~response_normal_start_distance"] = 100
        self.assertFalse(self.node.service("start").success)
        self.assertEqual(self.node.model.state, "EMPTY")

    def test_gui_response_settings_are_atomic_and_ages_do_not_stop_calculation(self):
        self.ready()
        self.response_inputs()
        settings = dict(self.module.RESPONSE_DEFAULTS, variant="early", adjustment=.5)
        _, reply = self.gui_request(response_settings=settings)
        self.assertTrue(reply["success"])
        self.assertEqual(self.status()["response"]["selected_start_route_m"], 4.5)
        self.node.target_received = self.node.speed_received = 0
        self.node.pose_received = self.node.route_received = 0
        self.node.pose = (5, 0)
        self.now = 11
        self.node.tick()
        self.assertEqual(self.status()["response"]["state"], "SLOWING")
        self.now = 12
        self.node.tick()
        limit = self.status()["response"]["scenario_limit_mps"]
        self.node.target_callback(types.SimpleNamespace(twist=types.SimpleNamespace(linear=types.SimpleNamespace(x=float("nan")))))
        self.now = 13
        self.node.tick()
        self.assertEqual(self.status()["response"]["scenario_limit_mps"], limit)
        self.assertTrue(self.status()["target_error"])
        self.ros.set_param.assert_not_called()

    def test_goal_or_backward_time_invalidates_response_without_resume(self):
        for action in ("goal", "clock"):
            self.node.service("reset")
            self.ready()
            self.response_inputs()
            self.now = 10
            self.node.service("start")
            if action == "goal":
                self.node.goal_callback(PoseStamped())
            else:
                self.now = 9
                self.node.tick()
            self.assertEqual(self.status()["response"]["state"], "INVALIDATED")
            self.now = 50
            self.node.tick()
            self.assertEqual(self.status()["response"]["state"], "INVALIDATED")


class ManagerPreviewLaunchTests(unittest.TestCase):
    def launch(self, name):
        return ET.parse(os.path.join(PACKAGE, "launch", name)).getroot()

    def test_live_and_offline_managers_start_one_optional_preview_backend(self):
        for name in ("manager_real_world.launch", "fault_injection/manager_offline_replay.launch"):
            root = self.launch(name)
            flags = root.findall("arg[@name='enable_cyclist_preview']")
            self.assertEqual(len(flags), 1, name)
            self.assertEqual(flags[0].get("default"), "false", name)
            preview = [item for item in root.iter("include")
                       if item.get("file", "").endswith("/cyclist_preview.launch")]
            self.assertEqual(len(preview), 1, name)
            self.assertIn(preview[0], list(root), name)
            if name == "manager_real_world.launch":
                self.assertEqual(preview[0].get("if"), "$(eval arg('enable_cyclist_preview') or arg('enable_cyclist_control'))")
                self.assertIn("not arg('use_recorded_acceleration')", preview[0].find("arg").get("value"))
            else:
                self.assertEqual(preview[0].get("if"), "$(arg enable_cyclist_preview)", name)
                self.assertEqual(preview[0].findall("arg"), [], name)

    def test_every_live_module_forwards_flag_to_its_one_manager(self):
        modules = ("configured", "base", "proxy_only", "steering_faults", "acceleration_faults",
                   "steering_acceleration_faults", "lidar_faults", "gnss_faults", "sensor_faults", "all_faults")
        for module in modules:
            name = "fault_injection/manager_real_world_%s.launch" % module
            root = self.launch(name)
            flags = root.findall("arg[@name='enable_cyclist_preview']")
            self.assertEqual(len(flags), 1, name)
            self.assertEqual(flags[0].get("default"), "false", name)
            target = ("/fault_injection/manager_real_world_sensor_faults.launch" if module == "all_faults"
                      else "/manager_real_world.launch")
            managers = [item for item in root.iter("include") if item.get("file", "").endswith(target)]
            self.assertEqual(len(managers), 1, name)
            forwarded = managers[0].findall("arg[@name='enable_cyclist_preview']")
            self.assertEqual(len(forwarded), 1, name)
            self.assertEqual(forwarded[0].get("value"), "$(arg enable_cyclist_preview)", name)
            self.assertFalse(any(item.get("file", "").endswith("/cyclist_preview.launch")
                                 for item in root.iter("include")), name)

    def test_preview_failure_cannot_shut_down_manager_and_no_auto_start(self):
        root = self.launch("fault_injection/cyclist_preview.launch")
        nodes = root.findall("node")
        self.assertEqual(len(nodes), 1)
        self.assertEqual(nodes[0].get("type"), "cyclist_preview_node.py")
        self.assertNotEqual(nodes[0].get("required"), "true")
        self.assertFalse(any(item.get("name", "").lower() in ("autostart", "auto_start")
                             for item in root.iter("param")))
        self.assertEqual(root.find("arg[@name='enable_vehicle_control']").get("default"), "false")


if __name__ == "__main__":
    unittest.main()
