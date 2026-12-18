#!/usr/bin/env python
"""Real ROS chain on test topics. Synthetic inputs, no CAN or physical car.

Build the catkin workspace with CATKIN_ENABLE_TESTING=ON, source devel/setup.bash,
then run: rostest adeye cyclist_lifecycle.test
Use rostest's separate master; do not launch this fixture alongside a live manager.
The logger prints its temporary file path. Files are kept for checking results.
This checks requested outputs, not real braking, CAN acceptance or stopping distance.
"""
import json
import tempfile
import threading
import time
import unittest
import uuid

import rosnode
import rospy
import rostest
from autoware_msgs.msg import Lane, LaneArray, Waypoint
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Float64, Int32, String
from std_srvs.srv import Trigger
from cyclist_test_fault_logger import FaultInjectionManager

PREFIX = "/cyclist_validation/"


class CyclistRosLifecycle(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.values, self.messages = {}, {}
        self.position, self.speed, self.target = 2.0, 1.5, 2.0
        self.vehicle_state, self.vehicle_boot = "ENABLED", "fixture-123-456"
        self.omit_inputs = False
        self.subscribers, self.publishers = [], {}
        for key, kind in (("live_status", String), ("live_reply", String), ("controller_status", String),
                          ("events", String), ("preview_status", String), ("preview_reply", String),
                          ("controller_request", String), ("fault_status", String),
                          ("output", Float64), ("nominal", Float64), ("baseline_acceleration", Float64),
                          ("fault_log", String), ("adeye_fault_log", String)):
            self.subscribers.append(rospy.Subscriber(PREFIX + key, kind,
                lambda message, name=key: self.receive(name, message), queue_size=100))
        for key, kind in (("pose", PoseStamped), ("target", TwistStamped), ("speed", TwistStamped),
                          ("vehicle_status", String), ("live_request", String), ("preview_request", String), ("commands", String),
                          ("goal", PoseStamped), ("goal_limit", Float64), ("channel", Int32)):
            self.publishers[key] = rospy.Publisher(PREFIX + key, kind, queue_size=10, latch=False)
        self.route_pub = rospy.Publisher(PREFIX + "route", LaneArray, queue_size=1, latch=True)
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self.feed)
        self.worker.daemon = True
        self.worker.start()
        self.addCleanup(self.cleanup)
        self.wait(lambda: all(self.publishers[key].get_num_connections() for key in
            ("pose", "target", "speed", "vehicle_status", "live_request", "preview_request", "commands", "goal_limit", "channel")), "test subscriptions")
        self.wait(lambda: self.controller().get("vehicle_known") and not self.controller().get("engaged"), "disengaged controller")
        self.wait(lambda: self.latest("live_status") is not None, "live backend")
        self.wait(lambda: ((self.latest("live_status") or {}).get("controller") or {}).get("vehicle_known") and
                  not ((self.latest("live_status") or {}).get("controller") or {}).get("engaged", True), "backend disengagement")
        self.publishers["goal_limit"].publish(Float64(data=-1))
        self.publishers["commands"].publish(String(data="ACCELOFFSET_command=0"))
        self.wait(lambda: not self.controller().get("goal_stop_active"), "goal-stop release")
        self.request("clear")
        self.route_pub.publish(self.route())
        self.wait(lambda: (self.latest("preview_status") or {}).get("candidate_route_count") == 1, "route")
        self.wait(lambda: self.controller().get("normal_speed_mps") == 2, "speed inputs")

        # Use the real manager logger, but do not create a manager or command callback.
        folder = tempfile.mkdtemp(prefix="adeye-cyclist-log-")
        rospy.set_param("~fault_log_dir", folder)
        self.logger = FaultInjectionManager(None)
        self.addCleanup(self.logger._close_fault_log)
        rospy.loginfo("Cyclist test event log: %s", self.logger.fault_log_path)
        self.wait(lambda: self.publishers["commands"].get_num_connections() >= 3, "command observers")

    def cleanup(self):
        self.vehicle_state = "ENABLED"
        self.publishers["vehicle_status"].publish(self.ad_message())
        self.stop.set()
        self.worker.join(2)
        for connection in self.subscribers + list(self.publishers.values()) + [self.route_pub]:
            connection.unregister()

    def receive(self, key, message):
        value = json.loads(message.data) if key in ("live_status", "live_reply", "controller_status", "events", "preview_status", "preview_reply", "controller_request", "fault_status") else message.data
        with self.lock:
            self.values[key] = value
            self.messages.setdefault(key, []).append(value)

    def latest(self, key):
        with self.lock:
            return self.values.get(key)

    def history(self, key):
        with self.lock:
            return list(self.messages.get(key, []))

    def controller(self):
        return self.latest("controller_status") or {}

    def record(self):
        return self.controller().get("record", {})

    def wait(self, condition, description, timeout=10):
        deadline = time.time() + timeout
        while time.time() < deadline and not rospy.is_shutdown():
            if condition():
                return
            time.sleep(.02)
        self.fail("Timed out waiting for %s; live=%r controller=%r" %
                  (description, self.latest("live_status"), self.controller()))

    def settle(self, seconds=.7):
        # Test pacing only; no production timeout or control action.
        until = time.time() + seconds
        while time.time() < until and not rospy.is_shutdown():
            time.sleep(.02)

    def ad_message(self):
        return String(data=json.dumps(dict(source="ros2can", state=self.vehicle_state,
            boot_id=self.vehicle_boot, ad_mode_state=1 if self.vehicle_state == "ENGAGED" else 0,
            wall_time_s=time.time())))

    def feed(self):
        while not self.stop.is_set() and not rospy.is_shutdown():
            self.publishers["vehicle_status"].publish(self.ad_message())
            if not self.omit_inputs:
                pose = PoseStamped()
                pose.header.frame_id = "map"
                pose.pose.position.x, pose.pose.orientation.w = self.position, 1
                self.publishers["pose"].publish(pose)
                for key, value in (("target", self.target), ("speed", self.speed)):
                    message = TwistStamped()
                    message.header.stamp = rospy.Time.now()
                    message.twist.linear.x = value
                    self.publishers[key].publish(message)
            self.stop.wait(.05)

    @staticmethod
    def route():
        lane = Lane()
        lane.header.frame_id = "map"
        for x in range(101):
            point = Waypoint()
            point.pose.pose.position.x, point.pose.pose.orientation.w = float(x), 1
            point.twist.twist.linear.x = 2
            lane.waypoints.append(point)
        return LaneArray(lanes=[lane])

    def request(self, action, variant="normal", success=True, scenario=None, crossing=None):
        status = self.latest("live_status")
        data = dict(schema_version=1, boot_id=status["boot_id"], request_token=status["request_token"],
                    request_id=uuid.uuid4().hex, action=action)
        if action == "activate":
            data.update(settings=dict(initial_distance=5, speed=1, cruise_distance=5, deceleration=.5,
                                      route_index=-1, match_tolerance=3),
                response_settings=dict(variant=variant, normal_start_distance=3, adjustment=1,
                                       following_speed=1, deceleration=.5, jerk=.5, stopped_speed=.1))
            if scenario is not None:
                data["scenario"] = scenario
            if crossing is not None:
                data["crossing_settings"] = crossing
        self.publishers["live_request"].publish(String(data=json.dumps(data)))
        def result():
            return next((reply for reply in self.history("live_reply") if
                         reply.get("request_id") == data["request_id"] and reply.get("confirmed")), None)
        self.wait(lambda: result() is not None, "confirmed public " + action)
        self.assertEqual(result()["success"], success, result())
        def reported():
            status = self.latest("live_status") or {}
            return any(isinstance(reply, dict) and reply.get("request_id") == data["request_id"] and
                       reply.get("confirmed") for reply in
                       (status.get("last_request"), status.get("last_confirmed_request")))
        # A reply and its updated request token can arrive on different topics.
        self.wait(reported, "status containing the final " + action + " result")
        return data

    def preview_request(self, action, direction="left_to_right"):
        status = self.latest("preview_status")
        data = dict(schema_version=1, boot_id=status["boot_id"], request_token=status["request_token"],
                    request_id=uuid.uuid4().hex, action=action)
        if action == "start":
            data.update(scenario=dict(kind="jaywalker", crossing_direction=direction),
                settings=dict(initial_distance=5, speed=.5, cruise_distance=0, deceleration=1, route_index=-1, match_tolerance=3),
                crossing_settings=dict(start_side_distance=2, finish_side_distance=2),
                response_settings=dict(variant="late", normal_start_distance=3, adjustment=1,
                                       following_speed=1, deceleration=.5, jerk=.5, stopped_speed=.1))
        self.publishers["preview_request"].publish(String(data=json.dumps(data)))
        def result():
            return next((reply for reply in self.history("preview_reply") if reply.get("request_id") == data["request_id"]), None)
        self.wait(lambda: result() is not None, "public preview " + action)
        self.assertTrue(result()["success"], result())
        self.wait(lambda: ((self.latest("preview_status") or {}).get("last_request") or {}).get("request_id") == data["request_id"],
                  "preview status with updated request token")
        return data

    def engage(self):
        self.vehicle_state = "ENGAGED"
        self.wait(lambda: self.controller().get("engaged"), "ENGAGED")
        self.wait(lambda: ((self.latest("live_status") or {}).get("controller") or {}).get("engaged"), "backend ENGAGED")

    def disengage(self):
        self.vehicle_state = "FAULT"
        self.wait(lambda: not self.record().get("active"), "test ended on software disengagement")
        self.wait(lambda: (self.latest("live_status") or {}).get("phase") == "ENDED", "backend ENDED")

    def test_normal_early_late_chain_zero_latch_and_writable_event_log(self):
        self.wait(lambda: self.latest("baseline_acceleration") is not None, "baseline output")
        self.assertAlmostEqual(self.latest("baseline_acceleration"), .05, places=5)
        for variant, selected in (("normal", 5), ("early", 4), ("late", 6)):
            self.position, self.speed, self.target = 2, 1.5, 2
            self.vehicle_state = "ENABLED"
            self.wait(lambda: not self.controller().get("engaged"), "disengaged")
            self.wait(lambda: not ((self.latest("live_status") or {}).get("controller") or {}).get("engaged", True), "backend disengaged")
            self.request("clear")
            self.settle()
            self.engage()
            data = self.request("activate", variant)
            self.wait(lambda: self.record().get("active") and self.controller().get("effective_speed_mps") == 1, "accepted following ceiling")
            self.wait(lambda: (self.latest("live_status") or {}).get("phase") == "ACTIVE", "backend active")
            self.assertTrue(any(reply.get("request_id") == data["request_id"] and reply.get("confirmed") is False
                                for reply in self.history("live_reply")))
            self.wait(lambda: self.latest("output") is not None and abs(self.latest("output") + .05) < 1e-5, "following acceleration through proxy")
            self.assertAlmostEqual(self.latest("baseline_acceleration"), .05, places=5)
            self.assertEqual(self.latest("live_status")["response"]["selected_start_route_m"], selected)
            self.request("clear", success=False)
            self.assertTrue(self.record()["active"])
            activation_count = len([e for e in self.history("events") if e["event"] == "activated"])
            self.publishers["live_request"].publish(String(data=json.dumps(data)))
            self.position = selected - .1
            self.settle()
            self.assertEqual(self.record()["stage"], "FOLLOWING")
            self.assertEqual(len([e for e in self.history("events") if e["event"] == "activated"]), activation_count)
            self.position = selected + .05
            self.wait(lambda: self.record().get("stage") == "SLOWING", "slowing at " + variant + " point")
            self.wait(lambda: self.record().get("stage") == "ZERO_SPEED_REQUESTED", "zero-speed latch")
            self.assertEqual(self.record()["limit"], 0)
            self.wait(lambda: self.controller().get("effective_speed_mps") == 0, "effective zero target")
            self.assertLessEqual(self.latest("output"), 0)
            self.assertGreaterEqual(self.latest("output"), -.500001)
            self.target = 5
            self.speed = .05
            self.wait(lambda: (self.latest("live_status") or {}).get("response", {}).get("observed_low_speed") is not None, "observed low-speed position")
            self.wait(lambda: abs(self.latest("output")) < 1e-6, "no brake hold near standstill")
            self.assertEqual(self.record()["limit"], 0)
            self.omit_inputs = True
            self.settle(1.0)
            self.assertEqual(self.record()["limit"], 0)
            self.assertTrue(self.record()["active"])
            self.omit_inputs = False
            self.disengage()
            self.engage()
            self.settle()
            self.assertFalse(self.record()["active"])
        self.wait(lambda: any("CYCLIST:ended" in line for line in self.history("fault_log")), "fault-log alias")
        self.wait(lambda: any("CYCLIST:ended" in line for line in self.history("adeye_fault_log")), "AD-EYE fault log")
        with open(self.logger.fault_log_path) as source:
            text = source.read()
        for event in ("activated", "stage_changed", "ended"):
            self.assertIn("CYCLIST:" + event, text)
        self.assertEqual(text.count("CYCLIST:activated"), 3)
        self.assertFalse(rospy.has_param("/adeye/cyclist_control/retained"))

    def test_selected_cyclist_and_jaywalker_scenarios_reach_the_controller_and_proxy(self):
        cases = (("approaching_cyclist", None, "early", 4),
                 ("jaywalker", "left_to_right", "late", 6),
                 ("jaywalker", "right_to_left", "late", 6))
        for kind, direction, variant, selected in cases:
            self.position, self.speed, self.target = 2, 1.5, 2
            self.vehicle_state = "ENABLED"
            self.wait(lambda: not self.controller().get("engaged"), "disengaged controller")
            self.wait(lambda: not ((self.latest("live_status") or {}).get("controller") or {}).get("engaged", True), "disengaged backend")
            self.request("clear")
            self.settle()
            self.engage()
            scenario = dict(kind=kind, crossing_direction=direction)
            sides = dict(start_side_distance=2, finish_side_distance=4) if kind == "jaywalker" else None
            self.request("activate", variant, scenario=scenario, crossing=sides)
            self.wait(lambda: self.record().get("active") and self.controller().get("effective_speed_mps") == 1, "selected scenario ceiling")
            status = self.latest("live_status")
            self.assertEqual(status["applied_scenario"], scenario)
            self.assertEqual(status["response"]["selected_start_route_m"], selected)
            if kind == "jaywalker":
                self.assertEqual(status["actor"]["actor_type"], "pedestrian")
                self.assertIsNone(status["cyclist"])
                self.assertEqual(status["applied_crossing_settings"], sides)
            self.wait(lambda: self.latest("output") is not None and abs(self.latest("output") + .05) < 1e-5, "scenario acceleration through proxy")
            self.request("clear", success=False)
            self.position = selected + .05
            self.wait(lambda: self.record().get("stage") == "SLOWING", "selected slowing point")
            self.wait(lambda: self.record().get("stage") == "ZERO_SPEED_REQUESTED", "selected scenario zero latch")
            self.wait(lambda: self.controller().get("effective_speed_mps") == 0, "effective zero target")
            self.assertEqual(self.record()["limit"], 0)
            self.assertLessEqual(self.latest("output"), 0)
            self.target = 5
            self.settle()
            self.assertEqual(self.record()["limit"], 0)
            self.disengage()
            session = status["session_id"]
            for key in ("fault_log", "adeye_fault_log"):
                self.wait(lambda name=key: any("CYCLIST:ended" in line and session in line for line in self.history(name)), "scenario event on " + key)
            with open(self.logger.fault_log_path) as source:
                events = [json.loads(line.split(" | ", 2)[2]) for line in source if " | CYCLIST:" in line]
            activated = [event for event in events if event["session"] == session and event["event"] == "activated"]
            self.assertEqual(len(activated), 1)
            self.assertEqual(activated[0]["scenario"], scenario)
            self.assertEqual(activated[0]["crossing_settings"], sides)
            self.assertEqual(activated[0]["response"]["selected_start_route_m"], selected)

    def test_jaywalker_public_preview_both_directions_never_commands_live_controller(self):
        self.wait(lambda: self.latest("baseline_acceleration") is not None, "baseline acceleration")
        for direction, sign in (("left_to_right", 1), ("right_to_left", -1)):
            self.preview_request("reset")
            before = len(self.history("controller_request"))
            data = self.preview_request("start", direction)
            status = self.latest("preview_status")
            self.assertEqual(status["applied_scenario"]["crossing_direction"], direction)
            self.assertEqual(status["actor"]["actor_type"], "pedestrian")
            self.assertGreater(sign * status["actor"]["position"][1], 0)
            self.publishers["preview_request"].publish(String(data=json.dumps(data)))
            self.settle(.2)
            self.assertEqual(self.latest("preview_status")["preview_id"], status["preview_id"])
            self.preview_request("pause")
            paused = self.latest("preview_status")
            self.assertTrue(paused["response"]["paused"])
            self.settle(.3)
            self.assertEqual(self.latest("preview_status")["actor"]["position"], paused["actor"]["position"])
            self.preview_request("resume")
            self.position = paused["response"]["selected_start_route_m"] + .1
            self.wait(lambda: (self.latest("preview_status") or {}).get("response", {}).get("state") == "SLOWING", "preview slowing")
            self.wait(lambda: (self.latest("preview_status") or {}).get("response", {}).get("state") == "ZERO_SPEED_REQUESTED", "preview zero")
            self.wait(lambda: (self.latest("preview_status") or {}).get("state") == "FINISHED", "completed crossing")
            self.assertAlmostEqual(self.latest("preview_status")["actor"]["position"][1], -sign * 2)
            self.assertFalse(self.record()["active"])
            self.assertEqual(len(self.history("controller_request")), before)
            self.assertAlmostEqual(self.latest("nominal"), .05, places=5)
            self.assertAlmostEqual(self.latest("baseline_acceleration"), .05, places=5)
            self.preview_request("reset")
            self.assertIsNone(self.latest("preview_status")["actor"])

    def test_missing_saved_state_withholds_controller_output_until_disengaged_clear(self):
        self.engage()
        self.request("activate")
        before = self.controller()["boot_id"]
        rospy.delete_param(PREFIX + "retained")
        rosnode.kill_nodes([PREFIX + "controller"])
        self.wait(lambda: self.controller().get("boot_id") != before and self.controller().get("state") == "BLOCKED", "missing-state block")
        self.wait(lambda: (self.latest("live_status") or {}).get("phase") == "BLOCKED", "reported missing state")
        self.settle()
        count = len(self.history("nominal"))
        previous = self.latest("output")
        self.settle(1)
        self.assertEqual(len(self.history("nominal")), count)
        # Withholding controller output is not a stop: the proxy can retain its output.
        self.assertEqual(self.latest("output"), previous)
        self.request("clear", success=False)
        self.vehicle_state = "ENABLED"
        self.wait(lambda: self.controller().get("vehicle_known") and not self.controller().get("engaged"), "disengagement")
        self.wait(lambda: ((self.latest("live_status") or {}).get("controller") or {}).get("vehicle_known") and
                  not ((self.latest("live_status") or {}).get("controller") or {}).get("engaged", True), "backend disengagement")
        self.request("clear")
        self.wait(lambda: self.controller().get("state") == "INACTIVE", "cleared missing state")

    def test_component_and_controller_restart_retain_limit_without_resuming(self):
        self.engage()
        self.request("activate")
        self.wait(lambda: self.record().get("active"), "active record")
        accepted = dict(self.record())
        for name, key in (("scenario", "live_status"), ("controller", "controller_status")):
            before = self.latest(key)["boot_id"]
            killed, failed = rosnode.kill_nodes([PREFIX + name])
            self.assertEqual(failed, [])
            self.assertEqual(killed, [PREFIX + name])
            self.wait(lambda: self.latest(key).get("boot_id") != before, name + " restart")
            self.wait(lambda: self.controller().get("state") == "INTERRUPTED", "retained interrupted limit")
            self.wait(lambda: (self.latest("live_status") or {}).get("phase") == "INTERRUPTED", "interrupted script")
            self.position = 10
            self.settle()
            self.assertTrue(self.record()["active"])
            self.assertEqual(self.record()["session"], accepted["session"])
            self.assertEqual(self.record()["limit"], accepted["limit"])
            self.assertEqual(self.record()["stage"], "FOLLOWING")
        self.assertEqual(len([e for e in self.history("events") if e["event"] == "activated"]), 1)
        self.disengage()

    def test_preview_controls_new_goal_and_missing_updates_do_not_clear_live_limit(self):
        self.engage()
        self.request("activate")
        for action in ("start", "pause", "reset"):
            service = PREFIX + "preview_" + action
            rospy.wait_for_service(service, timeout=5)
            self.assertTrue(rospy.ServiceProxy(service, Trigger)().success)
        self.assertTrue(self.record()["active"])
        self.omit_inputs = True
        self.settle(1)
        self.assertEqual(self.record()["limit"], 1)
        self.assertTrue(self.record()["active"])
        self.publishers["goal"].publish(PoseStamped())
        self.wait(lambda: self.controller().get("state") == "INTERRUPTED", "new-goal interruption")
        self.assertEqual(self.record()["limit"], 1)
        self.assertTrue(self.record()["active"])
        self.omit_inputs = False
        self.disengage()

    def test_proxy_override_is_reported_and_goal_stop_keeps_its_priority(self):
        self.engage()
        self.request("activate")
        self.publishers["commands"].publish(String(data="ACCELOFFSET_command=0.1"))
        self.wait(lambda: ((self.latest("live_status") or {}).get("acceleration_fault") or {}).get("active"), "reported acceleration fault")
        self.wait(lambda: self.latest("output") is not None and abs(self.latest("output") - .05) < 1e-5, "downstream override")
        self.assertTrue(self.record()["active"])
        self.publishers["commands"].publish(String(data="ACCELERATE_command=0.2"))
        self.publishers["channel"].publish(Int32(data=1))
        self.wait(lambda: (self.latest("live_status") or {}).get("direct_acceleration_attempt") is not None, "direct attempt, acceptance unknown")
        self.wait(lambda: (self.latest("live_status") or {}).get("switch_channel") == 1, "safety channel information")
        self.publishers["goal_limit"].publish(Float64(data=.4))
        self.wait(lambda: self.controller().get("goal_stop_active") and self.controller().get("effective_speed_mps") == .4, "lower goal-stop ceiling")
        self.wait(lambda: self.latest("output") is not None and self.latest("output") < 0, "goal-stop output priority")
        self.assertTrue(self.record()["active"])
        self.assertEqual(self.record()["limit"], 1)
        self.wait(lambda: any(e["event"] == "command_conflict" for e in self.history("events")), "conflict event")
        self.disengage()


if __name__ == "__main__":
    rospy.init_node("cyclist_lifecycle_test")
    rostest.rosrun("adeye", "cyclist_lifecycle", CyclistRosLifecycle)
