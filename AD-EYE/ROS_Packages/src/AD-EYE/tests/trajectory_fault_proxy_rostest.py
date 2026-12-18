#!/usr/bin/env python
"""Exercise real ROS connections using test topics only. No CAN or car required."""
import json
import threading
import time
import unittest
import uuid

import rospy
import rostest
from autoware_msgs.msg import Lane, Waypoint
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import String


PREFIX = "/trajectory_validation/"


class TrajectoryRosLifecycle(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.values = {}
        self.messages = {}
        self.subscribers = []
        for name, kind in (("status", String), ("reply", String), ("events", String),
                           ("output", Lane), ("original_path", Path), ("output_path", Path)):
            self.subscribers.append(rospy.Subscriber(PREFIX + name, kind,
                lambda message, key=name: self.receive(key, message), queue_size=100))
        self.input = rospy.Publisher(PREFIX + "nominal", Lane, queue_size=1)
        self.pose = rospy.Publisher(PREFIX + "pose", PoseStamped, queue_size=1)
        self.ad = rospy.Publisher(PREFIX + "vehicle_status", String, queue_size=1)
        self.request = rospy.Publisher(PREFIX + "request", String, queue_size=1, latch=False)
        self.wait(lambda: all(p.get_num_connections() for p in
                             (self.input, self.pose, self.ad, self.request)), "proxy subscriptions")
        self.wait(lambda: self.latest("status") is not None, "initial status")

    def tearDown(self):
        for connection in self.subscribers + [self.input, self.pose, self.ad, self.request]:
            connection.unregister()

    def receive(self, key, message):
        value = json.loads(message.data) if isinstance(message, String) else message
        with self.lock:
            self.values[key] = value
            self.messages.setdefault(key, []).append(value)

    def latest(self, key):
        with self.lock:
            return self.values.get(key)

    def count(self, key):
        with self.lock:
            return len(self.messages.get(key, []))

    def wait(self, condition, description, timeout=8):
        # Wall time also works when a replay clock is paused.
        deadline = time.time() + timeout
        while time.time() < deadline and not rospy.is_shutdown():
            if condition():
                return
            time.sleep(0.02)
        self.fail("Timed out waiting for " + description + "; status=" + str(self.latest("status")))

    def send_ad(self, state):
        self.ad.publish(String(data=json.dumps(dict(source="ros2can", state=state,
            ad_mode_state=1 if state == "ENGAGED" else 0, wall_time_s=time.time()))))
        self.wait(lambda: self.latest("status")["vehicle_state"] == state, "AD state " + state)

    def send_pose(self):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x = 2.0
        pose.pose.orientation.w = 1.0
        sent_at = time.time()
        self.pose.publish(pose)
        self.wait(lambda: self.latest("status")["pose_age_s"] is not None and
                  self.latest("status")["wall_time_s"] - self.latest("status")["pose_age_s"] >= sent_at,
                  "new pose information")

    def lane(self, start=0):
        lane = Lane()
        # Blank frame names are used by the existing OpenPlanner output.
        for x in range(start, start + 31):
            waypoint = Waypoint()
            waypoint.pose.pose.position.x = float(x)
            waypoint.pose.pose.orientation.w = 1.0
            waypoint.twist.twist.linear.x = 1.5
            lane.waypoints.append(waypoint)
        return lane

    def send_request(self, shift):
        status = self.latest("status")
        request = dict(schema_version=1, request_id=uuid.uuid4().hex,
            boot_id=status["boot_id"], activation_token=status["activation_token"],
            action="activate", shift_m=shift, transition_length_m=10.0)
        self.request.publish(String(data=json.dumps(request)))
        self.wait(lambda: (self.latest("reply") or {}).get("request_id") == request["request_id"],
                  "activation reply")
        return request

    def test_complete_left_and_right_lifecycle(self):
        self.send_ad("ENABLED")
        self.send_pose()
        self.input.publish(self.lane())
        self.wait(lambda: self.latest("output") is not None, "pass-through output")
        self.assertEqual(self.latest("output").waypoints[-1].pose.pose.position.y, 0.0)
        self.send_request(0.8)
        self.assertFalse(self.latest("reply")["accepted"])

        self.send_ad("ENGAGED")
        self.wait(lambda: self.latest("status")["pose_age_s"] is not None, "pose information")
        first = self.send_request(0.8)
        self.assertTrue(self.latest("reply")["accepted"])
        self.wait(lambda: self.latest("output").waypoints[-1].pose.pose.position.y == 0.8,
                  "left shift")
        self.wait(lambda: self.latest("output_path") is not None and
                  self.latest("output_path").poses[-1].pose.position.y == 0.8, "RViz output")
        self.assertEqual(self.latest("original_path").poses[-1].pose.position.y, 0.0)
        self.assertEqual(self.latest("output_path").poses[-1].pose.position.y, 0.8)
        self.assertEqual(self.latest("output_path").header.frame_id, "map")
        self.assertTrue(all(w.twist.twist.linear.x == 1.5 for w in self.latest("output").waypoints))

        for start in range(1, 6):
            self.input.publish(self.lane(start))
            self.wait(lambda: self.latest("output").waypoints[0].pose.pose.position.x == start,
                      "rolling path")
            self.assertEqual(self.latest("output").waypoints[-1].pose.pose.position.y, 0.8)

        self.input.publish(Lane())
        self.wait(lambda: "rejected" in self.latest("status")["reason"], "invalid path rejection")
        count = self.count("output")
        event_count = self.count("events")
        self.wait(lambda: any(e["event"] == "input_missing" for e in self.messages.get("events", [])[event_count:]),
                  "information-only missing-input event")
        self.assertEqual(self.count("output"), count)
        self.assertEqual(self.latest("status")["state"], "ACTIVE")
        self.assertEqual(self.latest("output_path").poses[-1].pose.position.y, 0.8)

        self.input.publish(self.lane(6))
        self.wait(lambda: self.latest("output").waypoints[0].pose.pose.position.x == 6,
                  "resumed output")
        self.send_ad("FAULT")
        self.wait(lambda: self.latest("status")["state"] == "TAKEN_OVER", "takeover")
        self.wait(lambda: self.latest("output").waypoints[-1].pose.pose.position.y == 0,
                  "normal path after disengagement")
        self.send_ad("ENGAGED")
        self.request.publish(String(data=json.dumps(first)))
        self.wait(lambda: self.latest("reply")["request_id"] == first["request_id"], "duplicate reply")
        self.assertEqual(self.latest("status")["state"], "TAKEN_OVER")

        self.send_pose()
        self.input.publish(self.lane())
        self.wait(lambda: self.latest("output").waypoints[0].pose.pose.position.x == 0, "new input")
        self.send_request(-0.8)
        self.assertTrue(self.latest("reply")["accepted"])
        self.wait(lambda: self.latest("output").waypoints[-1].pose.pose.position.y == -0.8,
                  "right shift")
        self.send_ad("ENABLED")
        self.wait(lambda: self.latest("status")["state"] == "TAKEN_OVER", "second takeover")
        self.wait(lambda: any(e["event"] == "test_ended" for e in self.messages.get("events", [])),
                  "test completion event")


if __name__ == "__main__":
    rospy.init_node("trajectory_lifecycle_test")
    rostest.rosrun("adeye", "trajectory_lifecycle", TrajectoryRosLifecycle)
