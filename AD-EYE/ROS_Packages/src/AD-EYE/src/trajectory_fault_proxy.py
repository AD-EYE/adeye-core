#!/usr/bin/env python
"""Forward nominal paths or apply one explicitly requested trajectory shift."""

import copy
import json
import threading
import time
import uuid
from collections import OrderedDict

from trajectory_shift_session import TrajectoryShiftSession


class TrajectoryFaultProxy(object):
    def __init__(self):
        import rospy
        import rosgraph
        import tf
        from autoware_msgs.msg import Lane
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path
        from std_msgs.msg import String

        input_topic = rospy.resolve_name(rospy.get_param(
            "~input_topic", "/nominal/final_waypoints"))
        output_topic = rospy.resolve_name(rospy.get_param(
            "~output_topic", "/final_waypoints"))
        if input_topic == output_topic:
            raise ValueError("Trajectory input and output must be different topics")

        self.rospy, self.String = rospy, String
        self.lock = threading.RLock()
        self.marker_param = rospy.get_param("~active_marker_param", "/adeye/trajectory_shift_active")
        self.session = TrajectoryShiftSession(
            rospy.get_param("~frame_id", "map"),
            rospy.get_param("~path_match_tolerance_m", 1.0),
            interrupted=rospy.get_param(self.marker_param, False) is True)
        self.listener = tf.TransformListener()
        self.boot_id, self.activation_token = uuid.uuid4().hex, uuid.uuid4().hex
        self.replies = OrderedDict()
        self.last_request = None
        self.last_ad_stamp = None
        self.input_received = self.pose_received = self.ad_received = None
        self.pose_error = self.ad_error = self.command_error = ""
        self.input_topic, self.output_topic = input_topic, output_topic
        self.node_name = rospy.get_name()
        self.master = rosgraph.Master(self.node_name)
        self.publisher_warnings = {}
        self.graph_unavailable = False
        self.Path, self.Lane = Path, Lane
        self.recovery_hold = self.recovery_waiting_goal = False
        self.recovery_token = ""
        self.recovery_prepared = ""
        self.event_number = 0
        self.active_request_id = None
        self.update_problem = None
        self.input_warning = None
        self.started_at = time.time()
        self.last_output_at = None
        self.visual_errors = {}
        # Match the planner's latched output so new subscribers get its last path.
        self.publisher = rospy.Publisher(output_topic, Lane, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher("/adeye/trajectory_fault_status", String, queue_size=1, latch=True)
        self.reply_pub = rospy.Publisher("/adeye/trajectory_fault_reply", String, queue_size=10, latch=False)
        self.event_pub = rospy.Publisher("/adeye/trajectory_fault_events", String, queue_size=50, latch=False)
        self.original_path_pub = rospy.Publisher("/adeye/trajectory_fault/original_path", Path, queue_size=1, latch=True)
        self.output_path_pub = rospy.Publisher("/adeye/trajectory_fault/output_path", Path, queue_size=1, latch=True)
        self.publish_status()
        self.subscriber = rospy.Subscriber(
            input_topic, Lane, self.trajectory_callback, queue_size=1)
        self.subs = [
            rospy.Subscriber("/current_pose", PoseStamped, self.pose_callback, queue_size=1),
            rospy.Subscriber("/adeye/vehicle_fault_status", String, self.ad_callback, queue_size=1),
            rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.goal_callback, queue_size=1),
            rospy.Subscriber("/adeye/trajectory_fault_request", String, self.request_callback, queue_size=10)]
        if rospy.get_param("/adeye/enable_manual_recovery", False):
            self.recovery_token = rospy.get_param("/adeye/vehicle_recovery_token", "")
            self.recovery_hold = bool(self.recovery_token)
            self.recovery_ack = rospy.Publisher("/adeye/vehicle_recovery_ack", String, queue_size=10, latch=True)
            self.subs.extend([
                rospy.Subscriber("/adeye/vehicle_recovery_control", String, self.recovery_callback, queue_size=10),
                rospy.Subscriber("/adeye/vehicle_recovery_probe", String, self.recovery_callback, queue_size=10)])
            self.publish_status()
        rospy.loginfo("Trajectory proxy: %s -> %s; starts pass-through unless an interrupted test requires takeover",
                      input_topic, output_topic)
        self.stop_event = threading.Event()
        rospy.on_shutdown(self.stop)
        # Check separately so a slow ROS master cannot delay forwarding paths.
        self.worker = threading.Thread(target=self.check_publishers_loop)
        self.worker.daemon = True
        self.worker.start()

    def trajectory_callback(self, message):
        with self.lock:
            if self.recovery_hold or self.recovery_waiting_goal:
                return
            previous = self.session.reason
            self.input_received = time.time()
            self.publish_path(message, self.original_path_pub, "original")
            result = self.session.trajectory(message)
            if result is not None:
                self.publisher.publish(result)
                self.show_output(result)
            problem = self.session.reason if result is None else None
            if problem != self.update_problem:
                self.record_event("update_rejected" if problem else "updates_resumed",
                                  problem or "Trajectory updates are being forwarded again")
                self.update_problem = problem
            if self.session.reason != previous:
                if result is None:
                    self.rospy.logwarn(self.session.reason)
                self.publish_status()

    def pose_callback(self, message):
        with self.lock:
            try:
                pose = copy.deepcopy(message)
                pose.header.frame_id = pose.header.frame_id.lstrip("/")
                if not pose.header.frame_id:
                    raise ValueError("Car pose has no coordinate frame")
                if pose.header.frame_id != self.session.frame_id:
                    pose.header.stamp = self.rospy.Time(0)
                    pose = self.listener.transformPose(self.session.frame_id, pose)
                self.session.set_pose(pose.pose.position.x, pose.pose.position.y)
                self.pose_error, self.pose_received = "", time.time()
            except Exception as error:
                self.session.pose = None
                self.pose_error = str(error)

    def ad_callback(self, message):
        with self.lock:
            try:
                data = json.loads(message.data)
                if not isinstance(data, dict) or data.get("source") != "ros2can":
                    raise ValueError("Vehicle state must come from ros2can")
                state = data.get("state")
                if state not in ("INITIALIZING", "ENABLED", "ENGAGED", "FAULT"):
                    raise ValueError("Invalid ros2can state")
                from trajectory_shift import checked_number
                stamp = checked_number(data["wall_time_s"], "Vehicle status time")
                if self.last_ad_stamp is not None and stamp < self.last_ad_stamp:
                    return
                self.last_ad_stamp = stamp
                previous_state, was_active = self.session.vehicle_state, self.session.state == "ACTIVE"
                if was_active and state != "ENGAGED":
                    self.record_event("test_ended", "ros2can left ENGAGED", vehicle_state_after=state)
                released = self.session.observe_ad(state)
                self.ad_error, self.ad_received = "", time.time()
                if state == "ENGAGED" and (data.get("ad_mode_state") != 1 or isinstance(data.get("ad_mode_state"), bool)):
                    self.session.ad_valid = False
                    self.ad_error = "AD engagement has not been confirmed by the CAN status"
                if previous_state != state or (was_active and state != "ENGAGED"):
                    self.activation_token = uuid.uuid4().hex
                if state != "ENGAGED" and (previous_state != state or was_active):
                    try:
                        self.rospy.set_param(self.marker_param, False)
                    except Exception as error:
                        self.rospy.logwarn("Could not clear the interrupted trajectory-test marker: %s", error)
                if was_active and state != "ENGAGED":
                    # The normal path can return only after ros2can rejects AD commands.
                    if released is not None:
                        self.publisher.publish(released)
                        self.show_output(released)
                    self.rospy.loginfo("Trajectory test ended: ros2can left ENGAGED")
                if previous_state != state or was_active != (self.session.state == "ACTIVE"):
                    self.publish_status()
            except (ValueError, KeyError, TypeError) as error:
                self.session.ad_valid = False
                self.ad_error = str(error)

    def goal_callback(self, message):
        with self.lock:
            if self.recovery_hold:
                return
            self.recovery_waiting_goal = False
            # Old delayed requests must not start a test for a different goal.
            self.activation_token = uuid.uuid4().hex
            self.publish_status()

    def recovery_callback(self, message):
        action, separator, token = message.data.partition(":")
        if not separator or not token or any(c not in "0123456789abcdef" for c in token):
            return
        with self.lock:
            if action == "CHECK":
                phase = "capable"
            elif action == "PREPARE":
                self.recovery_hold = True
                if token != self.recovery_prepared:
                    # Never restore a shifted path or its cached input after reset.
                    self.session = TrajectoryShiftSession(self.session.frame_id, self.session.match_tolerance)
                    self.activation_token = uuid.uuid4().hex
                    self.rospy.set_param(self.marker_param, False)
                    empty = self.Lane()
                    empty.header.frame_id = self.session.frame_id
                    self.publisher.publish(empty)
                    self.show_output(empty)
                    self.publish_path(empty, self.original_path_pub, "original")
                    self.recovery_token = token
                    self.recovery_prepared = token
                    self.record_event("test_ended", "Trajectory cleared for manual vehicle recovery")
                phase = "prepared"
                self.publish_status()
            elif action == "RELEASE" and token == self.recovery_token:
                if self.recovery_hold:
                    self.recovery_hold = False
                    self.recovery_waiting_goal = True
                phase = "released"
                self.publish_status()
            else:
                return
            self.recovery_ack.publish(self.String(data=json.dumps({
                "component": self.node_name, "token": token, "phase": phase})))

    def request_callback(self, message):
        with self.lock:
            request_id = ""
            data = None
            try:
                if self.recovery_hold or self.recovery_waiting_goal:
                    raise ValueError("Manual recovery requires release and a new RViz goal before a trajectory test")
                data = json.loads(message.data)
                if not isinstance(data, dict):
                    raise ValueError("Trajectory request must be a JSON object")
                candidate_id = data.get("request_id", "")
                if not isinstance(candidate_id, type(u"")) and not isinstance(candidate_id, str):
                    raise ValueError("Invalid request id")
                if len(candidate_id) != 32 or any(c not in "0123456789abcdef" for c in candidate_id):
                    raise ValueError("Request id must contain 32 lowercase hexadecimal characters")
                request_id = candidate_id
                if getattr(message, "_connection_header", {}).get("latching") == "1":
                    raise ValueError("Latched trajectory requests are not accepted")
                if request_id in self.replies:
                    self.reply_pub.publish(self.String(data=json.dumps(self.replies[request_id])))
                    return
                if data.get("schema_version") != 1 or isinstance(data.get("schema_version"), bool):
                    raise ValueError("Unsupported request schema")
                if data.get("boot_id") != self.boot_id or data.get("activation_token") != self.activation_token:
                    raise ValueError("Request belongs to an old proxy, goal or AD session; read current status first")
                self.activation_token = uuid.uuid4().hex
                if data.get("action") != "activate":
                    raise ValueError("Only activate is supported; driver takeover ends an active test")
                prepared = self.session.prepare_activation(data["shift_m"], data["transition_length_m"])
                # If this process restarts mid-test, do not silently restore the normal path.
                self.rospy.set_param(self.marker_param, True)
                result = self.session.commit_activation(prepared)
                self.active_request_id = request_id
                self.publisher.publish(result)
                self.show_output(result)
                self.command_error = ""
                reply = dict(accepted=True, detail="Trajectory shift active until driver takeover")
                self.record_event("activated", reply["detail"], request_id=request_id)
                self.rospy.loginfo("Trajectory shift activated: %.3f m over %.3f m",
                                  self.session.engine.shift_m, self.session.engine.transition_length_m)
            except Exception as error:
                self.command_error = str(error)
                reply = dict(accepted=False, detail=self.command_error)
                self.record_event("activation_rejected", self.command_error, request_id=request_id,
                                  requested_shift=repr(data.get("shift_m")) if isinstance(data, dict) else None,
                                  requested_transition=repr(data.get("transition_length_m")) if isinstance(data, dict) else None)
                self.rospy.logwarn("Trajectory request rejected: %s", self.command_error)
            reply.update(schema_version=1, boot_id=self.boot_id, request_id=request_id,
                         state=self.session.state)
            self.last_request = reply
            if request_id and request_id not in self.replies:
                self.replies[request_id] = reply
                while len(self.replies) > 64:
                    self.replies.popitem(last=False)
            self.reply_pub.publish(self.String(data=json.dumps(reply)))
            self.publish_status()

    def publish_status(self):
        with self.lock:
            now = time.time()
            engine = self.session.engine
            data = dict(schema_version=1, boot_id=self.boot_id, activation_token=self.activation_token,
                        recovery_held=self.recovery_hold, recovery_waiting_goal=self.recovery_waiting_goal,
                        state=self.session.state, reason=self.session.reason,
                        vehicle_state=self.session.vehicle_state, ad_status_valid=self.session.ad_valid,
                        shift_m=engine.shift_m if engine else None,
                        transition_length_m=engine.transition_length_m if engine else None,
                        start_distance_m=self.session.start_distance,
                        frame_id=self.session.frame_id, path_match_tolerance_m=self.session.match_tolerance,
                        input_topic=self.input_topic, output_topic=self.output_topic,
                        input_age_s=now - self.input_received if self.input_received is not None else None,
                        pose_age_s=now - self.pose_received if self.pose_received is not None else None,
                        ad_status_age_s=now - self.ad_received if self.ad_received is not None else None,
                        pose_error=self.pose_error, ad_error=self.ad_error, command_error=self.command_error,
                        last_request=self.last_request, wall_time_s=now,
                        last_output_wall_time_s=self.last_output_at,
                        visualization_errors=self.visual_errors,
                        limitations="Input ages are information only. Rejected active updates send no replacement or stop command.")
            self.status_pub.publish(self.String(data=json.dumps(data, allow_nan=False)))

    def record_event(self, event, detail, **extra):
        # Logging must never stop the command path if a connection fails.
        try:
            self.event_number += 1
            engine = self.session.engine
            data = dict(schema_version=1, source="trajectory", boot_id=self.boot_id,
                        event_id="%s:%d" % (self.boot_id, self.event_number),
                        event=event, detail=detail, wall_time_s=time.time(),
                        test_request_id=self.active_request_id,
                        state=self.session.state, vehicle_state=self.session.vehicle_state,
                        shift_m=engine.shift_m if engine else None,
                        transition_length_m=engine.transition_length_m if engine else None)
            data.update(extra)
            self.event_pub.publish(self.String(data=json.dumps(data, allow_nan=False)))
        except Exception as error:
            self.rospy.logwarn_throttle(10.0, "Could not publish trajectory event: %s" % error)

    def publish_path(self, lane, publisher, name):
        # These copies are for RViz only. Never change the planner's Lane message.
        try:
            from trajectory_shift import checked_number
            path = self.Path()
            path.header.frame_id = self.session.frame_id
            path.header.stamp = self.rospy.Time.now()
            path.poses = []
            frame = lane.header.frame_id.lstrip("/")
            if frame and frame != self.session.frame_id:
                raise ValueError("Trajectory has a different coordinate frame")
            for waypoint in lane.waypoints:
                pose = copy.deepcopy(waypoint.pose)
                frame = pose.header.frame_id.lstrip("/")
                if frame and frame != self.session.frame_id:
                    raise ValueError("Waypoint has a different coordinate frame")
                for axis in ("x", "y", "z"):
                    checked_number(getattr(pose.pose.position, axis), "Path position")
                pose.header = copy.deepcopy(path.header)
                path.poses.append(pose)
            publisher.publish(path)
            if name in self.visual_errors:
                del self.visual_errors[name]
                self.record_event("visualization_resumed", name)
        except Exception as error:
            detail = str(error)
            if self.visual_errors.get(name) != detail:
                self.visual_errors[name] = detail
                self.record_event("visualization_unavailable", "%s: %s" % (name, detail))
            # Clear an invalid original preview. Keep the last actually sent output.
            if name == "original":
                try:
                    empty = self.Path()
                    empty.header.frame_id = self.session.frame_id
                    empty.header.stamp = self.rospy.Time.now()
                    empty.poses = []
                    publisher.publish(empty)
                except Exception:
                    pass

    def show_output(self, lane):
        self.last_output_at = time.time()
        self.publish_path(lane, self.output_path_pub, "output")

    def check_input_information(self):
        with self.lock:
            received = self.input_received
            late = time.time() - (received if received is not None else self.started_at) > 2.0
            warning = "No recent trajectory input; information only" if late else None
            if warning != self.input_warning:
                self.record_event("input_missing" if warning else "input_resumed",
                                  warning or "Trajectory input has returned")
                self.input_warning = warning

    def check_publishers(self):
        try:
            publishers, _, _ = self.master.getSystemState()
            by_topic = {topic: sorted(set(nodes)) for topic, nodes in publishers}
            warnings = {}
            input_nodes = by_topic.get(self.input_topic, [])
            output_nodes = by_topic.get(self.output_topic, [])
            if len(input_nodes) > 1:
                warnings[self.input_topic] = tuple(input_nodes)
            if any(node != self.node_name for node in output_nodes):
                warnings[self.output_topic] = tuple(output_nodes)
        except Exception as error:
            if not self.graph_unavailable:
                self.rospy.logwarn("Cannot check trajectory publishers: %s. Paths are still forwarded.", error)
            self.graph_unavailable = True
            return

        if self.graph_unavailable:
            self.rospy.loginfo("Trajectory publisher checks are available again")
        self.graph_unavailable = False
        for topic, nodes in warnings.items():
            if self.publisher_warnings.get(topic) != nodes:
                self.rospy.logwarn(
                    "Competing trajectory publishers on %s: %s. Warning only; no commands or nodes changed.",
                    topic, ", ".join(nodes))
        for topic in self.publisher_warnings:
            if topic not in warnings:
                self.rospy.loginfo("Competing trajectory publishers no longer reported on %s", topic)
        self.publisher_warnings = warnings

    def check_publishers_loop(self):
        while not self.stop_event.is_set():
            self.check_publishers()
            self.check_input_information()
            self.publish_status()
            # Wall time keeps this check running while a rosbag is paused.
            self.stop_event.wait(2.0)

    def stop(self):
        self.stop_event.set()


def main():
    import rospy
    rospy.init_node("trajectory_fault_proxy")
    proxy = TrajectoryFaultProxy()
    rospy.spin()
    return proxy


if __name__ == "__main__":
    main()
