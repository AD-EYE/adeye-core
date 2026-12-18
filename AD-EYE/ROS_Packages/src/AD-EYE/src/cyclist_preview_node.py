#!/usr/bin/env python
"""Cyclist preview and optional live trials. Preview buttons never activate live control."""
import copy
import json
import math
import threading
import time
import uuid
from collections import OrderedDict

from cyclist_preview_model import (CyclistPreview, ReferenceRoute, VehicleResponsePreview,
                                   RESPONSE_DEFAULTS, response_settings, number)
from road_user_scenarios import scenario_catalog, default_selection, checked_request_selection
from road_user_preview_model import (CROSSING_DEFAULTS, crossing_settings, start_preview, predicted_points)


class CyclistPreviewNode(object):
    PREFIX = "/adeye/cyclist_preview/"

    def __init__(self):
        import rospy
        import tf
        from autoware_msgs.msg import LaneArray
        from geometry_msgs.msg import Point, PoseStamped, TwistStamped
        from nav_msgs.msg import Path
        from std_msgs.msg import String
        from std_srvs.srv import Trigger, TriggerResponse
        from visualization_msgs.msg import Marker, MarkerArray

        self.ros, self.Path, self.PoseStamped, self.Point = rospy, Path, PoseStamped, Point
        self.String, self.Marker, self.MarkerArray = String, Marker, MarkerArray
        self.Response = TriggerResponse
        self.lock = threading.RLock()
        self.listener = tf.TransformListener()
        self.frame = rospy.get_param("~frame_id", "map").lstrip("/")
        if not self.frame:
            raise ValueError("Preview coordinate frame must not be empty")
        self.route_topic = rospy.get_param("~route_topic", "/lane_waypoints_array")
        self.pose_topic = rospy.get_param("~pose_topic", "/current_pose")
        self.target_topic = rospy.get_param("~target_speed_topic", "/TwistS")
        self.speed_topic = rospy.get_param("~measured_speed_topic", "/current_velocity")
        self.model = CyclistPreview()
        self.live_control = None
        self.response = self.response_snapshot = None
        self.calculation_paused = False
        self.target_speed = self.measured_speed = None
        self.target_received = self.speed_received = None
        self.target_error = self.speed_error = ""
        self.speed_sequence = 0
        self.boot_id, self.preview_id = uuid.uuid4().hex, None
        self.request_token = uuid.uuid4().hex
        self.replies, self.last_request = OrderedDict(), None
        self.defaults, self.defaults_error = None, ""
        try:
            self.defaults = self.read_defaults()
        except ValueError as error:
            self.defaults_error = str(error)
        self.response_defaults, self.response_defaults_error = None, ""
        try:
            self.response_defaults = self.read_response_defaults()
        except ValueError as error:
            self.response_defaults_error = str(error)
        self.crossing_defaults, self.crossing_defaults_error = None, ""
        try:
            self.crossing_defaults = self.read_crossing_defaults()
        except ValueError as error:
            self.crossing_defaults_error = str(error)
        self.candidate = self.pose = None
        self.route_received = self.pose_received = None
        self.route_error = self.pose_error = self.request_error = ""
        self.settings = None
        self.applied_scenario = None
        self.applied_crossing_settings = None
        self.candidate_differs = None
        self.status_signature, self.status_at = None, 0.0
        self.path_pub = rospy.Publisher(self.PREFIX + "reference_path", Path, queue_size=1, latch=True)
        self.predicted_pub = rospy.Publisher(self.PREFIX + "predicted_path", Path, queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher(self.PREFIX + "markers", MarkerArray, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher(self.PREFIX + "status", String, queue_size=1, latch=True)
        self.reply_pub = rospy.Publisher(self.PREFIX + "reply", String, queue_size=10, latch=False)
        self.clear_drawings()
        self.publish_status(force=True)
        self.subscribers = [
            rospy.Subscriber(self.route_topic, LaneArray, self.route_callback, queue_size=1),
            rospy.Subscriber(self.pose_topic, PoseStamped, self.pose_callback, queue_size=1),
            rospy.Subscriber(self.target_topic, TwistStamped, self.target_callback, queue_size=1),
            rospy.Subscriber(self.speed_topic, TwistStamped, self.speed_callback, queue_size=1),
            rospy.Subscriber(self.PREFIX + "request", String, self.request_callback, queue_size=10),
            rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.goal_callback, queue_size=1)]
        self.services = [rospy.Service(self.PREFIX + name, Trigger,
                         lambda request, action=name: self.service(action))
                         for name in ("start", "pause", "resume", "reset")]
        if rospy.get_param("~enable_vehicle_control", False):
            from cyclist_live_control import CyclistLiveControl
            self.live_control = CyclistLiveControl(self)
        self.stop_event = threading.Event()
        rospy.on_shutdown(self.stop)
        self.worker = threading.Thread(target=self.run)
        self.worker.daemon = True
        self.worker.start()
        if self.live_control is None:
            rospy.loginfo("Cyclist preview ready; visualization only. Call %sstart explicitly.", self.PREFIX)
        else:
            rospy.loginfo("Cyclist preview and live controls ready; nothing starts automatically. Activate live trials separately.")

    def route_callback(self, message):
        with self.lock:
            # Candidate updates never replace the route frozen by Start.
            self.candidate = copy.deepcopy(message)
            self.route_received = time.time()
            if self.model.route is not None:
                try:
                    route, _ = self.select_route(self.settings["route_index"])
                    self.candidate_differs = route.points != self.model.route.points
                    self.route_error = ("Candidate route differs; preview keeps its frozen reference"
                                        if self.candidate_differs else "")
                except (ValueError, AttributeError, TypeError) as error:
                    self.candidate_differs = None
                    self.route_error = "Latest candidate route cannot be used: " + str(error)
            elif self.route_error == "New goal received; waiting for a route published after it":
                self.route_error = ""

    def pose_callback(self, message):
        with self.lock:
            try:
                pose = copy.deepcopy(message)
                pose.header.frame_id = pose.header.frame_id.lstrip("/")
                if not pose.header.frame_id:
                    raise ValueError("Vehicle pose has no coordinate frame")
                if pose.header.frame_id != self.frame:
                    pose.header.stamp = self.ros.Time(0)
                    pose = self.listener.transformPose(self.frame, pose)
                self.pose = (number(pose.pose.position.x, "Vehicle x"),
                             number(pose.pose.position.y, "Vehicle y"))
                self.pose_received, self.pose_error = time.time(), ""
            except Exception as error:
                self.pose, self.pose_error = None, str(error)

    def goal_callback(self, message):
        with self.lock:
            if self.live_control is not None:
                self.live_control.goal_changed()
            self.request_token = uuid.uuid4().hex
            self.candidate = None
            self.candidate_differs = None
            self.route_error = "New goal received; waiting for a route published after it"
            self.model.invalidate("Goal changed; start a new preview explicitly")
            if self.response is not None:
                self.response.invalidate("Goal changed; start a new calculation explicitly")
                self.response_snapshot = self.response.snapshot()
            self.draw()
            self.publish_status(force=True)

    def select_route(self, index=None):
        if self.candidate is None or not self.candidate.lanes:
            raise ValueError("Waiting for a global LaneArray route on " + self.route_topic)
        if index is None:
            index = self.ros.get_param("~route_index", -1)
        if isinstance(index, bool) or not isinstance(index, int):
            raise ValueError("Route index must be an integer")
        if index == -1 and len(self.candidate.lanes) == 1:
            index = 0
        if index < 0 or index >= len(self.candidate.lanes):
            raise ValueError("Choose route_index explicitly: planner supplied %d routes" % len(self.candidate.lanes))
        lane = self.candidate.lanes[index]
        frames = [getattr(self.candidate, "header", None), lane.header]
        frames.extend(w.pose.header for w in lane.waypoints)
        if any(header is not None and header.frame_id.lstrip("/") not in ("", self.frame) for header in frames):
            raise ValueError("Route frames must match " + self.frame + "; route coordinates are not transformed")
        return ReferenceRoute([(w.pose.pose.position.x, w.pose.pose.position.y,
                                w.pose.pose.position.z) for w in lane.waypoints]), index

    @staticmethod
    def checked_settings(values):
        names = {"initial_distance", "speed", "cruise_distance", "deceleration", "match_tolerance", "route_index"}
        if not isinstance(values, dict) or set(values) != names:
            raise ValueError("Provide all six preview settings and no extra fields")
        checked = {name: number(values[name], name) for name in names if name != "route_index"}
        index = values["route_index"]
        if isinstance(index, bool) or not isinstance(index, int) or index < -1:
            raise ValueError("Route index must be a whole number, -1 or greater")
        if (checked["initial_distance"] <= 0 or checked["speed"] < 0 or checked["cruise_distance"] < 0
                or checked["deceleration"] <= 0 or checked["match_tolerance"] <= 0):
            raise ValueError("Distances/deceleration/tolerance must be positive; speed/cruise may be zero")
        checked["route_index"] = index
        return checked

    def read_defaults(self):
        return self.checked_settings(dict(initial_distance=self.ros.get_param("~initial_distance_m", 5.0),
            speed=self.ros.get_param("~cyclist_speed_mps", 1.0),
            cruise_distance=self.ros.get_param("~cruise_distance_m", 5.0),
            deceleration=self.ros.get_param("~cyclist_deceleration_mps2", 0.5),
            match_tolerance=self.ros.get_param("~route_match_tolerance_m", 3.0),
            route_index=self.ros.get_param("~route_index", -1)))

    def read_response_defaults(self):
        return response_settings({key: self.ros.get_param("~response_" + key, value)
                                  for key, value in RESPONSE_DEFAULTS.items()})

    def read_crossing_defaults(self):
        return crossing_settings({key: self.ros.get_param("~crossing_" + key + "_m", value)
                                  for key, value in CROSSING_DEFAULTS.items()})

    def target_callback(self, message):
        with self.lock:
            try:
                self.target_speed = number(message.twist.linear.x, "Selected speed")
                self.target_received, self.target_error = time.time(), ""
            except (ValueError, AttributeError) as error:
                self.target_speed, self.target_error = None, str(error)

    def speed_callback(self, message):
        with self.lock:
            try:
                self.measured_speed = number(message.twist.linear.x, "CAN speed")
                self.speed_received, self.speed_error = time.time(), ""
                self.speed_sequence += 1
            except (ValueError, AttributeError) as error:
                self.measured_speed, self.speed_error = None, str(error)

    def refresh_response(self, now):
        if self.response is None:
            return
        if self.model.state == "INVALIDATED":
            self.response.invalidate(self.model.reason)
        vehicle_s, error = None, self.pose_error or self.target_error or self.speed_error
        if self.pose is not None:
            try:
                vehicle_s = self.model.route.project(self.pose, self.model.match_tolerance)
            except ValueError as projection_error:
                error = str(projection_error)
        self.response_snapshot = self.response.update(now, vehicle_s, self.target_speed,
            self.measured_speed, self.speed_sequence,
            self.calculation_paused or self.model.state == "PAUSED", error)

    def request_callback(self, message):
        with self.lock:
            request_id = ""
            try:
                data = json.loads(message.data)
                if not isinstance(data, dict):
                    raise ValueError("Preview request must be a JSON object")
                ident = data.get("request_id")
                if not isinstance(ident, (str, type(u""))) or len(ident) != 32 or any(c not in "0123456789abcdef" for c in ident):
                    raise ValueError("Invalid preview request id")
                request_id = ident
                if getattr(message, "_connection_header", {}).get("latching") == "1":
                    raise ValueError("Latched preview requests are not accepted")
                if request_id in self.replies:
                    self.reply_pub.publish(self.String(data=json.dumps(self.replies[request_id])))
                    return
                if data.get("schema_version") != 1 or isinstance(data.get("schema_version"), bool):
                    raise ValueError("Unsupported preview request schema")
                if data.get("boot_id") != self.boot_id or data.get("request_token") != self.request_token:
                    raise ValueError("Preview backend/session changed; read current status first")
                action = data.get("action")
                if action not in ("start", "pause", "resume", "reset"):
                    raise ValueError("Only preview start, pause, resume and reset are supported")
                selection = checked_request_selection(data, action, "preview")
                crossing = data.get("crossing_settings")
                if "crossing_settings" in data:
                    if action != "start" or selection["kind"] != "jaywalker":
                        raise ValueError("Crossing side distances apply only to a jaywalker Start")
                    crossing = crossing_settings(crossing)
                if action != "start" and "settings" in data:
                    raise ValueError("Settings are accepted only with Start")
                if action != "start" and "response_settings" in data:
                    raise ValueError("Vehicle calculation settings are accepted only with Start")
                settings = self.checked_settings(data.get("settings")) if action == "start" else None
                response = response_settings(data["response_settings"]) if "response_settings" in data else None
                result = self.service(action, settings, response,
                                      selection if action == "start" else None, crossing)
                reply = dict(success=result.success, message=result.message)
            except Exception as error:
                reply = dict(success=False, message=str(error))
            reply.update(schema_version=1, boot_id=self.boot_id, request_id=request_id,
                         state=self.model.state, preview_id=self.preview_id)
            self.last_request = reply
            if request_id and request_id not in self.replies:
                self.replies[request_id] = reply
                while len(self.replies) > 64:
                    self.replies.popitem(last=False)
            self.reply_pub.publish(self.String(data=json.dumps(reply, allow_nan=False)))
            self.publish_status(force=True)

    def service(self, action, settings=None, response=None, scenario=None, crossing=None):
        with self.lock:
            self.request_token = uuid.uuid4().hex
            try:
                now = self.ros.Time.now().to_sec()
                selection = checked_request_selection(dict(scenario=scenario), action, "preview") if scenario is not None else default_selection()
                if crossing is not None and (action != "start" or selection["kind"] != "jaywalker"):
                    raise ValueError("Crossing side distances apply only to a jaywalker Start")
                if action == "start":
                    if self.model.state in ("RUNNING", "PAUSED") or (self.response is not None and
                            self.response.state not in ("INVALIDATED",)):
                        raise ValueError("Reset the current preview and calculation before starting another")
                    if self.ros.get_param("/use_sim_time", False) and now == 0:
                        raise ValueError("Replay clock has not started; publish /clock before starting the preview")
                    if self.pose is None:
                        raise ValueError("Waiting for a valid vehicle pose on " + self.pose_topic)
                    if settings is None:
                        try:
                            self.defaults = self.read_defaults()
                            self.defaults_error = ""
                        except ValueError as error:
                            self.defaults_error = str(error)
                            raise
                        settings = self.defaults
                    settings = self.checked_settings(settings)
                    if response is None:
                        try:
                            self.response_defaults = self.read_response_defaults()
                            self.response_defaults_error = ""
                        except ValueError as error:
                            self.response_defaults_error = str(error)
                            raise
                        response = self.response_defaults
                    response = response_settings(response) if response is not None else None
                    sides = None
                    if selection["kind"] == "jaywalker":
                        if crossing is None:
                            try:
                                self.crossing_defaults = self.read_crossing_defaults()
                                self.crossing_defaults_error = ""
                            except ValueError as error:
                                self.crossing_defaults_error = str(error)
                                raise
                            crossing = self.crossing_defaults
                        sides = crossing_settings(crossing)
                    try:
                        route, index = self.select_route(settings["route_index"])
                    except (ValueError, AttributeError) as error:
                        self.route_error = str(error)
                        raise
                    # Check both parts before replacing either accepted preview.
                    model = start_preview(selection, route, self.pose, now, settings, sides)
                    # Actor motion does not choose when the car starts slowing.
                    calculation = VehicleResponsePreview(route, model.initial_vehicle_s, now, response)
                    self.model, self.response = model, calculation
                    self.response_snapshot = None
                    self.calculation_paused = False
                    self.preview_id, self.settings = uuid.uuid4().hex, dict(settings, route_index=index)
                    self.applied_scenario, self.applied_crossing_settings = selection, sides
                    self.route_error, self.candidate_differs = "", False
                    self.clear_drawings()
                    self.path_pub.publish(self.path(route.points))
                    self.predicted_pub.publish(self.path(predicted_points(model)))
                elif action == "reset":
                    self.model, self.preview_id, self.settings = CyclistPreview(), None, None
                    self.applied_scenario = None
                    self.applied_crossing_settings = None
                    self.response = self.response_snapshot = None
                    self.calculation_paused = False
                    self.candidate_differs = None
                    self.clear_drawings()
                elif action == "pause":
                    self.refresh_response(now)
                    if self.model.state == "RUNNING":
                        self.model.pause(now)
                    elif (self.model.state != "FINISHED" or self.response is None or
                          self.response.state == "INVALIDATED" or self.calculation_paused):
                        raise ValueError("Only a running preview or calculation can be paused")
                    self.calculation_paused = True
                elif action == "resume":
                    self.refresh_response(now)
                    if self.model.state == "PAUSED":
                        self.model.resume(now)
                    elif self.model.state != "FINISHED" or not self.calculation_paused:
                        raise ValueError("Only a paused preview or calculation can be resumed")
                    self.calculation_paused = False
                else:
                    raise ValueError("Unknown preview action")
                self.request_error = ""
                self.refresh_response(now)
                self.draw()
                self.publish_status(force=True)
                return self.Response(success=True, message="PREVIEW ONLY: " + self.model.state)
            except Exception as error:
                self.request_error = str(error)
                self.draw()
                self.publish_status(force=True)
                return self.Response(success=False, message=self.request_error)

    def path(self, points):
        path = self.Path()
        path.header.frame_id, path.header.stamp = self.frame, self.ros.Time.now()
        for xyz in points:
            pose = self.PoseStamped()
            pose.header = copy.deepcopy(path.header)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = xyz
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        return path

    def marker(self, ident, kind, sample):
        marker = self.Marker()
        marker.header.frame_id, marker.header.stamp = self.frame, self.ros.Time.now()
        marker.ns, marker.id, marker.type, marker.action = "cyclist_preview", ident, kind, self.Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = sample["position"]
        marker.pose.orientation.z, marker.pose.orientation.w = math.sin(sample["yaw"] / 2), math.cos(sample["yaw"] / 2)
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.75, 0.1, 1.0
        if sample.get("preview_state", self.model.state) in ("PAUSED", "INVALIDATED"):
            marker.color.r, marker.color.g, marker.color.b = 0.6, 0.6, 0.6
        return marker

    def point(self, x, y, z):
        point = self.Point()
        point.x, point.y, point.z = x, y, z
        return point

    def draw(self, model=None, response=None, publisher=None, live=False):
        model = self.model if model is None else model
        response = self.response if response is None else response
        sample = model.sample()
        if sample is None:
            return
        sample["preview_state"] = model.state
        bike = self.marker(0, self.Marker.LINE_LIST, sample)
        bike.scale.x = 0.04
        # Simple line drawings need no external bicycle or pedestrian model file.
        segments = [((-0.65, 0, 0.35), (0, 0, 0.35)), ((0, 0, 0.35), (-0.3, 0, 0.85)),
            ((-0.3, 0, 0.85), (-0.65, 0, 0.35)), ((-0.3, 0, 0.85), (0.45, 0, 0.85)),
            ((0.45, 0, 0.85), (0, 0, 0.35)), ((0.45, 0, 0.85), (0.65, 0, 0.35)),
            ((0.45, 0, 0.85), (0.4, 0, 1.1)), ((-0.3, 0, 0.85), (-0.2, 0, 1.35)),
            ((-0.2, 0, 1.35), (0.4, 0, 1.1)), ((-0.3, 0, 0.85), (0, 0, 0.35))]
        pedestrian = sample.get("actor_type") == "pedestrian"
        if pedestrian:
            stride = 0.18 * math.sin(2 * math.pi * model.elapsed) if model.state == "RUNNING" and sample["speed_mps"] else 0.0
            segments = [((0, 0, 0.85), (0, 0, 1.4)), ((0, 0, 1.3), (stride, -0.3, 0.95)),
                ((0, 0, 1.3), (-stride, 0.3, 0.95)), ((0, 0, 0.85), (stride, -0.15, 0.05)),
                ((0, 0, 0.85), (-stride, 0.15, 0.05))]
        for center in (() if pedestrian else (-0.65, 0.65)):
            for i in range(24):
                a, b = 2 * math.pi * i / 24, 2 * math.pi * (i + 1) / 24
                segments.append(((center + 0.33 * math.cos(a), 0, 0.35 + 0.33 * math.sin(a)),
                                 (center + 0.33 * math.cos(b), 0, 0.35 + 0.33 * math.sin(b))))
        for a, b in segments:
            bike.points.extend([self.point(*a), self.point(*b)])
        head = self.marker(1, self.Marker.SPHERE, sample)
        head.pose.position.z += 1.55
        head.scale.x = head.scale.y = head.scale.z = 0.25
        label = self.marker(2, self.Marker.TEXT_VIEW_FACING, sample)
        label.pose.orientation.z, label.pose.orientation.w = 0.0, 1.0
        label.pose.position.z += 2.2
        label.scale.z = 0.35
        heading = "LIVE ROAD-USER SCENARIO - check live controller status" if live else "PREVIEW ONLY - no vehicle commands"
        actor_name = "Jaywalker" if pedestrian else "Cyclist ahead" if sample.get("scenario_kind") == "approaching_cyclist" else "Following cyclist"
        label.text = "%s\n%s | %s / %s | %.2f m/s\nDistances from vehicle pose" % (
            heading, actor_name, model.state, sample["phase"], sample.get("speed_mps", sample.get("cyclist_speed_mps", 0.0)))
        arrow = self.marker(3, self.Marker.ARROW, sample)
        arrow.pose.position.z += 0.15
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 1.4, 0.15, 0.15
        markers = [bike, head, label, arrow]
        if response is not None:
            for ident, distance, text, color in (
                    (4, response.normal_s, "Normal slowing start", (0.2, 0.8, 1.0)),
                    (5, response.selected_s, "Selected %s slowing start" % response.settings["variant"], (1.0, 0.4, 0.2))):
                xyz, yaw = model.route.at(distance)
                line = self.marker(ident, self.Marker.LINE_LIST, dict(position=xyz, yaw=yaw, preview_state=model.state))
                line.color.r, line.color.g, line.color.b = color
                line.scale.x = 0.09
                line.points = [self.point(0, -0.8, 0.1), self.point(0, 0.8, 0.1)]
                caption = self.marker(ident + 2, self.Marker.TEXT_VIEW_FACING, dict(position=xyz, yaw=0, preview_state=model.state))
                caption.pose.position.z += 0.6 if ident == 4 else 1.0
                caption.scale.z, caption.text = 0.25, text + (" - live reference" if live else " - calculation only")
                markers.extend([line, caption])
            low_speed = response.observed_stop
            if low_speed is not None:
                xyz, _ = model.route.at(low_speed["route_distance_m"])
                observed = self.marker(8, self.Marker.TEXT_VIEW_FACING, dict(position=xyz, yaw=0, preview_state=model.state))
                observed.pose.position.z += 1.4
                observed.scale.z, observed.text = 0.25, "CAN speed below threshold here"
                markers.append(observed)
        (self.marker_pub if publisher is None else publisher).publish(self.MarkerArray(markers=markers))

    def clear_drawings(self):
        self.path_pub.publish(self.path([]))
        self.predicted_pub.publish(self.path([]))
        markers = []
        for ident in range(9):
            marker = self.Marker()
            marker.header.frame_id = self.frame
            marker.ns, marker.id, marker.action = "cyclist_preview", ident, self.Marker.DELETE
            marker.pose.orientation.w = 1.0
            markers.append(marker)
        self.marker_pub.publish(self.MarkerArray(markers=markers))

    def publish_status(self, force=False):
        now = time.time()
        sample = self.model.sample()
        distance, projection_error = None, ""
        if sample is not None and self.pose is not None:
            try:
                distance = sample["route_distance_m"] - self.model.route.project(self.pose, self.model.match_tolerance)
            except ValueError as error:
                projection_error = str(error)
        data = dict(schema_version=1, source="cyclist_preview", visualization_only=True,
            scenario_catalog=scenario_catalog(), applied_scenario=self.applied_scenario,
            actor_protocol=1, actor=sample,
            crossing_defaults=self.crossing_defaults, crossing_defaults_error=self.crossing_defaults_error,
            applied_crossing_settings=self.applied_crossing_settings,
            movement_only=self.model.route is not None and self.response is None,
            motion_note=("Constant-speed crossing. Cyclist cruise distance and cyclist slowing rate are unused. Slowing is calculated separately from the entered start distance; it does not follow crossing progress."
                         if sample and sample.get("actor_type") == "pedestrian" else
                         "Actor motion and vehicle slowing are separate scripts. The entered response settings select normal, early or late slowing."
                         if sample else ""),
            request_protocol=1, request_token=self.request_token, last_request=self.last_request,
            defaults=self.defaults, defaults_error=self.defaults_error,
            response_protocol=1, response_defaults=self.response_defaults,
            response_defaults_error=self.response_defaults_error, response=self.response_snapshot,
            vehicle_control_enabled=False, boot_id=self.boot_id, preview_id=self.preview_id,
            state=self.model.state, reason=self.model.reason, frame_id=self.frame,
            route_topic=self.route_topic, pose_topic=self.pose_topic, settings=self.settings,
            target_speed_topic=self.target_topic, measured_speed_topic=self.speed_topic,
            target_error=self.target_error, speed_error=self.speed_error,
            cyclist=sample if sample is None or sample.get("actor_type", "cyclist") == "cyclist" else None,
            distance_from_vehicle_pose_m=distance,
            distance_label="along route to crossing point from vehicle pose" if sample and sample.get("actor_type") == "pedestrian" else "from vehicle pose", route_error=self.route_error,
            pose_error=self.pose_error, projection_error=projection_error, request_error=self.request_error,
            candidate_received=self.candidate is not None,
            candidate_differs_from_reference=self.candidate_differs,
            candidate_route_count=len(self.candidate.lanes) if self.candidate is not None else 0)
        signature = json.dumps(data, sort_keys=True, allow_nan=False)
        # Slow status updates; changing input ages are information only.
        if force or (now - self.status_at >= 0.5 and signature != self.status_signature) or now - self.status_at >= 2:
            self.status_signature, self.status_at = signature, now
            data.update(wall_time_s=now,
                pose_age_s=now - self.pose_received if self.pose_received is not None else None,
                route_age_s=now - self.route_received if self.route_received is not None else None)
            data.update(target_age_s=now - self.target_received if self.target_received is not None else None,
                        speed_age_s=now - self.speed_received if self.speed_received is not None else None)
            self.status_pub.publish(self.String(data=json.dumps(data, allow_nan=False)))

    def tick(self):
        with self.lock:
            previous = (self.model.state, self.model.elapsed)
            self.model.update(self.ros.Time.now().to_sec())
            previous_response = self.response_snapshot
            self.refresh_response(self.ros.Time.now().to_sec())
            if previous[0] != "INVALIDATED" and self.model.state == "INVALIDATED":
                self.request_token = uuid.uuid4().hex
            if previous != (self.model.state, self.model.elapsed) or previous_response != self.response_snapshot:
                self.draw()
            self.publish_status()
            if self.live_control is not None:
                self.live_control.tick(self.ros.Time.now().to_sec())

    def run(self):
        while not self.stop_event.is_set():
            try:
                self.tick()
            except Exception as error:
                self.ros.logwarn_throttle(5.0, "Cyclist preview update failed: %s" % error)
            self.stop_event.wait(0.1)

    def stop(self):
        self.stop_event.set()


if __name__ == "__main__":
    import rospy
    rospy.init_node("cyclist_preview")
    preview = CyclistPreviewNode()
    rospy.spin()
