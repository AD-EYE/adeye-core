"""Explicit live road-user trials. Preview buttons never call this interface."""
import json
import time
import uuid
from collections import OrderedDict

from cyclist_preview_model import VehicleResponsePreview, response_settings, number
from road_user_scenarios import scenario_catalog, default_selection, checked_request_selection
from road_user_preview_model import crossing_settings, start_preview


def identifier(value):
    return isinstance(value, (str, type(u""))) and len(value) == 32 and all(c in "0123456789abcdef" for c in value)


class CyclistLiveControl(object):
    PREFIX = "/adeye/cyclist_control/"

    def __init__(self, preview):
        from std_msgs.msg import String, Int32, Float64
        from std_srvs.srv import Trigger
        self.p, self.ros = preview, preview.ros
        self.boot, self.token = uuid.uuid4().hex, uuid.uuid4().hex
        self.phase, self.reason = "WAITING", "Waiting for the live controller; nothing starts automatically"
        self.controller = self.pending = self.session_id = None
        self.model = self.response = None
        self.controller_at = None
        self.sequence, self.sent_value = 0, None
        self.last_request, self.replies = None, OrderedDict()
        self.last_confirmed_request = None
        self.applied_settings = None
        self.applied_scenario = None
        self.applied_crossing_settings = None
        self.clock_uses_sim_time = bool(self.ros.get_param("/use_sim_time", False))
        self.interruption, self.interruption_sent = "", None
        self.last_status = 0.0
        self.event_number = 0
        self.switch_channel, self.physical_output = None, None
        self.route_index, self.route_warning = None, ""
        self.faults, self.direct_attempt = {}, None
        self.command_pub = self.ros.Publisher(self.PREFIX + "controller_request", preview.String, queue_size=10, latch=False)
        self.status_pub = self.ros.Publisher(self.PREFIX + "status", preview.String, queue_size=1, latch=True)
        self.reply_pub = self.ros.Publisher(self.PREFIX + "reply", preview.String, queue_size=10, latch=False)
        self.events = self.ros.Publisher(self.PREFIX + "events", preview.String, queue_size=10, latch=False)
        self.markers = self.ros.Publisher(self.PREFIX + "markers", preview.MarkerArray, queue_size=1, latch=True)
        self.reference = self.ros.Publisher(self.PREFIX + "reference_path", preview.Path, queue_size=1, latch=True)
        self.clear_drawings()
        self.subscribers = [
            self.ros.Subscriber(self.PREFIX + "controller_status", String, self.controller_callback, queue_size=10),
            self.ros.Subscriber(self.PREFIX + "request", String, self.request_callback, queue_size=10),
            self.ros.Subscriber("/switch_command", Int32, self.channel_callback, queue_size=1),
            self.ros.Subscriber("/acceleration_requested_phy", Float64, self.output_callback, queue_size=1),
            self.ros.Subscriber("/vehicle_commands", String, self.direct_callback, queue_size=10),
            self.ros.Subscriber("/adeye/physical_fault_status", String, self.fault_callback, queue_size=10)]
        self.services = [self.ros.Service(self.PREFIX + action, Trigger,
                         lambda request, name=action: self.service(name)) for action in ("activate", "clear")]
        self.publish_status(force=True)

    def command(self, action, **values):
        if self.controller is None:
            raise ValueError("Live vehicle controller is not available")
        ident = uuid.uuid4().hex
        data = dict(schema_version=1, request_id=ident, controller_boot=self.controller["boot_id"],
                    controller_token=self.controller["request_token"], action=action)
        data.update(values)
        self.command_pub.publish(self.p.String(data=json.dumps(data, allow_nan=False)))
        return ident

    def controller_callback(self, message):
        with self.p.lock:
            try:
                data = json.loads(message.data)
                if (not isinstance(data, dict) or data.get("schema_version") != 1 or
                        data.get("source") != "vehicle_controller" or not identifier(data.get("boot_id")) or
                        not identifier(data.get("request_token")) or data.get("state") not in
                        ("BLOCKED", "INACTIVE", "ACTIVE", "INTERRUPTED") or
                        type(data.get("vehicle_known")) is not bool or type(data.get("engaged")) is not bool):
                    raise ValueError("Unsupported cyclist controller status")
                record = data["record"]
                if not isinstance(record, dict) or type(record.get("active")) is not bool:
                    raise ValueError("Invalid cyclist controller record")
                number(record["limit"], "Controller ceiling")
                json.dumps(data, allow_nan=False)
                previous_phase = self.phase
                previous = self.controller
                pending = dict(self.pending) if self.pending else None
                self.controller, self.controller_at = data, time.time()
                restarted = previous and previous["boot_id"] != data["boot_id"]
                if restarted and (self.pending or self.phase in ("ACTIVATING", "ACTIVE", "INTERRUPTED")):
                    self.interruption = "Vehicle controller restarted; the script will not resume"
                    self.pending = None
                if self.pending and data.get("last_request_id") == self.pending["id"]:
                    if not data.get("last_success"):
                        self.phase, self.reason = "REJECTED", data.get("last_error", "Controller rejected request")
                        self.pending = None
                    elif self.pending["action"] == "clear":
                        self.phase, self.reason = "ENDED", "Live state cleared while disengaged; no test resumed"
                        self.pending = None
                        self.token = uuid.uuid4().hex
                if record["active"]:
                    if (record.get("owner") != self.boot or record.get("session") != self.session_id or
                            self.model is None or self.interruption or data["state"] == "INTERRUPTED"):
                        self.phase, self.reason = "INTERRUPTED", self.interruption or "A previous live test was interrupted; ceiling retained"
                        self.freeze_drawings(self.reason)
                        if previous_phase != "INTERRUPTED":
                            self.event("interrupted", self.reason)
                        key = (data["boot_id"], record.get("session"))
                        if data["state"] == "ACTIVE" and key != self.interruption_sent:
                            self.interruption_sent = key
                            self.command("interrupt", session=record["session"], reason=self.reason)
                        self.pending = None
                    elif self.phase == "ACTIVATING":
                        self.phase, self.reason = "ACTIVE", "Live scenario speed ceiling accepted by the controller"
                        # The accepted route is fixed; do not count time spent waiting for acceptance.
                        now = self.ros.Time.now().to_sec()
                        self.model.last_time = self.response.last_time = now
                        self.pending = None
                        self.event("activated", self.reason)
                elif data["state"] == "BLOCKED":
                    self.phase, self.reason = "BLOCKED", data.get("reason", "Explicit clearance required")
                elif self.phase in ("ACTIVE", "INTERRUPTED"):
                    self.phase, self.reason = "ENDED", "ros2can disengaged; live trial ended without automatic resumption"
                    # Freeze only the drawing and calculation; do not send another vehicle command.
                    self.freeze_drawings(self.reason)
                    self.token = uuid.uuid4().hex
                    self.event("ended", self.reason)
                elif self.phase in ("WAITING", "BLOCKED") and not self.pending:
                    self.phase, self.reason = "READY", "No active trial; activation is explicit"
                if pending and not restarted:
                    matching = data.get("last_request_id") == pending["id"]
                    if matching and not data.get("last_success"):
                        self.finish_public_request(pending, False, data.get("last_error", "Controller rejected request"))
                    elif (pending["action"] == "activate" and self.phase == "ACTIVE" and
                            record.get("owner") == self.boot and record.get("session") == self.session_id):
                        self.finish_public_request(pending, True, "Controller confirmed live scenario activation")
                    elif (pending["action"] == "clear" and matching and data.get("last_success") and
                            data["state"] == "INACTIVE" and not record["active"]):
                        self.finish_public_request(pending, True, "Controller confirmed live state cleared while disengaged")
            except (ValueError, KeyError, TypeError) as error:
                self.reason = "Controller status could not be read: " + str(error)
                # Invalid status must not release a retained limit or resume a script.
                if self.phase == "ACTIVE":
                    self.interrupt(self.reason)

    def service(self, action, settings=None, response=None, scenario=None, crossing=None):
        with self.p.lock:
            self.token = uuid.uuid4().hex
            try:
                selection = checked_request_selection(dict(scenario=scenario), action, "live") if scenario is not None else default_selection()
                if crossing is not None and (action != "activate" or selection["kind"] != "jaywalker"):
                    raise ValueError("Crossing side distances apply only to a jaywalker activation")
                if self.pending:
                    raise ValueError("A live request is already pending; check controller status")
                if self.controller is None:
                    raise ValueError("Waiting for the cyclist-enabled live controller")
                if action == "clear":
                    if self.controller.get("recovery_held"):
                        raise ValueError("Finish manual recovery before clearing the live scenario state")
                    if not self.controller["vehicle_known"] or self.controller["engaged"]:
                        raise ValueError("Clear requires confirmed ros2can disengagement")
                    ident = self.command("clear")
                    self.pending = dict(action=action, id=ident, at=time.time())
                    self.reason = "Clear requested; waiting for controller confirmation"
                elif action == "activate":
                    if self.controller["state"] != "INACTIVE" or self.controller.get("recovery_held"):
                        raise ValueError("Clear the saved live state and finish manual recovery first")
                    if not self.controller["vehicle_known"] or not self.controller["engaged"]:
                        raise ValueError("ros2can must confirm ENGAGED before live activation")
                    self.clock_uses_sim_time = bool(self.ros.get_param("/use_sim_time", False))
                    if self.clock_uses_sim_time:
                        raise ValueError("Live activation does not use a rosbag clock; use the calculation-only preview")
                    if self.p.pose is None or self.p.target_speed is None or self.p.measured_speed is None:
                        raise ValueError("Live activation needs vehicle pose, selected speed and CAN speed")
                    if self.p.pose_error or self.p.target_error or self.p.speed_error or self.p.target_speed < 0 or self.p.measured_speed < 0:
                        raise ValueError("Live activation requires usable forward-driving inputs")
                    settings = self.p.checked_settings(self.p.read_defaults() if settings is None else settings)
                    response = response_settings(self.p.read_response_defaults() if response is None else response)
                    sides = None
                    if selection["kind"] == "jaywalker":
                        sides = crossing_settings(self.p.read_crossing_defaults() if crossing is None else crossing)
                    route, index = self.p.select_route(settings["route_index"])
                    now = self.ros.Time.now().to_sec()
                    model = start_preview(selection, route, self.p.pose, now, settings, sides)
                    calculation = VehicleResponsePreview(route, model.initial_vehicle_s, now, response)
                    calculation.update(now, model.initial_vehicle_s, self.p.target_speed, self.p.measured_speed, self.p.speed_sequence)
                    session = uuid.uuid4().hex
                    record = dict(schema_version=1, active=True, blocked=False, session=session, owner=self.boot,
                        stage="FOLLOWING", limit=response["following_speed"], deceleration=response["deceleration"],
                        jerk=response["jerk"], stopped_speed=response["stopped_speed"], sequence=0)
                    ident = self.command("start", record=record)
                    self.model, self.response, self.session_id = model, calculation, session
                    self.applied_settings = dict(settings, route_index=index)
                    self.applied_scenario, self.applied_crossing_settings = selection, sides
                    self.route_index, self.route_warning = index, ""
                    self.sequence, self.sent_value = 0, (record["limit"], "FOLLOWING")
                    self.interruption, self.interruption_sent = "", None
                    self.phase, self.reason = "ACTIVATING", "Activation requested; waiting for controller confirmation"
                    self.pending = dict(action=action, id=ident, at=time.time())
                    self.clear_drawings()
                    self.reference.publish(self.p.path(route.points))
                else:
                    raise ValueError("Only live activate and clear are supported; preview controls are separate")
                self.publish_status(force=True)
                return self.p.Response(success=True, message=self.reason)
            except Exception as error:
                self.reason = str(error)
                self.publish_status(force=True)
                return self.p.Response(success=False, message=self.reason)

    def request_callback(self, message):
        with self.p.lock:
            ident, action = "", ""
            try:
                data = json.loads(message.data)
                if not isinstance(data, dict) or not identifier(data.get("request_id")):
                    raise ValueError("Invalid live scenario request")
                ident = data["request_id"]
                if getattr(message, "_connection_header", {}).get("latching") == "1":
                    raise ValueError("Latched live requests are not accepted")
                if ident in self.replies:
                    self.reply_pub.publish(self.p.String(data=json.dumps(self.replies[ident])))
                    return
                if data.get("schema_version") != 1 or isinstance(data.get("schema_version"), bool) or data.get("boot_id") != self.boot or data.get("request_token") != self.token:
                    raise ValueError("Live scenario backend/session changed")
                action = data.get("action")
                if action not in ("activate", "clear") or (action == "clear" and ("settings" in data or "response_settings" in data)):
                    raise ValueError("Only explicit activation settings or disengaged clearance are accepted")
                selection = checked_request_selection(data, action, "live")
                crossing = None
                if "crossing_settings" in data:
                    if action != "activate" or selection["kind"] != "jaywalker":
                        raise ValueError("Crossing side distances apply only to a jaywalker activation")
                    crossing = crossing_settings(data["crossing_settings"])
                if action == "activate" and not ("settings" in data and "response_settings" in data):
                    raise ValueError("Send both sets of settings together for live activation")
                result = self.service(action, data.get("settings"), data.get("response_settings"),
                                      selection if action == "activate" else None, crossing)
                reply = dict(success=result.success, message=result.message)
                if result.success and self.pending:
                    self.pending["public_request_id"] = ident
                    reply.update(confirmed=False, controller_request_id=self.pending["id"])
                else:
                    reply["confirmed"] = True
            except Exception as error:
                reply = dict(success=False, confirmed=True, message=str(error))
            reply.update(schema_version=1, boot_id=self.boot, request_id=ident, action=action, phase=self.phase,
                         session_id=self.session_id,
                         controller_boot_id=self.controller["boot_id"] if self.controller else None)
            self.last_request = reply
            if ident:
                self.replies[ident] = reply
                while len(self.replies) > 64:
                    self.replies.popitem(last=False)
            self.reply_pub.publish(self.p.String(data=json.dumps(reply)))
            self.publish_status(force=True)

    def finish_public_request(self, pending, success, message):
        ident = pending.get("public_request_id")
        if not ident:
            return
        reply = dict(schema_version=1, boot_id=self.boot, request_id=ident, action=pending["action"],
            success=success, confirmed=True, message=message, phase=self.phase, session_id=self.session_id,
            controller_boot_id=self.controller["boot_id"] if self.controller else None)
        self.last_request = self.last_confirmed_request = reply
        self.replies[ident] = reply
        self.reply_pub.publish(self.p.String(data=json.dumps(reply)))

    def blocker(self, action):
        if self.pending:
            return "A live request is pending; wait for controller confirmation"
        controller = self.controller
        if controller is None:
            return "Waiting for the cyclist-enabled live controller"
        if controller.get("recovery_held"):
            return "Manual recovery currently owns the controller"
        if not controller["vehicle_known"]:
            return "Waiting for a confirmed ros2can software state"
        if action == "clear":
            return "Leave AD mode before clearing the live state" if controller["engaged"] else ""
        if controller["state"] != "INACTIVE":
            return "Clear the retained live state while disengaged before another trial"
        if not controller["engaged"]:
            return "ros2can must confirm ENGAGED before live activation"
        if self.clock_uses_sim_time:
            return "A rosbag clock is preview-only; live activation is unavailable"
        if self.p.pose is None or self.p.target_speed is None or self.p.measured_speed is None:
            return "Waiting for usable vehicle pose, selected speed and CAN speed"
        if self.p.pose_error or self.p.target_error or self.p.speed_error or self.p.target_speed < 0 or self.p.measured_speed < 0:
            return "Live activation needs usable forward-driving inputs"
        if self.p.candidate is None or not self.p.candidate.lanes:
            return "Waiting for a reference route"
        return ""

    def interrupt(self, reason):
        if self.phase not in ("ACTIVE", "ACTIVATING", "INTERRUPTED"):
            return
        self.interruption = reason
        self.phase, self.reason = "INTERRUPTED", reason + "; last speed ceiling retained"
        self.freeze_drawings(self.reason)
        self.token = uuid.uuid4().hex
        if self.controller and self.controller["record"]["active"]:
            key = (self.controller["boot_id"], self.controller["record"]["session"])
            if self.interruption_sent != key:
                self.interruption_sent = key
                self.command("interrupt", session=key[1], reason=reason)
        self.event("interrupted", self.reason)

    def goal_changed(self):
        self.interrupt("Navigation goal changed; live script will not resume")

    def clear_drawings(self):
        markers = []
        for ident in range(9):
            marker = self.p.Marker()
            marker.header.frame_id = self.p.frame
            marker.ns, marker.id, marker.action = "cyclist_preview", ident, self.p.Marker.DELETE
            marker.pose.orientation.w = 1.0
            markers.append(marker)
        self.markers.publish(self.p.MarkerArray(markers=markers))
        self.reference.publish(self.p.path([]))

    def freeze_drawings(self, reason):
        if self.model is not None:
            self.model.invalidate(reason)
            self.response.invalidate(reason)
            self.p.draw(self.model, self.response, self.markers, live=True)

    def tick(self, now):
        if self.phase == "ACTIVE":
            try:
                self.model.update(now)
                if self.model.state == "INVALIDATED":
                    self.interrupt(self.model.reason)
                else:
                    try:
                        current, _ = self.p.select_route(self.route_index)
                        warning = "Candidate route changed; live trial keeps its frozen reference" if current.points != self.model.route.points else ""
                    except (ValueError, AttributeError, TypeError) as problem:
                        warning = "Candidate route cannot be used; frozen reference retained: " + str(problem)
                    if warning and not self.route_warning:
                        self.event("route_warning", warning)
                    self.route_warning = warning
                    vehicle_s = None
                    error = self.p.pose_error or self.p.target_error or self.p.speed_error
                    if self.p.pose is not None:
                        try: vehicle_s = self.model.route.project(self.p.pose, self.model.match_tolerance)
                        except ValueError as problem: error = str(problem)
                    before = self.response.state
                    result = self.response.update(now, vehicle_s, self.p.target_speed, self.p.measured_speed,
                                                  self.p.speed_sequence, error=error)
                    if result["state"] in ("FOLLOWING", "SLOWING", "ZERO_SPEED_REQUESTED"):
                        value = (result["scenario_limit_mps"], result["state"])
                        accepted = self.controller["record"] if self.controller else {}
                        acknowledged = accepted.get("limit") == value[0] and accepted.get("stage") == value[1]
                        if value != self.sent_value or not acknowledged:
                            self.sequence += 1
                            self.command("limit", session=self.session_id, owner=self.boot, sequence=self.sequence,
                                         limit=value[0], stage=value[1])
                            self.sent_value = value
                        if before != result["state"]:
                            self.event("stage_changed", result["state"])
                    self.p.draw(self.model, self.response, self.markers, live=True)
            except (ValueError, TypeError, KeyError, AttributeError) as error:
                self.reason = "Live update rejected; last ceiling retained: " + str(error)
        self.publish_status()

    def channel_callback(self, message):
        with self.p.lock:
            if self.phase == "ACTIVE" and message.data == 1 and self.switch_channel != 1:
                self.event("command_conflict", "Safety channel selected; clean scripted comparison unavailable")
            self.switch_channel = message.data

    def output_callback(self, message):
        with self.p.lock:
            try: self.physical_output = number(message.data, "Final acceleration request")
            except ValueError: pass

    def direct_callback(self, message):
        with self.p.lock:
            if message.data.startswith("ACCELERATE_command"):
                self.direct_attempt = dict(command=message.data, wall_time_s=time.time(), session=self.session_id)
                if self.phase == "ACTIVE":
                    self.event("command_conflict", "Direct acceleration command attempted; acceptance is not confirmed")

    def fault_callback(self, message):
        with self.p.lock:
            try:
                data = json.loads(message.data)
                if data.get("source") in ("steering", "acceleration"):
                    json.dumps(data, allow_nan=False)
                    before = self.faults.get(data["source"], {})
                    if self.phase == "ACTIVE" and data.get("active") and (not before.get("active") or before.get("fault") != data.get("fault")):
                        self.event("command_conflict", "Concurrent %s fault: %s" % (data["source"], data.get("fault")))
                    self.faults[data["source"]] = data
            except (ValueError, TypeError, AttributeError): pass

    def event(self, event, reason):
        self.event_number += 1
        try:
            record = self.controller["record"] if self.controller else None
            data = dict(schema_version=1, source="cyclist_control",
                event=event, event_id="%s:%d" % (self.boot, self.event_number), reason=reason,
                scenario=self.applied_scenario, crossing_settings=self.applied_crossing_settings,
                settings=self.applied_settings,
                actor=None if self.model is None else self.model.sample(),
                response=None if self.response is None else self.response.snapshot(),
                accepted_controller=None if record is None else {key: record.get(key) for key in ("active", "session", "limit", "stage")},
                final_acceleration_requested_mps2=self.physical_output,
                session=self.session_id, boot_id=self.boot, wall_time_s=time.time(),
                meaning="Script and last reported controller readings at this event; not CAN acceptance or a measured stopping result")
            # Save snapshots at events, not on every changing speed/status sample.
            self.events.publish(self.p.String(data=json.dumps(data, allow_nan=False)))
        except Exception as error:
            # A failed log must not interrupt, clear or resume the live test.
            self.ros.logwarn_throttle(5.0, "Road-user event could not be published: %s" % error)

    def publish_status(self, force=False):
        now = time.time()
        if not force and now - self.last_status < .5:
            return
        self.last_status = now
        sample = None if self.model is None else self.model.sample()
        data = dict(schema_version=1, source="cyclist_control", boot_id=self.boot, request_token=self.token,
            scenario_catalog=scenario_catalog(), applied_scenario=self.applied_scenario,
            actor_protocol=1, actor=sample, movement_only=False,
            crossing_defaults=self.p.crossing_defaults, crossing_defaults_error=self.p.crossing_defaults_error,
            applied_crossing_settings=self.applied_crossing_settings,
            request_protocol=1, vehicle_control_enabled=True,
            phase=self.phase, reason=self.reason, session_id=self.session_id, last_request=self.last_request,
            last_confirmed_request=self.last_confirmed_request, applied_settings=self.applied_settings,
            activation_blocker=self.blocker("activate"), clear_blocker=self.blocker("clear"),
            clock_uses_sim_time=self.clock_uses_sim_time,
            pending=self.pending, controller=self.controller,
            controller_age_s=None if self.controller_at is None else now - self.controller_at,
            response=None if self.response is None else self.response.snapshot(),
            cyclist=sample if sample is None or sample.get("actor_type") == "cyclist" else None,
            final_acceleration_requested_mps2=self.physical_output, switch_channel=self.switch_channel,
            route_warning=self.route_warning,
            input_ages_s={key: None if at is None else now - at for key, at in (
                ("pose", self.p.pose_received), ("route", self.p.route_received),
                ("selected_speed", self.p.target_received), ("can_speed", self.p.speed_received))},
            acceleration_fault=self.faults.get("acceleration"), steering_fault=self.faults.get("steering"),
            direct_acceleration_attempt=self.direct_attempt,
            warning="A retained nonzero ceiling can allow movement. Direct/downstream commands can bypass it. Ages are information only; zero is not brake hold.")
        self.status_pub.publish(self.p.String(data=json.dumps(data, allow_nan=False)))
