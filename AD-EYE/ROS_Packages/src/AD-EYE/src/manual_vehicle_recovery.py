#!/usr/bin/env python
"""Reset ros2can software on request."""
import errno
import json
import os
import sys
import threading
import time
import uuid
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

SUPPORTED_REASONS = frozenset(["DRIVER_BRAKE_INTERVENTION", "DRIVER_ACCELERATOR_INTERVENTION",
                               "DRIVER_STEERING_INTERVENTION", "STOP_COMMAND"])
CONTROL = "/adeye/vehicle_recovery_control"
TOKEN_PARAM = "/adeye/vehicle_recovery_token"
ACTORS = frozenset(["vicontroller", "controlswitch", "ctrlcmdrepublisher", "vehiclecontroller",
                   "steeringfaultproxylive", "steeringfaultproxyrecorded", "accelerationfaultproxylive",
                   "recordedaccelerationfaultproxy", "sensorfaultinjectionmanager", "lidarfaultinjectionmanager",
                   "gnssfaultinjectionmanager", "physicalgoalstopmonitor", "trajectoryfaultproxy"])
PROBE = "/adeye/vehicle_recovery_probe"
REQUEST_TOPIC = "/adeye/vehicle_recovery_request"
REPLY_TOPIC = "/adeye/vehicle_recovery_reply"


def validate_reset(snapshot, confirmation):
    if confirmation is not True:
        raise ValueError("Confirm physical standstill, AD mode off and rosbag stopped before requesting reset")
    if not snapshot or snapshot.get("state") != "FAULT":
        raise ValueError("Reset is only available for a latched ros2can FAULT")
    if snapshot.get("reason") not in SUPPORTED_REASONS or snapshot.get("fault_entry_reason") not in SUPPORTED_REASONS:
        raise ValueError("Fault reason is not supported for manual software reset")
    if snapshot.get("manual_recovery_enabled") is not True or not snapshot.get("boot_id"):
        raise ValueError("ros2can manual recovery is not enabled or its code needs updating")
    validate_observations(snapshot)


def validate_observations(snapshot):
    """Check standstill and AD off, not whether stored intervention flags cleared."""
    from vehicle_recovery_monitor import ad_mode_disengaged, finite_number
    speed = snapshot.get("speed_mps")
    if not finite_number(speed) or abs(speed) > 0.1:
        raise ValueError("A usable standstill speed reading is required")
    if ad_mode_disengaged(snapshot.get("ad_mode_state")) is not True:
        raise ValueError("Vehicle must report AD mode Idle (0) or Not active (2)")
    # Stored intervention flags are reported separately from these checks.


def run_reset(backend):
    """Wait until old commands and pending tests are cleared before restarting communication."""
    try:
        backend.prepare()
        backend.restart()
        backend.initialize()
        backend.release()
    except Exception as error:
        backend.abort(str(error))
        return False, str(error)
    return True, "Software reset completed. ros2can restarted in INITIALIZING."


class ManualVehicleRecovery(object):
    def __init__(self):
        import rospy
        from std_msgs.msg import String
        from std_srvs.srv import SetBool, SetBoolResponse
        self.rospy, self.String, self.Response = rospy, String, SetBoolResponse
        self.lock = threading.RLock()
        self.operation_lock = threading.Lock()
        self.snapshot = None
        self.acks, self.pending_gui = {}, set()
        self.token, self.phase, self.detail = "", "idle", "Manual software reset is available on explicit request only; stored intervention flags do not prevent it"
        self.required = set()
        self.commands_held = False
        self.restart_required = False
        self.failed_stage = self.last_request_error = ""
        self.probe_token, self.probe_acks = "", set()
        self.old_pid = None
        self.old_boot = None
        # Set up roslaunch on the main thread so it can handle shutdown correctly.
        import roslaunch
        self.launcher = roslaunch.scriptapi.ROSLaunch()
        self.launcher.start()
        self.failed_ack = False
        self.request_session = uuid.uuid4().hex
        self.request_nonce = uuid.uuid4().hex
        self.topic_replies = {}
        self.latest_topic_reply = None
        self.control = rospy.Publisher(CONTROL, String, queue_size=10, latch=True)
        # A check must not replace the last hold/release message seen by a new panel.
        self.probe_pub = rospy.Publisher(PROBE, String, queue_size=10, latch=False)
        self.status_pub = rospy.Publisher("/adeye/vehicle_recovery_operation_status", String, queue_size=1, latch=True)
        self.reply_pub = rospy.Publisher(REPLY_TOPIC, String, queue_size=10)
        self.subs = [
            rospy.Subscriber("/adeye/vehicle_recovery_inputs", String, self.inputs, queue_size=1),
            rospy.Subscriber("/adeye/vehicle_recovery_ack", String, self.ack, queue_size=50),
            rospy.Subscriber("/adeye/vehicle_recovery_gui_state", String, self.gui_state, queue_size=50),
            rospy.Subscriber(REQUEST_TOPIC, String, self.topic_request, queue_size=10)]
        self.service = rospy.Service("/adeye/recover_to_ready", SetBool, self.request)
        # Keep status visible even when rosbag time is paused. This never starts a reset.
        self.shutdown = threading.Event()
        self.worker = threading.Thread(target=self.status_loop)
        self.worker.daemon = True
        self.worker.start()
        rospy.on_shutdown(self.close)
        self.publish_status()

    def inputs(self, message):
        try:
            from vehicle_recovery_monitor import read_snapshot
            snapshot = read_snapshot(message.data)
            with self.lock:
                self.snapshot = snapshot
        except (ValueError, TypeError, KeyError):
            with self.lock:
                self.snapshot = None

    def gui_state(self, message):
        try:
            state = json.loads(message.data)
            component = state["component"]
            if not isinstance(component, (str, type(u""))) or not component.startswith("gui-"):
                return
            with self.lock:
                if state.get("pending") is True:
                    self.pending_gui.add(component)
                else:
                    self.pending_gui.discard(component)
        except (ValueError, TypeError, KeyError):
            pass

    def ack(self, message):
        try:
            value = json.loads(message.data)
            with self.lock:
                if value.get("token") == getattr(self, "probe_token", None) and value.get("phase") == "capable":
                    self.probe_acks.add(value["component"])
                    return
                if value.get("token") == self.token:
                    self.acks[(value["component"], value["phase"])] = value
                    if value["phase"] == "failed":
                        self.failed_ack = True
        except (ValueError, TypeError, KeyError):
            pass

    def publish_status(self):
        with self.lock:
            snapshot = self.snapshot or {}
            try:
                validate_reset(self.snapshot, True)
                blocker = ""
            except ValueError as error:
                blocker = str(error)
            restart_required = getattr(self, "restart_required", False)
            if restart_required:
                blocker = "Restart the manager: the previous reset stopped after ros2can restart began"
            status = {"phase": self.phase, "detail": self.detail, "token": self.token,
                      "held": getattr(self, "commands_held", bool(self.token and self.phase != "complete")),
                      "restart_required": restart_required,
                      "failed_stage": getattr(self, "failed_stage", ""),
                      "last_request_error": getattr(self, "last_request_error", ""),
                      "can_request": not blocker and self.phase in ("idle", "complete", "failed"),
                      "enabled": True, "automatic_recovery": False,
                      "requires_operator_confirmation": True,
                      "intervention_flags_informational_only": True,
                      "intervention_flags": {name: (self.snapshot or {}).get(name) for name in
                                             ["brake_interrupt", "accelerator_interrupt", "steering_interrupt"]},
                      "waiting_for_cleanup": (sorted(self.required - self.probe_acks) if self.phase == "checking" else
                                              sorted(name for name in self.required if (name, "prepared") not in self.acks) if self.phase == "preparing" else []),
                      "can_sample_freshness_verified": False,
                      "vehicle_state": snapshot.get("state"), "vehicle_reason": snapshot.get("reason"),
                      "fault_entry_reason": snapshot.get("fault_entry_reason"),
                      "supported_reasons": sorted(SUPPORTED_REASONS),
                      "speed_mps": snapshot.get("speed_mps"), "ad_mode_state": snapshot.get("ad_mode_state"),
                      "request_blocker": blocker,
                      "request_session": getattr(self, "request_session", None),
                      "request_nonce": getattr(self, "request_nonce", None),
                      "topic_request": getattr(self, "latest_topic_reply", None),
                      "wall_time_s": time.time()}
        self.status_pub.publish(self.String(data=json.dumps(status)))

    def topic_request(self, message):
        """Accept one explicit GUI request; never repeat a restart on replay."""
        try:
            if getattr(message, "_connection_header", {}).get("latching") == "1": return
            value = json.loads(message.data)
            if not isinstance(value, dict) or value.get("schema_version") != 1 or value.get("data") is not True: return
            request_id = value.get("request_id")
            if not isinstance(request_id, (str, type(u""))) or len(request_id) != 32 or any(c not in "0123456789abcdef" for c in request_id): return
            with self.lock:
                if value.get("request_session") != self.request_session: return
                previous = self.topic_replies.get(request_id)
                if previous:
                    self.reply_pub.publish(self.String(data=json.dumps(previous)))
                    return
                if value.get("request_nonce") != self.request_nonce:
                    reply = dict(schema_version=1, request_session=self.request_session, request_id=request_id,
                                 phase="result", success=False, message="Request no longer matches the manager. Check its current status before pressing recovery again.")
                    self.reply_pub.publish(self.String(data=json.dumps(reply)))
                    return
                # Consume the displayed request token before calling the existing
                # service handler. Old messages cannot start another recovery.
                self.request_nonce = uuid.uuid4().hex
                reply = dict(schema_version=1, request_session=self.request_session, request_id=request_id,
                             phase="accepted", success=None, message="Request received; checking recovery conditions")
                self.topic_replies[request_id] = reply
                self.latest_topic_reply = reply
            self.reply_pub.publish(self.String(data=json.dumps(reply)))
            self.publish_status()
            result = self.request(type("OperatorRequest", (object,), {"data": True})())
            with self.lock:
                reply = dict(reply, phase="result", success=result.success, message=result.message)
                self.topic_replies[request_id] = reply
                self.latest_topic_reply = reply
                # The one-use request token still prevents replay after eviction.
                if len(self.topic_replies) > 128:
                    old = next(key for key in self.topic_replies if key != request_id)
                    self.topic_replies.pop(old)
            self.reply_pub.publish(self.String(data=json.dumps(reply)))
            self.publish_status()
        except (ValueError, TypeError, AttributeError): return

    def stage(self, phase, detail):
        with self.lock:
            self.phase, self.detail = phase, detail
        self.publish_status()

    def send(self, action):
        self.control.publish(self.String(data=action + ":" + self.token))

    def wait(self, predicate, action=None, seconds=15.0):
        clock = getattr(time, "monotonic", time.time)
        end = clock() + seconds
        next_send = 0
        event = threading.Event()
        while not self.rospy.is_shutdown() and clock() < end:
            with self.lock:
                if self.failed_ack:
                    raise RuntimeError("A component refused recovery or emergency stop was requested")
                if predicate():
                    return
            if action and clock() >= next_send:
                if action == "CHECK":
                    self.probe_pub.publish(self.String(data="CHECK:" + self.probe_token))
                else:
                    self.send(action)
                next_send = clock() + 0.25
            event.wait(0.05)
        missing = (sorted(self.required - self.probe_acks) if self.phase == "checking" else
                   sorted(name for name in self.required if (name, "prepared") not in self.acks) if self.phase == "preparing" else [])
        raise RuntimeError("Manual recovery step was not confirmed: " + self.phase + ("; missing: " + ", ".join(missing) if missing else ""))

    def preflight(self, publishers, subscribers, nodes):
        """Check support without holding commands, cancelling tests or touching CAN."""
        required = {node for node in nodes if node.rsplit("/", 1)[-1].replace("_", "").lower() in ACTORS}
        guarded = {"/steering_requested_phy", "/acceleration_requested_phy",
                   "/nominal/steering_requested_phy", "/nominal/acceleration_requested_phy",
                   "/TwistS", "/old_steering_requested_phy",
                   "/adeye/goal_stop_speed_limit", "/adeye/goal_stop_acceleration"}
        for topic, producers in publishers:
            if topic in guarded:
                required.update(producers)
        required.add("/vi_controller")
        listeners = {node for topic, consumers in subscribers if topic == PROBE for node in consumers}
        unsupported = required - listeners
        if unsupported:
            raise RuntimeError("Cleanup support is missing for: " + ", ".join(sorted(unsupported)) +
                               ". Stop/remove this publisher or update it before recovery. No new command hold was applied.")
        with self.lock:
            self.required = required | self.pending_gui
            self.probe_token, self.probe_acks = uuid.uuid4().hex, set()
            self.failed_ack = False
        self.stage("checking", "Checking cleanup support; commands and tests are unchanged")
        try:
            self.wait(lambda: self.required.issubset(self.probe_acks), "CHECK")
        except Exception as error:
            raise RuntimeError(str(error) + ". No new command hold was applied. Reconnect/cancel pending delayed-test panels if listed.")

    def request(self, request):
        if not self.operation_lock.acquire(False):
            return self.Response(success=False, message="A manual reset is already in progress")
        try:
            with self.lock:
                if getattr(self, "restart_required", False):
                    raise ValueError("Restart the manager: this interrupted reset cannot safely continue from the button")
                validate_reset(self.snapshot, request.data)
                self.old_boot = self.snapshot["boot_id"]
            # Restart only ros2can on this computer, never a process on another computer.
            import rosnode
            import rosgraph
            import socket
            try:
                from xmlrpc.client import ServerProxy
            except ImportError:
                from xmlrpclib import ServerProxy
            try:
                from urllib.parse import urlparse
            except ImportError:
                from urlparse import urlparse
            master = rosgraph.Master(self.rospy.get_name())
            uri = rosnode.get_api_uri(master, "/vi_controller")
            if not uri:
                raise RuntimeError("ros2can node /vi_controller is not available")
            local_addresses = set()
            for host in [socket.gethostname(), "localhost", os.environ.get("ROS_IP"), os.environ.get("ROS_HOSTNAME")]:
                if host:
                    try:
                        local_addresses.update(item[4][0] for item in socket.getaddrinfo(host, None))
                    except socket.gaierror:
                        pass
            remote_addresses = {item[4][0] for item in socket.getaddrinfo(urlparse(uri).hostname, None)}
            if not remote_addresses.intersection(local_addresses):
                raise RuntimeError("Recovery cannot restart ros2can on a different computer")
            code, _, pid = ServerProxy(uri).getPid(self.rospy.get_name())
            if code != 1 or not isinstance(pid, int) or pid <= 1 or pid == os.getpid():
                raise RuntimeError("Could not verify the ros2can process")
            if not self.old_boot.startswith(str(pid) + "-"):
                raise RuntimeError("Recovery inputs do not belong to the running ros2can process")
            with open("/proc/{0}/cmdline".format(pid), "rb") as process:
                arguments = [part.decode("utf-8") for part in process.read().split(b"\0") if part]
                executable = arguments[0]
            if os.path.basename(executable) != "vi_controller":
                raise RuntimeError("Recovery only supports a local vi_controller process")
            self.old_pid = pid
            try:
                from shlex import quote
            except ImportError:
                from pipes import quote
            self.restart_args = " ".join(quote(arg) for arg in arguments[1:] if not arg.startswith(("__name:=", "__log:=")))
            publishers, subscribers, _ = master.getSystemState()
            self.preflight(publishers, subscribers, rosnode.get_node_names())
            with self.lock:
                # Recheck the car after waiting for panels. Do not approve from the earlier reading.
                validate_reset(self.snapshot, request.data)
                if self.snapshot["boot_id"] != self.old_boot:
                    raise RuntimeError("ros2can changed during the checks; request recovery again after checking its state")
                if not self.pending_gui.issubset(self.probe_acks):
                    raise RuntimeError("A new pending GUI test appeared during the checks. Cancel it or request recovery again. No new command hold was applied.")
                self.required.update(self.pending_gui)
                self.acks = {}
                self.failed_ack = False
                self.token = uuid.uuid4().hex
                self.last_request_error = self.failed_stage = ""
            self.rospy.set_param(TOKEN_PARAM, self.token)
            self.commands_held = True
            success, detail = run_reset(self)
            if success:
                self.stage("complete", detail)
            return self.Response(success=success, message=detail)
        except Exception as error:
            self.last_request_error = str(error)
            if self.phase == "checking":
                self.stage("failed" if getattr(self, "commands_held", False) else "idle", str(error))
            else:
                self.publish_status()
            return self.Response(success=False, message=str(error))
        finally:
            self.operation_lock.release()

    def prepare(self):
        self.stage("preparing", "Holding command sources and cancelling tests; waiting for cleanup acknowledgements")
        self.wait(lambda: all((component, "prepared") in self.acks for component in self.required), "PREPARE")
        validate_observations(self.snapshot or {})

    def restart(self):
        import rosnode
        import roslaunch
        self.stage("restarting", "Restarting only ros2can to recreate CAN receivers and software state")
        success, failed = rosnode.kill_nodes(["/vi_controller"])
        if failed or "/vi_controller" not in success:
            raise RuntimeError("ros2can did not accept shutdown")
        def stopped():
            try:
                os.kill(self.old_pid, 0)
                return False
            except OSError as error:
                if error.errno == errno.ESRCH:
                    return True
                raise
        self.wait(stopped)
        # Keep ros2can's saved ROS settings. Do not automatically restart it again if it exits.
        self.process = self.launcher.launch(roslaunch.core.Node("can_vehicle", "vi_controller", name="vi_controller", output="screen", args=self.restart_args))
        def booted():
            ack = self.acks.get(("/vi_controller", "booted"), {})
            return bool(ack.get("boot_id") and ack["boot_id"] != self.old_boot)
        self.wait(booted, "PREPARE")

    def initialize(self):
        self.stage("initializing", "Restoring startup CAN communication while commands remain held; stored intervention flags are information only")
        self.wait(lambda: ("/vi_controller", "initialized") in self.acks, "INITIALIZE")
        def ready_observation():
            if not self.snapshot or self.snapshot.get("boot_id") == self.old_boot:
                return False
            if self.snapshot.get("state") != "INITIALIZING":
                return False
            try:
                validate_observations(self.snapshot)
                return True
            except ValueError:
                return False
        self.wait(ready_observation)

    def release(self):
        self.stage("releasing", "Finishing in INITIALIZING; live command sources require a new RViz goal")
        # Panels confirm that pending tests were cancelled; they do not release the reset hold.
        components = {name for name in self.required if not name.startswith("gui-")}
        self.wait(lambda: all((name, "released") in self.acks for name in components), "RELEASE")
        self.rospy.set_param(TOKEN_PARAM, "")
        self.commands_held = False

    def abort(self, detail):
        self.failed_stage = self.phase
        self.restart_required = self.failed_stage in ("restarting", "initializing", "releasing")
        failures = []
        for action in ("PREPARE", "ABORT"):
            try:
                self.send(action)
            except Exception as error:
                failures.append(str(error))
        if failures:
            self.restart_required = True
            detail += ". Hold messages could not be confirmed: " + "; ".join(failures)
        next_step = " Manager restart required." if self.restart_required else ""
        self.stage("failed", "Reset failed; command hold remains active. " + detail + next_step)

    def status_loop(self):
        while not self.shutdown.wait(1.0):
            try:
                self.publish_status()
            except Exception as error:
                self.rospy.logwarn("Recovery status could not be published: %s", error)

    def close(self):
        self.shutdown.set()
        if self.launcher is not None:
            self.launcher.stop()


if __name__ == "__main__":
    import rospy
    rospy.init_node("manual_vehicle_recovery")
    ManualVehicleRecovery()
    rospy.spin()
