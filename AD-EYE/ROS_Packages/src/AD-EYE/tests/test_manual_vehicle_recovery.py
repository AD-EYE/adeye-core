"""Check manual-reset steps and inspect the C++ code without building ROS locally."""
import ast
import json
import os
import re
import sys
import threading
import unittest
import xml.etree.ElementTree as ET
from unittest import mock
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import manual_vehicle_recovery as manual


class Obj(object):
    def __init__(self, **kwargs): self.__dict__.update(kwargs)


def sample(**changes):
    data = {"state": "FAULT", "reason": "DRIVER_BRAKE_INTERVENTION", "fault_entry_reason": "DRIVER_BRAKE_INTERVENTION",
            "manual_recovery_enabled": True, "boot_id": "123-456", "speed_mps": 0,
            "ad_mode_state": 0, "brake_interrupt": 0, "accelerator_interrupt": 0, "steering_interrupt": 0}
    data.update(changes)
    return data


class ResetPolicyTests(unittest.TestCase):
    def test_explicit_confirmation_and_supported_software_fault_required(self):
        manual.validate_reset(sample(), True)
        for confirmation in [False, None, 1, "true"]:
            with self.assertRaises(ValueError): manual.validate_reset(sample(), confirmation)
        for changes in [{"state": "ENGAGED"}, {"state": "INITIALIZING"}, {"reason": "CAN_SIGNAL_INVALID"},
                        {"fault_entry_reason": "WHEEL_LOCK_FAILED"}, {"manual_recovery_enabled": False}, {"boot_id": ""}]:
            with self.assertRaises(ValueError): manual.validate_reset(sample(**changes), True)

    def test_stop_and_accelerator_faults_are_identified_software_reset_candidates(self):
        for reason in ["STOP_COMMAND", "DRIVER_ACCELERATOR_INTERVENTION", "DRIVER_STEERING_INTERVENTION"]:
            manual.validate_reset(sample(reason=reason, fault_entry_reason=reason), True)

    def test_missing_motion_or_ad_off_evidence_refuses_reset(self):
        changes_to_check = [{"speed_mps": None}, {"speed_mps": float("nan")},
                            {"speed_mps": 1}, {"speed_mps": -1}]
        changes_to_check.extend({"ad_mode_state": value} for value in
                               [1, 3, -1, 0.5, None, False, True, "0", "2", float("nan"), float("inf")])
        for changes in changes_to_check:
            with self.assertRaises(ValueError): manual.validate_reset(sample(**changes), True)

    def test_idle_and_not_active_allow_reset_without_changing_reported_values(self):
        for mode in [0, 2]:
            for reason in manual.SUPPORTED_REASONS:
                snapshot = sample(ad_mode_state=mode, reason=reason, fault_entry_reason=reason)
                original = dict(snapshot)
                manual.validate_reset(snapshot, True)
                manual.validate_observations(snapshot)
                self.assertEqual(snapshot, original)

    def test_inactive_ad_mode_does_not_bypass_other_reset_conditions(self):
        for changes in [{"state": "ENGAGED"}, {"reason": "CAN_SIGNAL_INVALID"},
                        {"fault_entry_reason": "WHEEL_LOCK_FAILED"}, {"speed_mps": 1},
                        {"manual_recovery_enabled": False}, {"boot_id": ""}]:
            with self.assertRaises(ValueError):
                manual.validate_reset(sample(ad_mode_state=2, **changes), True)

    def test_stored_intervention_flags_do_not_prevent_operator_requested_reset(self):
        for field in ["brake_interrupt", "accelerator_interrupt", "steering_interrupt"]:
            for value in [0, 1, 2, 3, None]:
                snapshot = sample(**{field: value})
                original = dict(snapshot)
                manual.validate_reset(snapshot, True)
                manual.validate_observations(snapshot)
                self.assertEqual(snapshot, original)

    def test_new_command_age_watchdogs_are_not_used(self):
        manual.validate_reset(sample(steering_command_age_s=10000, acceleration_command_age_s=10000,
                                     wall_time_s=1, can_sample_freshness_verified=False), True)

    def test_vehicle_not_ready_does_not_prevent_software_startup_attempt(self):
        # Readiness is not used to claim that an OEM fault was cleared.
        manual.validate_reset(sample(ad_activation_ok=0), True)


class ResetOrderingTests(unittest.TestCase):
    def backend(self, fail=None):
        trace = []
        def step(name):
            trace.append(name)
            if fail == name: raise RuntimeError("step failed: " + name)
        return Obj(prepare=lambda: step("prepare"), restart=lambda: step("restart"),
                   initialize=lambda: step("initialize"), release=lambda: step("release"),
                   abort=lambda detail: trace.append("abort")), trace

    def test_cleanup_must_precede_restart_and_initialization(self):
        backend, trace = self.backend()
        success, detail = manual.run_reset(backend)
        self.assertTrue(success)
        self.assertEqual(trace, ["prepare", "restart", "initialize", "release"])
        self.assertIn("INITIALIZING", detail)

    def test_every_failed_step_aborts_without_running_later_steps(self):
        stages = ["prepare", "restart", "initialize", "release"]
        for stage in stages:
            backend, trace = self.backend(stage)
            success, detail = manual.run_reset(backend)
            self.assertFalse(success)
            self.assertEqual(trace, stages[:stages.index(stage) + 1] + ["abort"])

    def test_stale_acknowledgements_are_ignored(self):
        node = manual.ManualVehicleRecovery.__new__(manual.ManualVehicleRecovery)
        node.lock = threading.RLock(); node.token = "aabb"; node.acks = {}; node.failed_ack = False
        node.ack(Obj(data=json.dumps({"component": "/vi_controller", "token": "old", "phase": "prepared"})))
        self.assertEqual(node.acks, {})
        node.ack(Obj(data=json.dumps({"component": "/vi_controller", "token": "aabb", "phase": "prepared"})))
        self.assertIn(("/vi_controller", "prepared"), node.acks)
        node.ack(Obj(data=json.dumps({"component": "/vi_controller", "token": "aabb", "phase": "failed"})))
        self.assertTrue(node.failed_ack)

    def test_pending_gui_panels_are_tracked_without_age_based_auto_actions(self):
        node = manual.ManualVehicleRecovery.__new__(manual.ManualVehicleRecovery)
        node.lock = threading.RLock(); node.pending_gui = set()
        node.gui_state(Obj(data=json.dumps({"component": "gui-123", "pending": True})))
        self.assertEqual(node.pending_gui, {"gui-123"})
        node.gui_state(Obj(data=json.dumps({"component": "gui-123", "pending": False})))
        self.assertEqual(node.pending_gui, set())

    def test_prepare_requires_every_actor_and_registered_pending_gui_ack(self):
        node = manual.ManualVehicleRecovery.__new__(manual.ManualVehicleRecovery)
        node.required = {"/vi_controller", "/steering_fault_proxy_live", "gui-123"}
        node.acks = {}; node.snapshot = sample()
        node.stage = lambda *args: None
        def wait(predicate, action=None):
            self.assertEqual(action, "PREPARE")
            self.assertFalse(predicate())
            for component in node.required:
                node.acks[(component, "prepared")] = {}
            self.assertTrue(predicate())
        node.wait = wait
        node.prepare()

    def test_prepare_does_not_wait_for_stored_intervention_flags_to_clear(self):
        node = manual.ManualVehicleRecovery.__new__(manual.ManualVehicleRecovery)
        node.required = {"/vi_controller"}
        node.acks = {("/vi_controller", "prepared"): {}}
        node.snapshot = sample(brake_interrupt=1, accelerator_interrupt=1, steering_interrupt=None)
        node.stage = lambda *args: None
        node.wait = lambda predicate, action: self.assertTrue(predicate())
        node.prepare()

    def test_initialization_accepts_new_boot_with_flags_still_set(self):
        node = manual.ManualVehicleRecovery.__new__(manual.ManualVehicleRecovery)
        node.old_boot = "old-boot"
        node.acks = {("/vi_controller", "initialized"): {}}
        node.snapshot = sample(state="INITIALIZING", boot_id="new-boot",
                               brake_interrupt=1, accelerator_interrupt=1, steering_interrupt=1)
        node.stage = lambda *args: None
        waits = []
        def wait(predicate, action=None):
            waits.append(action)
            self.assertTrue(predicate())
        node.wait = wait
        node.initialize()
        self.assertEqual(waits, ["INITIALIZE", None])
        self.assertEqual(node.snapshot["state"], "INITIALIZING")

    def test_status_keeps_intervention_values_visible_without_changing_them(self):
        node = manual.ManualVehicleRecovery.__new__(manual.ManualVehicleRecovery)
        node.lock = threading.RLock()
        node.phase = "idle"; node.detail = "Ready"; node.token = ""
        node.snapshot = sample(brake_interrupt=1, accelerator_interrupt=None, steering_interrupt=1)
        sent = []
        node.String = lambda **kwargs: Obj(**kwargs)
        node.status_pub = Obj(publish=lambda message: sent.append(json.loads(message.data)))
        node.publish_status()
        self.assertTrue(sent[0]["intervention_flags_informational_only"])
        self.assertEqual(sent[0]["intervention_flags"], {
            "brake_interrupt": 1, "accelerator_interrupt": None, "steering_interrupt": 1})

    def test_release_does_not_wait_for_a_gui_to_rearm_or_send_commands(self):
        node = manual.ManualVehicleRecovery.__new__(manual.ManualVehicleRecovery)
        node.required = {"/vi_controller", "/vehicle_controller", "gui-123"}
        node.acks = {("/vi_controller", "released"): {}, ("/vehicle_controller", "released"): {}}
        node.stage = lambda *args: None
        node.wait = lambda predicate, action: self.assertTrue(predicate())
        params = []
        node.rospy = Obj(set_param=lambda key, value: params.append((key, value)))
        node.release()
        self.assertEqual(params, [(manual.TOKEN_PARAM, "")])


class ResetSourceGuards(unittest.TestCase):
    def read(self, name):
        root = os.path.abspath(os.path.join(os.path.dirname(__file__), *([".."] * 6)))
        with open(os.path.join(root, name)) as source: return source.read()

    def block(self, text, marker):
        start = text.index("{", text.index(marker)); depth = 1; end = start + 1
        while depth:
            depth += (text[end] == "{") - (text[end] == "}"); end += 1
        return text[start:end]

    def test_replacement_starts_held_and_only_initializes_on_explicit_stage(self):
        main = self.read("ros2can/ros_canlib/src/vehicle/src/main.cpp")
        self.assertIn("if (!vehicle_controller.recoveryHeld()) vehicle_controller.initalizeCAN()", main)
        text = self.read("ros2can/ros_canlib/src/vehicle/src/VehicleController.cpp")
        callback = self.block(text, "void VehicleController::recoveryControlCallback(")
        self.assertIn("recovery_held_ = true", callback)
        self.assertIn("initalizeCAN()", callback)
        self.assertNotIn("startVIM(", callback)
        self.assertNotIn("enterAD(", callback)
        self.assertNotIn("state_ = VCState::ENABLED", callback)
        self.assertIn("state_ == VCState::INITIALIZING", callback)
        self.assertIn("recovery_needs_ad_request_ = true", callback)
        self.assertIn("recovery_boot_ = false", callback)
        state = self.block(text, "void VehicleController::handleStateEvents()")
        self.assertIn("if (recovery_held_) return", state)
        self.assertIn("!recovery_needs_ad_request_", state)

    def test_existing_driver_emergency_and_stop_command_paths_remain_present(self):
        text = self.read("ros2can/ros_canlib/src/vehicle/src/VehicleController.cpp")
        intervention = self.block(text, "void VehicleController::checkDriverInterrupt()")
        self.assertNotIn("if (recovery_held_) return", intervention)
        for marker in ["DrvrIntvStsDrvrIntvByBrkPedl", "DrvrIntvStsDrvrIntvByAccrPedl",
                       "DrvrIntvStsDrvrIntvBySteering", "DRIVER_BRAKE_INTERVENTION",
                       "DRIVER_ACCELERATOR_INTERVENTION", "DRIVER_STEERING_INTERVENTION", "emergency_stop("]:
            self.assertIn(marker, intervention)
        emergency = self.block(text, "void VehicleController::emergency_stop(")
        self.assertIn("state_ = VCState::FAULT", emergency)
        self.assertIn("exitAD()", emergency)
        self.assertIn("stopCAN()", emergency)
        self.assertIn('\\"phase\\":\\"failed\\"', emergency)
        hvi = self.read("ros2can/ros_canlib/src/vehicle/src/HVIController.cpp")
        self.assertIn("vh_.recoveryHeld() && command != HVICommand::STOP_command", hvi)
        stop = self.block(hvi, "case HVICommand::STOP_command:")
        self.assertIn("vh_.emergency_stop()", stop)

    def test_both_driving_commands_and_all_gui_commands_are_held(self):
        text = self.read("ros2can/ros_canlib/src/vehicle/src/VehicleController.cpp")
        for method in ["scSteer(double", "scAccelerate(double", "scEnterAD()"]:
            # A diagnostic report inside the hold check must still end in a return.
            self.assertRegex(self.block(text, "void VehicleController::" + method),
                             r"if \(recovery_held_\)\s*(?:return;|\{[^{}]*return;\s*\})")
        hvi = self.read("ros2can/ros_canlib/src/vehicle/src/HVIController.cpp")
        self.assertIn("vh_.recoveryHeld() && command != HVICommand::STOP_command", hvi)

    def test_fault_cleanup_does_not_run_recovery_to_old_commands(self):
        base = "adeye-core/AD-EYE/ROS_Packages/src/AD-EYE/src/"
        for name in ["steering_fault_proxy.cpp", "recorded_acceleration_fault_proxy.cpp"]:
            text = self.read(base + name)
            cleanup = self.block(text, "new RecoveryGate(nh_")
            for field in ["active_fault_ = Fault::NONE", "has_latest_input_ = has_last_published_ = false", "constant_duration_s_ = 0.0"]:
                self.assertIn(field, cleanup)
            for forbidden in ["publishOutput(", "publishRecordedOutput(", "beginRecovery("]:
                self.assertNotIn(forbidden, cleanup)
            for method in ["inputCallback(", "commandCallback(", "timerCallback("]:
                self.assertIn("recovery_gate_->blocked()", self.block(text, "void " + method))

    def test_live_cached_targets_are_cleared_and_new_goal_is_required(self):
        base = "adeye-core/AD-EYE/ROS_Packages/src/AD-EYE/"
        for name in ["vehicle_controller.cpp", "ctrl_cmd_republisher.cpp", "control_switch.cpp"]:
            text = self.read(base + "src/" + name)
            self.assertIn("RecoveryGate", text)
            self.assertIn("}, true)", text)
            self.assertIn("blocked()", text)
        text = self.read(base + "src/vehicle_controller.cpp")
        self.assertIn("accelPIDController.resetForRecovery()", text)
        header = self.read(base + "include/recovery_gate.h")
        self.assertIn("waiting_goal_ = new_goal_", header)
        self.assertIn("if (!held_ && waiting_goal_)", header)
        self.assertIn("if (!enabled_) return", header)

    def test_opt_in_flag_is_forwarded_by_all_module_launches(self):
        package = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
        import glob
        filenames = glob.glob(os.path.join(package, "launch", "manager_real_world*.launch"))
        filenames += glob.glob(os.path.join(package, "launch", "fault_injection", "manager_real_world*.launch"))
        for filename in filenames:
            root = ET.parse(filename).getroot()
            args = {a.get("name"): a for a in root.findall("arg")}
            self.assertEqual(args["enable_manual_recovery"].get("default"), "false", filename)
            if os.path.basename(filename) != "manager_real_world.launch":
                self.assertTrue(any(a.get("name") == "enable_manual_recovery" for a in root.find("include").findall("arg")), filename)
        source = self.read("adeye-core/AD-EYE/ROS_Packages/src/AD-EYE/src/manual_vehicle_recovery.py")
        self.assertIn("rosnode.kill_nodes", source)
        self.assertIn("os.kill(self.old_pid, 0)", source)
        self.assertNotIn("SIGKILL", source)
        self.assertIn("self.old_boot.startswith(str(pid)", source)


class TopicRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.node = manual.ManualVehicleRecovery.__new__(manual.ManualVehicleRecovery)
        node = self.node
        node.lock = threading.RLock(); node.operation_lock = threading.Lock()
        node.request_session = "a" * 32; node.request_nonce = "b" * 32
        node.topic_replies = {}; node.latest_topic_reply = None
        node.snapshot = sample(); node.phase = "idle"; node.detail = "Ready"; node.token = ""
        node.required = set(); node.acks = {}
        node.String = lambda **kwargs: Obj(**kwargs)
        node.Response = lambda **kwargs: Obj(**kwargs)
        self.replies, self.statuses, self.calls = [], [], []
        node.reply_pub = Obj(publish=lambda msg: self.replies.append(json.loads(msg.data)))
        node.status_pub = Obj(publish=lambda msg: self.statuses.append(json.loads(msg.data)))
        def request(value):
            self.calls.append(value.data)
            manual.validate_reset(node.snapshot, value.data)
            return Obj(success=True, message="INITIALIZING")
        node.request = request

    def message(self, **changes):
        value = dict(schema_version=1, request_session="a" * 32, request_nonce="b" * 32,
                     request_id="c" * 32, data=True)
        value.update(changes)
        return Obj(data=json.dumps(value))

    def test_topic_calls_existing_handler_once_and_reports_acceptance_and_result(self):
        self.node.topic_request(self.message())
        self.assertEqual(self.calls, [True])
        self.assertEqual([reply["phase"] for reply in self.replies], ["accepted", "result"])
        self.assertTrue(self.replies[-1]["success"])
        self.assertNotEqual(self.node.request_nonce, "b" * 32)
        self.node.topic_request(self.message())
        self.assertEqual(self.calls, [True])
        self.assertEqual(self.replies[-1]["phase"], "result")

    def test_old_session_bad_payload_and_missing_human_request_do_nothing(self):
        for changes in [dict(request_session="old"), dict(data=False), dict(data=1), dict(request_id="bad"), dict(schema_version=2)]:
            self.node.topic_request(self.message(**changes))
        self.assertEqual(self.calls, [])
        self.assertEqual(self.replies, [])

    def test_consumed_nonce_cannot_be_reused_with_a_new_request_id(self):
        self.node.topic_request(self.message())
        self.node.topic_request(self.message(request_id="d" * 32))
        self.assertEqual(self.calls, [True])
        self.assertFalse(self.replies[-1]["success"])
        self.assertIn("no longer matches", self.replies[-1]["message"])

    def test_backend_rejection_is_returned_without_starting_cleanup_or_reset(self):
        self.node.request = manual.ManualVehicleRecovery.request.__get__(self.node)
        self.node.snapshot = sample(speed_mps=2)
        self.node.topic_request(self.message())
        self.assertFalse(self.replies[-1]["success"])
        self.assertIn("standstill", self.replies[-1]["message"])
        self.assertEqual(self.node.phase, "idle")
        self.assertEqual(self.node.token, "")

    def test_status_separates_vehicle_state_from_recovery_and_shows_blocker(self):
        self.node.snapshot = sample(state="ENGAGED", speed_mps=2, ad_mode_state=1)
        self.node.publish_status()
        status = self.statuses[-1]
        self.assertEqual(status["phase"], "idle")
        self.assertEqual(status["vehicle_state"], "ENGAGED")
        self.assertEqual(status["speed_mps"], 2)
        self.assertIn("FAULT", status["request_blocker"])
        self.assertEqual(status["request_session"], "a" * 32)

    def test_inactive_mode_is_available_but_never_starts_recovery_without_a_click(self):
        self.node.snapshot = sample(ad_mode_state=2, brake_interrupt=1)
        self.node.publish_status()
        status = self.statuses[-1]
        self.assertTrue(status["can_request"])
        self.assertEqual(status["request_blocker"], "")
        self.assertEqual(status["ad_mode_state"], 2)
        self.assertEqual(self.calls, [])
        self.node.topic_request(self.message())
        self.assertEqual(self.calls, [True])
        self.assertTrue(self.replies[-1]["success"])

    def test_latched_requests_never_start_recovery(self):
        message = self.message()
        message._connection_header = {"latching": "1"}
        self.node.topic_request(message)
        self.assertEqual(self.calls, [])

    def test_restart_required_is_reported_and_refuses_retry_even_for_supported_fault(self):
        self.node.restart_required = True
        self.node.commands_held = True
        self.node.phase = "failed"
        self.node.request = manual.ManualVehicleRecovery.request.__get__(self.node)
        self.node.topic_request(self.message())
        self.assertFalse(self.replies[-1]["success"])
        self.assertIn("Restart the manager", self.replies[-1]["message"])
        self.assertTrue(self.statuses[-1]["restart_required"])
        self.assertTrue(self.statuses[-1]["held"])
        self.assertFalse(self.statuses[-1]["can_request"])


class PreflightTests(unittest.TestCase):
    def setUp(self):
        self.node = manual.ManualVehicleRecovery.__new__(manual.ManualVehicleRecovery)
        node = self.node
        node.lock = threading.RLock(); node.pending_gui = set(); node.token = ""
        node.required = set(); node.acks = {}; node.probe_token = ""; node.probe_acks = set()
        node.failed_ack = False; node.commands_held = False
        node.String = lambda **kwargs: Obj(**kwargs)
        self.sent = []
        node.control = Obj(publish=lambda msg: self.sent.append(msg.data))
        node.stage = lambda phase, detail: setattr(node, "phase", phase)

    def test_unsupported_publisher_rejects_before_any_hold_or_can_restart(self):
        with self.assertRaisesRegex(RuntimeError, "/play_123"):
            self.node.preflight([["/acceleration_requested_phy", ["/play_123"]]],
                                [[manual.PROBE, ["/vi_controller"]]], ["/vi_controller"])
        self.assertEqual(self.sent, [])
        self.assertFalse(self.node.commands_held)
        self.assertEqual(self.node.token, "")

    def test_all_known_and_renamed_command_sources_confirm_support_before_prepare(self):
        node = self.node
        node.pending_gui.add("gui-test")
        expected = {"/vi_controller", "/trajectory_fault_proxy", "/renamed_controller", "gui-test"}
        def wait(predicate, action):
            self.assertEqual(action, "CHECK")
            self.assertFalse(predicate())
            for name in expected:
                node.ack(Obj(data=json.dumps(dict(component=name, token=node.probe_token, phase="capable"))))
            self.assertTrue(predicate())
        node.wait = wait
        node.preflight([["/TwistS", ["/renamed_controller"]]],
                       [[manual.PROBE, list(expected - {"gui-test"})]],
                       ["/vi_controller", "/trajectory_fault_proxy", "/renamed_controller"])
        self.assertEqual(node.required, expected)
        self.assertEqual(node.token, "")
        self.assertEqual(node.acks, {})
        self.assertEqual(self.sent, [])

    def test_disconnected_pending_panel_fails_before_new_hold_and_is_not_silently_discarded(self):
        node = self.node
        node.pending_gui = {"gui-disconnected"}
        def wait(predicate, action):
            self.assertEqual(action, "CHECK")
            node.probe_acks.add("/vi_controller")
            self.assertFalse(predicate())
            raise RuntimeError("missing: gui-disconnected")
        node.wait = wait
        with self.assertRaisesRegex(RuntimeError, "No new command hold was applied"):
            node.preflight([], [[manual.PROBE, ["/vi_controller"]]], ["/vi_controller"])
        self.assertEqual(node.pending_gui, {"gui-disconnected"})
        self.assertFalse(node.commands_held)
        self.assertEqual(self.sent, [])

    def test_old_probe_reply_is_not_a_cleanup_or_capability_confirmation(self):
        self.node.probe_token = "abcd"
        self.node.ack(Obj(data=json.dumps(dict(component="/vi_controller", token="old", phase="capable"))))
        self.assertEqual(self.node.probe_acks, set())
        self.assertEqual(self.node.acks, {})

    def test_failed_stage_explicitly_distinguishes_retry_from_manager_restart(self):
        for phase in ["preparing", "restarting", "initializing", "releasing"]:
            self.node.phase = phase
            self.node.abort("confirmation missing")
            self.assertEqual(self.node.failed_stage, phase)
            self.assertEqual(self.node.restart_required, phase != "preparing")
        self.assertEqual(self.sent[-2:], ["PREPARE:", "ABORT:"])

    def test_capability_check_does_not_replace_latched_control_or_use_ros_time(self):
        with open(os.path.join(os.path.dirname(__file__), "..", "src", "manual_vehicle_recovery.py")) as source:
            text = source.read()
        self.assertIn('Publisher(PROBE, String, queue_size=10, latch=False)', text)
        self.assertNotIn('rospy.Timer(', text)
        with open(os.path.join(os.path.dirname(__file__), "..", "include", "recovery_gate.h")) as source:
            gate = source.read()
        self.assertIn('vehicle_recovery_probe', gate)
        check = gate.split('if (action == "CHECK") {', 1)[1].split('} else', 1)[0]
        self.assertIn('phase = "capable"', check)
        self.assertNotIn('clear_', check)
        self.assertNotIn('held_ =', check)

    def test_sensor_and_goal_stop_checks_do_not_clear_faults_goals_or_holds(self):
        package = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
        for filename, class_name in [("fault_injections/SensorFaultInjectionManager.py", "SensorFaultInjectionManager"),
                                     ("physical_goal_stop_monitor.py", "PhysicalGoalStopMonitor")]:
            with open(os.path.join(package, "src", filename)) as source:
                tree = ast.parse(source.read())
            owner = next(item for item in tree.body if isinstance(item, ast.ClassDef) and item.name == class_name)
            callback = next(item for item in owner.body if isinstance(item, ast.FunctionDef) and item.name == "recovery_callback")
            namespace = dict(json=json, rospy=Obj(get_name=lambda: "/component"), String=lambda **kwargs: Obj(**kwargs))
            exec(compile(ast.Module(body=[callback], type_ignores=[]), filename, "exec"), namespace)
            sent, goal = [], object()
            node = Obj(lock=threading.RLock(), _lock=threading.RLock(),
                       rospy=namespace["rospy"], String=namespace["String"], recovery_hold=False,
                       recovery_token="existing", active_fault="test fault", goal=goal,
                       recovery_ack=Obj(publish=lambda msg: sent.append(json.loads(msg.data))))
            namespace["recovery_callback"](node, Obj(data="CHECK:aabb"))
            self.assertEqual(sent[-1]["phase"], "capable")
            self.assertFalse(node.recovery_hold)
            self.assertIs(node.goal, goal)
            self.assertEqual(node.active_fault, "test fault")
            self.assertEqual(node.recovery_token, "existing")

    def test_failed_hold_broadcast_still_reports_failure_and_requires_manager_restart(self):
        self.node.phase = "preparing"
        calls = []
        def send(action):
            calls.append(action)
            raise RuntimeError("ROS connection closed")
        self.node.send = send
        self.node.abort("cleanup failed")
        self.assertEqual(calls, ["PREPARE", "ABORT"])
        self.assertTrue(self.node.restart_required)
        self.assertEqual(self.node.phase, "failed")


class RequestLifecycleTests(unittest.TestCase):
    def execute(self, fail_initialization=False, initial_ad_mode=0, restarted_ad_mode=0):
        node = manual.ManualVehicleRecovery.__new__(manual.ManualVehicleRecovery)
        node.lock = threading.RLock(); node.operation_lock = threading.Lock()
        node.snapshot = sample(ad_mode_state=initial_ad_mode); node.phase = "idle"; node.detail = ""; node.token = ""
        node.required = set(); node.pending_gui = set(); node.acks = {}; node.probe_acks = set()
        node.probe_token = ""; node.commands_held = node.restart_required = node.failed_ack = False
        node.String = node.Response = lambda **kwargs: Obj(**kwargs)
        node.status_pub = Obj(publish=lambda msg: None)
        trace = []
        node.rospy = Obj(get_name=lambda: "/manual_vehicle_recovery",
                         set_param=lambda key, value: trace.append((key, value)))
        node.control = Obj(publish=lambda msg: trace.append(msg.data.split(":")[0]))
        components = ["/vi_controller", "/trajectory_fault_proxy"]
        def launch(specification):
            trace.append("launch")
            node.snapshot = sample(state="INITIALIZING", boot_id="456-new", reason="NONE", fault_entry_reason="NONE",
                                   ad_mode_state=restarted_ad_mode)
            return Obj()
        node.launcher = Obj(launch=launch)
        def wait(predicate, action=None, seconds=15.0):
            if fail_initialization and action == "INITIALIZE":
                raise RuntimeError("initialization not confirmed")
            if action == "CHECK":
                trace.append("CHECK")
                node.probe_acks.update(components)
            elif action:
                node.send(action)
                phase = ("prepared" if node.phase == "preparing" else "booted") if action == "PREPARE" else {
                    "INITIALIZE": "initialized", "RELEASE": "released"}[action]
                for name in components:
                    node.acks[(name, phase)] = dict(boot_id="456-new")
            self.assertTrue(predicate())
        node.wait = wait
        graph = Obj(getSystemState=lambda: ([["/steering_requested_phy", ["/vi_controller"]]],
                                            [[manual.PROBE, components]], []))
        rosnode = Obj(get_api_uri=lambda *args: "http://127.0.0.1:1234", get_node_names=lambda: components,
                      kill_nodes=lambda names: (trace.append("kill") or names, []))
        with mock.patch.dict(sys.modules, {"rosnode": rosnode, "rosgraph": Obj(Master=lambda name: graph)}), \
             mock.patch("socket.getaddrinfo", return_value=[(0, 0, 0, "", ("127.0.0.1", 0))]), \
             mock.patch("xmlrpc.client.ServerProxy", return_value=Obj(getPid=lambda name: (1, "", 123))), \
             mock.patch("builtins.open", mock.mock_open(read_data=b"/local/vi_controller\0__name:=vi_controller\0__log:=old.log\0")), \
             mock.patch("os.kill", side_effect=OSError(manual.errno.ESRCH, "not running")), \
             mock.patch.dict(sys.modules, {"roslaunch": Obj(core=Obj(Node=lambda *args, **kwargs: Obj(**kwargs))) }):
            result = node.request(Obj(data=True))
        return node, result, trace

    def test_confirmed_request_checks_support_then_cleans_restarts_initializes_and_releases(self):
        node, result, trace = self.execute()
        self.assertTrue(result.success)
        self.assertEqual([entry for entry in trace if isinstance(entry, str)],
                         ["CHECK", "PREPARE", "kill", "launch", "PREPARE", "INITIALIZE", "RELEASE"])
        self.assertEqual(trace[-1], (manual.TOKEN_PARAM, ""))
        self.assertFalse(node.commands_held)
        self.assertEqual(node.phase, "complete")
        self.assertIn("ros2can restarted in INITIALIZING", result.message)

    def test_partial_restart_failure_keeps_hold_and_requires_manager_restart(self):
        node, result, trace = self.execute(fail_initialization=True)
        self.assertFalse(result.success)
        self.assertTrue(node.commands_held)
        self.assertTrue(node.restart_required)
        self.assertEqual(node.phase, "failed")
        self.assertEqual(trace[-2:], ["PREPARE", "ABORT"])
        self.assertNotIn("RELEASE", trace)

    def test_inactive_mode_passes_request_preparation_and_reinitialization(self):
        for initial_mode in [0, 2]:
            for restarted_mode in [0, 2]:
                node, result, trace = self.execute(initial_ad_mode=initial_mode, restarted_ad_mode=restarted_mode)
                self.assertTrue(result.success)
                self.assertEqual(node.phase, "complete")
                self.assertEqual(node.snapshot["ad_mode_state"], restarted_mode)
                self.assertEqual(node.snapshot["state"], "INITIALIZING")
                self.assertFalse(node.commands_held)
                self.assertEqual([entry for entry in trace if isinstance(entry, str)],
                                 ["CHECK", "PREPARE", "kill", "launch", "PREPARE", "INITIALIZE", "RELEASE"])

    def test_active_or_unknown_mode_after_restart_does_not_release_commands(self):
        for mode in [1, 3, None]:
            node, result, trace = self.execute(initial_ad_mode=2, restarted_ad_mode=mode)
            self.assertFalse(result.success)
            self.assertTrue(node.commands_held)
            self.assertTrue(node.restart_required)
            self.assertEqual(node.failed_stage, "initializing")
            self.assertNotIn("RELEASE", trace)


if __name__ == "__main__": unittest.main()
