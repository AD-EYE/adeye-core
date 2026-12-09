"""Check real intervention method bodies without ROS, CAN hardware, or a car."""
import os
import re
import shutil
import subprocess
import tempfile
import unittest

PACKAGE = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WORKSPACE = os.path.abspath(os.path.join(PACKAGE, *([".."] * 5)))
CAN_SOURCE = os.path.join(WORKSPACE, "ros2can", "ros_canlib", "src", "vehicle", "src")


def read(name):
    with open(os.path.join(CAN_SOURCE, name), encoding="utf-8") as source:
        return source.read()


def method(text, marker):
    first = text.index(marker)
    start = text.index("{", first)
    depth, end = 1, start + 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[first:end]


def without_comments(text):
    return re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.S)


class DriverInterventionTests(unittest.TestCase):
    def test_driver_check_precedes_test_guards_and_state_processing(self):
        text = read("VehicleController.cpp")
        body = method(text, "void VehicleController::checkDriverInterrupt()")
        self.assertNotIn("recovery_held_", body)
        self.assertNotIn("goal_stop_active_", body)
        self.assertNotIn("direct_steering_commands_allowed_", body)
        self.assertIn("emergency_stop_requested_", body)
        main = read("main.cpp")
        loop = main[main.index("while(ros::ok())"):]
        self.assertLess(loop.index("checkDriverInterrupt()"), loop.index("handleStateEvents()"))
        for name in ("scSteer", "scAccelerate", "scEnterAD"):
            body = method(text, "void VehicleController::" + name + "(")
            self.assertLess(body.index("checkDriverInterrupt()"), body.index("recovery_held_"))
        gui = method(read("HVIController.cpp"), "void HVIController::commandsCallback(")
        self.assertLess(gui.index("checkDriverInterrupt()"), gui.index("recoveryHeld()"))

    def test_blocking_command_waits_keep_checking_the_driver(self):
        text = without_comments(read("VehicleController.cpp"))
        for name in ("startVIM", "enterAD", "setWheelLock", "releaseWheelLock"):
            body = method(text, "void VehicleController::" + name + "(")
            self.assertIn("waitWithDriverIntervention(", body, name)
            self.assertNotRegex(body, r"\b(?:msleep|usleep|sleep)\s*\(", name)
            self.assertIn("if (state_ == VCState::FAULT) return", body)
        # Do not call intervention handling recursively inside the OEM exit sequence.
        exit_body = method(text, "void VehicleController::exitAD()")
        self.assertNotIn("waitWithDriverIntervention", exit_body)
        self.assertIn("msleep(250)", exit_body)
        init = method(text, "void VehicleController::initalizeCAN()")
        self.assertLess(init.index("VCState::FAULT"), init.index("sendFrame("))

    def test_stop_in_a_combined_gui_message_is_first_and_ends_the_callback(self):
        body = method(read("HVIController.cpp"), "void HVIController::commandsCallback(")
        stop = method(body, 'if (signal_message_split.count("STOP_command"))')
        self.assertIn("emergency_stop()", stop)
        self.assertIn("return;", stop)
        self.assertLess(body.index('count("STOP_command")'), body.index("for (map"))
        self.assertLess(body.index('count("STOP_command")'), body.index("std::stoi"))

    def test_steering_intervention_is_monitored_reported_and_recoverable_only_manually(self):
        text = read("VehicleController.cpp")
        for name in ("subscribeToCANSignals", "publishVehicleFaultStatus", "checkDriverInterrupt"):
            self.assertIn("DrvrIntvStsDrvrIntvBySteering", method(text, "void VehicleController::" + name + "("))
        with open(os.path.join(PACKAGE, "src", "manual_vehicle_recovery.py")) as source:
            self.assertIn('"DRIVER_STEERING_INTERVENTION"', source.read())
        switch = method(text, "void VehicleController::switchState(")
        self.assertIn("if(state_ != VCState::FAULT)", switch)

    def test_real_intervention_and_emergency_bodies_compile_and_run(self):
        compiler = shutil.which("g++") or shutil.which("clang++")
        if not compiler and os.path.isfile("C:/msys64/mingw64/bin/g++.exe"):
            compiler = "C:/msys64/mingw64/bin/g++.exe"
        if not compiler:
            self.skipTest("No C++ compiler")
        text = read("VehicleController.cpp")
        bodies = "\n".join(method(text, marker) for marker in (
            "void VehicleController::emergency_stop(", "void VehicleController::stopCAN()",
            "void VehicleController::checkDriverInterrupt()", "bool VehicleController::waitWithDriverIntervention("))
        env = dict(os.environ)
        env["PATH"] = os.path.dirname(compiler) + os.pathsep + env.get("PATH", "")
        with tempfile.TemporaryDirectory(prefix="adeye-driver-intervention-") as folder:
            source = os.path.join(folder, "test.cpp")
            binary = os.path.join(folder, "test.exe" if os.name == "nt" else "test")
            with open(source, "w", encoding="utf-8") as output:
                output.write(PREAMBLE + bodies + CHECKS)
            compiled = subprocess.run([compiler, "-std=c++11", "-Wall", "-Wextra", "-pedantic", source, "-o", binary],
                                      env=env, text=True, capture_output=True, timeout=60)
            self.assertEqual(compiled.returncode, 0, compiled.stdout + compiled.stderr)
            executed = subprocess.run([binary], env=env, text=True, capture_output=True, timeout=15)
            self.assertEqual(executed.returncode, 0, executed.stdout + executed.stderr)
            self.assertIn("driver intervention checks passed", executed.stdout)


PREAMBLE = r'''
#include <algorithm>
#include <cassert>
#include <exception>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>
#define ROS_ERROR(...) do {} while (false)
enum class VCState { INITIALIZING, ENABLED, ENGAGED, FAULT };
namespace std_msgs { struct String { std::string data; }; }
namespace ros { namespace this_node { std::string getName() { return "/vi_controller"; } } }
const std::string DrvrIntvStsDrvrIntvByBrkPedl = "brake";
const std::string DrvrIntvStsDrvrIntvByAccrPedl = "accelerator";
const std::string DrvrIntvStsDrvrIntvBySteering = "steering";
struct Signal { int value; int getValueRaw() const { return value; } };
static std::vector<int> stop_order;
struct CANNode {
    int number;
    bool stop_fails = false;
    std::map<std::string, int> values;
    std::set<std::string> unreadable;
    explicit CANNode(int n) : number(n) {}
    Signal getSignal(const std::string& name) {
        if (unreadable.count(name)) throw std::runtime_error("read failed");
        return Signal{values[name]};
    }
    void stopAll() {
        stop_order.push_back(number);
        if (stop_fails) throw std::runtime_error("stop failed");
    }
};
struct Publisher {
    bool fails = false;
    explicit operator bool() const { return true; }
    void publish(const std_msgs::String&) { if (fails) throw std::runtime_error("publish failed"); }
};
struct VehicleController {
    VCState state_ = VCState::ENGAGED;
    bool emergency_stop_requested_ = false, recovery_held_ = false, goal_stop_active_ = false;
    bool direct_steering_commands_allowed_ = true, direct_acceleration_commands_allowed_ = true;
    bool status_fails = false, exit_fails = false;
    int exit_calls = 0;
    std::string recovery_token_ = "abc", reason;
    Publisher recovery_ack_pub_;
    CANNode can3_{3}, can5_{5}, can6_{6};
    void publishVehicleFaultStatus(const std::string& r, const std::string&) {
        reason = r;
        if (status_fails) throw std::runtime_error("status failed");
    }
    void exitAD() { ++exit_calls; if (exit_fails) throw std::runtime_error("exit failed"); }
    void emergency_stop(const std::string& reason, const std::string& detail);
    void stopCAN();
    void checkDriverInterrupt();
    bool waitWithDriverIntervention(unsigned long milliseconds);
};
static VehicleController* waiting = nullptr;
static unsigned long slept = 0;
static void msleep(unsigned long amount) {
    assert(amount <= 50);
    slept += amount;
    if (waiting && slept >= 100) waiting->can3_.values["steering"] = 1;
}
'''

CHECKS = r'''
int main() {
    const std::string signals[] = {"brake", "accelerator", "steering"};
    const std::string reasons[] = {"DRIVER_BRAKE_INTERVENTION", "DRIVER_ACCELERATOR_INTERVENTION", "DRIVER_STEERING_INTERVENTION"};
    // Test every software state, both recovery states, goal-stop ownership and direct policies.
    for (int state = 0; state < 4; ++state) for (int mode = 0; mode < 16; ++mode) {
        for (int signal = 0; signal < 3; ++signal) {
            VehicleController car;
            car.state_ = static_cast<VCState>(state);
            car.recovery_held_ = mode & 1; car.goal_stop_active_ = mode & 2;
            car.direct_steering_commands_allowed_ = mode & 4;
            car.direct_acceleration_commands_allowed_ = mode & 8;
            car.can3_.values[signals[signal]] = 1;
            stop_order.clear();
            car.checkDriverInterrupt();
            assert(car.state_ == VCState::FAULT && car.reason == reasons[signal]);
            assert(car.exit_calls == 1 && stop_order == std::vector<int>({3,5,6}));
            car.checkDriverInterrupt();
            assert(car.exit_calls == 1); // No repeated stop for the same latched intervention.
        }
    }
    for (int mode = 0; mode < 16; ++mode) {
        VehicleController car;
        car.status_fails = mode & 1; car.exit_fails = mode & 2;
        car.recovery_held_ = true; car.recovery_ack_pub_.fails = mode & 4;
        car.can3_.stop_fails = mode & 8;
        car.can3_.values["steering"] = 1;
        stop_order.clear(); car.checkDriverInterrupt();
        assert(car.state_ == VCState::FAULT && car.exit_calls == 1);
        assert(stop_order == std::vector<int>({3,5,6}));
    }
    VehicleController brake;
    brake.can3_.values["brake"] = 1;
    brake.can3_.unreadable.insert("accelerator");
    brake.checkDriverInterrupt();
    assert(brake.reason == "DRIVER_BRAKE_INTERVENTION");
    VehicleController accelerator;
    accelerator.can3_.values["accelerator"] = 1;
    accelerator.can3_.unreadable.insert("steering");
    accelerator.checkDriverInterrupt();
    assert(accelerator.reason == "DRIVER_ACCELERATOR_INTERVENTION");
    VehicleController broken;
    broken.can3_.unreadable.insert("steering"); broken.status_fails = true;
    stop_order.clear(); broken.checkDriverInterrupt();
    assert(broken.state_ == VCState::FAULT && stop_order == std::vector<int>({3,5,6}));
    VehicleController clear;
    stop_order.clear(); clear.checkDriverInterrupt();
    assert(clear.state_ == VCState::ENGAGED && clear.exit_calls == 0 && stop_order.empty());
    slept = 0; assert(clear.waitWithDriverIntervention(250) && slept == 250);
    VehicleController during_wait;
    waiting = &during_wait; slept = 0; stop_order.clear();
    assert(!during_wait.waitWithDriverIntervention(1000));
    assert(slept == 100 && during_wait.reason == "DRIVER_STEERING_INTERVENTION");
    assert(stop_order == std::vector<int>({3,5,6}));
    std::cout << "driver intervention checks passed\n";
}
'''


if __name__ == "__main__":
    unittest.main()
