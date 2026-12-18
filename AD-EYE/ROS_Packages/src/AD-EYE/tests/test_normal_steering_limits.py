"""Check normal steering bounds without changing direct-send or replay policy."""
import math
import os
import re
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

PACKAGE = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def read(relative):
    with open(os.path.join(PACKAGE, relative)) as source:
        return source.read()


class NormalSteeringTests(unittest.TestCase):
    def test_planner_proxy_and_producers_use_the_same_35_degree_default(self):
        header = read("include/normal_steering_limits.h")
        limit = float(re.search(r"kNormalSteeringLimitRad = ([0-9.]+)", header).group(1))
        self.assertAlmostEqual(math.degrees(limit), 35)
        planner = ET.fromstring(read("launch/my_motion_planning.launch"))
        manager = ET.fromstring(read("launch/manager_real_world.launch"))
        self.assertEqual(float(planner.find("arg[@name='maxSteerAngle']").get("default")), limit)
        self.assertEqual(float(manager.find("arg[@name='steering_proxy_max_angle_rad']").get("default")), limit)
        for filename in ["src/ctrl_cmd_republisher.cpp", "src/vehicle_controller.cpp"]:
            source = read(filename)
            self.assertIn('#include "normal_steering_limits.h"', source)
            self.assertIn("adeye::kNormalSteeringLimitRad", source)
            self.assertIn("adeye::limitNormalSteering(", source)
        template = ET.fromstring(read("template_launch_files/rp_my_motion_planning.launch"))
        self.assertEqual(template.find("arg[@name='maxSteerAngle']").get("default"),
                         "/adeye/motion_planning/op_common_params/maxSteerAngle")

    def test_nominal_capture_and_timeout_reuse_the_bounded_value(self):
        source = read("src/ctrl_cmd_republisher.cpp")
        callback = source[source.index("void ctrlCmdCallback("):source.index("void steeringFaultWatchdogCallback(")]
        self.assertLess(callback.index("adeye::limitNormalSteering("), callback.index("last_unfaulted_steering ="))
        self.assertIn("last_unfaulted_steering = steering_command", callback)
        self.assertLess(callback.index("last_unfaulted_steering ="), callback.index("if (steering_freeze_enabled)"))
        self.assertIn("steering_cmd.data = last_unfaulted_steering", source)

    def test_continuous_exception_and_proxy_rejection_policy_are_preserved(self):
        source = read("src/steering_fault_proxy.cpp")
        self.assertIn("active_fault_ != Fault::CONSTANT && !valueAllowed(value)", source)
        self.assertIn("if (!valueAllowed(message->data))", source)
        self.assertIn("nominal steering outside configured bounds: received ", source)
        self.assertIn("std::setprecision(17)", source)

    def test_real_cpp_limit_handles_signs_boundaries_and_nonfinite_values(self):
        compiler = shutil.which("g++") or shutil.which("clang++")
        if not compiler and os.path.isfile("C:/msys64/mingw64/bin/g++.exe"):
            compiler = "C:/msys64/mingw64/bin/g++.exe"
        if not compiler:
            self.skipTest("No C++ compiler; run the registered CMake test on Ubuntu")
        env = dict(os.environ)
        env["PATH"] = os.path.dirname(compiler) + os.pathsep + env.get("PATH", "")
        with tempfile.TemporaryDirectory(prefix="adeye-normal-steering-") as folder:
            binary = os.path.join(folder, "test.exe" if os.name == "nt" else "test")
            subprocess.run([compiler, "-std=c++11", "-Wall", "-Wextra", "-pedantic",
                "-I" + os.path.join(PACKAGE, "include"), os.path.join(PACKAGE, "tests", "test_normal_steering_limits.cpp"),
                "-o", binary], env=env, check=True, capture_output=True, timeout=60)
            result = subprocess.run([binary], env=env, check=True, capture_output=True, timeout=15)
            self.assertIn(b"checks passed", result.stdout)


if __name__ == "__main__":
    unittest.main()
