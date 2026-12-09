"""Compile and execute the real C++ state/slowing helpers without ROS."""
import os
import json
import shutil
import subprocess
import tempfile
import unittest

PACKAGE = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


class CppTests(unittest.TestCase):
    def test_goal_stop_release_receipts_without_ros_or_can(self):
        compiler = shutil.which("g++") or shutil.which("clang++")
        if not compiler and os.path.isfile("C:/msys64/mingw64/bin/g++.exe"):
            compiler = "C:/msys64/mingw64/bin/g++.exe"
        if not compiler:
            self.skipTest("No C++ compiler; run the registered CMake test on Ubuntu")
        env = dict(os.environ)
        env["PATH"] = os.path.dirname(compiler) + os.pathsep + env.get("PATH", "")
        core_header = os.path.join(PACKAGE, "include", "goal_stop_release_ack.h")
        workspace = os.path.abspath(os.path.join(PACKAGE, *([".."] * 5)))
        can_header = os.path.join(workspace, "ros2can", "ros_canlib", "src", "vehicle", "src", "include", "goal_stop_release_ack.h")
        if os.path.isfile(can_header):
            with open(core_header) as first, open(can_header) as second:
                self.assertEqual(first.read(), second.read())
        with tempfile.TemporaryDirectory(prefix="adeye-goal-release-") as folder:
            binary = os.path.join(folder, "test.exe" if os.name == "nt" else "test")
            subprocess.run([compiler, "-std=c++11", "-Wall", "-Wextra", "-pedantic",
                "-I" + os.path.join(PACKAGE, "tests", "goal_stop_stubs"), "-I" + os.path.join(PACKAGE, "include"),
                os.path.join(PACKAGE, "tests", "test_goal_stop_release_ack.cpp"), "-o", binary],
                env=env, check=True, capture_output=True, timeout=60)
            result = subprocess.run([binary], env=env, check=True, capture_output=True, timeout=15)
            self.assertIn(b"checks passed", result.stdout)
            reports = [json.loads(line) for line in result.stdout.decode("utf-8").splitlines() if line.startswith("{")]
            self.assertTrue(reports)
            self.assertTrue(all(report["role"] == "controller" for report in reports))
            self.assertTrue(any(report["phase"] == "controller_output" and report["acceleration_mps2"] == -0.5 for report in reports))
            self.assertFalse(reports[-1]["limit_active"])

    def test_controller_state_and_slowness_helpers(self):
        compiler = shutil.which("g++") or shutil.which("clang++")
        if not compiler and os.path.isfile("C:/msys64/mingw64/bin/g++.exe"):
            compiler = "C:/msys64/mingw64/bin/g++.exe"
        if not compiler:
            self.skipTest("No C++ compiler; run the registered CMake test on Ubuntu")
        env = dict(os.environ)
        env["PATH"] = os.path.dirname(compiler) + os.pathsep + env.get("PATH", "")
        with tempfile.TemporaryDirectory(prefix="adeye-cyclist-cpp-") as folder:
            binary = os.path.join(folder, "test.exe" if os.name == "nt" else "test")
            subprocess.run([compiler, "-std=c++11", "-Wall", "-Wextra", "-pedantic",
                "-I" + os.path.join(PACKAGE, "include"), os.path.join(PACKAGE, "tests", "test_cyclist_speed_session.cpp"),
                "-o", binary], env=env, check=True, capture_output=True, timeout=60)
            result = subprocess.run([binary], env=env, check=True, capture_output=True, timeout=15)
            self.assertIn(b"checks passed", result.stdout)


if __name__ == "__main__":
    unittest.main()
