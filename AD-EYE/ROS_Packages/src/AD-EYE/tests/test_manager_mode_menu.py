"""Run the command builder with scripted answers; no ROS or car is started."""
import os
import shutil
import subprocess
import unittest
import xml.etree.ElementTree as ET

PACKAGE = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SCRIPT = os.path.join(PACKAGE, "sh", "choose_manager_mode.sh")


class ManagerModeMenuTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        candidates = [shutil.which("bash"), "C:/Program Files/Git/bin/bash.exe", "C:/msys64/usr/bin/bash.exe"]
        cls.bash = next((p for p in candidates if p and os.path.isfile(p)), None)
        if not cls.bash:
            raise unittest.SkipTest("Bash is not installed")

    def run_menu(self, answers="", args=()):
        result = subprocess.run([self.bash, SCRIPT] + list(args), input=answers,
                                text=True, capture_output=True, timeout=15)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return result.stdout

    def flags(self, output):
        commands = [line for line in output.splitlines() if line.startswith("roslaunch ")]
        self.assertEqual(len(commands), 1, output)
        parts = commands[0].split()
        self.assertEqual(parts[:3], ["roslaunch", "adeye", "manager_real_world_configured.launch"])
        values = dict(item.split(":=", 1) for item in parts[3:])
        self.assertEqual(len(values), len(parts) - 3, "Duplicate launch switches")
        self.assertTrue(all(v in ("true", "false") for v in values.values()))
        return values

    def test_bash_syntax(self):
        subprocess.run([self.bash, "-n", SCRIPT], check=True, capture_output=True, timeout=15)

    def test_defaults_are_printed_without_launching(self):
        output = self.run_menu("\n")
        flags = self.flags(output)
        for key in ("enable_steering_proxy", "enable_acceleration_proxy", "enable_trajectory_proxy",
                    "enable_steering_faults", "enable_acceleration_faults", "enable_gnss_path", "enable_lidar_path",
                    "enable_physical_fault_timeout", "enable_vehicle_recovery_monitor"):
            self.assertEqual(flags[key], "true", key)
        for key in ("enable_goal_stop", "enable_cyclist_control", "record_physical_commands",
                    "use_recorded_steering", "use_recorded_acceleration"):
            self.assertEqual(flags[key], "false", key)
        self.assertIn("Nothing was started", output)
        self.assertIn("Other commands: available", output)

    def test_all_option_includes_gnss_without_advisory_output(self):
        output = self.run_menu("15\n")
        flags = self.flags(output)
        for key in flags:
            expected = "false" if key in ("record_physical_commands", "use_recorded_steering", "use_recorded_acceleration") else "true"
            self.assertEqual(flags[key], expected, key)
        self.assertNotIn("WARNING:", output)
        self.assertEqual(flags, self.flags(self.run_menu(args=["--all"])))

    def test_multiple_panel_choices_add_features_without_goal_stop(self):
        flags = self.flags(self.run_menu("8, 9,10,14\n"))
        for key in ("enable_cyclist_control", "enable_goal_stop_monitor", "enable_manual_recovery"):
            self.assertEqual(flags[key], "true")
        self.assertEqual(flags["enable_goal_stop"], "false")

    def test_detailed_mode_can_turn_default_features_off(self):
        flags = self.flags(self.run_menu("1\n1,2,3,4,5,6,7\n"))
        for key in ("enable_steering_proxy", "enable_acceleration_proxy", "enable_steering_faults",
                    "enable_acceleration_faults", "enable_lidar_path", "enable_gnss_path", "enable_trajectory_proxy"):
            self.assertEqual(flags[key], "false", key)

    def test_missing_proxy_dependency_is_added_and_explained(self):
        output = self.run_menu("1\n1\n")
        self.assertEqual(self.flags(output)["enable_steering_proxy"], "true")
        self.assertIn("Added dependency: enable_steering_proxy", output)

    def test_duplicate_detailed_numbers_only_toggle_once(self):
        flags = self.flags(self.run_menu("1\n6,6\n"))
        self.assertEqual(flags["enable_gnss_path"], "false")

    def test_timeout_off_is_explicit_not_a_changed_launch_default(self):
        flags = self.flags(self.run_menu("1\n16\n"))
        self.assertEqual(flags["enable_physical_fault_timeout"], "false")
        self.assertEqual(self.flags(self.run_menu(args=["--defaults"]))["enable_physical_fault_timeout"], "true")

    def test_replay_choices_remain_unchanged_without_advisory_output(self):
        output = self.run_menu("1\n9,11,14,15\n")
        flags = self.flags(output)
        self.assertEqual(flags["enable_goal_stop"], "true")
        self.assertEqual(flags["enable_cyclist_control"], "true")
        self.assertNotIn("WARNING:", output)
        self.assertEqual(flags["use_recorded_steering"], "true")
        self.assertEqual(flags["use_recorded_acceleration"], "true")
        self.assertIn("/steering_requested_phy:=/replay/steering_requested_phy", output)

    def test_invalid_input_and_exclusive_choices_do_not_print_extra_commands(self):
        for invalid in ("2;exit", "1 2", "99", "01", "2,", "1,2", "0,2", "15,8"):
            output = self.run_menu(invalid + "\n\n")
            self.assertEqual(self.flags(output)["enable_goal_stop"], "false")

    def test_quit_eof_and_back_never_launch_anything(self):
        for answers in ("q\n", "", "1\nq\n", "1\n"):
            self.assertNotIn("\nroslaunch ", self.run_menu(answers))
        self.flags(self.run_menu("1\nb\n\n"))

    def test_base_command_keeps_only_original_information_and_timeout_defaults(self):
        flags = self.flags(self.run_menu("0\n"))
        for key, value in flags.items():
            self.assertEqual(value, "true" if key in ("enable_physical_fault_timeout", "enable_vehicle_recovery_monitor") else "false")

    def test_every_emitted_switch_is_supported_by_the_configured_launch(self):
        root = ET.parse(os.path.join(PACKAGE, "launch", "fault_injection", "manager_real_world_configured.launch")).getroot()
        defaults = {node.get("name"): node.get("default") for node in root.findall("arg")}
        # The menu keeps the launcher's automatic console-recording settings.
        recorder_options = {"record_manager_console", "manager_console_log_directory"}
        self.assertEqual(set(self.flags(self.run_menu(args=["--all"]))), set(defaults) - recorder_options)
        self.assertEqual(defaults["record_manager_console"], "true")
        self.assertEqual(defaults["manager_console_log_directory"],
                         "$(optenv ADEYE_TEST_LOG_DIR $(env HOME)/adeye-test-logs)")

    def test_script_contains_only_shell_builtin_commands(self):
        # Even with no ROS installed, every menu path must finish without running a process.
        env = dict(os.environ, PATH="/directory-that-does-not-exist")
        if os.name == "nt":
            env["MSYS2_PATH_TYPE"] = "strict"
        result = subprocess.run([self.bash, SCRIPT, "--all"], env=env,
                                text=True, capture_output=True, timeout=15)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.flags(result.stdout)


if __name__ == "__main__":
    unittest.main()
