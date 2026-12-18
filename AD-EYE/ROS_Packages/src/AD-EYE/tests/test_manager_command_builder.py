"""Check the local GUI against the terminal menu and configured launcher."""
import json
import os
import shutil
import subprocess
import unittest
import xml.etree.ElementTree as ET

PACKAGE = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
HTML = os.path.join(PACKAGE, "sh", "manager_command_builder.html")
CHECKS = os.path.join(PACKAGE, "tests", "manager_command_builder_checks.cjs")


class ManagerCommandBuilderTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        workspace = os.path.abspath(os.path.join(PACKAGE, "..", "..", "..", "..", ".."))
        candidates = [os.environ.get("MENU_NODE"), shutil.which("node"),
                      os.path.join(workspace, ".build-tools", "node-v22.14.0-win-x64", "node.exe")]
        cls.node = next((p for p in candidates if p and os.path.isfile(p)), None)
        if not cls.node:
            raise unittest.SkipTest("Node is needed for the GUI logic checks; the GUI itself needs only a browser")

    def js(self, expression):
        code = ("const fs=require('fs'),vm=require('vm'),context={};"
                "const html=fs.readFileSync(process.argv[1],'utf8');"
                "vm.runInNewContext(html.match(/<script id=\"builder-script\">([\\s\\S]*?)<\\/script>/)[1],context);"
                "const m=context.ManagerCommandBuilder;console.log(JSON.stringify(" + expression + "));")
        result = subprocess.run([self.node, "-e", code, HTML], capture_output=True, text=True, timeout=15)
        self.assertEqual(result.returncode, 0, result.stderr)
        return json.loads(result.stdout)

    def test_command_builder_checks(self):
        result = subprocess.run([self.node, CHECKS], capture_output=True, text=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("512 dependency combinations", result.stdout)

    def test_all_launch_arguments_are_present_in_gui(self):
        root = ET.parse(os.path.join(PACKAGE, "launch", "fault_injection",
                                     "manager_real_world_configured.launch")).getroot()
        arguments = {node.get("name") for node in root.findall("arg")}
        keys = set(self.js("m.switches.map(function(item){return item[0];})"))
        keys.update(("record_manager_console", "manager_console_log_directory"))
        self.assertEqual(keys, arguments)

    def test_presets_match_actual_terminal_commands(self):
        candidates = [shutil.which("bash"), "C:/Program Files/Git/bin/bash.exe", "C:/msys64/usr/bin/bash.exe"]
        bash = next((p for p in candidates if p and os.path.isfile(p)), None)
        if not bash:
            self.skipTest("Bash is needed for the terminal comparison")
        script = os.path.join(PACKAGE, "sh", "choose_manager_mode.sh")
        for mode in ("defaults", "base", "all"):
            result = subprocess.run([bash, script, "--" + mode], capture_output=True, text=True, timeout=15)
            self.assertEqual(result.returncode, 0, result.stderr)
            terminal = next(line for line in result.stdout.splitlines() if line.startswith("roslaunch "))
            gui = self.js("m.command(m.preset('%s'))" % mode)
            self.assertEqual(gui, terminal + " record_manager_console:=true")

    def test_custom_path_is_one_literal_shell_argument(self):
        candidates = [shutil.which("bash"), "C:/Program Files/Git/bin/bash.exe", "C:/msys64/usr/bin/bash.exe"]
        bash = next((p for p in candidates if p and os.path.isfile(p)), None)
        if not bash:
            self.skipTest("Bash is needed for the quoting check")
        folder = "/media/adeye/Olha's logs/$HOME; echo NOT_A_COMMAND"
        expression = ("(function(){var s=m.preset('defaults');s.manager_console_log_directory=" +
                      json.dumps(folder) + ";return m.command(s);})()")
        command = self.js(expression)
        # Replace roslaunch with a function that prints arguments instead of starting ROS.
        result = subprocess.run([bash, "-c", 'roslaunch() { printf "%s\\0" "$@"; }; ' + command],
                                capture_output=True, timeout=15)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.split(b"\0")[-2],
                         ("manager_console_log_directory:=" + folder).encode("utf-8"))

    def test_html_is_installed_as_a_regular_file(self):
        with open(os.path.join(PACKAGE, "CMakeLists.txt"), encoding="utf-8") as source:
            self.assertIn("install(FILES sh/manager_command_builder.html\n"
                          "  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/sh)", source.read())
        with open(HTML, "rb") as source:
            data = source.read()
        self.assertNotIn(b"\r", data)
        self.assertFalse(data.startswith(b"\xef\xbb\xbf"))


if __name__ == "__main__":
    unittest.main()
