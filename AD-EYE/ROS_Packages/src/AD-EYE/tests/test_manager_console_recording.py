"""Check automatic console recording without starting ROS or the car."""
import errno
import importlib.util
import io
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from unittest import mock


PACKAGE = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
CAPTURE = os.path.join(PACKAGE, "sh", "capture_console.py")
spec = importlib.util.spec_from_file_location("console_capture", CAPTURE)
capture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(capture)


class LaunchTests(unittest.TestCase):
    def test_configured_launch_enables_recording_and_passes_options_to_base(self):
        root = ET.parse(os.path.join(PACKAGE, "launch", "fault_injection",
                                     "manager_real_world_configured.launch")).getroot()
        args = {arg.get("name"): arg.get("default") for arg in root.findall("arg")}
        self.assertEqual(args["record_manager_console"], "true")
        self.assertEqual(args["record_physical_commands"], "false")
        include = next(item for item in root.findall("include")
                       if item.get("file").endswith("/manager_real_world.launch"))
        values = {arg.get("name"): arg.get("value") for arg in include.findall("arg")}
        for name in ["record_manager_console", "manager_console_log_directory"]:
            self.assertEqual(values[name], "$(arg %s)" % name)

    def test_only_manager_gets_prefix_and_other_launchers_keep_previous_default(self):
        root = ET.parse(os.path.join(PACKAGE, "launch", "manager_real_world.launch")).getroot()
        args = {arg.get("name"): arg.get("default") for arg in root.findall("arg")}
        self.assertEqual(args["record_manager_console"], "false")
        self.assertEqual(args["manager_console_log_directory"],
                         "$(optenv ADEYE_TEST_LOG_DIR $(env HOME)/adeye-test-logs)")
        prefixes = [arg for arg in root.findall("arg") if arg.get("name") == "manager_console_prefix"]
        disabled = next(arg for arg in prefixes if arg.get("unless"))
        enabled = next(arg for arg in prefixes if arg.get("if"))
        self.assertEqual(disabled.get("value"), "")
        self.assertEqual(disabled.get("unless"), "$(arg record_manager_console)")
        self.assertEqual(enabled.get("if"), "$(arg record_manager_console)")
        self.assertEqual(enabled.get("value"),
            'python "$(find adeye)/sh/capture_console.py" --directory "$(arg manager_console_log_directory)" --prefix manager --')
        nodes = [node for node in root.iter("node") if node.get("launch-prefix")]
        self.assertEqual([node.get("name") for node in nodes], ["manager"])
        self.assertEqual(nodes[0].get("launch-prefix"), "$(arg manager_console_prefix)")
        self.assertEqual(nodes[0].get("output"), "screen")

    def test_full_session_script_uses_same_recorder_without_duplicate_manager_copy(self):
        with open(os.path.join(PACKAGE, "sh", "launch_manager_real_world_with_log.sh")) as source:
            text = source.read()
        self.assertIn('exec python "${SCRIPT_DIRECTORY}/capture_console.py"', text)
        self.assertIn('manager_real_world_configured.launch record_manager_console:=false "$@"', text)
        with open(os.path.join(PACKAGE, "CMakeLists.txt")) as source:
            cmake = source.read()
        self.assertIn("install(PROGRAMS sh/capture_console.py sh/launch_manager_real_world_with_log.sh", cmake)
        self.assertIn("DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/sh)", cmake)

    def test_shell_script_syntax(self):
        bash = shutil.which("bash")
        if not bash:
            bash = next((path for path in ["C:/msys64/usr/bin/bash.exe", "C:/Program Files/Git/bin/bash.exe"]
                         if os.path.isfile(path)), None)
        if not bash:
            self.skipTest("No Bash; check the shell script on Ubuntu")
        subprocess.run([bash, "-n", os.path.join(PACKAGE, "sh", "launch_manager_real_world_with_log.sh")],
                       check=True, capture_output=True, timeout=15)


class CaptureTests(unittest.TestCase):
    def run_capture(self, directory, code, arguments=()):
        return subprocess.run([sys.executable, CAPTURE, "--directory", directory, "--prefix", "manager", "--",
                               sys.executable, "-c", code] + list(arguments),
                              capture_output=True, timeout=15)

    def test_both_streams_arguments_and_exit_code_are_preserved(self):
        with tempfile.TemporaryDirectory(prefix="adeye console ") as directory:
            args = ["value with spaces", "__name:=manager", "topic:=/test/input"]
            result = self.run_capture(directory,
                "import sys,os,json; print(json.dumps(sys.argv[1:])); print(os.environ['PYTHONUNBUFFERED']); "
                "sys.stdout.flush(); sys.stderr.write('error line\\n'); sys.exit(7)", args)
            self.assertEqual(result.returncode, 7, result.stderr)
            self.assertEqual(json.loads(result.stdout.splitlines()[0]), args)
            self.assertIn(b"1\n", result.stdout.replace(b"\r\n", b"\n"))
            self.assertIn(b"error line", result.stdout)
            files = os.listdir(directory)
            self.assertEqual(len(files), 1)
            self.assertRegex(files[0], r"^manager_\d{8}_\d{6}_\d+\.log$")
            with open(os.path.join(directory, files[0]), "rb") as saved:
                self.assertEqual(saved.read(), result.stdout)
            self.assertIn(b"saving to", result.stderr)

    def test_new_directory_large_output_and_two_runs_do_not_overwrite(self):
        with tempfile.TemporaryDirectory() as parent:
            directory = os.path.join(parent, "new logs")
            for _ in range(2):
                result = self.run_capture(directory, "import sys; sys.stdout.write('x' * 200000)")
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(result.stdout, b"x" * 200000)
            self.assertEqual(len(os.listdir(directory)), 2)

    def test_invalid_directory_still_starts_command_without_recording(self):
        with tempfile.TemporaryDirectory() as parent:
            invalid = os.path.join(parent, "not-a-folder")
            with open(invalid, "w") as saved:
                saved.write("keep this file")
            result = self.run_capture(invalid, "import sys; print('started'); sys.exit(9)")
            self.assertEqual(result.returncode, 9, result.stderr)
            self.assertIn(b"started", result.stdout)
            self.assertIn(b"starting command without extra recording", result.stderr)
            with open(invalid) as saved:
                self.assertEqual(saved.read(), "keep this file")

    def test_disk_write_error_does_not_stop_child_or_console_output(self):
        with tempfile.TemporaryDirectory() as directory, tempfile.TemporaryFile() as terminal:
            original = capture.write_all

            def no_space(fd, data):
                if fd == terminal.fileno():
                    return original(fd, data)
                raise OSError(errno.ENOSPC, "disk full")

            before = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
            with mock.patch.object(capture, "write_all", side_effect=no_space), \
                    mock.patch.object(capture.sys, "stdout", terminal), \
                    mock.patch.object(capture, "report") as reports:
                code = capture.capture([sys.executable, "-c", "import sys; print('still running'); sys.exit(3)"], directory, "manager")
            self.assertEqual(code, 3)
            terminal.seek(0)
            self.assertIn(b"still running", terminal.read())
            self.assertTrue(any("file write failed" in call.args[0] for call in reports.call_args_list))
            self.assertEqual(before, {sig: signal.getsignal(sig) for sig in before})

    def test_ubuntu_log_open_failure_replaces_wrapper_with_original_command(self):
        class ExecCalled(Exception):
            pass

        with tempfile.TemporaryDirectory() as parent:
            invalid = os.path.join(parent, "not-a-folder")
            with open(invalid, "w") as saved:
                saved.write("keep")
            command = ["manager.py", "__name:=manager"]
            with mock.patch.object(capture.os, "name", "posix"), \
                    mock.patch.object(capture.os, "execvpe", side_effect=ExecCalled) as execute, \
                    mock.patch.object(capture, "report"):
                with self.assertRaises(ExecCalled):
                    capture.capture(command, invalid, "manager")
            self.assertEqual(execute.call_args.args[:2], ("manager.py", command))
            self.assertEqual(execute.call_args.args[2]["PYTHONUNBUFFERED"], "1")

    def test_closed_terminal_does_not_stop_file_recording(self):
        with tempfile.TemporaryDirectory() as directory:
            with mock.patch.object(capture.sys, "stdout", io.StringIO()), mock.patch.object(capture, "report"):
                code = capture.capture([sys.executable, "-c", "print('saved without terminal')"], directory, "manager")
            self.assertEqual(code, 0)
            with open(os.path.join(directory, os.listdir(directory)[0]), "rb") as saved:
                self.assertIn(b"saved without terminal", saved.read())

    def test_missing_command_reports_failure_and_restores_signals(self):
        with tempfile.TemporaryDirectory() as directory:
            before = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
            with mock.patch.object(capture, "report"):
                code = capture.main(["--directory", directory, "--", "missing-adeye-console-test-command"])
            self.assertEqual(code, 127)
            self.assertEqual(before, {sig: signal.getsignal(sig) for sig in before})

    def test_manager_exit_is_not_hidden_by_an_inherited_open_pipe(self):
        with tempfile.TemporaryDirectory() as directory:
            child = mock.Mock()
            child.poll.return_value = 7
            child.wait.return_value = 7
            with mock.patch.object(capture.os, "name", "posix"), \
                    mock.patch.object(capture.subprocess, "Popen", return_value=child), \
                    mock.patch.object(capture.select, "select", return_value=([], [], [])), \
                    mock.patch.object(capture, "report"):
                code = capture.capture(["manager.py"], directory, "manager")
            self.assertEqual(code, 7)
            child.stdout.close.assert_called_once()

    def test_output_from_children_cannot_keep_a_finished_manager_hidden(self):
        with tempfile.TemporaryDirectory() as directory:
            child = mock.Mock()
            child.poll.return_value = 7
            child.wait.return_value = 7
            with mock.patch.object(capture.os, "name", "posix"), \
                    mock.patch.object(capture.subprocess, "Popen", return_value=child), \
                    mock.patch.object(capture.select, "select", return_value=([child.stdout], [], [])), \
                    mock.patch.object(capture.os, "read", return_value=b"still printing"), \
                    mock.patch.object(capture, "write_all"), \
                    mock.patch.object(capture.time, "time", side_effect=[100, 100.6]), \
                    mock.patch.object(capture, "report"):
                code = capture.capture(["manager.py"], directory, "manager")
            self.assertEqual(code, 7)

    @unittest.skipUnless(os.name == "posix", "Process-group signals need Ubuntu/POSIX")
    def test_roslaunch_style_group_stop_reaches_child_and_records_shutdown(self):
        import select
        for stop in (signal.SIGINT, signal.SIGTERM):
            with self.subTest(signal=stop), tempfile.TemporaryDirectory() as directory:
                code = ("import signal,sys,time\n"
                        "def stop(signum, frame):\n print('shutdown'); sys.stdout.flush(); sys.exit(0)\n"
                        "signal.signal(signal.SIGINT, stop)\n"
                        "signal.signal(signal.SIGTERM, stop)\n"
                        "print('ready'); sys.stdout.flush()\n"
                        "while True: time.sleep(0.1)\n")
                process = subprocess.Popen([sys.executable, CAPTURE, "--directory", directory, "--",
                                            sys.executable, "-c", code], stdout=subprocess.PIPE,
                                           stderr=subprocess.PIPE, start_new_session=True)
                try:
                    self.assertTrue(select.select([process.stdout], [], [], 10)[0], "Child did not start")
                    self.assertEqual(process.stdout.readline().strip(), b"ready")
                    os.killpg(process.pid, stop)
                    output, errors = process.communicate(timeout=10)
                    self.assertEqual(process.returncode, 0, errors)
                    self.assertIn(b"shutdown", output)
                    with open(os.path.join(directory, os.listdir(directory)[0]), "rb") as saved:
                        self.assertIn(b"shutdown", saved.read())
                finally:
                    if process.poll() is None:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.communicate()


if __name__ == "__main__":
    unittest.main()
