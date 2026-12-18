"""Check Git's Ubuntu executable flags without relying on Windows permissions."""
import os
import shutil
import subprocess
import tempfile
import unittest


PACKAGE = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


class GitScriptPermissionsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not shutil.which("git"):
            raise unittest.SkipTest("Git is not installed")
        result = subprocess.run(["git", "rev-parse", "--show-toplevel"], cwd=PACKAGE,
                                capture_output=True, text=True, timeout=15)
        if result.returncode:
            raise unittest.SkipTest("Source copy has no Git metadata")
        cls.root = result.stdout.strip()
        entries = subprocess.check_output(["git", "ls-files", "--stage", "-z"], cwd=cls.root, timeout=15)
        cls.entries = {}
        for entry in entries.split(b"\0"):
            if not entry:
                continue
            metadata, path = entry.split(b"\t", 1)
            mode, blob, stage = metadata.split()
            if stage == b"0":
                cls.entries[path.decode("utf-8")] = (mode.decode("ascii"), blob.decode("ascii"))

    def test_project_script_entrypoints_are_executable_in_git(self):
        checked = 0
        for path, (mode, unused_blob) in self.entries.items():
            if not path.startswith(("AD-EYE/ROS_Packages/src/AD-EYE/", "Helper_Scripts/")):
                continue
            if not path.endswith((".py", ".sh", ".bash")):
                continue
            full = os.path.join(self.root, path)
            if not os.path.isfile(full):
                continue
            with open(full, "rb") as source:
                header = source.readline()
            if header.startswith(b"#!"):
                checked += 1
                self.assertEqual(mode, "100755", 'Missing executable flag: git add --chmod=+x "%s"' % path)
        self.assertGreater(checked, 20)

    def test_ubuntu_line_endings_are_set_for_scripts_and_launch_files(self):
        paths = ["new_node.py", "new_script.sh", "new_script.bash", "new.launch"]
        output = subprocess.check_output(["git", "check-attr", "-z", "eol", "--"] + paths,
                                         cwd=self.root, timeout=15).split(b"\0")
        for index in range(0, len(output) - 1, 3):
            self.assertEqual(output[index + 1:index + 3], [b"eol", b"lf"])

    def test_restore_helper_handles_spaced_names_and_does_not_change_libraries(self):
        bash = next((path for path in [shutil.which("bash"), "C:/Program Files/Git/bin/bash.exe",
                                     "C:/msys64/usr/bin/bash.exe"] if path and os.path.isfile(path)), None)
        if not bash:
            self.skipTest("No Bash; run this helper test on Ubuntu")
        original = os.path.join(self.root, "Helper_Scripts", "restore_executable_permissions.sh")
        with tempfile.TemporaryDirectory(prefix="adeye permissions ") as parent:
            root = os.path.join(parent, "repository")
            helper_dir = os.path.join(root, "Helper_Scripts")
            os.makedirs(helper_dir)
            helper = os.path.join(helper_dir, "restore_executable_permissions.sh")
            shutil.copyfile(original, helper)
            scripts = ["run with spaces.sh", "library.py"]
            for name in scripts:
                with open(os.path.join(root, name), "w", newline="\n") as source:
                    source.write("#!/usr/bin/env python\n")
            subprocess.run(["git", "init", "-q", root], check=True, capture_output=True, timeout=15)
            subprocess.run(["git", "add", "--"] + scripts, cwd=root, check=True, capture_output=True, timeout=15)
            subprocess.run(["git", "update-index", "--chmod=+x", "--", scripts[0]], cwd=root,
                           check=True, capture_output=True, timeout=15)
            subprocess.run(["git", "update-index", "--chmod=-x", "--", scripts[1]], cwd=root,
                           check=True, capture_output=True, timeout=15)
            calls = os.path.join(parent, "chmod-calls.bin")
            env = dict(os.environ, PERMISSION_TEST_CALLS=calls.replace("\\", "/"))
            # Record chmod requests without depending on the host filesystem's Unix support.
            command = 'chmod() { printf "%s\\0" "$@" >> "$PERMISSION_TEST_CALLS"; }; source "$1"'
            result = subprocess.run([bash, "-c", command, "permission-test", helper.replace("\\", "/")],
                                    cwd=parent, env=env, capture_output=True, text=True, timeout=15)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            with open(calls, "rb") as saved:
                arguments = saved.read().split(b"\0")
            self.assertEqual(arguments[0], b"+x")
            self.assertTrue(arguments[1].endswith(b"/run with spaces.sh"), arguments)
            self.assertEqual(arguments[2:], [b""])
            self.assertIn("1 file(s)", result.stdout)


if __name__ == "__main__":
    unittest.main()
