"""Exercise the Autoware patch helper in separate temporary Git checkouts."""
import hashlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

REPOSITORY = Path(__file__).resolve().parents[5]
HELPER = REPOSITORY / "Helper_Scripts/autoware_pure_pursuit_fix.sh"
PATCH = REPOSITORY / "Helper_Scripts/autoware_patches/pure_pursuit_empty_path.patch"
FILES = (
    "waypoint_follower/CMakeLists.txt",
    "waypoint_follower/nodes/pure_pursuit/pure_pursuit_core.cpp",
    "waypoint_follower/test/test_pure_pursuit_path_regression.py",
    "waypoint_follower/test/src/pure_pursuit_path_regression.cpp.in",
)


def pre_fix_files(patch):
    """Keep the old hunk lines; blank gaps stand in for unchanged Autoware code."""
    result = {}
    sections = re.split(r"(?=^diff --git )", patch, flags=re.MULTILINE)
    for section in sections:
        if not section.startswith("diff --git ") or "\nnew file mode " in section:
            continue
        name = re.search(r"^--- a/(.+)$", section, re.MULTILINE).group(1)
        lines, inside = [], False
        for line in section.splitlines(keepends=True):
            match = re.match(r"@@ -(\d+)(?:,\d+)? \+\d+(?:,\d+)? @@", line)
            if match:
                lines.extend(["\n"] * (int(match.group(1)) - 1 - len(lines)))
                inside = True
            elif inside and line[:1] in (" ", "-"):
                lines.append(line[1:])
        result[name] = "".join(lines)
    return result


class AutowarePurePursuitPatchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bash = next((name for name in (shutil.which("bash"), "C:/Program Files/Git/bin/bash.exe",
                                          "C:/msys64/usr/bin/bash.exe")
                         if name and os.path.isfile(name)), None)
        if not cls.bash or not shutil.which("git"):
            raise unittest.SkipTest("Bash and Git are required for the patch-helper checks")
        cls.patch_text = PATCH.read_text(encoding="utf-8")
        cls.before_files = pre_fix_files(cls.patch_text)

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="adeye patch tests ")
        self.addCleanup(self.temporary.cleanup)
        self.project = Path(self.temporary.name) / "project with spaces"
        self.project.mkdir()
        self.helper = self.project / "Helper_Scripts/autoware_pure_pursuit_fix.sh"
        self.helper.parent.mkdir()
        shutil.copyfile(str(HELPER), str(self.helper))
        bundled = self.helper.parent / "autoware_patches/pure_pursuit_empty_path.patch"
        bundled.parent.mkdir()
        shutil.copyfile(str(PATCH), str(bundled))
        self.common = self.project / "autoware.ai/src/autoware/common"
        self.common.mkdir(parents=True)
        self.git("init", "-q")
        self.git("config", "user.name", "Patch test")
        self.git("config", "user.email", "patch-test@example.invalid")
        self.git("config", "core.autocrlf", "false")
        self.git("config", "core.hooksPath", str(self.project / "no-hooks"))
        for name, content in self.before_files.items():
            self.write(name, content)
        self.write("unrelated.txt", "Original unrelated content\n")
        self.git("add", ".")
        self.git("commit", "-qm", "Temporary original source")

    def write(self, name, content):
        target = self.common / name
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open("w", encoding="utf-8", newline="\n") as source:
            source.write(content)

    def git(self, *args, **kwargs):
        result = subprocess.run(["git", "-C", str(self.common)] + list(args),
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                input=kwargs.get("input"), timeout=15)
        self.assertEqual(result.returncode, 0, result.stderr.decode("utf-8", "replace"))
        return result.stdout

    def run_helper(self, action=None, *args, expected=0, script=None):
        command = [self.bash, str(script or self.helper)]
        if action is not None:
            command.append(action)
        command.extend(str(arg) for arg in args)
        result = subprocess.run(command, cwd=self.temporary.name, stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, timeout=15)
        output = (result.stdout + result.stderr).decode("utf-8", "replace")
        self.assertEqual(result.returncode, expected, output)
        return output

    def snapshot(self):
        return {file.relative_to(self.common).as_posix(): hashlib.sha256(file.read_bytes()).hexdigest()
                for file in self.common.rglob("*") if file.is_file() and ".git" not in file.relative_to(self.common).parts}

    def index(self):
        return self.git("ls-files", "--stage", "-z")

    def test_patch_contains_only_the_committed_four_file_fix(self):
        names = re.findall(r"^diff --git a/(.+) b/.*$", self.patch_text, re.MULTILINE)
        self.assertEqual(set(names), set(FILES))
        self.assertEqual(len(names), 4)
        self.assertEqual(set(self.before_files), set(FILES[:2]))
        self.assertNotIn("waypoint_follower/nodes/twist_gate/twist_gate.cpp", names)
        self.assertIn("+    find_program(PURE_PURSUIT_TEST_PYTHON NAMES python3)", self.patch_text)
        self.assertIn("+    if (can_get_curvature)", self.patch_text)

    def test_syntax_help_and_bad_arguments_do_not_edit_sources(self):
        result = subprocess.run([self.bash, "-n", str(self.helper)], stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, timeout=15)
        self.assertEqual(result.returncode, 0, result.stderr)
        before = self.snapshot()
        self.assertIn("No commit, pull, build or launch", self.run_helper("--help"))
        self.run_helper("unknown", expected=2)
        self.run_helper("check", self.common, "extra", expected=2)
        self.assertEqual(before, self.snapshot())

    def test_check_default_is_read_only_and_finds_target_from_script_location(self):
        before, index = self.snapshot(), self.index()
        self.assertIn("State: READY", self.run_helper())
        self.assertEqual(before, self.snapshot())
        self.assertEqual(index, self.index())

    def test_apply_and_undo_restore_exact_source_and_leave_index_and_head_unchanged(self):
        before, index, head = self.snapshot(), self.index(), self.git("rev-parse", "HEAD")
        self.assertIn("Applied the source fix", self.run_helper("apply"))
        for name in FILES:
            self.assertTrue((self.common / name).is_file(), name)
        source = (self.common / FILES[1]).read_text(encoding="utf-8")
        self.assertIn("if (can_get_curvature)", source)
        self.assertIn("if (waypoints.size() < 2)", source)
        self.assertIn("!std::isfinite(a)", source)
        self.assertIn("State: APPLIED", self.run_helper("check"))
        self.assertEqual(index, self.index())
        self.assertEqual(head, self.git("rev-parse", "HEAD"))
        self.assertIn("Undid the source fix", self.run_helper("undo"))
        self.assertEqual(before, self.snapshot())
        self.assertEqual(index, self.index())
        self.assertEqual(head, self.git("rev-parse", "HEAD"))

    def test_repeated_apply_and_undo_leave_source_unchanged(self):
        self.run_helper("apply")
        after = self.snapshot()
        self.assertIn("Already applied", self.run_helper("apply"))
        self.assertEqual(after, self.snapshot())
        self.run_helper("undo")
        before = self.snapshot()
        self.assertIn("Not applied", self.run_helper("undo"))
        self.assertEqual(before, self.snapshot())

    def test_preserves_other_staged_unstaged_and_untracked_changes(self):
        self.write("unrelated.txt", "Staged unrelated content\n")
        self.git("add", "unrelated.txt")
        self.write("unrelated.txt", "Working unrelated content\n")
        self.write("other untracked file.txt", "Keep this too\n")
        before, index = self.snapshot(), self.index()
        self.run_helper("apply")
        self.assertEqual(index, self.index())
        self.assertEqual((self.common / "unrelated.txt").read_text(), "Working unrelated content\n")
        self.run_helper("undo")
        self.assertEqual(before, self.snapshot())
        self.assertEqual(index, self.index())

    def test_keeps_other_edits_to_a_touched_file_outside_the_patch_hunks(self):
        original = (self.common / FILES[0]).read_text(encoding="utf-8")
        self.write(FILES[0], "# A separate local edit\n" + original)
        before = self.snapshot()
        self.run_helper("apply")
        self.assertTrue((self.common / FILES[0]).read_text().startswith("# A separate local edit\n"))
        self.run_helper("undo")
        self.assertEqual(before, self.snapshot())

    def test_modified_hunk_blocks_apply_and_undo_without_partial_edits(self):
        source = (self.common / FILES[1]).read_text(encoding="utf-8")
        self.write(FILES[1], source.replace("pub11_.publish", "other_publisher.publish"))
        before = self.snapshot()
        for action in ("check", "apply", "undo"):
            self.assertIn("State: DIFFERENT", self.run_helper(action, expected=2))
            self.assertEqual(before, self.snapshot())

    def test_existing_new_test_file_is_not_overwritten(self):
        self.write(FILES[2], "A different test file\n")
        before = self.snapshot()
        self.run_helper("apply", expected=2)
        self.assertEqual(before, self.snapshot())

    def test_partial_or_edited_fix_is_left_alone(self):
        for name in FILES[2:]:
            self.run_helper("apply")
            original = (self.common / name).read_text(encoding="utf-8")
            self.write(name, original + "\nA separate local edit\n")
            self.assertNotEqual((self.common / name).read_text(encoding="utf-8"), original)
            before = self.snapshot()
            for action in ("check", "apply", "undo"):
                self.run_helper(action, expected=2)
                self.assertEqual(before, self.snapshot())
            self.write(name, original)
            self.run_helper("undo")

    def test_an_explicit_common_folder_with_spaces_is_supported(self):
        custom = self.project / "another common checkout"
        self.common.rename(custom)
        self.common = custom
        self.assertIn("State: READY", self.run_helper("check", custom))
        self.run_helper("apply", custom)
        self.run_helper("undo", custom)

    def test_parent_repository_cannot_be_mistaken_for_nested_common(self):
        (self.common / ".git").rename(self.project / "saved-common-git")
        result = subprocess.run(["git", "init", "-q", str(self.project)], stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, timeout=15)
        self.assertEqual(result.returncode, 0, result.stderr)
        before = self.snapshot()
        self.assertIn("root of the common Git checkout", self.run_helper("apply", expected=2))
        self.assertEqual(before, self.snapshot())

    def test_missing_target_patch_or_expected_source_is_reported(self):
        self.run_helper("check", self.project / "missing checkout", expected=2)
        (self.common / FILES[1]).unlink()
        self.assertIn("expected waypoint_follower", self.run_helper("check", expected=2))
        (self.helper.parent / "autoware_patches/pure_pursuit_empty_path.patch").unlink()
        self.assertIn("Patch file is missing", self.run_helper("apply", expected=2))

    def test_unresolved_merge_in_a_patch_file_is_not_changed(self):
        name = FILES[0]
        blob = self.git("rev-parse", "HEAD:" + name).decode().strip()
        entries = "0 " + "0" * 40 + "\t" + name + "\n"
        entries += "".join("100644 %s %d\t%s\n" % (blob, stage, name) for stage in (1, 2, 3))
        self.git("update-index", "--index-info", input=entries.encode("utf-8"))
        before, index = self.snapshot(), self.index()
        self.assertIn("unresolved Git merge", self.run_helper("apply", expected=2))
        self.assertEqual(before, self.snapshot())
        self.assertEqual(index, self.index())

    def test_patch_and_helper_have_linux_line_endings(self):
        for source in (PATCH, HELPER):
            data = source.read_bytes()
            self.assertNotIn(b"\r", data)
            self.assertFalse(data.startswith(b"\xef\xbb\xbf"))
        attributes = subprocess.check_output(["git", "-C", str(REPOSITORY), "check-attr", "eol", "--",
                                              "new.patch", "new.sh"], timeout=15).decode()
        self.assertIn("new.patch: eol: lf", attributes)
        self.assertIn("new.sh: eol: lf", attributes)


if __name__ == "__main__":
    unittest.main()
