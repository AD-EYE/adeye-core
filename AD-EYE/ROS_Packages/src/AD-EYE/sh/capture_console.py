#!/usr/bin/env python
"""Copy a command's stdout/stderr to the terminal and a dated file (Python 2/3)."""
from __future__ import print_function

import argparse
import errno
import os
import re
import select
import signal
import subprocess
import sys
import time


def write_all(fd, data):
    while data:
        try:
            count = os.write(fd, data)
        except OSError as error:
            if error.errno == errno.EINTR:
                continue
            raise
        if count <= 0:
            raise IOError("No data written")
        data = data[count:]


def report(text):
    try:
        sys.stderr.write("Console recording: %s\n" % text)
        sys.stderr.flush()
    except (IOError, OSError):
        pass


def capture(command, directory, prefix):
    env = dict(os.environ, PYTHONUNBUFFERED="1")
    fd = None
    try:
        directory = os.path.abspath(os.path.expanduser(directory or "~/adeye-test-logs"))
        if not os.path.isdir(directory):
            try:
                os.makedirs(directory)
            except OSError as error:
                if error.errno != errno.EEXIST or not os.path.isdir(directory):
                    raise
        name = "%s_%s_%s.log" % (prefix, time.strftime("%Y%m%d_%H%M%S"), os.getpid())
        path = os.path.join(directory, name)
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | getattr(os, "O_BINARY", 0), 0o600)
    except (IOError, OSError) as error:
        report("cannot open log (%s); starting command without extra recording" % error)
        if os.name == "posix":
            os.execvpe(command[0], command, env)
        return subprocess.call(command, env=env)

    report("saving to " + path)
    # Stay in roslaunch's process group. Its stop signals reach the command too;
    # keep this reader alive long enough to save the command's final output.
    previous_signals = {}
    for signum in (signal.SIGINT, signal.SIGTERM):
        previous_signals[signum] = signal.signal(signum, lambda unused_signum, unused_frame: None)
    child = None
    try:
        child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)
        mirror = True
        finished_at = None
        while True:
            if os.name == "posix":
                # A child process may inherit the pipe. Do not let it hide the
                # manager's exit; drain the last output and finish this recorder.
                if child.poll() is not None:
                    if finished_at is None:
                        finished_at = time.time()
                    elif time.time() - finished_at >= 0.5:
                        break
                try:
                    ready = select.select([child.stdout], [], [], 0.1)[0]
                except (select.error, OSError) as error:
                    if error.args[0] == errno.EINTR:
                        continue
                    raise
                if not ready:
                    if finished_at is not None:
                        break
                    continue
            try:
                data = os.read(child.stdout.fileno(), 65536)
            except OSError as error:
                if error.errno == errno.EINTR:
                    continue
                raise
            if not data:
                break
            if fd is not None:
                try:
                    write_all(fd, data)
                except (IOError, OSError) as error:
                    report("file write failed (%s); continuing without file recording" % error)
                    os.close(fd)
                    fd = None
            if mirror:
                try:
                    write_all(sys.stdout.fileno(), data)
                except (IOError, OSError):
                    mirror = False
        code = child.wait()
        return code if code >= 0 else 128 - code
    finally:
        if child is not None:
            child.stdout.close()
        if fd is not None:
            os.close(fd)
        for signum, handler in previous_signals.items():
            signal.signal(signum, handler)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", default=os.environ.get("ADEYE_TEST_LOG_DIR", "~/adeye-test-logs"))
    parser.add_argument("--prefix", default="manager")
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if not command:
        parser.error("a command is required after --")
    if not re.match(r"^[A-Za-z0-9_-]+$", args.prefix):
        parser.error("prefix must contain only letters, numbers, underscores or hyphens")
    try:
        return capture(command, args.directory, args.prefix)
    except OSError as error:
        report("could not run command: %s" % error)
        return 127


if __name__ == "__main__":
    sys.exit(main())
