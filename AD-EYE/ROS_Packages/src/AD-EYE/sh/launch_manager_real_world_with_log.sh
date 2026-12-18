#!/usr/bin/env bash

set -uo pipefail

readonly SCRIPT_DIRECTORY="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if ! command -v roslaunch >/dev/null 2>&1; then
    echo "Error: roslaunch is not available. Source the ROS workspace first." >&2
    exit 1
fi

# This captures the whole launch session, so skip the separate manager-only copy.
exec python "${SCRIPT_DIRECTORY}/capture_console.py" --prefix manager_real_world_configured -- \
    roslaunch adeye manager_real_world_configured.launch record_manager_console:=false "$@"
