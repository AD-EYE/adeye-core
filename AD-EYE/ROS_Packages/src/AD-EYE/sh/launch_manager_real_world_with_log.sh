#!/usr/bin/env bash

set -uo pipefail

readonly LOG_DIRECTORY="${ADEYE_TEST_LOG_DIR:-${HOME}/adeye-test-logs}"
readonly TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
readonly LOG_PATH="${LOG_DIRECTORY}/manager_real_world_${TIMESTAMP}.log"

if ! command -v roslaunch >/dev/null 2>&1; then
    echo "Error: roslaunch is not available. Source the ROS workspace first." >&2
    exit 1
fi

if ! mkdir -p "${LOG_DIRECTORY}"; then
    echo "Error: could not create log directory: ${LOG_DIRECTORY}" >&2
    exit 1
fi

echo "Starting manager_real_world.launch"
echo "Console output will also be saved to:"
echo "  ${LOG_PATH}"

roslaunch adeye manager_real_world.launch "$@" 2>&1 | tee "${LOG_PATH}"
readonly ROSLAUNCH_STATUS="${PIPESTATUS[0]}"

echo "Manager console log saved to: ${LOG_PATH}"
exit "${ROSLAUNCH_STATUS}"
