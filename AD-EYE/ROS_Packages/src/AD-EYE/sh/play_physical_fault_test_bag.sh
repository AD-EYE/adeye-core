#!/usr/bin/env bash

set -euo pipefail

readonly DEFAULT_BAG_PATH="/media/adeye/Ubuntu/rosbags/with phy topics/recording1732891409.5.bag"
readonly BAG_PATH="${1:-${DEFAULT_BAG_PATH}}"

if ! command -v rosbag >/dev/null 2>&1; then
    echo "Error: rosbag is not available. Source the ROS workspace first." >&2
    exit 1
fi

if [[ ! -f "${BAG_PATH}" ]]; then
    echo "Error: bag file not found: ${BAG_PATH}" >&2
    echo "Usage: $0 [path/to/recording.bag]" >&2
    exit 1
fi

echo "Playing physical fault-test command streams from:"
echo "  ${BAG_PATH}"
echo "Routing:"
echo "  /steering_requested_phy     -> /replay/steering_requested_phy"
echo "  /acceleration_requested_phy -> /replay/acceleration_requested_phy"

exec rosbag play "${BAG_PATH}" \
    --topics \
    /steering_requested_phy \
    /acceleration_requested_phy \
    /steering_requested_phy:=/replay/steering_requested_phy \
    /acceleration_requested_phy:=/replay/acceleration_requested_phy
