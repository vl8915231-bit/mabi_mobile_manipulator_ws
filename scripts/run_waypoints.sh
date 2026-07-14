#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASE_WS="${BASE_OCS2_WS:-/home/fang/ocs2_ws}"

set +u
source /opt/ros/humble/setup.bash
source "${BASE_WS}/install/setup.bash"
source "${WS_DIR}/install/setup.bash"
set -u

export CMAKE_PREFIX_PATH="/opt/openrobots:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="/opt/openrobots/lib:${LD_LIBRARY_PATH:-}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-${WS_DIR}/log/ros}"
mkdir -p "${ROS_LOG_DIR}"

ros2 launch ocs2_mobile_manipulator_ros manipulator_mabi_mobile_waypoints.launch.py "$@"
