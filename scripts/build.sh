#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASE_WS="${BASE_OCS2_WS:-/home/fang/ocs2_ws}"

set +u
source /opt/ros/humble/setup.bash
set -u
if [ ! -f "${BASE_WS}/install/setup.bash" ]; then
  echo "Base OCS2 install space not found: ${BASE_WS}/install/setup.bash" >&2
  echo "Set BASE_OCS2_WS=/path/to/ocs2_ws if your base workspace is elsewhere." >&2
  exit 1
fi
set +u
source "${BASE_WS}/install/setup.bash"
set -u

export CMAKE_PREFIX_PATH="/opt/openrobots:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="/opt/openrobots/lib:${LD_LIBRARY_PATH:-}"

cd "${WS_DIR}"
colcon build --symlink-install --packages-up-to ocs2_mobile_manipulator_ros --event-handlers console_direct+
