#!/usr/bin/env bash
set -eo pipefail
RBY1_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
cd "${RBY1_DIR}/ros2_ws"
/usr/bin/python3 -m colcon build --symlink-install --packages-select rby1_mobile_manipulation "$@"
