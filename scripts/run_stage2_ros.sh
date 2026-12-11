#!/usr/bin/env bash
set -eo pipefail
RBY1_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RBY1_ROS_PYTHON="${RBY1_ROS_PYTHON:-${RBY1_DIR}/.venv_ros/bin/python}"
source /opt/ros/humble/setup.bash
source "${RBY1_DIR}/ros2_ws/install/setup.bash"
export RBY1_RUNTIME_DIR="${RBY1_RUNTIME_DIR:-${RBY1_DIR}/runtime}"
exec ros2 launch rby1_mobile_manipulation stage2.launch.py python_executable:="${RBY1_ROS_PYTHON}" "$@"
