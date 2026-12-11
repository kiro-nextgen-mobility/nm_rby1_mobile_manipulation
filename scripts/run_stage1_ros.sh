#!/usr/bin/env bash
set -eo pipefail
RBY1_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RBY1_ROS_PYTHON="${RBY1_ROS_PYTHON:-${RBY1_DIR}/.venv_ros/bin/python}"
if [[ ! -x "${RBY1_ROS_PYTHON}" ]]; then
    echo 'Run scripts/setup_ros_python.sh first.' >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
source "${RBY1_DIR}/ros2_ws/install/setup.bash"
export RBY1_RUNTIME_DIR="${RBY1_RUNTIME_DIR:-${RBY1_DIR}/runtime}"
exec ros2 launch rby1_mobile_manipulation stage1.launch.py python_executable:="${RBY1_ROS_PYTHON}" "$@"
