#!/usr/bin/env bash
# Isolated pre-contact Stage 2 controller; preserve experimental working files.
set -eo pipefail
RBY1_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RBY1_BASELINE_DIR="${RBY1_DIR}/runtime/stage2_baseline_9131c09"
if [[ ! -d "${RBY1_BASELINE_DIR}/ros2_ws/src/rby1_mobile_manipulation" ]]; then
    mkdir -p "${RBY1_BASELINE_DIR}"
    git -C "${RBY1_DIR}" archive 9131c09 ros2_ws/src/rby1_mobile_manipulation | tar -x -C "${RBY1_BASELINE_DIR}"
fi
source /opt/ros/humble/setup.bash
source "${RBY1_DIR}/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=143 CYCLONEDDS_URI=''
export RBY1_RUNTIME_DIR="${RBY1_DIR}/runtime"
export PYTHONPATH="${RBY1_BASELINE_DIR}/ros2_ws/src/rby1_mobile_manipulation:${RBY1_DIR}:${PYTHONPATH:-}"
exec "${RBY1_DIR}/.venv_ros/bin/python" -c 'import os; from rby1_mobile_manipulation import runtime; runtime.PoseController = __import__("tools.fast_pregrasp",fromlist=["FastPregraspController"]).FastPregraspController if os.environ.get("RBY1_STAGE2_FAST_TRACKING")=="1" else runtime.PoseController; from rby1_mobile_manipulation.ros_node import main; main()' --ros-args \
 -p config_dir:="${RBY1_BASELINE_DIR}/ros2_ws/src/rby1_mobile_manipulation/config" \
 -p runtime_dir:="${RBY1_RUNTIME_DIR}" -p simulator_container:=rby1-research-isaac61 \
 -p goal_source:=ros -p orientation_control:=true -p adaptive_grasp:=false \
 -p resume_reference:=false -p fixed_base:=true -p torso_z:=true -p torso_yaw:=true "$@"
