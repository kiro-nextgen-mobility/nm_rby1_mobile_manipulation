#!/usr/bin/env bash
# Source this file for the operational python -m tools.* commands.
RBY1_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export RBY1_PYTHON="${RBY1_PYTHON:-${RBY1_DIR}/.venv_ros/bin/python}"
export RBY1_RUNTIME_DIR="${RBY1_RUNTIME_DIR:-${RBY1_DIR}/runtime}"
export PYTHONPATH="${RBY1_DIR}:${RBY1_DIR}/ros2_ws/src/rby1_mobile_manipulation:${RBY1_DIR}/ros2_ws/src/rby1_sim_bridge:${RBY1_DIR}/ros2_ws/src/rby1_bringup${PYTHONPATH:+:${PYTHONPATH}}"
