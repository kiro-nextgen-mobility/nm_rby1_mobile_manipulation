#!/usr/bin/env bash
# Native MoveIt PlanningSceneMonitor; no motion planning or execution.
set -eo pipefail
source /opt/ros/humble/setup.bash
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"
cd "${RBY1_DIR}"
export ROS_DOMAIN_ID=143 CYCLONEDDS_URI=''
exec runtime/moveit_model_audit_build/isaac_scene_monitor runtime/moveit_model/robot.urdf runtime/moveit_model/robot.srdf
