#!/usr/bin/env bash
set -eo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"
source /opt/ros/humble/setup.bash
source "${RBY1_DIR}/ros2_ws/install/setup.bash"
cd "${RBY1_DIR}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-143}"
export CYCLONEDDS_URI=''
exec "${RBY1_PYTHON}" -m tools.mobile_contact_pick "$@"
