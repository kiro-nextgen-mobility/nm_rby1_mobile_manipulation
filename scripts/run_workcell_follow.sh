#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"
cd "${RBY1_DIR}"
export ROS_DOMAIN_ID=143 CYCLONEDDS_URI=''
exec "${RBY1_PYTHON}" -m tools.realtime_workcell_follow
