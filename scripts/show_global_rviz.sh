#!/usr/bin/env bash
set -euo pipefail
RBY1_VIEW_DIR="$(cd "$(dirname "$0")/.." && pwd)"
set +u
source /opt/ros/humble/setup.bash
set -u
source "$RBY1_VIEW_DIR/scripts/env.sh"
cd "$RBY1_VIEW_DIR"
"$RBY1_PYTHON" -m tools.global_path_rviz &
RBY1_BRIDGE_PID=$!
trap 'kill -INT "$RBY1_BRIDGE_PID" 2>/dev/null || true' EXIT INT TERM
rviz2 -d "$RBY1_VIEW_DIR/assets/rviz/global_path.rviz"
