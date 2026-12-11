#!/usr/bin/env bash
set -euo pipefail
RBY1_PROJECT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
RBY1_USV_SOURCE="${RBY1_USV_SOURCE:-$RBY1_PROJECT_DIR/integrations/usv_global_planner/upstream}"
cmake -S "$RBY1_PROJECT_DIR/integrations/usv_global_planner" -B "$RBY1_PROJECT_DIR/runtime/usv_global/build" -DUSV_PLANNER_SOURCE="$RBY1_USV_SOURCE"
cmake --build "$RBY1_PROJECT_DIR/runtime/usv_global/build" -j4
