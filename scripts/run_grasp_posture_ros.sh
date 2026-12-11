#!/usr/bin/env bash
set -eo pipefail
RBY1_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "${RBY1_DIR}/scripts/run_stage1_ros.sh" adaptive_grasp:=true resume_reference:=false "$@"
