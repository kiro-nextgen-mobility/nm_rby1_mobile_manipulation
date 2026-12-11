#!/usr/bin/env bash
set -eo pipefail

if [[ $# -lt 1 || $# -gt 2 || $1 != /* || ( $# -eq 2 && $2 != --enable-motion ) ]]; then
    printf '%s\n' 'Usage: bash deploy/thor/run.bash /absolute/path/to/run [--enable-motion]' >&2
    exit 2
fi
runtime_dir=$1
enable_motion=false
if [[ $# -eq 2 ]]; then
    enable_motion=true
fi

deploy_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$deploy_dir/environment.bash"

if [[ ${RBY1_SDK_PYTHON:-} != /* || ! -x ${RBY1_SDK_PYTHON:-} ]] ||
   ! "$RBY1_SDK_PYTHON" -c 'import sys; sys.exit(sys.version_info[:2] != (3, 12))'; then
    printf '%s\n' 'Set RBY1_SDK_PYTHON to the installed RBY1 SDK Python 3.12.' >&2
    exit 1
fi
if [[ -z ${RBY1_THOR_INTERFACE:-} || -z ${RBY1_THOR_DDS_PEER:-} ||
      -z ${RBY1_SDK_ADDRESS:-} || ${RBY1_THOR_DDS_PROFILE:-} != /* ||
      ! -f ${RBY1_THOR_DDS_PROFILE:-} ]]; then
    printf '%s\n' 'Set the wired interface, DDS peer/profile, and scoped SDK address in the Thor config.' >&2
    exit 1
fi
if [[ ! -f $RBY1_ORCHESTRATION_PREFIX/share/rby1_task_orchestrator/package.xml ||
      ! -f $RBY1_NAV_INSTALL_PREFIX/share/rby1_navigation/package.xml ||
      ! -x $RBY1_THOR_PROJECT_ROOT/runtime/usv_global/build/rby1_global ]]; then
    printf '%s\n' 'Run deploy/thor/build.bash before launching the pipeline.' >&2
    exit 1
fi
if [[ $enable_motion == true &&
      ( ${RBY1_COLLISION_GEOMETRY_JSON:-} != /* || ! -f ${RBY1_COLLISION_GEOMETRY_JSON:-} ||
        ! ${RBY1_COLLISION_GEOMETRY_SHA256:-} =~ ^[0-9a-f]{64}$ ) ]]; then
    printf '%s\n' 'Set the exported collision geometry file and its recorded SHA-256 for motion.' >&2
    exit 1
fi

exec "$RBY1_THOR_ROS_PREFIX/bin/ros2" launch rby1_task_orchestrator pipeline.launch.py \
    "runtime_dir:=$runtime_dir" "project_root:=$RBY1_THOR_PROJECT_ROOT" \
    "sdk_python:=$RBY1_SDK_PYTHON" "enable_motion:=$enable_motion" \
    "ollama_url:=${RBY1_OLLAMA_URL:-http://127.0.0.1:11434/api/chat}"
