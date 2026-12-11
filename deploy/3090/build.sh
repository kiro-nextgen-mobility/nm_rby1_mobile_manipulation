#!/usr/bin/env bash
set -eo pipefail

rby1_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
rby1_humble_setup="${RBY1_HUMBLE_SETUP:-/opt/ros/humble/setup.bash}"
rby1_ros_python="$(realpath -ms -- "${RBY1_3090_ROS_PYTHON:-/usr/bin/python3}")"
rby1_build_root="$(realpath -m -- "${RBY1_3090_BUILD_ROOT:-$rby1_root/runtime/deploy_3090}")"

if [[ ! -r "$rby1_humble_setup" ]]; then
    printf 'ROS 2 Humble setup file is missing: %s\n' "$rby1_humble_setup" >&2
    exit 1
fi

if [[ ! -x "$rby1_ros_python" ]]; then
    printf 'ROS 2 Humble Python executable is missing: %s\n' "$rby1_ros_python" >&2
    exit 1
fi

source "$rby1_humble_setup"
# Keep Humble's ROSIDL generators on the distribution's Python.
colcon --log-base "$rby1_build_root/log" build \
    --base-paths "$rby1_root/ros2_ws/src" \
    --packages-select rby1_interfaces rby1_sim_bridge rby1_bringup \
    --build-base "$rby1_build_root/build" \
    --install-base "$rby1_build_root/install" "$@" \
    --cmake-args "-DPython3_EXECUTABLE:FILEPATH=$rby1_ros_python" \
                 "-DPYTHON_EXECUTABLE:FILEPATH=$rby1_ros_python"
