#!/usr/bin/env bash
set -eo pipefail

deploy_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$deploy_dir/environment.bash"

if ! "$RBY1_ROS_PYTHON" -c 'import sys; sys.exit(sys.version_info[:2] != (3, 14))' ||
   ! "$RBY1_NAV_ROS_PYTHON" -c 'import sys; sys.exit(sys.version_info[:2] != (3, 14))'; then
    printf '%s\n' 'The Jazzy and Nav2 environments must both use Python 3.14.' >&2
    exit 1
fi

install_package() (
    local package=$1 python=$2 install_prefix=$3 build_dir=$4
    cd -- "$RBY1_THOR_PROJECT_ROOT/ros2_ws/src/$package"
    mkdir -p -- "$build_dir"
    "$python" setup.py build --build-base "$build_dir" install \
        --prefix "$install_prefix" --single-version-externally-managed \
        --record "$build_dir/install-record.txt"
)

# The Task/Plan approach uses the bundled native global planner.
bash "$RBY1_THOR_PROJECT_ROOT/scripts/build_usv_global.sh"

interfaces_build="$RBY1_THOR_WORK_DIR/interfaces_build"
cmake -S "$RBY1_THOR_PROJECT_ROOT/ros2_ws/src/rby1_interfaces" -B "$interfaces_build" \
    -DCMAKE_INSTALL_PREFIX="$RBY1_ORCHESTRATION_PREFIX" \
    -DPython3_EXECUTABLE="$RBY1_ROS_PYTHON" -DPython_EXECUTABLE="$RBY1_ROS_PYTHON" \
    -DBUILD_TESTING=OFF
cmake --build "$interfaces_build" --parallel
cmake --install "$interfaces_build"

for package in rby1_bringup rby1_mobile_manipulation rby1_task_orchestrator \
               rby1_language rby1_semantic_memory rby1_perception; do
    install_package "$package" "$RBY1_ROS_PYTHON" "$RBY1_ORCHESTRATION_PREFIX" \
        "$RBY1_THOR_WORK_DIR/build/$package"
done

(
    source "$deploy_dir/navigation_environment.bash"
    install_package rby1_navigation "$RBY1_NAV_ROS_PYTHON" "$RBY1_NAV_INSTALL_PREFIX" \
        "$RBY1_THOR_WORK_DIR/build/rby1_navigation"
)
