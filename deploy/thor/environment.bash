# Source from Bash. The SDK backend also sources this file for ROS subprocesses.
rby1_thor_environment() {
    local deploy_dir root mode prefix install_prefix python_site
    deploy_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd) || return
    root=$(cd -- "$deploy_dir/../.." && pwd) || return
    mode=${1:-ros}

    if [[ ${RBY1_THOR_CONFIG:-} != /* || ! -f ${RBY1_THOR_CONFIG:-} ]]; then
        printf '%s\n' 'Set RBY1_THOR_CONFIG to the absolute path of your Thor config.' >&2
        return 1
    fi
    source "$RBY1_THOR_CONFIG" || return

    RBY1_THOR_WORK_DIR=${RBY1_THOR_WORK_DIR:-"$root/runtime/thor_deploy"}
    if [[ $RBY1_THOR_WORK_DIR != /* ]]; then
        printf '%s\n' 'RBY1_THOR_WORK_DIR must be an absolute path.' >&2
        return 1
    fi
    for prefix in "${RBY1_THOR_ROS_PREFIX:-}" "${RBY1_THOR_NAV_PREFIX:-}"; do
        if [[ $prefix != /* || ! -f $prefix/setup.bash || ! -x $prefix/bin/python ]]; then
            printf '%s\n' 'Set absolute paths to the installed Jazzy and Nav2 Pixi environments.' >&2
            return 1
        fi
    done

    export RBY1_THOR_CONFIG RBY1_THOR_WORK_DIR RBY1_THOR_ROS_PREFIX RBY1_THOR_NAV_PREFIX
    export RBY1_THOR_PROJECT_ROOT="$root"
    export RBY1_ORCHESTRATION_PREFIX="$RBY1_THOR_WORK_DIR/orchestration_install"
    export RBY1_NAV_INSTALL_PREFIX="$RBY1_THOR_WORK_DIR/navigation_install"
    export RBY1_ROS_PYTHON="$RBY1_THOR_ROS_PREFIX/bin/python"
    export RBY1_NAV_ROS_PYTHON="$RBY1_THOR_NAV_PREFIX/bin/python"
    export RBY1_ROS_ENV_FILE="$deploy_dir/environment.bash"
    export RBY1_NAV_ENV_FILE="$deploy_dir/navigation_environment.bash"

    if [[ $mode == navigation ]]; then
        prefix=$RBY1_THOR_NAV_PREFIX
        install_prefix=$RBY1_NAV_INSTALL_PREFIX
    else
        prefix=$RBY1_THOR_ROS_PREFIX
        install_prefix=$RBY1_ORCHESTRATION_PREFIX
    fi
    source "$prefix/setup.bash" || return
    python_site=lib/python3.14/site-packages
    export PATH="$prefix/bin${PATH:+:$PATH}"
    if [[ $mode == navigation ]]; then
        export AMENT_PREFIX_PATH="$install_prefix:$RBY1_ORCHESTRATION_PREFIX${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
        export PYTHONPATH="$install_prefix/$python_site:$RBY1_ORCHESTRATION_PREFIX/$python_site:$root"
        export LD_LIBRARY_PATH="$install_prefix/lib:$prefix/lib:$RBY1_ORCHESTRATION_PREFIX/lib"
    else
        export AMENT_PREFIX_PATH="$install_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
        export PYTHONPATH="$install_prefix/$python_site${RBY1_PERCEPTION_DEPS:+:$RBY1_PERCEPTION_DEPS}:$root"
        export LD_LIBRARY_PATH="$install_prefix/lib:$prefix/lib"
    fi

    export RBY1_SDK_PYTHON RBY1_PERCEPTION_DEPS RBY1_THOR_INTERFACE RBY1_THOR_DDS_PEER
    export RBY1_SDK_ADDRESS RBY1_THOR_DDS_PROFILE RBY1_OLLAMA_URL
    export RBY1_COLLISION_GEOMETRY_JSON RBY1_COLLISION_GEOMETRY_SHA256
    export RBY1_CAMERA_TRANSPORT=ros2 RBY1_CAMERA_RELIABILITY=reliable RBY1_DETECTION_DEVICE=cpu
    export RBY1_THOR_ROS_DOMAIN_ID="${RBY1_THOR_ROS_DOMAIN_ID:-1}"
    if [[ ! $RBY1_THOR_ROS_DOMAIN_ID =~ ^(0|[1-9][0-9]{0,2})$ ]] ||
       (( RBY1_THOR_ROS_DOMAIN_ID > 232 )); then
        printf '%s\n' 'RBY1_THOR_ROS_DOMAIN_ID must be an integer from 0 to 232.' >&2
        return 1
    fi
    export ROS_DOMAIN_ID="$RBY1_THOR_ROS_DOMAIN_ID"
    export ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE
    if [[ -n ${RBY1_THOR_DDS_PROFILE:-} ]]; then
        export CYCLONEDDS_URI="file://$RBY1_THOR_DDS_PROFILE"
    fi
}
rby1_thor_environment "${RBY1_THOR_ENV_MODE:-ros}"
