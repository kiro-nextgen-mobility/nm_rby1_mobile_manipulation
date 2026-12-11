"""Run the existing Stage 1 controller behind one ROS 2 node."""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def controller_launch(stage=1):
    share = get_package_share_directory('rby1_mobile_manipulation')
    defaults = {
        'config_dir': os.path.join(share, 'config'),
        'runtime_dir': os.environ.get(
            'RBY1_RUNTIME_DIR', os.path.expanduser('~/.local/state/rby1_mobile_manipulation')),
        'simulator_container': 'rby1-research-isaac61',
        'goal_source': 'ros' if stage == 2 else 'scene',
        'torso_z': 'true',
        'torso_yaw': 'true',
        'fixed_base': 'true' if stage == 2 else 'false',
        'resume_reference': 'false' if stage == 2 else 'true',
        'orientation_control': 'true' if stage == 2 else 'false',
        'adaptive_grasp': 'false',
    }
    descriptions = {
        'orientation_control': 'Stage 2 EE pose tracking; requires goal_source=ros.',
        'adaptive_grasp': 'Generate a smooth height-dependent grasp orientation for position goals.',
        'config_dir': 'Directory containing the validated Stage 1 JSON configuration.',
        'runtime_dir': 'Writable session directory; contains status, stop flag and reference files.',
        'simulator_container': 'Local Isaac Sim Docker container providing scene telemetry.',
        'goal_source': 'scene: follow the visible sphere; ros: wait for ~/goal_pose in world.',
        'torso_z': 'Enable torso height allocation.',
        'torso_yaw': 'Enable torso yaw allocation; requires torso_z.',
        'fixed_base': 'Disable base motion for validation.',
        'resume_reference': 'Resume the existing fixed EE orientation reference if present.',
    }
    parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=bool if name in {
            'torso_z', 'torso_yaw', 'fixed_base', 'resume_reference', 'orientation_control', 'adaptive_grasp'} else str)
        for name in defaults
    }
    return LaunchDescription([
        DeclareLaunchArgument(
            'python_executable', default_value=sys.executable,
            description='Python matching both ROS 2 and rby1_sdk; e.g. the project .venv_ros/bin/python.'),
        *[DeclareLaunchArgument(name, default_value=value, description=descriptions[name])
          for name, value in defaults.items()],
        Node(package='rby1_mobile_manipulation', executable='rby1_controller',
             name='rby1_controller', output='screen', parameters=[parameters],
             prefix=[LaunchConfiguration('python_executable')]),
    ])
