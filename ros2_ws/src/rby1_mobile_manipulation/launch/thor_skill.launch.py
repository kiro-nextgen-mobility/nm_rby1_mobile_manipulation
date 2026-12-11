"""Start the Thor skill API. Motion is disabled unless explicitly enabled."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from pathlib import Path


def generate_launch_description():
    share = Path(get_package_share_directory('rby1_mobile_manipulation'))
    paths = ('runtime_dir', 'project_root', 'sdk_python', 'ros_python', 'source_clock_calibration')
    return LaunchDescription([
        DeclareLaunchArgument('runtime_dir', description='Absolute path for the persistent skill ledger'),
        *(DeclareLaunchArgument(name, default_value='') for name in paths[1:]),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('config', default_value=str(share/'config/thor_skill.yaml')),
        Node(
            package='rby1_mobile_manipulation',
            executable='rby1_skill_coordinator',
            name='rby1_skill_coordinator',
            output='screen',
            parameters=[
                LaunchConfiguration('config'),
                {**{name: ParameterValue(LaunchConfiguration(name), value_type=str) for name in paths},
                 'enable_motion': ParameterValue(LaunchConfiguration('enable_motion'), value_type=bool)},
            ],
        ),
    ])
