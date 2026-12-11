"""Start Nav2 reference servers and read-only localization; never open an SDK stream."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('rby1_navigation'))
    nodes = [Node(package='rby1_navigation', executable='localization_bridge', output='screen',
                  parameters=[{'use_sim_time': False,
                               **{name: LaunchConfiguration(name) for name in
                                  ('runtime_dir', 'map_dir', 'registration', 'source_clock_calibration')}}])]
    for package, name in [('nav2_planner', 'planner_server'), ('nav2_controller', 'controller_server'),
                          ('nav2_lifecycle_manager', 'lifecycle_manager')]:
        nodes.append(Node(package=package, executable=name, namespace='nav2_transfer', name=name,
                          output='screen', parameters=[LaunchConfiguration('params')]))
    return LaunchDescription([
        DeclareLaunchArgument('runtime_dir'), DeclareLaunchArgument('map_dir'),
        DeclareLaunchArgument('source_clock_calibration'),
        DeclareLaunchArgument('registration', default_value=str(share/'config/pantry_registration.json')),
        DeclareLaunchArgument('params', default_value=str(share/'config/nav2_jazzy.yaml')),
        *[RegisterEventHandler(OnProcessExit(target_action=node,
                   on_exit=[EmitEvent(event=Shutdown(reason='navigation component exited'))])) for node in nodes],
        *nodes])
