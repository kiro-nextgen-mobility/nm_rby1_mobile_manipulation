"""Launch packaged IO only; Isaac must already be running. No SDK stream."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    value=lambda name:LaunchConfiguration(name).perform(context)
    if not Path(value('ledger_file')).is_absolute():
        raise ValueError('ledger_file must be absolute to preserve the persistent request ledger')
    camera=Node(package='rby1_sim_bridge',executable='rgbd_bridge',name='rby1_rgbd_network_bridge',
      namespace=value('node_namespace'),
      arguments=['--topic-root',value('topic_root'),'--cameras']+value('cameras').split()+['--hz',value('camera_hz'),'--stride',value('pixel_stride'),'--full-resolution-cameras']+value('full_resolution_cameras').split()+(['--reliable'] if value('reliable_cameras').lower()=='true' else []),
      output='screen',respawn=False,parameters=[{'use_sim_time':False}])
    args=['--ledger',value('ledger_file'),'--topic-root',value('topic_root')]
    if value('enable_commands').lower()=='true':args+=['--enable-commands']
    gateway=Node(package='rby1_sim_bridge',executable='sim_gateway',name='rby1_sim_gateway',
      namespace=value('node_namespace'),arguments=args,output='screen',respawn=False,parameters=[{'use_sim_time':False}])
    # If either IO node fails, stop its sibling rather than leave half a stack running.
    return [RegisterEventHandler(OnProcessExit(target_action=node,
        on_exit=[EmitEvent(event=Shutdown(reason='sim IO node exited'))])) for node in (camera,gateway)]+[camera,gateway]


def generate_launch_description():
    return LaunchDescription([
      DeclareLaunchArgument('ledger_file',description='Absolute EXISTING persistent gripper ledger path; never reset for a launch'),
      DeclareLaunchArgument('enable_commands',default_value='false',choices=['true','false']),
      DeclareLaunchArgument('topic_root',default_value='/rby1'),
      DeclareLaunchArgument('node_namespace',default_value=''),
      DeclareLaunchArgument('cameras',default_value='table1'),
      DeclareLaunchArgument('camera_hz',default_value='1.0'),
      DeclareLaunchArgument('pixel_stride',default_value='2'),
      DeclareLaunchArgument('full_resolution_cameras',default_value=''),
      DeclareLaunchArgument('reliable_cameras',default_value='false',choices=['true','false']),
      OpaqueFunction(function=start)])
