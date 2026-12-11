"""Natural-language task APIs. Command admission is disabled by default."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess
from launch.substitutions import EnvironmentVariable,LaunchConfiguration,PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    runtime=LaunchConfiguration('runtime_dir');root=LaunchConfiguration('project_root')
    sdk=LaunchConfiguration('sdk_python');enabled=ParameterValue(LaunchConfiguration('enable_motion'),value_type=bool)
    ollama=LaunchConfiguration('ollama_url')
    clock=PathJoinSubstitution([runtime,'source_clock_calibration.json'])
    def folder(name):return ParameterValue(PathJoinSubstitution([runtime,name]),value_type=str)
    common=dict(project_root=ParameterValue(root,value_type=str),source_clock_calibration=ParameterValue(clock,value_type=str))
    return LaunchDescription([
      DeclareLaunchArgument('runtime_dir'),DeclareLaunchArgument('project_root'),DeclareLaunchArgument('sdk_python'),
      DeclareLaunchArgument('enable_motion',default_value='false'),
      DeclareLaunchArgument('ollama_url',default_value=EnvironmentVariable(
        'RBY1_OLLAMA_URL',default_value='http://127.0.0.1:11434/api/chat')),
      DeclareLaunchArgument('database_path',default_value=PathJoinSubstitution([runtime,'memory','semantic_map.sqlite3'])),
      ExecuteProcess(cmd=[sdk,'-m','tools.task_clock_monitor',clock],cwd=root,output='screen',
        additional_env={'PYTHONPATH':[root,':',root,'/ros2_ws/src/rby1_mobile_manipulation']}),
      Node(package='rby1_language',executable='language',parameters=[dict(
        ollama_url=ParameterValue(ollama,value_type=str))],output='screen'),
      Node(package='rby1_semantic_memory',executable='semantic_memory',parameters=[dict(runtime_dir=folder('memory'),
        database_path=ParameterValue(LaunchConfiguration('database_path'),value_type=str))],output='screen'),
      Node(package='rby1_perception',executable='capture_server',parameters=[dict(common,runtime_dir=folder('perception'))],output='screen'),
      Node(package='rby1_mobile_manipulation',executable='rby1_plan_coordinator',output='screen',
        additional_env={'RBY1_OLLAMA_URL':ollama},parameters=[dict(common,
        runtime_dir=folder('skills'),sdk_python=ParameterValue(sdk,value_type=str),enable_motion=enabled)]),
      Node(package='rby1_task_orchestrator',executable='task_orchestrator',output='screen',parameters=[dict(
        runtime_dir=folder('tasks'),project_root=ParameterValue(root,value_type=str),enable_motion=enabled)]),
    ])
