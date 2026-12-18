"""
Bring up the Wild Thumper + Puma 560 stand.

Start order (every step waits for the previous one, no fixed delays):

    robot_state_publisher + Gazebo + ros_gz_bridge
        -> spawn the robot from /robot_description
        -> joint_state_broadcaster
        -> arm_controller (+ optional slider GUI) and RViz2

The rover wheels are commanded by ArduPilot SITL through ArduPilotPlugin.
Run ./sitl-start.sh once the arm controller is active (thumper-arm-start.sh
does it for you).
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, LogInfo, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _ardupilot_plugin_dirs():
    """Return the directories that hold libArduPilotPlugin.so, if built."""
    candidates = []
    if os.environ.get('ARDUPILOT_GZ_PLUGIN_DIR'):
        candidates.append(Path(os.environ['ARDUPILOT_GZ_PLUGIN_DIR']))
    # <workspace>/install/thumper_arm -> <workspace>/3rdparty/ardupilot_gazebo/build
    workspace = Path(get_package_prefix('thumper_arm')).parents[1]
    candidates.append(workspace / '3rdparty' / 'ardupilot_gazebo' / 'build')
    return [str(path) for path in candidates if (path / 'libArduPilotPlugin.so').is_file()]


def _controller_spawner(name):
    return Node(
        package='controller_manager',
        executable='spawner',
        arguments=[name, '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120'],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )


def _then(step, followers):
    """Start `followers` when `step` has finished successfully."""
    def start_followers(event, context):
        if event.returncode != 0:
            return [LogInfo(msg=f'{event.process_name} failed ({event.returncode}), '
                                'the rest of the start-up sequence is skipped')]
        return followers

    return RegisterEventHandler(OnProcessExit(target_action=step, on_exit=start_followers))


def generate_launch_description():
    share = FindPackageShare('thumper_arm')
    use_sim_time = {'use_sim_time': True}

    arguments = [
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution(
            [share, 'worlds', 'proving_ground.sdf']),
            description='SDF world to load'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run the Gazebo server without GUI'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start RViz2 (ignored when headless)'),
        DeclareLaunchArgument('rviz_config', default_value=PathJoinSubstitution(
            [share, 'rviz', 'thumper_arm.rviz']),
            description='RViz2 configuration file'),
        DeclareLaunchArgument('arm_gui', default_value='false',
                              description='Open the joint trajectory slider GUI'),
        DeclareLaunchArgument('spectator', default_value='false',
                              description='Spawn the fixed spectator camera used for recording'),
        DeclareLaunchArgument('lock_step', default_value='1',
                              description='ArduPilotPlugin lock-step mode (1 or 0)'),
        DeclareLaunchArgument('observe_passive', default_value='true',
                              description='Export wheel/suspension states to /joint_states'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.02'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]

    # Gazebo resolves package:// and model:// URIs through GZ_SIM_RESOURCE_PATH,
    # ArduPilotPlugin through GZ_SIM_SYSTEM_PLUGIN_PATH.
    environment = [
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            str(Path(get_package_share_directory(package)).parent))
        for package in ('thumper_arm', 'basic_robot')
    ]
    plugin_dirs = _ardupilot_plugin_dirs()
    if plugin_dirs:
        environment.extend(
            AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', path) for path in plugin_dirs)
    else:
        environment.append(LogInfo(msg=(
            'libArduPilotPlugin.so not found: build 3rdparty/ardupilot_gazebo or set '
            'ARDUPILOT_GZ_PLUGIN_DIR. The rover will spawn but ArduPilot cannot drive it.')))

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ',
            PathJoinSubstitution([share, 'urdf', 'thumper_arm.urdf.xacro']),
            ' controllers_file:=',
            PathJoinSubstitution([share, 'config', 'arm_controllers.yaml']),
            ' lock_step:=', LaunchConfiguration('lock_step'),
            ' observe_passive:=', LaunchConfiguration('observe_passive'),
        ]),
        value_type=str)

    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}, use_sim_time],
        output='screen',
    )

    headless_flags = PythonExpression([
        "'-s --headless-rendering' if '", LaunchConfiguration('headless'), "' == 'true' else ''"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={
            'gz_args': ['-r -v 2 ', headless_flags, ' ', LaunchConfiguration('world')],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': PathJoinSubstitution([share, 'config', 'gz_bridge.yaml'])},
                    use_sim_time],
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'thumper_arm',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')],
        output='screen',
    )

    spawn_spectator = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-file', PathJoinSubstitution([share, 'worlds', 'spectator_camera.sdf']),
                   '-name', 'spectator', '-x', '2.0', '-y', '3.6', '-z', '1.45',
                   '-P', '0.36', '-Y', '-1.5708'],
        condition=IfCondition(LaunchConfiguration('spectator')),
        output='screen',
    )

    joint_state_broadcaster = _controller_spawner('joint_state_broadcaster')
    arm_controller = _controller_spawner('arm_controller')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[use_sim_time],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('rviz'), "' == 'true' and '",
            LaunchConfiguration('headless'), "' != 'true'"])),
        output='screen',
    )

    arm_gui = Node(
        package='rqt_joint_trajectory_controller',
        executable='rqt_joint_trajectory_controller',
        parameters=[use_sim_time],
        condition=IfCondition(LaunchConfiguration('arm_gui')),
    )

    sequence = [
        _then(spawn_robot, [joint_state_broadcaster, spawn_spectator]),
        _then(joint_state_broadcaster, [arm_controller, rviz]),
        _then(arm_controller, [arm_gui]),
    ]

    return LaunchDescription(
        arguments + environment + [state_publisher, gazebo, bridge, spawn_robot] + sequence)
