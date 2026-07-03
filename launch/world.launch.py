import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_exoskeleton = FindPackageShare('exoskeleton')
    pkg_gazebo_ros = FindPackageShare('gazebo_ros')

    paused = LaunchConfiguration('paused')
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    headless = LaunchConfiguration('headless')
    debug = LaunchConfiguration('debug')

    return LaunchDescription([
        DeclareLaunchArgument('paused', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('debug', default_value='false'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [pkg_gazebo_ros, '/launch/gzserver.launch.py']
            ),
            launch_arguments={
                'world': PathJoinSubstitution([pkg_exoskeleton, 'worlds', 'exoskeleton.world']),
                'debug': debug,
                'gui': gui,
                'paused': paused,
                'use_sim_time': use_sim_time,
                'headless': headless,
            }.items(),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [pkg_gazebo_ros, '/launch/gzclient.launch.py']
            ),
            condition=IfCondition(gui),
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': Command([
                    'xacro', ' ', PathJoinSubstitution([pkg_exoskeleton, 'robot_description', 'robot.xacro']),
                    ' ', 'use_sim_time:=', use_sim_time,
                ]),
                'use_sim_time': use_sim_time,
            }],
        ),

        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'exoskeleton',
                '-x', '0.0', '-y', '0.0', '-z', '1.10',
                '-R', '0.0', '-P', '0.1', '-Y', '0.0',
            ],
            output='screen',
        ),

        Node(
            package='exoskeleton',
            executable='run_balance.py',
            name='run_balance',
            output='screen',
        ),

        Node(
            package='exoskeleton',
            executable='set_joints.py',
            name='set_joints',
            output='screen',
        ),

        Node(
            package='uango_ros_py',
            executable='custom_command_service.py',
            name='custom_command_service',
            output='screen',
            parameters=[{'only_simulator': True}],
        ),

        Node(
            package='uango_ros_py',
            executable='get_joints.py',
            name='get_joints',
            output='log',
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_root_frame_broadcaster',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'waist_link'],
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [pkg_exoskeleton, '/launch/control.launch.py']
            ),
        ),
    ])
