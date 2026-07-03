import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ros_gz_sim.actions import GzServer


def generate_launch_description():
    pkg_exoskeleton = FindPackageShare('exoskeleton')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    headless = LaunchConfiguration('headless')

    robot_desc = Command([
        'xacro', ' ', PathJoinSubstitution(
            [pkg_exoskeleton, 'robot_description', 'robot.xacro']),
        ' ', 'use_sim_time:=', use_sim_time,
    ])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),

        GzServer(
            world_sdf_file=PathJoinSubstitution(
                [pkg_exoskeleton, 'worlds', 'exoskeleton.world']
            ),
            use_composition=True,
            create_own_container=True,
        ),

        ExecuteProcess(
            cmd=['gz', 'sim', '-g'],
            name='gz_gui',
            output='screen',
            condition=IfCondition(gui),
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_desc,
                'use_sim_time': use_sim_time,
            }],
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/camera/depth/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                '/camera/color/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/camera/depth/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            ],
            output='screen',
        ),

        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_exoskeleton',
            output='screen',
            arguments=['-topic', '/robot_description',
                       '-name', 'exoskeleton',
                       '-x', '0.0', '-y', '0.0', '-z', '1.10',
                       '-R', '0.0', '-P', '0.1', '-Y', '0.0'],
        ),

        # Node(
        #     package='exoskeleton',
        #     executable='run_balance.py',
        #     name='run_balance',
        #     output='screen',
        # ),

        # Node(
        #     package='exoskeleton',
        #     executable='set_joints.py',
        #     name='set_joints',
        #     output='screen',
        # ),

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
