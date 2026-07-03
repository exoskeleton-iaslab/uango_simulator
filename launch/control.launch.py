import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_exoskeleton = FindPackageShare('exoskeleton')

    controllers_file = PathJoinSubstitution([pkg_exoskeleton, 'config', 'control.yaml'])

    return LaunchDescription([
        SetParameter(name='use_sim_time', value=True),

        Node(
            package='controller_manager',
            executable='spawner',
            name='controller_spawner',
            namespace='exoskeleton',
            arguments=[
                'joint_state_broadcaster',
                'LU_position_controller',
                'RU_position_controller',
                'LD_position_controller',
                'RD_position_controller',
                'LF_position_controller',
                'RF_position_controller',
                '--controller-manager', '/exoskeleton/controller_manager',
            ],
            output='screen',
        ),

        # Node(
        #     package='robot_state_publisher',
        #     executable='robot_state_publisher',
        #     name='robot_state_publisher',
        #     output='log',
        #     parameters=[{'use_sim_time': True}],
        #     remappings=[('/joint_states', '/exoskeleton/joint_states')],
        # ),
    ])
