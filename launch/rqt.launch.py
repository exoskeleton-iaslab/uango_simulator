import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_exoskeleton = FindPackageShare('exoskeleton')

    perspective_file = PathJoinSubstitution([pkg_exoskeleton, 'launch', 'exoskeleton.perspective'])

    return LaunchDescription([
        Node(
            package='rqt_gui',
            executable='rqt_gui',
            name='exoskeleton_rqt',
            output='screen',
            arguments=['--perspective-file', perspective_file],
        ),
    ])
