import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('my_robot_navigation'),
        'config', 'patrol_params.yaml')

    return LaunchDescription([
        Node(
            package='my_robot_navigation',
            executable='patrol_node',
            name='patrol_node',
            parameters=[params],
            output='screen'),
    ])
