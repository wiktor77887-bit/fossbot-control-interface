import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('fossbot_control_interface'),
                        'config', 'params.yaml')
    return LaunchDescription([
        Node(
            package='fossbot_control_interface',
            executable='click_teleop',
            name='click_teleop',
            parameters=[params],
            output='screen',
        ),

        Node(
            package='fossbot_control_interface',
            executable='dashboard',
            name='dashboard',
            parameters=[params],
            output='screen',
        ),

        Node(
            package='fossbot_control_interface',
            executable='gesture_control',
            name='gesture_control',
            parameters=[params],
            output='screen',
        ),
    ])