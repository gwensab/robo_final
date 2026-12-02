import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('rosbot_arm'), 'config', 'arm.yaml')
    params = LaunchConfiguration('params_file')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_config),
        Node(package='rosbot_arm', executable='arm_control', name='arm_control',
             parameters=[params], output='screen'),
        Node(package='rosbot_arm', executable='ik_node', name='ik_node',
             parameters=[params], output='screen'),
    ])
