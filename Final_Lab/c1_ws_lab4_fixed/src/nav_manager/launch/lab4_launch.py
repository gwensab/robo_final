import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    manager = get_package_share_directory('nav_manager')
    arm = get_package_share_directory('rosbot_arm')
    nav = get_package_share_directory('rosbot_nav')
    sensors = get_package_share_directory('rosbot')
    config = LaunchConfiguration('delivery_config')
    return LaunchDescription([
        DeclareLaunchArgument('delivery_config', default_value=os.path.join(
            manager, 'config', 'delivery.yaml')),
        DeclareLaunchArgument('arm_config', default_value=os.path.join(
            arm, 'config', 'arm.yaml')),
        DeclareLaunchArgument('nav_config', default_value=os.path.join(
            nav, 'params', 'nav2_params.yaml')),
        DeclareLaunchArgument('map', default_value=os.path.join(nav, 'maps', 'Robo_Lab.yaml')),
        DeclareLaunchArgument('start_sensors', default_value='true'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        DeclareLaunchArgument('start_manager', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(sensors, 'launch', 'sensors_launch.py')),
            launch_arguments={'start_sensor_rviz': 'false'}.items(),
            condition=IfCondition(LaunchConfiguration('start_sensors'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(arm, 'launch', 'arm_launch.py')),
            launch_arguments={'params_file': LaunchConfiguration('arm_config')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('nav_config'),
                'use_sim_time': 'false',
                # The camera launch leaves log_level='none' behind, which crashes Nav2.
                'log_level': 'info',
            }.items()),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(nav, 'rviz', 'nav2_default_view.rviz')],
             condition=IfCondition(LaunchConfiguration('start_rviz'))),
        Node(package='nav_manager', executable='nav_manager', name='nav_manager',
             parameters=[config], output='screen',
             condition=IfCondition(LaunchConfiguration('start_manager'))),
    ])
