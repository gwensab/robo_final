import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    vision = get_package_share_directory('rosbot_vision')
    manager = get_package_share_directory('nav_manager')

    dry_run = ParameterValue(LaunchConfiguration('dry_run'), value_type=bool)
    auto_start = ParameterValue(LaunchConfiguration('auto_start'), value_type=bool)
    stop_after = ParameterValue(LaunchConfiguration('stop_after'), value_type=str)
    grasp_z = ParameterValue(LaunchConfiguration('grasp_z'), value_type=float)

    return LaunchDescription([
        DeclareLaunchArgument('vision_config', default_value=os.path.join(
            vision, 'config', 'vision_params.yaml')),
        DeclareLaunchArgument('approach_config', default_value=os.path.join(
            manager, 'config', 'approach.yaml')),
        # Drive for real only when this is false. Leave true for the first test of a new setup.
        DeclareLaunchArgument('dry_run', default_value='false'),
        # '', scan, pick or find_dest: end the mission after that stage.
        DeclareLaunchArgument('stop_after', default_value=''),
        # Start the mission on launch instead of waiting for the start_mission service.
        DeclareLaunchArgument('auto_start', default_value='false'),
        # Height of the grasp in the arm base frame, m. Raise it if the arm hits the chassis.
        DeclareLaunchArgument('grasp_z', default_value='0.16'),

        Node(package='rosbot_vision', executable='can_finder', name='can_finder',
             parameters=[LaunchConfiguration('vision_config')], output='screen'),
        Node(package='nav_manager', executable='approach_can', name='approach_can',
             parameters=[LaunchConfiguration('approach_config'), {'dry_run': dry_run}],
             output='screen'),
        Node(package='nav_manager', executable='can_mission', name='can_mission',
             parameters=[{'stop_after': stop_after, 'auto_start': auto_start, 'grasp_z': grasp_z}],
             output='screen'),
    ])
