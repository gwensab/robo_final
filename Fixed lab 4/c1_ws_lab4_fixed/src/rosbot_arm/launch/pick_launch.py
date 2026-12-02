# Retain the old launch entry point for the Lab 4 arm action servers.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    arm_launch = os.path.join(
        get_package_share_directory('rosbot_arm'), 'launch', 'arm_launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(arm_launch)),
    ])
