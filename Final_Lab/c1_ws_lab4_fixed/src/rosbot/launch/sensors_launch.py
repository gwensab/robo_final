import os
from ament_index_python.packages import get_package_share_directory

import launch
import launch_ros.actions
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Find the location of the package on your computer
    example_pkg_path = get_package_share_directory('sllidar_ros2')
    orbbec_pkg_path = get_package_share_directory('orbbec_camera')
    rviz_pkg_path = get_package_share_directory('rviz2')
    rosbot_pkg_path = get_package_share_directory('rosbot')
    laser_filters_config = os.path.join(rosbot_pkg_path, 'config/lidar_filters_config_a1.yaml')

    # TODO: Launch your sllidar_node, adding parameters options
    example_node = Node(
        package= 'sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        parameters=[
        {'frame_id': 'lidar_frame'},
        {'serial_baudrate': 115200},
        {'serial_port' : '/dev/ttyCH341USB0'}
        ],
        # Don't edit the remapping.
        # It is needed for the lidar filter included below.
        remappings=[('scan', 'scan_raw')]
        )


    # TODO: Launch dabai_dcw.launch.py from orbbec camera
    # This is the same as running
    # `ros2 launch example_pkg example_launch.py`
    example_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(orbbec_pkg_path, 'launch/dabai_dcw.launch.py')),
            launch_arguments=[('camera_name', 'depth_cam')]
    )

    laser_filter_node = Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            output='screen',
            parameters=[laser_filters_config],
            remappings=[('scan', 'scan_raw'),
                        ('scan_filtered', 'scan')]
        )
    rviz = Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            condition=IfCondition(LaunchConfiguration('start_sensor_rviz')),
        )

    # TODO: Launch rviz. 

    # Your final returned LaunchDescription includes 
    # a list of all of the nodes, launch files, etc.
    return launch.LaunchDescription([
        DeclareLaunchArgument('start_sensor_rviz', default_value='true'),
        example_node,
        example_launch,
        laser_filter_node,
        rviz
    ])


if __name__ == '__main__':
    # Create a LaunchDescription object
    ld = generate_launch_description()

    ls = launch.LaunchService()
    ls.include_launch_description(ld)
    ls.run()
