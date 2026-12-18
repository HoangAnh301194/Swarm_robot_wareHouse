import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory('mobile2_bot_description')
    fastdds_xml = os.path.join(pkg_share, 'config', 'fastdds_udp_only.xml')

    return LaunchDescription([
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', fastdds_xml),
        DeclareLaunchArgument('num_robots', default_value='3', description='Number of swarm robots (default 3)'),
        DeclareLaunchArgument('use_composition', default_value='True', description='Use composed Nav2 containers'),
        DeclareLaunchArgument('gui', default_value='true', description='Launch Gazebo client GUI'),
        DeclareLaunchArgument('rviz', default_value='true', description='Launch RViz2 visualization'),
        DeclareLaunchArgument('visualize_lidar', default_value='false', description='Visualize LiDAR rays in Gazebo'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'coverage_demo.launch.py')),
            launch_arguments={
                'num_robots': LaunchConfiguration('num_robots'),
                'use_composition': LaunchConfiguration('use_composition'),
                'gui': LaunchConfiguration('gui'),
                'rviz': LaunchConfiguration('rviz'),
                'visualize_lidar': LaunchConfiguration('visualize_lidar'),
            }.items(),
        ),
    ])
