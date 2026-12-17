import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('mobile2_bot_description')
    default_map = os.path.join(pkg_share, 'maps', 'global_map.yaml')
    default_rviz = os.path.join(pkg_share, 'config', 'multi2_robot.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    visualize_lidar = LaunchConfiguration('visualize_lidar')
    map_yaml = LaunchConfiguration('map')
    autostart = LaunchConfiguration('autostart')

    # 1-2. Gazebo + Spawn robot1 & robot2
    two_robots = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'two_robots.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'gui': gui,
            'visualize_lidar': visualize_lidar,
        }.items(),
    )

    # 3-5. Map Server + AMCL + Nav2 for both robots (launched after both robots spawn)
    multi_nav = TimerAction(
        period=9.0,
        actions=[
            LogInfo(msg='=== Starting Map Server, AMCL, and Nav2 stacks ==='),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_share, 'launch', 'multi_robot_navigation.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'autostart': autostart,
                    'map': map_yaml,
                }.items(),
            ),
        ],
    )

    # 6. Coverage Grid Server (subscribes to /map and /robot*/amcl_pose)
    coverage_grid_server = TimerAction(
        period=10.0,
        actions=[
            LogInfo(msg='=== Starting Coverage Grid Server ==='),
            Node(
                package='mobile2_bot_coverage',
                executable='coverage_grid_server',
                name='coverage_grid_server',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time_bool}],
            ),
        ],
    )

    # 7. Coverage Dispatcher (performs explicit readiness checks for map, AMCL, lifecycle, actions)
    coverage_dispatcher = TimerAction(
        period=12.0,
        actions=[
            LogInfo(msg='=== Starting Coverage Dispatcher (waiting for readiness checks) ==='),
            Node(
                package='mobile2_bot_coverage',
                executable='coverage_dispatcher',
                name='multi_robot_dispatcher',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time_bool}],
            ),
        ],
    )

    # 8. RViz2 (optional via rviz:=true/false)
    rviz_node = TimerAction(
        period=11.0,
        actions=[
            Node(
                condition=IfCondition(rviz),
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=['-d', default_rviz],
                parameters=[{'use_sim_time': use_sim_time_bool}],
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use Gazebo simulation clock'),
        DeclareLaunchArgument('gui', default_value='true', description='Launch Gazebo client GUI'),
        DeclareLaunchArgument('rviz', default_value='true', description='Launch RViz2 visualization'),
        DeclareLaunchArgument('visualize_lidar', default_value='true', description='Visualize LiDAR rays in Gazebo'),
        DeclareLaunchArgument('map', default_value=default_map, description='Path to global map yaml'),
        DeclareLaunchArgument('autostart', default_value='true', description='Autostart Nav2 lifecycle nodes'),
        SetParameter(name='use_sim_time', value=use_sim_time_bool),
        two_robots,
        multi_nav,
        coverage_grid_server,
        coverage_dispatcher,
        rviz_node,
    ])
