import os
import uuid
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from mobile2_bot_description.fleet_config import get_fleet


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('mobile2_bot_description')
    num_robots = int(LaunchConfiguration('num_robots').perform(context))
    map_profile = LaunchConfiguration('map_profile').perform(context)
    robot_names = [r[0] for r in get_fleet(num_robots, map_profile)]

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    visualize_lidar = LaunchConfiguration('visualize_lidar')
    map_arg = os.path.expanduser(LaunchConfiguration('map').perform(context))
    world_arg = os.path.expanduser(LaunchConfiguration('world').perform(context))
    if map_profile == 'small' and not map_arg:
        map_yaml = os.path.join(pkg_share, 'maps', 'small_map.yaml')
    elif map_arg:
        map_yaml = map_arg
    else:
        map_yaml = os.path.join(pkg_share, 'maps', 'global_map.yaml')
    if map_profile == 'small' and not world_arg:
        world_sdf = os.path.join(pkg_share, 'worlds', 'small_room.sdf')
    elif world_arg:
        world_sdf = world_arg
    else:
        world_sdf = os.path.join(pkg_share, 'worlds', 'room.sdf')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')

    if num_robots <= 2:
        rviz_name = 'multi2_robot.rviz'
    elif num_robots == 3:
        rviz_name = 'multi3_robot.rviz'
    else:
        rviz_name = 'multi4_robot.rviz'
    default_rviz = os.path.join(pkg_share, 'config', rviz_name)

    robots_launch_file = 'swarm_robots.launch.py'
    robots_args = {
        'num_robots': str(num_robots),
        'map_profile': map_profile,
        'world': world_sdf,
        'use_sim_time': use_sim_time,
        'gui': gui,
        'visualize_lidar': visualize_lidar,
    }

    spawn_delay = 9.0 if num_robots <= 2 else float(num_robots * 2.5 + 2.0)

    cyclone_uri = f"file://{os.path.join(pkg_share, 'config', 'cyclonedds_local.xml')}"
    mode = LaunchConfiguration('coordination_mode').perform(context)
    auction_mode = LaunchConfiguration('auction_mode').perform(context)
    if mode == 'distributed':
        if num_robots != len(robot_names):
            raise ValueError('Distributed mode supports 1-4 initial robots')
        session = 'mission_' + uuid.uuid4().hex
        coordination = TimerAction(
            period=spawn_delay + 3.0,
            actions=[
                Node(
                    package='mobile2_bot_coverage', executable='swarm_agent',
                    namespace=name, name='swarm_agent', output='screen',
                    remappings=[('tf', '/tf'), ('tf_static', '/tf_static')],
                    parameters=[{'robot': name, 'robots': robot_names,
                                 'session': session, 'auction_mode': auction_mode,
                                 'use_sim_time': use_sim_time_bool}],
                ) for name in robot_names
            ],
        )
    else:
        coordination = TimerAction(
            period=spawn_delay + 3.0,
            actions=[
                LogInfo(msg=f'=== Starting Swarm Coverage Dispatcher ({robot_names}) ==='),
                Node(
                    package='mobile2_bot_coverage',
                    executable='coverage_dispatcher',
                    name='multi_robot_dispatcher',
                    output='screen',
                    parameters=[{'use_sim_time': use_sim_time_bool, 'robots': robot_names, 'map_profile': map_profile}],
                ),
                Node(
                    package='mobile2_bot_coverage',
                    executable='dynamic_robot_spawner',
                    name='dynamic_robot_spawner',
                    output='screen',
                    parameters=[{
                        'use_sim_time': use_sim_time_bool,
                        'initial_num_robots': num_robots,
                        'max_robots': 6,
                        'visualize_lidar': ParameterValue(visualize_lidar, value_type=bool),
                        'use_composition': ParameterValue(use_composition, value_type=bool),
                    }],
                ),
            ],
        )

    return [
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        SetEnvironmentVariable('CYCLONEDDS_URI', cyclone_uri),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', robots_launch_file)),
            launch_arguments=robots_args.items(),
        ),
        TimerAction(
            period=spawn_delay,
            actions=[
                LogInfo(msg=f'=== Starting Map Server, AMCL, and Nav2 for {robot_names} ==='),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(pkg_share, 'launch', 'multi_robot_navigation.launch.py')
                    ),
                    launch_arguments={
                        'num_robots': str(num_robots),
                        'map_profile': map_profile,
                        'use_composition': use_composition,
                        'use_sim_time': use_sim_time,
                        'autostart': autostart,
                        'map': map_yaml,
                    }.items(),
                ),
            ],
        ),
        TimerAction(
            period=spawn_delay + 1.0,
            actions=[
                LogInfo(msg=f'=== Starting Coverage Grid Server ({robot_names}) ==='),
                Node(
                    package='mobile2_bot_coverage',
                    executable='coverage_grid_server',
                    name='coverage_grid_server',
                    output='screen',
                    parameters=[{'use_sim_time': use_sim_time_bool, 'robots': robot_names}],
                ),
            ],
        ),
        coordination,
        TimerAction(
            period=spawn_delay + 4.0 + num_robots * 4.5,
            actions=[
                Node(
                    condition=IfCondition(rviz),
                    package='rviz2',
                    executable='rviz2',
                    name='rviz2',
                    output='screen',
                    arguments=['-d', default_rviz],
                    parameters=[{'use_sim_time': use_sim_time_bool}],
                    additional_env={
                        'QT_QPA_PLATFORM': 'xcb',
                        'LIBGL_ALWAYS_SOFTWARE': '1',
                        'LP_NUM_THREADS': '1',
                        'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
                        'CYCLONEDDS_URI': cyclone_uri,
                    },
                ),
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('coordination_mode', default_value='centralized',
                              choices=['centralized', 'distributed']),
        DeclareLaunchArgument('auction_mode', default_value='synchronous',
                              choices=['synchronous', 'asynchronous']),
        DeclareLaunchArgument('num_robots', default_value='2', description='Number of robots (1-4)'),
        DeclareLaunchArgument('map_profile', default_value='room', description='Map profile: room or small'),
        DeclareLaunchArgument('world', default_value='', description='Optional override path to Gazebo world SDF'),
        DeclareLaunchArgument('use_composition', default_value='False', description='Use composed Nav2 containers'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use Gazebo simulation clock'),
        DeclareLaunchArgument('gui', default_value='true', description='Launch Gazebo client GUI'),
        DeclareLaunchArgument('rviz', default_value='true', description='Launch RViz2 visualization'),
        DeclareLaunchArgument('visualize_lidar', default_value='false', description='Visualize LiDAR rays in Gazebo'),
        DeclareLaunchArgument('map', default_value='', description='Optional override path to global map yaml'),
        DeclareLaunchArgument('autostart', default_value='true', description='Autostart Nav2 lifecycle nodes'),
        OpaqueFunction(function=_launch_setup),
    ])
