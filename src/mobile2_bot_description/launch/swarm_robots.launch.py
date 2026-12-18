from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from mobile2_bot_description.fleet_config import get_fleet


def _launch_setup(context, *args, **kwargs):
    num_robots = int(LaunchConfiguration('num_robots').perform(context))
    map_profile = LaunchConfiguration('map_profile').perform(context)
    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    visualize_lidar = LaunchConfiguration('visualize_lidar')

    pkg_share = FindPackageShare('mobile2_bot_description')
    gazebo_launch = PathJoinSubstitution([pkg_share, 'launch', 'gazebo.launch.py'])
    spawn_one_launch = PathJoinSubstitution([pkg_share, 'launch', 'spawn_one.launch.py'])

    actions = [
        LogInfo(msg=f'Launching Gazebo with {num_robots} swarm robots (profile={map_profile})'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={
                'world': world,
                'use_sim_time': use_sim_time,
                'gui': gui,
            }.items(),
        ),
    ]

    for idx, (name, x, y, yaw) in enumerate(get_fleet(num_robots, map_profile)):
        spawn = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(spawn_one_launch),
            launch_arguments={
                'namespace': name,
                'prefix': name,
                'x': str(x),
                'y': str(y),
                'z': '0.065',
                'yaw': str(yaw),
                'use_sim_time': use_sim_time,
                'visualize_lidar': visualize_lidar,
            }.items(),
        )
        if idx == 0:
            actions.append(spawn)
        else:
            actions.append(TimerAction(period=float(idx * 2.5), actions=[spawn]))

    return actions


def generate_launch_description():
    pkg_share = FindPackageShare('mobile2_bot_description')
    return LaunchDescription([
        DeclareLaunchArgument('num_robots', default_value='4', description='Number of robots (1-4)'),
        DeclareLaunchArgument('map_profile', default_value='room', description='Fleet profile: room or small'),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution([pkg_share, 'worlds', 'room.sdf']), description='World SDF path'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation clock'),
        DeclareLaunchArgument('gui', default_value='true', description='Launch Gazebo client GUI'),
        DeclareLaunchArgument('visualize_lidar', default_value='true', description='Visualize LiDAR rays'),
        OpaqueFunction(function=_launch_setup),
    ])
