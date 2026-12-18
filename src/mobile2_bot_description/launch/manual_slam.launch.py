import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('mobile2_bot_description')
    slam_share = get_package_share_directory('slam_toolbox')

    world = LaunchConfiguration('world').perform(context)
    x = LaunchConfiguration('x').perform(context)
    y = LaunchConfiguration('y').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    slam_params = os.path.join(pkg_share, 'config', 'slam_small_map.yaml')
    rviz_cfg = os.path.join(pkg_share, 'config', 'multi2_robot.rviz')
    cyclone_uri = f"file://{os.path.join(pkg_share, 'config', 'cyclonedds_local.xml')}"

    return [
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        SetEnvironmentVariable('CYCLONEDDS_URI', cyclone_uri),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'gazebo.launch.py')),
            launch_arguments={'world': world, 'use_sim_time': use_sim_time, 'gui': gui}.items(),
        ),
        TimerAction(
            period=4.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'spawn_one.launch.py')),
                    launch_arguments={
                        'namespace': 'robot1',
                        'prefix': 'robot1',
                        'x': x,
                        'y': y,
                        'z': '0.065',
                        'yaw': '0.0',
                        'use_sim_time': use_sim_time,
                        'visualize_lidar': 'false',
                    }.items(),
                ),
            ],
        ),
        TimerAction(
            period=7.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(slam_share, 'launch', 'online_async_launch.py')),
                    launch_arguments={'use_sim_time': use_sim_time, 'slam_params_file': slam_params}.items(),
                ),
            ],
        ),
        TimerAction(
            period=9.0,
            actions=[
                Node(
                    condition=IfCondition(rviz),
                    package='rviz2',
                    executable='rviz2',
                    name='rviz2',
                    arguments=['-d', rviz_cfg],
                    parameters=[{'use_sim_time': use_sim_time_bool}],
                    additional_env={'QT_QPA_PLATFORM': 'xcb', 'LIBGL_ALWAYS_SOFTWARE': '1'},
                ),
            ],
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('mobile2_bot_description')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(pkg_share, 'worlds', 'small_room.sdf')),
        DeclareLaunchArgument('x', default_value='1.0'),
        DeclareLaunchArgument('y', default_value='1.0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=_launch_setup),
    ])
