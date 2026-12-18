import importlib.util
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

from mobile2_bot_description.fleet_config import generate_nav2_params_file


def _load_nav_helper(pkg_share):
    nav_launch_path = os.path.join(pkg_share, 'launch', 'multi_robot_navigation.launch.py')
    spec = importlib.util.spec_from_file_location('multi_robot_navigation', nav_launch_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod._make_robot_nav_actions


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('mobile2_bot_description')
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')

    namespace = LaunchConfiguration('namespace').perform(context)
    x = float(LaunchConfiguration('x').perform(context))
    y = float(LaunchConfiguration('y').perform(context))
    yaw = float(LaunchConfiguration('yaw').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)
    autostart_bool = ParameterValue(autostart, value_type=bool)
    use_composition = LaunchConfiguration('use_composition').perform(context)
    visualize_lidar = LaunchConfiguration('visualize_lidar')

    spawn_launch = os.path.join(pkg_share, 'launch', 'spawn_one.launch.py')
    template_yaml = os.path.join(pkg_share, 'config', 'nav2_robot1.yaml')
    params_path = generate_nav2_params_file(template_yaml, namespace, x, y, yaw)

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(spawn_launch),
            launch_arguments={
                'namespace': namespace,
                'prefix': namespace,
                'x': str(x),
                'y': str(y),
                'z': '0.065',
                'yaw': str(yaw),
                'use_sim_time': use_sim_time,
                'visualize_lidar': visualize_lidar,
            }.items(),
        )
    ]
    _make_robot_nav_actions = _load_nav_helper(pkg_share)
    actions.extend(
        _make_robot_nav_actions(
            namespace,
            params_path,
            nav2_launch_dir,
            use_sim_time,
            autostart,
            use_sim_time_bool,
            autostart_bool,
            use_composition,
            start_offset=2.0,
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot3'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_composition', default_value='False'),
        DeclareLaunchArgument('visualize_lidar', default_value='false'),
        OpaqueFunction(function=_launch_setup),
    ])
