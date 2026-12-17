import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace, SetParameter, SetRemap
from launch_ros.descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def _make_robot_nav_group(namespace, params_file, nav2_launch_dir, use_sim_time, autostart,
                          use_sim_time_bool, autostart_bool):
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={'use_sim_time': use_sim_time, 'autostart': autostart},
            convert_types=True,
        ),
        allow_substs=True,
    )

    tf_remaps = [('/tf', '/tf'), ('/tf_static', '/tf_static'), ('tf', '/tf'), ('tf_static', '/tf_static')]

    return GroupAction([
        LogInfo(msg=f'=== Launching AMCL + Nav2 for {namespace} ==='),
        SetParameter(name='use_sim_time', value=use_sim_time_bool),
        PushRosNamespace(namespace),
        SetRemap(src='tf', dst='/tf'),
        SetRemap(src='tf_static', dst='/tf_static'),
        SetRemap(src='/tf', dst='/tf'),
        SetRemap(src='/tf_static', dst='/tf_static'),
        SetRemap(src='map', dst='/map'),

        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[configured_params],
            remappings=tf_remaps,
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time_bool},
                {'autostart': autostart_bool},
                {'node_names': ['amcl']},
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_launch_dir, 'navigation_launch.py')),
            launch_arguments={
                'namespace': namespace,
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'params_file': params_file,
                'use_composition': 'False',
            }.items(),
        ),
    ])


def generate_launch_description():
    pkg_share = get_package_share_directory('mobile2_bot_description')
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')

    default_map_yaml = os.path.join(pkg_share, 'maps', 'global_map.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)
    autostart_bool = ParameterValue(autostart, value_type=bool)
    map_yaml = LaunchConfiguration('map')

    robot1_params = PathJoinSubstitution([FindPackageShare('mobile2_bot_description'), 'config', 'nav2_robot1.yaml'])
    robot2_params = PathJoinSubstitution([FindPackageShare('mobile2_bot_description'), 'config', 'nav2_robot2.yaml'])

    global_map_server = GroupAction([
        LogInfo(msg='=== Launching Shared Global Map Server ==='),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time_bool},
                {'yaml_filename': map_yaml},
                {'frame_id': 'map'},
            ],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time_bool},
                {'autostart': autostart_bool},
                {'node_names': ['map_server']},
            ],
        ),
    ])

    robot1_nav = _make_robot_nav_group('robot1', robot1_params, nav2_launch_dir, use_sim_time, autostart, use_sim_time_bool, autostart_bool)
    robot2_nav = _make_robot_nav_group('robot2', robot2_params, nav2_launch_dir, use_sim_time, autostart, use_sim_time_bool, autostart_bool)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('map', default_value=default_map_yaml, description='Full path to global map yaml'),
        SetParameter(name='use_sim_time', value=use_sim_time_bool),
        global_map_server,
        TimerAction(period=2.0, actions=[robot1_nav]),
        TimerAction(period=8.0, actions=[robot2_nav]),
    ])
