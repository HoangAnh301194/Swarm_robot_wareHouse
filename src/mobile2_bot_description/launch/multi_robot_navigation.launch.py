import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetParameter, SetRemap
from launch_ros.descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml

from mobile2_bot_description.fleet_config import generate_nav2_params_file, get_fleet


def _make_robot_nav_actions(namespace, params_file, nav2_launch_dir, use_sim_time, autostart,
                            use_sim_time_bool, autostart_bool, use_composition, start_offset):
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

    def _scoped_group(*body):
        return GroupAction([
            SetParameter(name='use_sim_time', value=use_sim_time_bool),
            PushRosNamespace(namespace),
            SetRemap(src='tf', dst='/tf'),
            SetRemap(src='tf_static', dst='/tf_static'),
            SetRemap(src='/tf', dst='/tf'),
            SetRemap(src='/tf_static', dst='/tf_static'),
            SetRemap(src='map', dst='/map'),
            *body,
        ])

    loc_group = _scoped_group(
        LogInfo(msg=f'=== Launching AMCL for {namespace} ==='),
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
        Node(
            condition=IfCondition(use_composition),
            package='rclcpp_components',
            executable='component_container_isolated',
            name='nav2_container',
            output='screen',
            sigterm_timeout='2.0',
            sigkill_timeout='2.0',
            parameters=[configured_params, {'autostart': autostart_bool}],
            remappings=tf_remaps,
        ),
    )

    nav_group = _scoped_group(
        LogInfo(msg=f'=== Launching Nav2 for {namespace} ==='),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_launch_dir, 'navigation_launch.py')),
            launch_arguments={
                'namespace': namespace,
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'params_file': params_file,
                'use_composition': use_composition,
                'container_name': 'nav2_container',
            }.items(),
        ),
    )

    return [
        TimerAction(period=start_offset, actions=[loc_group]),
        TimerAction(period=start_offset + 4.0, actions=[nav_group]),
    ]


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('mobile2_bot_description')
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')

    num_robots = int(LaunchConfiguration('num_robots').perform(context))
    map_profile = LaunchConfiguration('map_profile').perform(context)
    use_composition = LaunchConfiguration('use_composition').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)
    autostart_bool = ParameterValue(autostart, value_type=bool)
    map_yaml = LaunchConfiguration('map')

    template_yaml = os.path.join(pkg_share, 'config', 'nav2_robot1.yaml')

    actions = [
        SetParameter(name='use_sim_time', value=use_sim_time_bool),
        GroupAction([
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
        ]),
    ]

    for idx, (name, x, y, yaw) in enumerate(get_fleet(num_robots, map_profile)):
        params_path = generate_nav2_params_file(template_yaml, name, x, y, yaw)
        actions.extend(
            _make_robot_nav_actions(
                name, params_path, nav2_launch_dir, use_sim_time, autostart,
                use_sim_time_bool, autostart_bool, use_composition,
                start_offset=1.0 + idx * 4.5,
            )
        )

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('mobile2_bot_description')
    default_map_yaml = os.path.join(pkg_share, 'maps', 'global_map.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('num_robots', default_value='2', description='Number of robots (1-4)'),
        DeclareLaunchArgument('map_profile', default_value='room', description='Fleet profile: room or small'),
        DeclareLaunchArgument('use_composition', default_value='False', description='Use composed Nav2 container per robot'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('map', default_value=default_map_yaml, description='Full path to global map yaml'),
        OpaqueFunction(function=_launch_setup),
    ])
