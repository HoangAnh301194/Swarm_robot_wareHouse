import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Package share directory (portable across users/workspaces)
    pkg_share_dir = get_package_share_directory('mobile2_bot_description')
    model_parent_dir = os.path.dirname(pkg_share_dir)
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    model_path_entries = [p for p in existing_model_path.split(':') if p]
    if model_parent_dir not in model_path_entries:
        model_path_entries.insert(0, model_parent_dir)
    gazebo_model_path = ':'.join(model_path_entries)

    set_gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=gazebo_model_path
    )

    pkg_share = FindPackageShare('mobile2_bot_description')
    default_world = PathJoinSubstitution([pkg_share, 'worlds', 'room.sdf'])
    world_file = LaunchConfiguration('world')
    dbg_world = LogInfo(msg=['[DEBUG] World SDF: ', world_file])
    dbg_model_path = LogInfo(msg=['[DEBUG] GAZEBO_MODEL_PATH: ', gazebo_model_path])

    # Gazebo (gzserver + gzclient)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('gazebo_ros'), 'launch', 'gazebo.launch.py'])
        ]),
        launch_arguments={
            'world': world_file,
            'verbose': 'true',
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'server_required': 'true',
            'gui': LaunchConfiguration('gui'),
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=default_world,
            description='Full path to Gazebo world SDF file'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Set to "false" to run Gazebo headless (gzserver only)'
        ),
        set_gazebo_model_path,
        SetEnvironmentVariable(name='LIBGL_ALWAYS_SOFTWARE', value='0'),
        SetEnvironmentVariable(name='LP_NUM_THREADS', value='1'),
        dbg_world,
        dbg_model_path,
        gazebo,
    ])
