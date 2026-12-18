"""Shared fleet definitions and dynamic Nav2 YAML generator for N-robot swarm."""

import os
import yaml

# Verified equal-area zone spawn coordinates inside room.sdf (>= 0.90m obstacle clearance)
DEFAULT_FLEET = [
    ('robot1', 0.0, 0.0, 0.0),
    ('robot2', 0.5, 3.0, 0.0),
    ('robot3', 0.8, 7.5, 0.0),
    ('robot4', 4.3, 8.8, 0.0),
]

# Charging dock square zones at map corners: (center_x, center_y, fixed_dock_yaw_rad, square_half_size_m)
DEFAULT_DOCKS = {
    'robot1': (-0.62, -0.82, 0.0, 0.35),
    'robot2': (7.68, 9.20, 0.0, 0.35),
    'robot3': (2.60, 11.05, 0.0, 0.35),
    'robot4': (4.30, 8.80, 0.0, 0.35),
}

SMALL_FLEET = [
    ('robot1', 1.0, 1.0, 0.0),
    ('robot2', 4.8, 5.0, 0.0),
    ('robot3', 1.0, 5.2, 0.0),
    ('robot4', 5.0, 1.0, 0.0),
]

SMALL_DOCKS = {
    'robot1': (0.60, 0.60, 0.0, 0.35),
    'robot2': (5.40, 5.40, 0.0, 0.35),
    'robot3': (1.00, 5.20, 0.0, 0.35),
    'robot4': (5.00, 1.00, 0.0, 0.35),
}


def get_fleet(num_robots, map_profile='room'):
    src = SMALL_FLEET if map_profile == 'small' else DEFAULT_FLEET
    count = max(1, min(int(num_robots), len(src)))
    return src[:count]


def get_docks(map_profile='room'):
    return SMALL_DOCKS if map_profile == 'small' else DEFAULT_DOCKS


def generate_nav2_params_file(template_yaml_path, robot_name, init_x, init_y, init_yaw=0.0):
    """Generate a robot-specific Nav2 YAML from nav2_robot1.yaml into /tmp."""
    with open(template_yaml_path, 'r') as f:
        text = f.read()

    if robot_name != 'robot1':
        text = text.replace('robot1base_link', f'{robot_name}base_link')
        text = text.replace('robot1odom', f'{robot_name}odom')
        text = text.replace('/robot1/', f'/{robot_name}/')

    data = yaml.safe_load(text)
    if 'amcl' in data and 'ros__parameters' in data['amcl']:
        ip = data['amcl']['ros__parameters'].setdefault('initial_pose', {})
        ip['x'] = float(init_x)
        ip['y'] = float(init_y)
        ip['z'] = 0.065
        ip['yaw'] = float(init_yaw)

    out_path = os.path.join('/tmp', f'swarm_nav2_{robot_name}.yaml')
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return out_path
