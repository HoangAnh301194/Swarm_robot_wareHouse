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


def get_fleet(num_robots):
    count = max(1, min(int(num_robots), len(DEFAULT_FLEET)))
    return DEFAULT_FLEET[:count]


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
        ip['z'] = 0.045
        ip['yaw'] = float(init_yaw)

    out_path = os.path.join('/tmp', f'swarm_nav2_{robot_name}.yaml')
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return out_path
