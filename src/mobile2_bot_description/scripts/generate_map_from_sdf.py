#!/usr/bin/env python3
"""Generate a ROS 2 Nav2 occupancy grid map (.pgm + .yaml) from a Gazebo SDF world."""

import argparse
from collections import deque
import math
import os
import xml.etree.ElementTree as ET


def parse_pose(pose_text):
    if not pose_text:
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    vals = [float(x) for x in pose_text.strip().split()]
    while len(vals) < 6:
        vals.append(0.0)
    return vals[:6]


def compose_2d(parent_pose, child_pose):
    px, py, _, _, _, pyaw = parent_pose
    cx, cy, _, _, _, cyaw = child_pose
    c = math.cos(pyaw)
    s = math.sin(pyaw)
    wx = px + cx * c - cy * s
    wy = py + cx * s + cy * c
    return [wx, wy, 0.0, 0.0, 0.0, pyaw + cyaw]


def extract_primitives(sdf_path):
    tree = ET.parse(sdf_path)
    world = tree.getroot().find('world')

    state_models = {}
    state = world.find('state')
    if state is not None:
        for m in state.findall('model'):
            mname = m.get('name')
            mpose = parse_pose(m.findtext('pose'))
            links = {}
            for l in m.findall('link'):
                links[l.get('name')] = parse_pose(l.findtext('pose'))
            state_models[mname] = (mpose, links)

    boxes = []
    cylinders = []

    for m in world.findall('model'):
        mname = m.get('name')
        if mname == 'ground_plane':
            continue
        default_mpose = parse_pose(m.findtext('pose'))
        mpose = state_models[mname][0] if mname in state_models else default_mpose
        state_links = state_models[mname][1] if mname in state_models else {}

        for l in m.findall('link'):
            lname = l.get('name')
            if lname in state_links:
                lpose = state_links[lname]
            else:
                lpose = compose_2d(mpose, parse_pose(l.findtext('pose')))

            for col in l.findall('collision'):
                cpose = compose_2d(lpose, parse_pose(col.findtext('pose')))
                geom = col.find('geometry')
                if geom is None:
                    continue
                box = geom.find('box')
                cyl = geom.find('cylinder')
                if box is not None:
                    sz = [float(x) for x in box.findtext('size').split()]
                    boxes.append((cpose[0], cpose[1], cpose[5], sz[0], sz[1]))
                elif cyl is not None:
                    r = float(cyl.findtext('radius'))
                    cylinders.append((cpose[0], cpose[1], r))

    return boxes, cylinders


def point_in_box(px, py, bx, by, yaw, sx, sy):
    dx = px - bx
    dy = py - by
    c = math.cos(-yaw)
    s = math.sin(-yaw)
    lx = dx * c - dy * s
    ly = dx * s + dy * c
    return abs(lx) <= sx * 0.5 and abs(ly) <= sy * 0.5


def generate_map(sdf_path, out_dir, map_name='global_map', resolution=0.05,
                 origin_x=-2.5, origin_y=-2.5, width=240, height=306,
                 seed_x=0.0, seed_y=0.0):
    boxes, cylinders = extract_primitives(sdf_path)

    # 0 = occupied, 205 = unknown, 254 = free
    grid = [205] * (width * height)

    for gy in range(height):
        py = origin_y + (gy + 0.5) * resolution
        for gx in range(width):
            px = origin_x + (gx + 0.5) * resolution
            occ = False
            for bx, by, yaw, sx, sy in boxes:
                if point_in_box(px, py, bx, by, yaw, sx, sy):
                    occ = True
                    break
            if not occ:
                for cx, cy, r in cylinders:
                    if (px - cx) ** 2 + (py - cy) ** 2 <= r ** 2:
                        occ = True
                        break
            if occ:
                grid[gy * width + gx] = 0

    sx_i = int((seed_x - origin_x) / resolution)
    sy_i = int((seed_y - origin_y) / resolution)
    if not (0 <= sx_i < width and 0 <= sy_i < height):
        raise ValueError('Seed pose is outside map bounds')
    if grid[sy_i * width + sx_i] == 0:
        raise ValueError('Seed pose is inside an obstacle')

    grid[sy_i * width + sx_i] = 254
    q = deque([(sx_i, sy_i)])
    leaked = False
    while q:
        cx, cy = q.popleft()
        if cx == 0 or cx == width - 1 or cy == 0 or cy == height - 1:
            leaked = True
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = cx + dx, cy + dy
            if 0 <= nx < width and 0 <= ny < height:
                idx = ny * width + nx
                if grid[idx] == 205:
                    grid[idx] = 254
                    q.append((nx, ny))

    if leaked:
        raise RuntimeError('Flood-fill leaked to map boundary! Check SDF wall closure.')

    os.makedirs(out_dir, exist_ok=True)
    pgm_path = os.path.join(out_dir, f'{map_name}.pgm')
    yaml_path = os.path.join(out_dir, f'{map_name}.yaml')

    # PGM stores rows top-to-bottom (gy = height-1 down to 0)
    with open(pgm_path, 'wb') as f:
        header = f'P5\n{width} {height}\n255\n'.encode('ascii')
        f.write(header)
        for gy in range(height - 1, -1, -1):
            row = bytes(grid[gy * width:(gy + 1) * width])
            f.write(row)

    with open(yaml_path, 'w') as f:
        f.write(f'image: {map_name}.pgm\n')
        f.write('mode: trinary\n')
        f.write(f'resolution: {resolution}\n')
        f.write(f'origin: [{origin_x}, {origin_y}, 0.0]\n')
        f.write('negate: 0\n')
        f.write('occupied_thresh: 0.65\n')
        f.write('free_thresh: 0.196\n')

    free_cnt = grid.count(254)
    occ_cnt = grid.count(0)
    unk_cnt = grid.count(205)
    print(f'Generated {pgm_path} and {yaml_path}')
    print(f'Size: {width}x{height}, res={resolution}, origin=[{origin_x}, {origin_y}, 0.0]')
    print(f'Cells: free={free_cnt} ({free_cnt*resolution*resolution:.2f} m^2), occ={occ_cnt}, unk={unk_cnt}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--sdf', required=True)
    parser.add_argument('--out-dir', required=True)
    args = parser.parse_args()
    generate_map(args.sdf, args.out_dir)
