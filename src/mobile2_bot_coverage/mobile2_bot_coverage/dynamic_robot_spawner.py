import json
import math
import os
import signal
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class DynamicRobotSpawner(Node):
    """Listen to RViz2 /clicked_point (Publish Point) to spawn extra robots at runtime."""

    def __init__(self):
        super().__init__('dynamic_robot_spawner')

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        if not self.get_parameter('use_sim_time').value:
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        self.declare_parameter('initial_num_robots', 2)
        self.declare_parameter('max_robots', 6)
        self.declare_parameter('visualize_lidar', False)
        self.declare_parameter('use_composition', False)

        init_n = int(self.get_parameter('initial_num_robots').value)
        self.next_robot_idx = init_n + 1
        self.max_robots = int(self.get_parameter('max_robots').value)
        self.visualize_lidar = bool(self.get_parameter('visualize_lidar').value)
        self.use_composition = bool(self.get_parameter('use_composition').value)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self.map_msg = None
        self.lock = threading.Lock()
        self.spawned_procs = []
        self.last_spawn_wall = 0.0
        self.spawned_points = []

        self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos)
        self.create_subscription(PointStamped, '/clicked_point', self._clicked_cb, 10)
        self.add_robot_pub = self.create_publisher(String, '/swarm/add_robot', reliable_qos)

        self.get_logger().info(
            f'DynamicRobotSpawner ready (next=robot{self.next_robot_idx}, max={self.max_robots}). '
            'Use RViz2 "Publish Point" (/clicked_point) on free floor to spawn another robot.'
        )

    def _map_cb(self, msg):
        with self.lock:
            self.map_msg = msg

    def _is_point_free(self, x, y, clearance_cells=5):
        with self.lock:
            m = self.map_msg
        if m is None:
            return False, 'Map not received yet'
        w, h, res = m.info.width, m.info.height, m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        gx = int((x - ox) / res)
        gy = int((y - oy) / res)
        if not (clearance_cells <= gx < w - clearance_cells and clearance_cells <= gy < h - clearance_cells):
            return False, 'Point out of safe map bounds'
        for dy in range(-clearance_cells, clearance_cells + 1):
            row = (gy + dy) * w
            for dx in range(-clearance_cells, clearance_cells + 1):
                if m.data[row + gx + dx] != 0:
                    return False, 'Point too close to wall/obstacle (<0.25m)'
        return True, 'ok'

    def _clicked_cb(self, msg):
        x = float(msg.point.x)
        y = float(msg.point.y)
        now = time.time()

        with self.lock:
            if now - self.last_spawn_wall < 2.0:
                self.get_logger().warn('Ignoring rapid double-click (<2s).')
                return
            if self.next_robot_idx > self.max_robots:
                self.get_logger().warn(f'Reached max_robots={self.max_robots}; cannot spawn more.')
                return
            for px, py in self.spawned_points:
                if math.hypot(x - px, y - py) < 0.50:
                    self.get_logger().warn(f'Point ({x:.2f}, {y:.2f}) too close (<0.50m) to a recent spawn.')
                    return

        ok, reason = self._is_point_free(x, y, clearance_cells=5)
        if not ok:
            self.get_logger().warn(f'Cannot spawn at ({x:.2f}, {y:.2f}): {reason}')
            return

        with self.lock:
            robot_name = f'robot{self.next_robot_idx}'
            self.next_robot_idx += 1
            self.last_spawn_wall = now
            self.spawned_points.append((x, y))

        self.get_logger().info(f'Spawning dynamic {robot_name} at ({x:.2f}, {y:.2f})...')
        cmd = [
            'ros2', 'launch', 'mobile2_bot_description', 'spawn_one_runtime.launch.py',
            f'namespace:={robot_name}',
            f'x:={x:.3f}',
            f'y:={y:.3f}',
            'yaw:=0.0',
            'use_sim_time:=true',
            f'use_composition:={"True" if self.use_composition else "False"}',
            f'visualize_lidar:={"true" if self.visualize_lidar else "false"}',
        ]
        log_f = open(f'/tmp/spawn_{robot_name}.log', 'w')
        proc = subprocess.Popen(cmd, stdout=log_f, stderr=subprocess.STDOUT, start_new_session=True)
        with self.lock:
            self.spawned_procs.append((robot_name, proc, log_f))

        threading.Thread(target=self._announce_after_spawn, args=(robot_name, x, y), daemon=True).start()

    def _announce_after_spawn(self, robot_name, x, y):
        # Allow spawn_entity + robot_state_publisher to register in Gazebo before dispatcher polls AMCL/Nav2
        time.sleep(3.5)
        if not rclpy.ok():
            return
        payload = String()
        payload.data = json.dumps({'name': robot_name, 'x': x, 'y': y, 'yaw': 0.0})
        self.add_robot_pub.publish(payload)
        self.get_logger().info(f'Announced {robot_name} to swarm at spawn=({x:.2f}, {y:.2f}).')

    def shutdown_children(self):
        with self.lock:
            procs = list(self.spawned_procs)
            self.spawned_procs.clear()
        for name, proc, log_f in procs:
            try:
                if proc.poll() is None:
                    os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                    proc.wait(timeout=3.0)
            except Exception:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    pass
            try:
                log_f.close()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = DynamicRobotSpawner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_children()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
