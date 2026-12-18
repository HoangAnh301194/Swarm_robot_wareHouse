import json
import math
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import String
import tf2_ros


class CoverageGridServer(Node):

    def __init__(self):
        super().__init__('coverage_grid_server')

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        if not self.get_parameter('use_sim_time').value:
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        self.declare_parameter('robots', ['robot1', 'robot2'])
        self.robots = list(self.get_parameter('robots').value)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.lock = threading.Lock()
        self.map_qos = map_qos
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.create_subscription(
            String,
            '/swarm/add_robot',
            self._add_robot_cb,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )

        self.poses = {r: None for r in self.robots}
        self.prev_poses = {r: None for r in self.robots}
        self._amcl_subs = {}
        for r in self.robots:
            self._amcl_subs[r] = self.create_subscription(
                PoseWithCovarianceStamped,
                f'/{r}/amcl_pose',
                lambda msg, name=r: self._pose_cb(name, msg),
                map_qos,
            )

        self.pub = self.create_publisher(OccupancyGrid, '/coverage_grid', map_qos)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.traj_pubs = {}
        self.trajectories = {}
        self.last_traj_xy = {}
        for r in self.robots:
            self.traj_pubs[r] = self.create_publisher(Path, f'/{r}/trajectory', map_qos)
            path_msg = Path()
            path_msg.header.frame_id = 'map'
            self.trajectories[r] = path_msg
            self.last_traj_xy[r] = None

        self.static_map_data = None
        self.coverage_data = None
        self.width = 0
        self.height = 0
        self.resolution = 0.0
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.grid_dirty = False
        self.last_pub_wall = 0.0

        self.create_timer(0.15, self.timer_callback)
        self.create_timer(0.15, self.trajectory_timer_callback)
        self.get_logger().info(
            f'Coverage Grid Server Started for robots={self.robots} (use_sim_time=True). Waiting for /map...'
        )

    def map_callback(self, msg):
        if self.coverage_data is None:
            self.width = msg.info.width
            self.height = msg.info.height
            self.resolution = msg.info.resolution
            self.origin_x = msg.info.origin.position.x
            self.origin_y = msg.info.origin.position.y

            self.static_map_data = list(msg.data)
            # 0 = unvisited free cell, 100 = covered free cell, -1 = non-floor (wall/unknown)
            self.coverage_data = [0 if v == 0 else -1 for v in self.static_map_data]
            self.grid_dirty = True
            floor_count = sum(1 for v in self.static_map_data if v == 0)
            self.get_logger().info(
                f'Map Received! Size: {self.width}x{self.height}, free floor cells: {floor_count}'
            )

    def _add_robot_cb(self, msg):
        try:
            info = json.loads(msg.data)
            r = str(info['name'])
        except Exception:
            return
        with self.lock:
            if r in self.robots:
                return
            self.robots.append(r)
            self.poses[r] = None
            self.prev_poses[r] = None
            self.traj_pubs[r] = self.create_publisher(Path, f'/{r}/trajectory', self.map_qos)
            path_msg = Path()
            path_msg.header.frame_id = 'map'
            self.trajectories[r] = path_msg
            self.last_traj_xy[r] = None
            self._amcl_subs[r] = self.create_subscription(
                PoseWithCovarianceStamped,
                f'/{r}/amcl_pose',
                lambda m, name=r: self._pose_cb(name, m),
                self.map_qos,
            )
        self.get_logger().info(f'Added dynamic robot {r} to CoverageGridServer.')

    def _pose_cb(self, robot_name, msg):
        self.poses[robot_name] = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _get_live_pose(self, robot_name):
        try:
            tf = self.tf_buffer.lookup_transform('map', f'{robot_name}base_link', Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            return (t.x, t.y, 0.0, q.x, q.y, q.z, q.w)
        except Exception:
            amcl_xy = self.poses.get(robot_name)
            if amcl_xy is not None:
                return (amcl_xy[0], amcl_xy[1], 0.0, 0.0, 0.0, 0.0, 1.0)
            return None

    def trajectory_timer_callback(self):
        now = self.get_clock().now().to_msg()
        with self.lock:
            robots_snap = list(self.robots)
        for r in robots_snap:
            live = self._get_live_pose(r)
            if live is None:
                continue
            x, y, z, qx, qy, qz, qw = live
            with self.lock:
                last_xy = self.last_traj_xy.get(r)
                path_msg = self.trajectories.get(r)
                pub = self.traj_pubs.get(r)
            if path_msg is None or pub is None:
                continue
            if last_xy is None or math.hypot(x - last_xy[0], y - last_xy[1]) >= 0.05:
                ps = PoseStamped()
                ps.header.frame_id = 'map'
                ps.header.stamp = now
                ps.pose.position.x = x
                ps.pose.position.y = y
                ps.pose.position.z = z
                ps.pose.orientation.x = qx
                ps.pose.orientation.y = qy
                ps.pose.orientation.z = qz
                ps.pose.orientation.w = qw
                path_msg.poses.append(ps)
                with self.lock:
                    self.last_traj_xy[r] = (x, y)
                path_msg.header.stamp = now
                pub.publish(path_msg)

    def timer_callback(self):
        if self.coverage_data is None:
            return

        with self.lock:
            robots_snap = list(self.robots)
        for r in robots_snap:
            live = self._get_live_pose(r)
            if live is not None:
                pose = (live[0], live[1])
                with self.lock:
                    p0 = self.prev_poses.get(r)
                    self.prev_poses[r] = pose
                self.paint_segment(p0, pose)

        if self.grid_dirty and (time.time() - self.last_pub_wall >= 0.20):
            self.publish_grid()
            self.grid_dirty = False
            self.last_pub_wall = time.time()

    def paint_segment(self, p0, p1):
        if p0 is None:
            self.paint_spot(p1[0], p1[1])
            return
        dx = p1[0] - p0[0]
        dy = p1[1] - p0[1]
        dist = math.hypot(dx, dy)
        step = max(self.resolution * 0.5, 0.025)
        steps = max(1, int(math.ceil(dist / step)))
        for s in range(steps + 1):
            t = s / steps
            self.paint_spot(p0[0] + t * dx, p0[1] + t * dy)

    def paint_spot(self, x, y):
        if self.coverage_data is None or self.static_map_data is None:
            return

        grid_x = int((x - self.origin_x) / self.resolution)
        grid_y = int((y - self.origin_y) / self.resolution)

        # Circular under-chassis brush r=0.158m (diameter 0.316m inside 0.36m wide robot body)
        brush_radius = 3
        for i in range(-brush_radius, brush_radius + 1):
            for j in range(-brush_radius, brush_radius + 1):
                if i * i + j * j > 10:
                    continue
                check_x = grid_x + i
                check_y = grid_y + j
                if 0 <= check_x < self.width and 0 <= check_y < self.height:
                    index = check_y * self.width + check_x
                    if self.static_map_data[index] == 0 and self.coverage_data[index] != 100:
                        self.coverage_data[index] = 100
                        self.grid_dirty = True

    def publish_grid(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y

        msg.data = self.coverage_data
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CoverageGridServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
