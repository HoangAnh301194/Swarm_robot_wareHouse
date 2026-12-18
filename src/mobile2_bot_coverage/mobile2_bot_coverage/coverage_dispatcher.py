from collections import deque
import heapq
import json
import math
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import Empty
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray

try:
    from mobile2_bot_description.fleet_config import DEFAULT_DOCKS, DEFAULT_FLEET, get_docks, get_fleet
    DEFAULT_INITIAL_POSES = {name: (x, y) for name, x, y, _ in DEFAULT_FLEET}
except Exception:
    DEFAULT_INITIAL_POSES = {
        'robot1': (0.0, 0.0),
        'robot2': (0.5, 3.0),
        'robot3': (0.8, 7.5),
        'robot4': (4.3, 8.8),
    }
    DEFAULT_DOCKS = {
        'robot1': (-0.62, -0.82, 0.0, 0.35),
        'robot2': (7.68, 9.20, 0.0, 0.35),
        'robot3': (2.60, 11.05, 0.0, 0.35),
        'robot4': (4.30, 8.80, 0.0, 0.35),
    }
    def get_fleet(n, profile='room'):
        return list((k, v[0], v[1], 0.0) for k, v in DEFAULT_INITIAL_POSES.items())[:n]
    def get_docks(profile='room'):
        return DEFAULT_DOCKS


def _normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class RobotNavHandle:
    """Thread-safe async NavigateToPose client wrapper for one robot."""

    def __init__(self, node, name, namespace, cb_group):
        self.node = node
        self.name = name
        self.namespace = namespace
        self.client = ActionClient(
            node, NavigateToPose, f'/{namespace}/navigate_to_pose', callback_group=cb_group
        )
        self.current_idx = None
        self.goal_handle = None
        self.send_future = None
        self.result_future = None
        self.busy = False
        self.last_status = None
        self.goal_sent_wall = 0.0
        self.cooldown_until = 0.0
        self.goal_seq = 0

    def send_goal(self, pose_stamped, idx):
        self.goal_seq += 1
        seq = self.goal_seq
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose_stamped
        self.current_idx = idx
        self.goal_handle = None
        self.result_future = None
        self.last_status = None
        self.goal_sent_wall = time.time()
        self.busy = True
        self.send_future = self.client.send_goal_async(goal_msg)
        self.send_future.add_done_callback(lambda fut, s=seq: self._on_goal_response(fut, s))

    def _on_goal_response(self, future, seq=None):
        if seq is not None and seq != self.goal_seq:
            return
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.node.get_logger().warn(f'{self.name} send_goal error: {exc}')
            self.last_status = GoalStatus.STATUS_ABORTED
            self.busy = False
            return

        if not goal_handle.accepted:
            self.node.get_logger().warn(f'{self.name} goal rejected')
            self.last_status = GoalStatus.STATUS_ABORTED
            self.busy = False
            return

        self.goal_handle = goal_handle
        self.result_future = goal_handle.get_result_async()
        self.result_future.add_done_callback(lambda fut, s=seq: self._on_result(fut, s))

    def _on_result(self, future, seq=None):
        if seq is not None and seq != self.goal_seq:
            return
        try:
            res = future.result()
            self.last_status = res.status
        except Exception as exc:
            self.node.get_logger().warn(f'{self.name} result error: {exc}')
            self.last_status = GoalStatus.STATUS_ABORTED
        finally:
            self.busy = False

    def cancel(self):
        if self.goal_handle is not None and self.busy:
            self.goal_handle.cancel_goal_async()


class MultiRobotDispatcher(Node):
    def __init__(self):
        super().__init__('multi_robot_dispatcher')

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        if not self.get_parameter('use_sim_time').value:
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        self.declare_parameter('robots', ['robot1', 'robot2'])
        self.robots = list(self.get_parameter('robots').value)
        self.declare_parameter('map_profile', 'room')
        self.map_profile = str(self.get_parameter('map_profile').value)
        self._profile_docks = get_docks(self.map_profile)
        self._profile_init_poses = {name: (x, y) for name, x, y, _ in get_fleet(4, self.map_profile)}
        self.declare_parameter('dock_half_size', 0.35)
        self.dock_half_size = float(self.get_parameter('dock_half_size').value)

        self.sub_cb_group = ReentrantCallbackGroup()
        self.ctrl_cb_group = MutuallyExclusiveCallbackGroup()

        map_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.map_qos = map_qos
        self.create_subscription(
            OccupancyGrid, '/coverage_grid', self.coverage_cb, map_qos, callback_group=self.sub_cb_group
        )
        self.create_subscription(
            OccupancyGrid, '/map', self.static_map_cb, map_qos, callback_group=self.sub_cb_group
        )
        self.create_subscription(
            String,
            '/swarm/add_robot',
            self._add_robot_cb,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
            callback_group=self.sub_cb_group,
        )
        self.dock_marker_pub = self.create_publisher(MarkerArray, '/charging_docks', map_qos)
        self.pass2_pub = self.create_publisher(OccupancyGrid, '/coverage_grid_pass2', map_qos)
        self.pass2_dirty = False
        self.last_pass2_pub_wall = 0.0

        self.handles = {}
        self.poses = {}
        self.headings = {}
        self.sweep_dirs = {}
        self.y_dirs = {}
        self.v_sweep_dirs = {}
        self.x_dirs = {}
        self.zone_bounds = {}
        self.zone_masks = {}
        self.robot_phase = {}
        self.queued_cleanup_goals = {}
        self.queued_lane_handoff = {}
        self.cleanup_tried = set()
        self.perim_tried = set()
        self.perim_entry_attempts = {}
        self.dock_stations = {}
        self.dock_retries = {}
        self.align_ok_count = {}
        self.align_start_wall = {}
        self.cmd_vel_pubs = {}
        self.prev_pass2_poses = {}
        self.init_pubs = {}

        for i, r in enumerate(self.robots):
            short_name = f'R{i + 1}'
            self.handles[r] = RobotNavHandle(self, short_name, r, self.sub_cb_group)
            self.poses[r] = None
            self.headings[r] = None
            self.sweep_dirs[r] = 1 if i % 2 == 0 else -1
            self.y_dirs[r] = -1 if i == 0 else 1
            self.v_sweep_dirs[r] = 1 if i % 2 == 0 else -1
            self.x_dirs[r] = 1
            self.robot_phase[r] = 'PASS1_H'
            self.queued_cleanup_goals[r] = None
            self.queued_lane_handoff[r] = None
            dx, dy, dyaw, dhalf = self._profile_docks.get(r, (0.0, 0.0, 0.0, self.dock_half_size))
            self.dock_stations[r] = (dx, dy, dyaw, self.dock_half_size if self.dock_half_size > 0 else dhalf)
            self.dock_retries[r] = 0
            self.align_ok_count[r] = 0
            self.align_start_wall[r] = 0.0
            self.prev_pass2_poses[r] = None
            self.cmd_vel_pubs[r] = self.create_publisher(Twist, f'/{r}/cmd_vel', 10)
            self.init_pubs[r] = self.create_publisher(PoseWithCovarianceStamped, f'/{r}/initialpose', 10)
            self.create_subscription(
                PoseWithCovarianceStamped,
                f'/{r}/amcl_pose',
                lambda msg, name=r: self._pose_cb(name, msg),
                map_qos,
                callback_group=self.sub_cb_group,
            )

        self.coverage_data = None
        self.pass2_data = None
        self.static_map_data = None
        self.floor_indices = []
        self.reachable_indices = []
        self.safe_goal_mask = []
        self.turn_safe_mask = []
        self.perim_ring_mask = []
        self.map_info = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.lock = threading.RLock()
        self.reserved_indices = set()
        self.fail_counts = {}
        self.blacklisted = set()

        self.mission_done = False
        self.last_log_wall = 0.0
        self.last_dock_pub_wall = 0.0

        self.nav_initialized = False
        self.robot_ready = {r: True for r in self.robots}
        self._lifecycle_clients = {}
        self._stack_node_clients = {}
        self._last_goal_idx = {}
        self._same_goal_streak = {}
        self._nomotion_clients = {
            r: self.create_client(Empty, f'/{r}/request_nomotion_update', callback_group=self.sub_cb_group)
            for r in self.robots
        }
        self._last_tf_refresh = {r: 0.0 for r in self.robots}
        nav_nodes = (
            'controller_server',
            'smoother_server',
            'planner_server',
            'behavior_server',
            'bt_navigator',
            'waypoint_follower',
            'velocity_smoother',
        )
        lifecycle_services = ['/map_server/get_state']
        self._stack_node_clients['/map_server'] = [(
            '/map_server',
            self.create_client(GetState, '/map_server/get_state', callback_group=self.sub_cb_group),
            self.create_client(ChangeState, '/map_server/change_state', callback_group=self.sub_cb_group),
        )]
        for r in self.robots:
            lifecycle_services.append(f'/{r}/amcl/get_state')
            lifecycle_services.append(f'/{r}/bt_navigator/get_state')
            self._stack_node_clients[f'/{r}/amcl'] = [(
                f'/{r}/amcl',
                self.create_client(GetState, f'/{r}/amcl/get_state', callback_group=self.sub_cb_group),
                self.create_client(ChangeState, f'/{r}/amcl/change_state', callback_group=self.sub_cb_group),
            )]
            self._stack_node_clients[f'/{r}/bt_navigator'] = [
                (
                    f'/{r}/{n}',
                    self.create_client(GetState, f'/{r}/{n}/get_state', callback_group=self.sub_cb_group),
                    self.create_client(ChangeState, f'/{r}/{n}/change_state', callback_group=self.sub_cb_group),
                )
                for n in nav_nodes
            ]
        for srv in lifecycle_services:
            node_base = srv.rsplit('/', 1)[0]
            self._lifecycle_clients[srv] = (
                self.create_client(GetState, srv, callback_group=self.sub_cb_group),
                self.create_client(ChangeState, f'{node_base}/change_state', callback_group=self.sub_cb_group),
            )

        threading.Thread(target=self._wait_for_nav2, daemon=True).start()

        self.timer = self.create_timer(0.05, self.control_loop, callback_group=self.ctrl_cb_group)
        self.pass2_timer = self.create_timer(0.15, self._paint_pass2_cb, callback_group=self.sub_cb_group)
        self.align_timer = self.create_timer(0.05, self._dock_align_cb, callback_group=self.sub_cb_group)
        self._publish_dock_markers()
        self.get_logger().info(
            f'Swarm Dispatcher Started for robots={self.robots} (H+V 2-pass + Row/Col cleanup + Square Dock).'
        )

    def _call_sync_short(self, client, req, timeout_sec=5.0):
        if client is None or not client.wait_for_service(timeout_sec=0.5):
            return None
        fut = client.call_async(req)
        deadline = time.time() + timeout_sec
        while rclpy.ok() and not fut.done() and time.time() < deadline:
            time.sleep(0.05)
        return fut.result() if fut.done() else None

    def _recover_stack_direct(self, node_base):
        nodes = self._stack_node_clients.get(node_base, [])
        for name, get_cli, chg_cli in nodes:
            res = self._call_sync_short(get_cli, GetState.Request(), timeout_sec=2.0)
            if res is None:
                continue
            state = res.current_state.label
            if state == 'unconfigured':
                self.get_logger().warn(f'Direct CONFIGURE {name}...')
                creq = ChangeState.Request()
                creq.transition.id = Transition.TRANSITION_CONFIGURE
                self._call_sync_short(chg_cli, creq, timeout_sec=5.0)
                res = self._call_sync_short(get_cli, GetState.Request(), timeout_sec=2.0)
                state = res.current_state.label if res is not None else state
            if state == 'inactive':
                self.get_logger().warn(f'Direct ACTIVATE {name}...')
                areq = ChangeState.Request()
                areq.transition.id = Transition.TRANSITION_ACTIVATE
                self._call_sync_short(chg_cli, areq, timeout_sec=5.0)

    def _wait_for_lifecycle_active(self, service_name):
        client, _ = self._lifecycle_clients[service_name]
        node_base = service_name.rsplit('/', 1)[0]
        inactive_since = None
        unconfigured_since = None
        while rclpy.ok():
            if not client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f'Waiting for service {service_name}...', throttle_duration_sec=5.0)
                continue
            res = self._call_sync_short(client, GetState.Request(), timeout_sec=2.0)
            if res is not None:
                state = res.current_state.label
                if state == 'active':
                    self.get_logger().info(f'{service_name} is active')
                    return
                if state == 'inactive':
                    unconfigured_since = None
                    if inactive_since is None:
                        inactive_since = time.time()
                    elif time.time() - inactive_since > 6.0:
                        self.get_logger().warn(f'{node_base} stuck inactive >6s, recovering full stack...')
                        self._recover_stack_direct(node_base)
                        inactive_since = time.time()
                elif state == 'unconfigured':
                    inactive_since = None
                    if unconfigured_since is None:
                        unconfigured_since = time.time()
                    elif time.time() - unconfigured_since > 8.0:
                        self.get_logger().warn(
                            f'{node_base} stuck unconfigured >8s, recovering stack directly...'
                        )
                        self._recover_stack_direct(node_base)
                        unconfigured_since = time.time()
                else:
                    inactive_since = None
                    unconfigured_since = None
                self.get_logger().info(
                    f'{service_name} state={state}, waiting for active...',
                    throttle_duration_sec=5.0,
                )
            time.sleep(0.5)

    def _is_tf_fresh(self, robot_name, min_margin_sec=1.5):
        try:
            tf = self.tf_buffer.lookup_transform('map', f'{robot_name}odom', Time())
            now_ns = self.get_clock().now().nanoseconds
            tf_ns = Time.from_msg(tf.header.stamp).nanoseconds
            return tf_ns >= now_ns + int(min_margin_sec * 1e9)
        except Exception:
            return False

    def _refresh_amcl_tf(self, robot_name):
        cli = self._nomotion_clients.get(robot_name)
        if cli is not None and cli.wait_for_service(timeout_sec=0.3):
            cli.call_async(Empty.Request())

    def _wait_for_nav2(self):
        self.get_logger().info(f'Waiting for {len(self.robots)} robots AMCL, Nav2, and action servers...')
        services = ['/map_server/get_state']
        for r in self.robots:
            services.append(f'/{r}/amcl/get_state')
            services.append(f'/{r}/bt_navigator/get_state')
        for srv in services:
            self._wait_for_lifecycle_active(srv)
        for r in self.robots:
            self._recover_stack_direct(f'/{r}/bt_navigator')

        while rclpy.ok():
            if all(h.client.wait_for_server(timeout_sec=1.0) for h in self.handles.values()):
                break
            self.get_logger().info('Waiting for navigate_to_pose action servers...', throttle_duration_sec=5.0)

        while rclpy.ok():
            with self.lock:
                ready = (
                    self.static_map_data is not None
                    and self.coverage_data is not None
                    and self.map_info is not None
                )
            tf_ready = all(
                self.tf_buffer.can_transform('map', f'{r}base_link', Time())
                and self._is_tf_fresh(r, min_margin_sec=0.25)
                for r in self.robots
            )
            if ready and all(self.poses[r] is not None for r in self.robots) and tf_ready:
                break
            if ready:
                for r in self.robots:
                    if self.poses[r] is None and r in self._profile_init_poses:
                        ix, iy = self._profile_init_poses[r]
                        self.publish_initial_pose(self.init_pubs[r], ix, iy)
                    elif not self._is_tf_fresh(r, min_margin_sec=0.25):
                        self._refresh_amcl_tf(r)
            time.sleep(0.5)

        self.nav_initialized = True
        self._rebalance_2d_zones(uncovered_only=False)
        self.get_logger().info('All robots Nav2, AMCL poses, and Coverage Grid Ready! Starting swarm coverage.')

    def _add_robot_cb(self, msg):
        try:
            info = json.loads(msg.data)
            r = str(info['name'])
            sx = float(info['x'])
            sy = float(info['y'])
            syaw = float(info.get('yaw', 0.0))
        except Exception as exc:
            self.get_logger().warn(f'Invalid /swarm/add_robot payload: {exc}')
            return

        nav_nodes = (
            'controller_server',
            'smoother_server',
            'planner_server',
            'behavior_server',
            'bt_navigator',
            'waypoint_follower',
            'velocity_smoother',
        )
        with self.lock:
            if r in self.robots:
                return
            idx = len(self.robots)
            short_name = f'R{idx + 1}'
            self.handles[r] = RobotNavHandle(self, short_name, r, self.sub_cb_group)
            self.poses[r] = None
            self.headings[r] = None
            self.sweep_dirs[r] = 1 if idx % 2 == 0 else -1
            self.y_dirs[r] = 1 if idx % 2 == 0 else -1
            self.v_sweep_dirs[r] = 1 if idx % 2 == 0 else -1
            self.x_dirs[r] = 1
            self.robot_phase[r] = 'PASS1_H'
            self.queued_cleanup_goals[r] = None
            self.queued_lane_handoff[r] = None
            # Return target for dynamically spawned robots is their initial spawn pose
            self.dock_stations[r] = (sx, sy, syaw, self.dock_half_size)
            self.dock_retries[r] = 0
            self.align_ok_count[r] = 0
            self.align_start_wall[r] = 0.0
            self.prev_pass2_poses[r] = None
            self.cmd_vel_pubs[r] = self.create_publisher(Twist, f'/{r}/cmd_vel', 10)
            self.init_pubs[r] = self.create_publisher(PoseWithCovarianceStamped, f'/{r}/initialpose', 10)
            self._nomotion_clients[r] = self.create_client(
                Empty, f'/{r}/request_nomotion_update', callback_group=self.sub_cb_group
            )
            self._last_tf_refresh[r] = 0.0
            self.create_subscription(
                PoseWithCovarianceStamped,
                f'/{r}/amcl_pose',
                lambda m, name=r: self._pose_cb(name, m),
                self.map_qos,
                callback_group=self.sub_cb_group,
            )
            self._stack_node_clients[f'/{r}/amcl'] = [(
                f'/{r}/amcl',
                self.create_client(GetState, f'/{r}/amcl/get_state', callback_group=self.sub_cb_group),
                self.create_client(ChangeState, f'/{r}/amcl/change_state', callback_group=self.sub_cb_group),
            )]
            self._stack_node_clients[f'/{r}/bt_navigator'] = [
                (
                    f'/{r}/{n}',
                    self.create_client(GetState, f'/{r}/{n}/get_state', callback_group=self.sub_cb_group),
                    self.create_client(ChangeState, f'/{r}/{n}/change_state', callback_group=self.sub_cb_group),
                )
                for n in nav_nodes
            ]
            for srv in (f'/{r}/amcl/get_state', f'/{r}/bt_navigator/get_state'):
                node_base = srv.rsplit('/', 1)[0]
                self._lifecycle_clients[srv] = (
                    self.create_client(GetState, srv, callback_group=self.sub_cb_group),
                    self.create_client(ChangeState, f'{node_base}/change_state', callback_group=self.sub_cb_group),
                )
            if self.map_info is not None:
                self.zone_bounds[r] = (0, self.map_info.height - 1)
            self.robot_ready[r] = False
            self.robots.append(r)

        self._publish_dock_markers()
        self.get_logger().info(
            f'Registered dynamic robot {short_name} ({r}) at ({sx:.2f}, {sy:.2f}); waiting for its Nav2 stack...'
        )
        threading.Thread(target=self._wait_for_single_robot, args=(r, sx, sy), daemon=True).start()

    def _wait_for_single_robot(self, r, sx, sy):
        for srv in (f'/{r}/amcl/get_state', f'/{r}/bt_navigator/get_state'):
            self._wait_for_lifecycle_active(srv)
        self._recover_stack_direct(f'/{r}/bt_navigator')
        while rclpy.ok():
            if self.handles[r].client.wait_for_server(timeout_sec=1.0):
                break
        while rclpy.ok():
            tf_ok = (
                self.tf_buffer.can_transform('map', f'{r}base_link', Time())
                and self._is_tf_fresh(r, min_margin_sec=0.25)
            )
            if self.poses.get(r) is not None and tf_ok:
                break
            if self.poses.get(r) is None:
                self.publish_initial_pose(self.init_pubs[r], sx, sy)
            else:
                self._refresh_amcl_tf(r)
            time.sleep(0.5)
        self.robot_ready[r] = True
        self._rebalance_2d_zones(uncovered_only=True)
        self.get_logger().info(f'{self.handles[r].name} ({r}) Nav2/AMCL ready -> joining live swarm with 2D rebalanced zones!')

    def publish_initial_pose(self, publisher, x, y):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.w = 1.0
        publisher.publish(msg)
        self.get_logger().info(f'Published Initial Pose at ({x}, {y})')

    def _publish_dock_markers(self):
        palette = [
            ColorRGBA(r=1.0, g=0.30, b=0.20, a=1.0),
            ColorRGBA(r=0.20, g=0.88, b=0.35, a=1.0),
            ColorRGBA(r=0.20, g=0.65, b=1.0, a=1.0),
            ColorRGBA(r=1.0, g=0.80, b=0.15, a=1.0),
        ]
        arr = MarkerArray()
        stamp = Time().to_msg()
        for idx, r in enumerate(self.robots):
            dx, dy, dyaw, half = self.dock_stations[r]
            col = palette[idx % len(palette)]

            pad = Marker()
            pad.header.frame_id = 'map'
            pad.header.stamp = stamp
            pad.ns = 'charging_docks'
            pad.id = idx * 4
            pad.type = Marker.CUBE
            pad.action = Marker.ADD
            pad.pose.position.x = dx
            pad.pose.position.y = dy
            pad.pose.position.z = 0.004
            pad.pose.orientation.w = 1.0
            pad.scale.x = half * 2.0
            pad.scale.y = half * 2.0
            pad.scale.z = 0.006
            pad.color = ColorRGBA(r=col.r, g=col.g, b=col.b, a=0.28)
            arr.markers.append(pad)

            border = Marker()
            border.header.frame_id = 'map'
            border.header.stamp = stamp
            border.ns = 'charging_docks'
            border.id = idx * 4 + 1
            border.type = Marker.LINE_STRIP
            border.action = Marker.ADD
            border.pose.orientation.w = 1.0
            border.scale.x = 0.035
            border.color = col
            corners = [
                (dx - half, dy - half),
                (dx + half, dy - half),
                (dx + half, dy + half),
                (dx - half, dy + half),
                (dx - half, dy - half),
            ]
            border.points = [Point(x=cx, y=cy, z=0.015) for cx, cy in corners]
            arr.markers.append(border)

            text = Marker()
            text.header.frame_id = 'map'
            text.header.stamp = stamp
            text.ns = 'charging_docks'
            text.id = idx * 4 + 3
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = dx
            text.pose.position.y = dy - half - 0.16
            text.pose.position.z = 0.22
            text.pose.orientation.w = 1.0
            text.scale.z = 0.22
            text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)
            text.text = f'DOCK R{idx + 1}'
            arr.markers.append(text)

        self.dock_marker_pub.publish(arr)

    def coverage_cb(self, msg):
        with self.lock:
            self.coverage_data = list(msg.data)
            if self.map_info is None:
                self.map_info = msg.info

    def static_map_cb(self, msg):
        with self.lock:
            self.static_map_data = list(msg.data)
            self.floor_indices = [i for i, v in enumerate(self.static_map_data) if v == 0]
            if self.pass2_data is None:
                self.pass2_data = [0 if v == 0 else -1 for v in self.static_map_data]
            self.map_info = msg.info
            w, h = msg.info.width, msg.info.height
            buf = 6
            buf_turn = 8
            sdata = self.static_map_data
            mask = [False] * (w * h)
            turn_mask = [False] * (w * h)
            for idx in self.floor_indices:
                cx, cy = idx % w, idx // w
                if cx < buf or cx >= w - buf or cy < buf or cy >= h - buf:
                    continue
                ok = True
                for dy in range(-buf, buf + 1):
                    row = (cy + dy) * w
                    for dx in range(-buf, buf + 1):
                        if sdata[row + cx + dx] != 0:
                            ok = False
                            break
                    if not ok:
                        break
                mask[idx] = ok
                if ok:
                    t_ok = (cx >= buf_turn and cx < w - buf_turn and cy >= buf_turn and cy < h - buf_turn)
                    if t_ok:
                        for dy in range(-buf_turn, buf_turn + 1):
                            row = (cy + dy) * w
                            for dx in range(-buf_turn, buf_turn + 1):
                                if abs(dx) <= buf and abs(dy) <= buf:
                                    continue
                                if sdata[row + cx + dx] != 0:
                                    t_ok = False
                                    break
                            if not t_ok:
                                break
                    turn_mask[idx] = t_ok
            self.safe_goal_mask = mask
            self.turn_safe_mask = turn_mask
            self.perim_ring_mask = [mask[i] and not turn_mask[i] for i in range(w * h)]

            br = 3
            reach_mask = [False] * (w * h)
            for idx in self.floor_indices:
                if not mask[idx]:
                    continue
                cx, cy = idx % w, idx // w
                for dy in range(-br, br + 1):
                    ny = cy + dy
                    if 0 <= ny < h:
                        row = ny * w
                        for dx in range(-br, br + 1):
                            if dx * dx + dy * dy > 10:
                                continue
                            nx = cx + dx
                            if 0 <= nx < w and sdata[row + nx] == 0:
                                reach_mask[row + nx] = True
            self.reachable_indices = [i for i in self.floor_indices if reach_mask[i]]
        self._rebalance_2d_zones(uncovered_only=False)
        self._publish_pass2_grid(force=True)

    def _rebalance_2d_zones(self, uncovered_only=False, custom_poses=None):
        """Balanced Multi-Source BFS 2D partition over (x, y) anchored at each robot's position."""
        with self.lock:
            if not self.static_map_data or self.map_info is None or not self.floor_indices:
                return
            w, h = self.map_info.width, self.map_info.height
            res = self.map_info.resolution
            ox, oy = self.map_info.origin.position.x, self.map_info.origin.position.y
            sdata = self.static_map_data
            cov = self.coverage_data if (uncovered_only and self.coverage_data is not None) else None
            active = [
                r for r in self.robots
                if self.robot_ready.get(r, True)
                and self.robot_phase.get(r) not in ('DOCKING_NAV', 'DOCKING_ALIGN', 'DOCKED')
            ]
            if not active:
                active = list(self.robots)

            snap_pool = self.reachable_indices if self.reachable_indices else self.floor_indices
            reach_set = set(snap_pool)
            seeds = []
            for i, r in enumerate(active):
                pose = None
                if custom_poses and r in custom_poses:
                    pose = custom_poses[r]
                else:
                    pose = self._get_live_pose_xy(r) or self.poses.get(r) or self._profile_init_poses.get(r)
                if pose is None:
                    continue
                idx = self.pose_to_index(pose[0], pose[1])
                if idx is None or idx not in reach_set:
                    # Snap to nearest reachable floor cell so seeds never land in wall cracks/pockets
                    gx = max(0, min(w - 1, int((pose[0] - ox) / res)))
                    gy = max(0, min(h - 1, int((pose[1] - oy) / res)))
                    best_i, best_d = None, 1e18
                    for fi in snap_pool:
                        fx, fy = fi % w, fi // w
                        d = (fx - gx) ** 2 + (fy - gy) ** 2
                        if d < best_d:
                            best_d, best_i = d, fi
                    idx = best_i
                if idx is not None:
                    seeds.append((r, idx))

            if not seeds:
                return

            n_rob = len(seeds)
            target_cells = (
                sum(1 for fi in self.floor_indices if cov is None or cov[fi] == 0) / max(1, n_rob)
            )
            target_cells = max(1.0, target_cells)

            masks = {r: [False] * (w * h) for r in self.robots}
            owner = [-1] * (w * h)
            counts = [0] * n_rob
            heap = []
            seq = 0
            for ri, (_, s_idx) in enumerate(seeds):
                if owner[s_idx] == -1:
                    owner[s_idx] = ri
                    masks[seeds[ri][0]][s_idx] = True
                    counts[ri] += 1
                    heapq.heappush(heap, (0.0, 0, seq, ri, s_idx))
                    seq += 1

            while heap:
                _, dist, _, ri, curr = heapq.heappop(heap)
                cx, cy = curr % w, curr // w
                ndist = dist + 1
                rname = seeds[ri][0]
                for nx, ny in ((cx + 1, cy), (cx - 1, cy), (cx, cy + 1), (cx, cy - 1)):
                    if 0 <= nx < w and 0 <= ny < h:
                        n_idx = ny * w + nx
                        if owner[n_idx] == -1 and sdata[n_idx] == 0:
                            owner[n_idx] = ri
                            masks[rname][n_idx] = True
                            if cov is None or cov[n_idx] == 0:
                                counts[ri] += 1
                            # Smooth area-balancing weight keeps regions equal-area & obstacle-aware
                            prio = ndist * (1.0 + 0.75 * (counts[ri] / target_cells))
                            heapq.heappush(heap, (prio, ndist, seq, ri, n_idx))
                            seq += 1

            # Any disconnected pocket falls back to nearest seed robot
            for fi in self.floor_indices:
                if owner[fi] == -1 and seeds:
                    fx, fy = fi % w, fi // w
                    best_ri = min(
                        range(n_rob),
                        key=lambda ri: (fx - (seeds[ri][1] % w)) ** 2 + (fy - (seeds[ri][1] // w)) ** 2,
                    )
                    masks[seeds[best_ri][0]][fi] = True
                    counts[best_ri] += 1

            self.zone_masks = masks
            summary = []
            for ri, (rname, _) in enumerate(seeds):
                xs = [ox + (fi % w) * res for fi in self.floor_indices if masks[rname][fi]]
                ys = [oy + (fi // w) * res for fi in self.floor_indices if masks[rname][fi]]
                if xs and ys:
                    summary.append(
                        f'{rname}:{counts[ri]}c(x=[{min(xs):.1f},{max(xs):.1f}],y=[{min(ys):.1f},{max(ys):.1f}])'
                    )
            self.get_logger().info(f'2D Balanced Zones (uncovered_only={uncovered_only}): {", ".join(summary)}')

    def _pose_cb(self, robot_name, msg):
        self.poses[robot_name] = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.headings[robot_name] = (math.cos(yaw), math.sin(yaw))

    def _get_live_pose_xy(self, robot_name):
        try:
            t = self.tf_buffer.lookup_transform('map', f'{robot_name}base_link', Time())
            return (t.transform.translation.x, t.transform.translation.y)
        except Exception:
            return self.poses.get(robot_name)

    def _get_live_pose_xy_yaw(self, robot_name):
        try:
            tf = self.tf_buffer.lookup_transform('map', f'{robot_name}base_link', Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return (t.x, t.y, yaw)
        except Exception:
            xy = self.poses.get(robot_name)
            hd = self.headings.get(robot_name)
            if xy is not None and hd is not None:
                return (xy[0], xy[1], math.atan2(hd[1], hd[0]))
            return None

    def _publish_pass2_grid(self, force=False):
        with self.lock:
            if self.pass2_data is None or self.map_info is None:
                return
            now_wall = time.time()
            if not force and (not self.pass2_dirty or (now_wall - self.last_pass2_pub_wall) < 0.35):
                return
            msg = OccupancyGrid()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'map'
            msg.info = self.map_info
            msg.data = [99 if v == 100 else 0 for v in self.pass2_data]
            self.pass2_dirty = False
            self.last_pass2_pub_wall = now_wall
        self.pass2_pub.publish(msg)

    def _paint_pass2_spot(self, x, y):
        if self.pass2_data is None or self.static_map_data is None or self.map_info is None:
            return
        w, h = self.map_info.width, self.map_info.height
        res = self.map_info.resolution
        ox, oy = self.map_info.origin.position.x, self.map_info.origin.position.y
        gx = int((x - ox) / res)
        gy = int((y - oy) / res)
        brush_radius = 3
        for dy in range(-brush_radius, brush_radius + 1):
            ny = gy + dy
            if not (0 <= ny < h):
                continue
            row = ny * w
            for dx in range(-brush_radius, brush_radius + 1):
                if dx * dx + dy * dy > 10:
                    continue
                nx = gx + dx
                if 0 <= nx < w:
                    idx = row + nx
                    if self.static_map_data[idx] == 0 and self.pass2_data[idx] != 100:
                        self.pass2_data[idx] = 100
                        self.pass2_dirty = True

    def _paint_pass2_cb(self):
        if self.mission_done or not self.nav_initialized:
            return
        with self.lock:
            if self.pass2_data is None or self.map_info is None:
                return
            step = max(self.map_info.resolution * 0.5, 0.025)
            for r in self.robots:
                if self.robot_phase.get(r) not in ('PASS2_V', 'PASS2_V_ASSIST', 'PERIM_PASS', 'CLEANUP_RC'):
                    continue
                pose = self._get_live_pose_xy(r)
                if pose is None:
                    continue
                p0 = self.prev_pass2_poses.get(r)
                if p0 is None:
                    self._paint_pass2_spot(pose[0], pose[1])
                else:
                    dx = pose[0] - p0[0]
                    dy = pose[1] - p0[1]
                    dist = math.hypot(dx, dy)
                    steps = max(1, int(math.ceil(dist / step)))
                    for s in range(steps + 1):
                        t = s / steps
                        self._paint_pass2_spot(p0[0] + t * dx, p0[1] + t * dy)
                self.prev_pass2_poses[r] = pose
        self._publish_pass2_grid(force=False)

    def _dock_align_cb(self):
        if self.mission_done:
            return
        for r in self.robots:
            if self.robot_phase.get(r) != 'DOCKING_ALIGN':
                continue
            pose = self._get_live_pose_xy_yaw(r)
            if pose is None:
                continue
            cur_x, cur_y, cur_yaw = pose
            dx, dy, dock_yaw, half = self.dock_stations[r]
            err = _normalize_angle(dock_yaw - cur_yaw)
            cmd = Twist()
            if abs(err) <= 0.04:
                self.cmd_vel_pubs[r].publish(cmd)
                self.align_ok_count[r] = self.align_ok_count.get(r, 0) + 1
                if self.align_ok_count[r] >= 8:
                    in_square = (abs(cur_x - dx) <= half and abs(cur_y - dy) <= half)
                    self.robot_phase[r] = 'DOCKED'
                    self.get_logger().info(
                        f'{self.handles[r].name} DOCKED at ({cur_x:.2f}, {cur_y:.2f}), '
                        f'yaw={math.degrees(cur_yaw):.1f} deg (target={math.degrees(dock_yaw):.1f} deg, '
                        f'err={math.degrees(err):.1f} deg, in_square={in_square})'
                    )
                continue

            if time.time() - self.align_start_wall.get(r, 0.0) > 25.0:
                self.cmd_vel_pubs[r].publish(cmd)
                in_square = (abs(cur_x - dx) <= half and abs(cur_y - dy) <= half)
                self.robot_phase[r] = 'DOCKED'
                self.get_logger().warn(
                    f'{self.handles[r].name} dock yaw align timeout at ({cur_x:.2f}, {cur_y:.2f}), '
                    f'yaw={math.degrees(cur_yaw):.1f} deg (err={math.degrees(err):.1f} deg, in_square={in_square})'
                )
                continue

            self.align_ok_count[r] = 0
            cmd.angular.z = math.copysign(max(0.10, min(0.60, abs(err) * 1.2)), err)
            self.cmd_vel_pubs[r].publish(cmd)

    def pose_to_index(self, x, y):
        if self.map_info is None:
            return None
        ox = self.map_info.origin.position.x
        oy = self.map_info.origin.position.y
        res = self.map_info.resolution
        w = self.map_info.width
        gx = int((x - ox) / res)
        gy = int((y - oy) / res)
        if 0 <= gx < w and 0 <= gy < self.map_info.height:
            return gy * w + gx
        return None

    def _is_cell_clear_of_peers(self, idx, other_indices, other_poses, min_goal_sep_m=1.6, min_robot_sep_m=1.1):
        if self.map_info is None:
            return True
        w = self.map_info.width
        res = self.map_info.resolution
        ox_map = self.map_info.origin.position.x
        oy_map = self.map_info.origin.position.y
        cx, cy = idx % w, idx // w
        wx = ox_map + (cx + 0.5) * res
        wy = oy_map + (cy + 0.5) * res

        if other_indices:
            min_sq = min_goal_sep_m * min_goal_sep_m
            res_sq = res * res
            for o_idx in other_indices:
                if o_idx is None:
                    continue
                ocx, ocy = o_idx % w, o_idx // w
                if ((cx - ocx) ** 2 + (cy - ocy) ** 2) * res_sq < min_sq:
                    return False

        if other_poses:
            min_r_sq = min_robot_sep_m * min_robot_sep_m
            for px, py in other_poses:
                if (wx - px) ** 2 + (wy - py) ** 2 < min_r_sq:
                    return False
        return True

    def _scan_axis_lane_segment(
        self, axis, start_cx, start_cy, direction, width, height, zone_mask,
        target_data, safe_mask, reserved, blacklisted, other_indices, other_poses,
        min_steps=6, max_steps=160, min_g_sep=1.6, min_r_sep=1.2
    ):
        """Walk along horizontal row (`axis='h'`) or vertical col (`axis='v'`) inside zone_mask."""
        best_idx = None
        best_step = 0
        last_safe_idx = None
        last_safe_step = 0
        for step in range(1, max_steps + 1):
            nx = start_cx + direction * step if axis == 'h' else start_cx
            ny = start_cy if axis == 'h' else start_cy + direction * step
            if nx < 0 or nx >= width or ny < 0 or ny >= height:
                break
            n_idx = ny * width + nx
            if (zone_mask is not None and not zone_mask[n_idx]) or not safe_mask[n_idx]:
                break
            if not self._is_cell_clear_of_peers(n_idx, other_indices, other_poses, min_g_sep, min_r_sep):
                break
            last_safe_idx = n_idx
            last_safe_step = step
            if target_data[n_idx] == 0 and n_idx not in reserved and n_idx not in blacklisted:
                if step >= min_steps:
                    best_idx = n_idx
                    best_step = step
        if (
            best_idx is not None
            and last_safe_idx is not None
            and (last_safe_step - best_step) <= 6
            and last_safe_idx not in reserved
            and last_safe_idx not in blacklisted
        ):
            return last_safe_idx
        return best_idx

    def _make_goal_pose(self, idx, from_xy=None, explicit_yaw=None):
        pose = self.index_to_pose(idx)
        if explicit_yaw is not None:
            pose.pose.orientation.z = math.sin(0.5 * explicit_yaw)
            pose.pose.orientation.w = math.cos(0.5 * explicit_yaw)
        elif from_xy is not None:
            dx = pose.pose.position.x - from_xy[0]
            dy = pose.pose.position.y - from_xy[1]
            if dx * dx + dy * dy > 1e-4:
                yaw = math.atan2(dy, dx)
                pose.pose.orientation.z = math.sin(0.5 * yaw)
                pose.pose.orientation.w = math.cos(0.5 * yaw)
        return pose

    def _count_lane_unvisited(self, axis, lane_coord, width, height, zone_mask, target_data, safe_mask, blacklisted):
        cnt = 0
        if axis == 'h':
            if not (0 <= lane_coord < height):
                return 0
            row = lane_coord * width
            for x in range(width):
                idx = row + x
                if (zone_mask is None or zone_mask[idx]) and safe_mask[idx] and target_data[idx] == 0 and idx not in blacklisted:
                    cnt += 1
        else:
            if not (0 <= lane_coord < width):
                return 0
            for y in range(height):
                idx = y * width + lane_coord
                if (zone_mask is None or zone_mask[idx]) and safe_mask[idx] and target_data[idx] == 0 and idx not in blacklisted:
                    cnt += 1
        return cnt

    def _find_axis_lane_goal(
        self, axis, robot_name, start_idx, start_cx, start_cy,
        zone_mask, width, height, res, target_data, static_data, safe_mask,
        turn_mask, reserved, blacklisted, other_indices, other_poses, strict_peers=True,
        assist_mode=False
    ):
        """Find boustrophedon lane goal along horizontal rows (`axis='h'`) or vertical columns (`axis='v'`)."""
        lane_step = 4  # 0.20m lane spacing
        sweep_map = self.sweep_dirs if axis == 'h' else self.v_sweep_dirs
        step_map = self.y_dirs if axis == 'h' else self.x_dirs
        sweep_dir = sweep_map.get(robot_name, 1)
        step_dir = step_map.get(robot_name, 1)
        if assist_mode:
            min_g_sep = 2.4
            min_r_sep = 2.2
            stage1_min_steps = 10
        else:
            min_g_sep = 1.6 if strict_peers else 0.85
            min_r_sep = 1.2 if strict_peers else 0.70
            stage1_min_steps = 4

        # Stage 1: Project straight along current lane row/column
        start_lane = start_cy if axis == 'h' else start_cx
        nearest_lane = int(round(start_lane / lane_step)) * lane_step
        if abs(nearest_lane - start_lane) <= 1:
            if axis == 'h' and 0 <= nearest_lane < height:
                lane_start_idx = nearest_lane * width + start_cx
                if (zone_mask is None or zone_mask[lane_start_idx]) and safe_mask[lane_start_idx]:
                    target_idx = self._scan_axis_lane_segment(
                        'h', start_cx, nearest_lane, sweep_dir, width, height, zone_mask,
                        target_data, safe_mask, reserved, blacklisted, other_indices, other_poses,
                        min_steps=stage1_min_steps, max_steps=160, min_g_sep=min_g_sep, min_r_sep=min_r_sep
                    )
                    if target_idx is not None:
                        return target_idx
            elif axis == 'v' and 0 <= nearest_lane < width and 0 <= start_cy < height:
                lane_start_idx = start_cy * width + nearest_lane
                if (zone_mask is None or zone_mask[lane_start_idx]) and safe_mask[lane_start_idx]:
                    target_idx = self._scan_axis_lane_segment(
                        'v', nearest_lane, start_cy, sweep_dir, width, height, zone_mask,
                        target_data, safe_mask, reserved, blacklisted, other_indices, other_poses,
                        min_steps=stage1_min_steps, max_steps=160, min_g_sep=min_g_sep, min_r_sep=min_r_sep
                    )
                    if target_idx is not None:
                        return target_idx

        # Stage 2: BFS to nearest reachable unvisited lane entry inside [y_lo, y_hi]
        min_dist_sq = (0.18 / res) ** 2
        queue = deque([start_idx])
        visited_bfs = {start_idx}
        iterations = 0
        max_iterations = 95000
        stop_iter = None
        lane_candidates = []
        lane_unvisited_cache = {}

        while queue:
            curr_idx = queue.popleft()
            iterations += 1
            if iterations > max_iterations:
                break
            if stop_iter is not None and iterations > stop_iter:
                break

            curr_cx = curr_idx % width
            curr_cy = curr_idx // width
            curr_lane = curr_cy if axis == 'h' else curr_cx
            curr_sweep = curr_cx if axis == 'h' else curr_cy
            start_sweep = start_cx if axis == 'h' else start_cy

            dx_c = curr_cx - start_cx
            dy_c = curr_cy - start_cy
            dist_sq = dx_c * dx_c + dy_c * dy_c

            if (
                (zone_mask is None or zone_mask[curr_idx])
                and target_data[curr_idx] == 0
                and static_data[curr_idx] == 0
                and curr_idx not in reserved
                and curr_idx not in blacklisted
                and safe_mask[curr_idx]
                and dist_sq >= min_dist_sq
                and (curr_lane % lane_step) == 0
                and not (abs(curr_lane - start_lane) <= 1 and (curr_sweep - start_sweep) * sweep_dir <= 0)
                and self._is_cell_clear_of_peers(
                    curr_idx, other_indices, other_poses,
                    min_goal_sep_m=min_g_sep, min_robot_sep_m=min_r_sep,
                )
            ):
                unvis_cnt = lane_unvisited_cache.get(curr_lane)
                if unvis_cnt is None:
                    unvis_cnt = self._count_lane_unvisited(
                        axis, curr_lane, width, height, zone_mask, target_data, safe_mask, blacklisted
                    )
                    lane_unvisited_cache[curr_lane] = unvis_cnt

                lane_ok = True
                if assist_mode:
                    if unvis_cnt < 10:
                        lane_ok = False
                elif axis == 'h':
                    if unvis_cnt < 4 or (abs(curr_lane - start_lane) * res > 0.90 and unvis_cnt < 10):
                        lane_ok = False
                else:
                    if unvis_cnt < 3:
                        lane_ok = False

                if lane_ok:
                    dist_m = math.sqrt(dist_sq) * res
                    d_lane = curr_lane - start_lane
                    dir_penalty = 0.0 if (d_lane * step_dir >= 0) else 0.35
                    lane_cost = abs(d_lane) * res * 8.0 + dir_penalty + dist_m
                    lane_candidates.append((lane_cost, curr_idx))
                    if stop_iter is None:
                        stop_iter = iterations + 4500
                    if len(lane_candidates) >= 120:
                        break

            for nx, ny in (
                (curr_cx + 1, curr_cy),
                (curr_cx - 1, curr_cy),
                (curr_cx, curr_cy + 1),
                (curr_cx, curr_cy - 1),
            ):
                if 0 <= nx < width and 0 <= ny < height:
                    n_idx = ny * width + nx
                    if n_idx not in visited_bfs and static_data[n_idx] == 0:
                        visited_bfs.add(n_idx)
                        queue.append(n_idx)

        if not lane_candidates:
            return None

        _, chosen_idx = min(lane_candidates, key=lambda item: item[0])
        chosen_cx = chosen_idx % width
        chosen_cy = chosen_idx // width
        chosen_lane = chosen_cy if axis == 'h' else chosen_cx
        chosen_sweep = chosen_cx if axis == 'h' else chosen_cy
        start_sweep = start_cx if axis == 'h' else start_cy

        if abs(chosen_lane - start_lane) > 1:
            # Snap turn entry back along the chosen lane toward start_sweep so rows/cols align cleanly
            step_to_start = -1 if start_sweep < chosen_sweep else (1 if start_sweep > chosen_sweep else 0)
            if step_to_start != 0:
                s = chosen_sweep
                while s != start_sweep:
                    ns = s + step_to_start
                    nx, ny = (ns, chosen_cy) if axis == 'h' else (chosen_cx, ns)
                    if not (0 <= nx < width and 0 <= ny < height):
                        break
                    n_idx = ny * width + nx
                    valid_turn = safe_mask[n_idx] and (zone_mask is None or zone_mask[n_idx])
                    if (
                        not valid_turn
                        or n_idx in reserved
                        or n_idx in blacklisted
                        or not self._is_cell_clear_of_peers(
                            n_idx, other_indices, other_poses,
                            min_goal_sep_m=min_g_sep, min_robot_sep_m=min_r_sep,
                        )
                    ):
                        break
                    s = ns
                cand_x, cand_y = (s, chosen_cy) if axis == 'h' else (chosen_cx, s)
                if ((cand_x - start_cx) ** 2 + (cand_y - start_cy) ** 2) >= min_dist_sq:
                    chosen_cx, chosen_cy = cand_x, cand_y
                    chosen_idx = cand_y * width + cand_x
                    chosen_sweep = s

            # Orient sweep direction toward the longer unobstructed half of the lane
            neg_free = 0
            s = chosen_sweep - 1
            while s >= 0:
                n_idx = (chosen_cy * width + s) if axis == 'h' else (s * width + chosen_cx)
                if not safe_mask[n_idx] or (zone_mask is not None and not zone_mask[n_idx]):
                    break
                neg_free += 1
                s -= 1
            pos_free = 0
            s = chosen_sweep + 1
            max_lim = (width - 1) if axis == 'h' else (height - 1)
            while s <= max_lim:
                n_idx = (chosen_cy * width + s) if axis == 'h' else (s * width + chosen_cx)
                if not safe_mask[n_idx] or (zone_mask is not None and not zone_mask[n_idx]):
                    break
                pos_free += 1
                s += 1
            new_dir = 1 if pos_free >= neg_free else -1
            sweep_map[robot_name] = new_dir
            step_map[robot_name] = 1 if chosen_lane > start_lane else -1

            # Pair exact perpendicular lane-start + full lane sweep for seamless centerline handoff
            if abs(chosen_lane - start_lane) <= 8:
                far_idx = self._scan_axis_lane_segment(
                    axis, chosen_cx, chosen_cy, new_dir, width, height, zone_mask,
                    target_data, safe_mask, reserved, blacklisted, other_indices, other_poses,
                    min_steps=6, max_steps=160, min_g_sep=min_g_sep, min_r_sep=min_r_sep
                )
                if far_idx is not None and far_idx != chosen_idx:
                    fcx, fcy = far_idx % width, far_idx // width
                    seg_cells = abs(fcx - chosen_cx) if axis == 'h' else abs(fcy - chosen_cy)
                    if seg_cells >= 6:
                        return [chosen_idx, far_idx]

        return chosen_idx

    def _extend_line(self, start_x, start_y, dx, dy, width, height, zone_mask, safe_mask, other_indices, other_poses, max_steps=100):
        cells = []
        x, y = start_x, start_y
        for _ in range(max_steps):
            nx, ny = x + dx, y + dy
            if nx < 0 or nx >= width or ny < 0 or ny >= height:
                break
            n_idx = ny * width + nx
            if (zone_mask is not None and not zone_mask[n_idx]) or not safe_mask[n_idx]:
                break
            if not self._is_cell_clear_of_peers(n_idx, other_indices, other_poses, min_goal_sep_m=0.90, min_robot_sep_m=0.75):
                break
            cells.append(n_idx)
            x, y = nx, ny
        return cells

    def _cell_uncovered_brush_gain(self, idx, width, height, cov_data, static_data):
        cx, cy = idx % width, idx // width
        gain = 0
        for dy in range(-3, 4):
            ny = cy + dy
            if not (0 <= ny < height):
                continue
            row = ny * width
            for dx in range(-3, 4):
                if dx * dx + dy * dy > 10:
                    continue
                nx = cx + dx
                if 0 <= nx < width:
                    n_idx = row + nx
                    if static_data[n_idx] == 0 and cov_data[n_idx] == 0:
                        gain += 1
        return gain

    def _mark_perim_tried(self, idx, width, height, perim_mask, radius=1):
        cx, cy = idx % width, idx // width
        for dy in range(-radius, radius + 1):
            ny = cy + dy
            if 0 <= ny < height:
                row = ny * width
                for dx in range(-radius, radius + 1):
                    nx = cx + dx
                    if 0 <= nx < width:
                        n_idx = row + nx
                        if perim_mask[n_idx]:
                            self.perim_tried.add(n_idx)

    def _find_perimeter_goal(
        self, robot_name, start_idx, start_cx, start_cy,
        zone_mask, width, height, res, cov_data, static_data, perim_mask,
        reserved, blacklisted, other_indices, other_poses, min_g_sep=1.6, min_r_sep=1.4
    ):
        """Sweep along safe wall/pillar contour ring (`buf=6..8`) where uncovered reachable edge cells remain."""
        if not perim_mask:
            return None
        min_dist_sq = (0.16 / res) ** 2
        queue = deque([start_idx])
        visited_bfs = {start_idx}
        iterations = 0
        max_iterations = 95000
        entry_idx = None

        while queue:
            curr_idx = queue.popleft()
            iterations += 1
            if iterations > max_iterations:
                break
            curr_cx = curr_idx % width
            curr_cy = curr_idx // width
            dist_sq = (curr_cx - start_cx) ** 2 + (curr_cy - start_cy) ** 2
            if (
                (zone_mask is None or zone_mask[curr_idx])
                and perim_mask[curr_idx]
                and curr_idx not in reserved
                and curr_idx not in blacklisted
                and curr_idx not in self.perim_tried
                and dist_sq >= min_dist_sq
                and self._is_cell_clear_of_peers(curr_idx, other_indices, other_poses, min_g_sep, min_r_sep)
                and self._cell_uncovered_brush_gain(curr_idx, width, height, cov_data, static_data) >= 2
            ):
                entry_idx = curr_idx
                break

            for nx, ny in (
                (curr_cx + 1, curr_cy),
                (curr_cx - 1, curr_cy),
                (curr_cx, curr_cy + 1),
                (curr_cx, curr_cy - 1),
            ):
                if 0 <= nx < width and 0 <= ny < height:
                    n_idx = ny * width + nx
                    if n_idx not in visited_bfs and static_data[n_idx] == 0:
                        visited_bfs.add(n_idx)
                        queue.append(n_idx)

        if entry_idx is None:
            return None

        ecx, ecy = entry_idx % width, entry_idx // width
        dist_to_entry_m = math.hypot(ecx - start_cx, ecy - start_cy) * res
        if dist_to_entry_m > 0.65:
            tries = self.perim_entry_attempts.get(entry_idx, 0) + 1
            self.perim_entry_attempts[entry_idx] = tries
            if tries >= 2:
                self._mark_perim_tried(entry_idx, width, height, perim_mask, radius=2)
            return entry_idx

        # Already near contour: walk a persistent-direction stroke, then keep only the longest near-straight chord
        cur_idx = entry_idx
        cur_x, cur_y = ecx, ecy
        dir_x = cur_x - start_cx
        dir_y = cur_y - start_cy
        visited_walk = {cur_idx}
        self._mark_perim_tried(cur_idx, width, height, perim_mask, radius=1)
        walk = [(cur_x, cur_y, cur_idx)]

        for _ in range(26):
            best_next = None
            best_score = -1e9
            for dx, dy in (
                (1, 0), (-1, 0), (0, 1), (0, -1),
                (1, 1), (1, -1), (-1, 1), (-1, -1),
            ):
                nx, ny = cur_x + dx, cur_y + dy
                if not (0 <= nx < width and 0 <= ny < height):
                    continue
                n_idx = ny * width + nx
                if (
                    (zone_mask is not None and not zone_mask[n_idx])
                    or n_idx in visited_walk
                    or not perim_mask[n_idx]
                    or n_idx in reserved
                    or n_idx in blacklisted
                    or not self._is_cell_clear_of_peers(n_idx, other_indices, other_poses, min_g_sep, min_r_sep)
                ):
                    continue
                dnorm = math.hypot(dir_x, dir_y)
                align = ((dx * dir_x + dy * dir_y) / (math.hypot(dx, dy) * dnorm)) if dnorm > 0 else 0.0
                if dnorm > 0 and align < 0.5:
                    continue
                gain = self._cell_uncovered_brush_gain(n_idx, width, height, cov_data, static_data)
                score = align * 6.0 + min(gain, 6) * 0.4 - (0.3 if abs(dx) + abs(dy) == 2 else 0.0)
                if score > best_score:
                    best_score = score
                    best_next = (n_idx, nx, ny, dx, dy)
            if best_next is None:
                break
            n_idx, nx, ny, dx, dy = best_next
            visited_walk.add(n_idx)
            walk.append((nx, ny, n_idx))
            cur_idx, cur_x, cur_y = n_idx, nx, ny
            # low-pass the heading so staircase steps do not make it zig-zag
            dn = max(1.0, math.hypot(dir_x, dir_y))
            dir_x = 0.7 * dir_x / dn + 0.3 * dx
            dir_y = 0.7 * dir_y / dn + 0.3 * dy

        # Longest prefix whose every point stays within 2.5 cells (0.125 m) of the chord start -> candidate
        sx, sy, _ = walk[0]
        best_k = 0
        for k in range(1, len(walk)):
            kx, ky, _ = walk[k]
            clen = math.hypot(kx - sx, ky - sy)
            if clen < 1e-6:
                continue
            ok = True
            for j in range(1, k):
                jx, jy, _ = walk[j]
                dev = abs((kx - sx) * (sy - jy) - (sx - jx) * (ky - sy)) / clen
                if dev > 2.5:
                    ok = False
                    break
            if ok:
                best_k = k
            else:
                break
        if best_k == 0 and len(walk) > 1:
            best_k = 1
        for j in range(best_k + 1):
            self._mark_perim_tried(walk[j][2], width, height, perim_mask, radius=3)
        return walk[best_k][2]

    def _find_cleanup_row_col_goal(
        self, robot_name, start_idx, start_cx, start_cy,
        zone_mask, width, height, res, cov_data, static_data, safe_mask,
        reserved, blacklisted, other_indices, other_poses, strict_peers=True,
        min_white_cells=2, min_g_sep_override=None, min_r_sep_override=None
    ):
        """Find nearest white cell and sweep the ENTIRE horizontal row or vertical column containing it."""
        pending = self.queued_cleanup_goals.get(robot_name)
        if pending is not None:
            self.queued_cleanup_goals[robot_name] = None
            px, py = pending % width, pending // width
            if (
                safe_mask[pending]
                and pending not in reserved
                and pending not in blacklisted
                and ((px - start_cx) ** 2 + (py - start_cy) ** 2) >= (0.12 / res) ** 2
                and self._is_cell_clear_of_peers(pending, other_indices, other_poses, min_goal_sep_m=1.0, min_robot_sep_m=0.85)
            ):
                return pending

        min_g_sep = min_g_sep_override if min_g_sep_override is not None else (1.4 if strict_peers else 0.90)
        min_r_sep = min_r_sep_override if min_r_sep_override is not None else (1.2 if strict_peers else 0.80)
        min_dist_sq = (0.12 / res) ** 2

        queue = deque([start_idx])
        visited_bfs = {start_idx}
        iterations = 0
        max_iterations = 95000

        while queue:
            curr_idx = queue.popleft()
            iterations += 1
            if iterations > max_iterations:
                break
            curr_cx = curr_idx % width
            curr_cy = curr_idx // width
            dist_sq = (curr_cx - start_cx) ** 2 + (curr_cy - start_cy) ** 2
            if (
                (zone_mask is None or zone_mask[curr_idx])
                and cov_data[curr_idx] == 0
                and static_data[curr_idx] == 0
                and safe_mask[curr_idx]
                and curr_idx not in reserved
                and curr_idx not in blacklisted
                and curr_idx not in self.cleanup_tried
                and dist_sq >= min_dist_sq
                and self._is_cell_clear_of_peers(curr_idx, other_indices, other_poses, min_g_sep, min_r_sep)
            ):
                wx, wy = curr_cx, curr_cy
                h_left = self._extend_line(wx, wy, -1, 0, width, height, zone_mask, safe_mask, other_indices, other_poses)
                h_right = self._extend_line(wx, wy, 1, 0, width, height, zone_mask, safe_mask, other_indices, other_poses)
                h_line = list(reversed(h_left)) + [curr_idx] + h_right
                h_white = sum(1 for i in h_line if cov_data[i] == 0)

                v_down = self._extend_line(wx, wy, 0, -1, width, height, zone_mask, safe_mask, other_indices, other_poses)
                v_up = self._extend_line(wx, wy, 0, 1, width, height, zone_mask, safe_mask, other_indices, other_poses)
                v_line = list(reversed(v_down)) + [curr_idx] + v_up
                v_white = sum(1 for i in v_line if cov_data[i] == 0)

                if max(h_white, v_white) < min_white_cells:
                    self.cleanup_tried.add(curr_idx)
                else:
                    line = h_line if (h_white > v_white or (h_white == v_white and len(h_line) >= len(v_line))) else v_line
                    for cell_idx in line:
                        if cov_data[cell_idx] == 0:
                            self.cleanup_tried.add(cell_idx)
                    self.cleanup_tried.add(curr_idx)

                    p_a, p_b = line[0], line[-1]
                    ax, ay = p_a % width, p_a // width
                    bx, by = p_b % width, p_b // width
                    da = (ax - start_cx) ** 2 + (ay - start_cy) ** 2
                    db = (bx - start_cx) ** 2 + (by - start_cy) ** 2
                    p_near, p_far = (p_a, p_b) if da <= db else (p_b, p_a)

                    near_dist_sq = ((p_near % width) - start_cx) ** 2 + ((p_near // width) - start_cy) ** 2
                    far_dist_sq = ((p_far % width) - start_cx) ** 2 + ((p_far // width) - start_cy) ** 2
                    if near_dist_sq <= 16 and far_dist_sq >= min_dist_sq and p_far not in reserved and p_far not in blacklisted:
                        return p_far
                    if p_near not in reserved and p_near not in blacklisted:
                        if p_far != p_near and p_far not in reserved and p_far not in blacklisted:
                            self.queued_cleanup_goals[robot_name] = p_far
                        return p_near
                    return curr_idx

            for nx, ny in (
                (curr_cx + 1, curr_cy),
                (curr_cx - 1, curr_cy),
                (curr_cx, curr_cy + 1),
                (curr_cx, curr_cy - 1),
            ):
                if 0 <= nx < width and 0 <= ny < height:
                    n_idx = ny * width + nx
                    if n_idx not in visited_bfs and static_data[n_idx] == 0:
                        visited_bfs.add(n_idx)
                        queue.append(n_idx)

        return None

    def _make_lane_goal_or_poses(self, robot_name, res_idx, robot_pose_xy):
        if isinstance(res_idx, list):
            mid_idx, far_idx = res_idx[0], res_idx[1]
            p_mid = self._make_goal_pose(mid_idx, robot_pose_xy)
            self.queued_lane_handoff[robot_name] = (mid_idx, far_idx)
            return p_mid, mid_idx
        self.queued_lane_handoff[robot_name] = None
        return self._make_goal_pose(res_idx, robot_pose_xy), res_idx

    def get_next_goal(self, robot_name, robot_pose_xy, other_indices=None, other_poses=None):
        with self.lock:
            if (
                self.coverage_data is None
                or self.pass2_data is None
                or self.static_map_data is None
                or self.map_info is None
                or not self.safe_goal_mask
            ):
                return None, None
            width = self.map_info.width
            height = self.map_info.height
            res = self.map_info.resolution
            cov_data = list(self.coverage_data)
            p2_data = list(self.pass2_data)
            static_data = self.static_map_data
            safe_mask = self.safe_goal_mask
            turn_mask = self.turn_safe_mask
            perim_mask = self.perim_ring_mask
            reserved = set(self.reserved_indices)
            blacklisted = set(self.blacklisted)
            zone_mask = self.zone_masks.get(robot_name)

        if robot_pose_xy is None:
            return None, None
        start_idx = self.pose_to_index(robot_pose_xy[0], robot_pose_xy[1])
        if start_idx is None:
            return None, None
        start_cx = start_idx % width
        start_cy = start_idx // width
        phase = self.robot_phase.get(robot_name, 'PASS1_H')

        # 1. PASS1_H: horizontal sweep in assigned 2D home zone
        if phase == 'PASS1_H':
            for strict in (True, False):
                idx = self._find_axis_lane_goal(
                    'h', robot_name, start_idx, start_cx, start_cy,
                    zone_mask, width, height, res, cov_data, static_data, safe_mask,
                    turn_mask, reserved, blacklisted, other_indices, other_poses, strict_peers=strict
                )
                if idx is not None:
                    goal_obj, res_id = self._make_lane_goal_or_poses(robot_name, idx, robot_pose_xy)
                    with self.lock:
                        self.reserved_indices.add(res_id)
                    return goal_obj, res_id
            self.robot_phase[robot_name] = 'PASS2_V'
            self.prev_pass2_poses[robot_name] = robot_pose_xy
            self.get_logger().info(f'{self.handles[robot_name].name} Pass 1 (Horizontal) complete -> starting Pass 2 (Vertical).')
            phase = 'PASS2_V'

        # 2. PASS2_V: vertical cross-hatch sweep in assigned 2D home zone
        if phase == 'PASS2_V':
            for strict in (True, False):
                idx = self._find_axis_lane_goal(
                    'v', robot_name, start_idx, start_cx, start_cy,
                    zone_mask, width, height, res, p2_data, static_data, safe_mask,
                    turn_mask, reserved, blacklisted, other_indices, other_poses, strict_peers=strict
                )
                if idx is not None:
                    goal_obj, res_id = self._make_lane_goal_or_poses(robot_name, idx, robot_pose_xy)
                    with self.lock:
                        self.reserved_indices.add(res_id)
                    return goal_obj, res_id
            self.robot_phase[robot_name] = 'PASS2_V_ASSIST'
            self.get_logger().info(f'{self.handles[robot_name].name} home vertical pass complete -> assisting distant lanes.')
            phase = 'PASS2_V_ASSIST'

        # 3. PASS2_V_ASSIST: assist distant >=10-cell lanes only if >=2.2m clear of peers (no corner crowding)
        if phase == 'PASS2_V_ASSIST':
            for target_axis, target_grid in (('v', p2_data), ('h', cov_data)):
                idx = self._find_axis_lane_goal(
                    target_axis, robot_name, start_idx, start_cx, start_cy,
                    None, width, height, res, target_grid, static_data, safe_mask,
                    turn_mask, reserved, blacklisted, other_indices, other_poses,
                    strict_peers=True, assist_mode=True
                )
                if idx is not None:
                    goal_obj, res_id = self._make_lane_goal_or_poses(robot_name, idx, robot_pose_xy)
                    with self.lock:
                        self.reserved_indices.add(res_id)
                    return goal_obj, res_id
            self.robot_phase[robot_name] = 'PERIM_PASS'
            self.get_logger().info(f'{self.handles[robot_name].name} vertical pass complete -> starting Perimeter/Pillar contour pass.')
            phase = 'PERIM_PASS'

        # 4. PERIM_PASS: contour sweep around walls & pillars for uncovered reachable edge strips
        if phase == 'PERIM_PASS':
            _, _, _, _, _, r_ratio, _, _, _ = self.get_coverage_stats()
            idx = self._find_perimeter_goal(
                robot_name, start_idx, start_cx, start_cy,
                zone_mask, width, height, res, cov_data, static_data, perim_mask,
                reserved, blacklisted, other_indices, other_poses,
                min_g_sep=1.6, min_r_sep=1.4
            )
            if idx is None and r_ratio < 0.985:
                idx = self._find_perimeter_goal(
                    robot_name, start_idx, start_cx, start_cy,
                    None, width, height, res, cov_data, static_data, perim_mask,
                    reserved, blacklisted, other_indices, other_poses,
                    min_g_sep=2.4, min_r_sep=2.2
                )
            if idx is not None:
                with self.lock:
                    self.reserved_indices.add(idx)
                return self._make_goal_pose(idx, robot_pose_xy), idx
            self.robot_phase[robot_name] = 'CLEANUP_RC'
            self.get_logger().info(f'{self.handles[robot_name].name} perimeter pass complete -> smart Row/Column cleanup.')
            phase = 'CLEANUP_RC'

        # 5. CLEANUP_RC: smart white-spot row/column cleanup (home-zone bounded once Reachable >= 98.2%)
        if phase == 'CLEANUP_RC':
            _, _, _, _, _, r_ratio, _, _, _ = self.get_coverage_stats()
            if r_ratio >= 0.988 and self.queued_cleanup_goals.get(robot_name) is None:
                return None, None
            if r_ratio >= 0.982:
                idx = self._find_cleanup_row_col_goal(
                    robot_name, start_idx, start_cx, start_cy,
                    zone_mask, width, height, res, cov_data, static_data, safe_mask,
                    reserved, blacklisted, other_indices, other_poses,
                    strict_peers=True, min_white_cells=3
                )
                if idx is not None:
                    with self.lock:
                        self.reserved_indices.add(idx)
                    return self._make_goal_pose(idx, robot_pose_xy), idx
            else:
                for strict in (True, False):
                    idx = self._find_cleanup_row_col_goal(
                        robot_name, start_idx, start_cx, start_cy,
                        zone_mask, width, height, res, cov_data, static_data, safe_mask,
                        reserved, blacklisted, other_indices, other_poses,
                        strict_peers=strict, min_white_cells=2
                    )
                    if idx is not None:
                        with self.lock:
                            self.reserved_indices.add(idx)
                        return self._make_goal_pose(idx, robot_pose_xy), idx
                idx = self._find_cleanup_row_col_goal(
                    robot_name, start_idx, start_cx, start_cy,
                    None, width, height, res, cov_data, static_data, safe_mask,
                    reserved, blacklisted, other_indices, other_poses,
                    strict_peers=True, min_white_cells=4,
                    min_g_sep_override=2.2, min_r_sep_override=2.0
                )
                if idx is not None:
                    with self.lock:
                        self.reserved_indices.add(idx)
                    return self._make_goal_pose(idx, robot_pose_xy), idx

        return None, None

    def index_to_pose(self, idx):
        with self.lock:
            if self.map_info is None:
                return PoseStamped()
            w = self.map_info.width
            r = self.map_info.resolution
            ox = self.map_info.origin.position.x
            oy = self.map_info.origin.position.y

            y_idx = idx // w
            x_idx = idx % w

            goal = PoseStamped()
            goal.header.frame_id = 'map'
            goal.header.stamp = Time().to_msg()
            goal.pose.position.x = (x_idx * r) + ox + (r * 0.5)
            goal.pose.position.y = (y_idx * r) + oy + (r * 0.5)
            goal.pose.orientation.w = 1.0
            return goal

    def release_reservation(self, idx):
        if idx is None:
            return
        with self.lock:
            self.reserved_indices.discard(idx)

    def _blacklist_patch(self, idx, radius_cells=5):
        if idx is None or self.map_info is None:
            return
        w = self.map_info.width
        h = self.map_info.height
        cx, cy = idx % w, idx // w
        for dy in range(-radius_cells, radius_cells + 1):
            for dx in range(-radius_cells, radius_cells + 1):
                if dx * dx + dy * dy <= radius_cells * radius_cells:
                    nx, ny = cx + dx, cy + dy
                    if 0 <= nx < w and 0 <= ny < h:
                        self.blacklisted.add(ny * w + nx)

    def record_failure(self, idx):
        if idx is None:
            return
        with self.lock:
            self.fail_counts[idx] = self.fail_counts.get(idx, 0) + 1
            if self.fail_counts[idx] >= 2:
                self._blacklist_patch(idx, radius_cells=4)

    def get_coverage_stats(self):
        with self.lock:
            if self.coverage_data is None or not self.floor_indices:
                return 0, 0, 0.0, 0, 0, 0.0, 0, 0, 0.0
            total = len(self.floor_indices)
            cov_data = self.coverage_data
            covered = sum(1 for i in self.floor_indices if cov_data[i] == 100)
            ratio = (covered / total) if total > 0 else 0.0
            r_total = len(self.reachable_indices) if self.reachable_indices else total
            r_src = self.reachable_indices if self.reachable_indices else self.floor_indices
            r_covered = sum(1 for i in r_src if cov_data[i] == 100)
            r_ratio = (r_covered / r_total) if r_total > 0 else 0.0
            p2_covered = (
                sum(1 for i in r_src if self.pass2_data[i] == 100)
                if self.pass2_data is not None else 0
            )
            p2_ratio = (p2_covered / r_total) if r_total > 0 else 0.0
            return covered, total, ratio, r_covered, r_total, r_ratio, p2_covered, r_total, p2_ratio

    def _finish_mission(self, status_msg):
        if self.mission_done:
            return
        self.mission_done = True
        self._publish_pass2_grid(force=True)
        for h in self.handles.values():
            h.cancel()
        for pub in self.cmd_vel_pubs.values():
            pub.publish(Twist())
        covered, total, ratio, r_covered, r_total, r_ratio, p2_cov, p2_tot, p2_ratio = self.get_coverage_stats()
        dock_summary = []
        for r in self.robots:
            dx, dy, dyaw, half = self.dock_stations[r]
            pose = self._get_live_pose_xy_yaw(r)
            if pose is not None:
                px, py, pyaw = pose
                err = abs(_normalize_angle(dyaw - pyaw))
                inside = abs(px - dx) <= half and abs(py - dy) <= half
                dock_summary.append(
                    f'{self.handles[r].name}@({px:.2f},{py:.2f},yaw={math.degrees(pyaw):.1f}deg,in_sq={inside},err={math.degrees(err):.1f}deg)'
                )
        self.get_logger().info(
            f'{status_msg} | Final Coverage: {ratio * 100.0:.2f}% ({covered}/{total} floor) | '
            f'Reachable: {r_ratio * 100.0:.2f}% ({r_covered}/{r_total}) | '
            f'Pass2 Vert: {p2_ratio * 100.0:.2f}% ({p2_cov}/{p2_tot}) | '
            f'Docks: {", ".join(dock_summary)}'
        )
        self.timer.cancel()

    def _send_dock_goal(self, robot_name):
        handle = self.handles[robot_name]
        dx, dy, dyaw, _ = self.dock_stations[robot_name]
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = Time().to_msg()
        pose.pose.position.x = float(dx)
        pose.pose.position.y = float(dy)
        pose.pose.orientation.z = math.sin(0.5 * dyaw)
        pose.pose.orientation.w = math.cos(0.5 * dyaw)
        self.get_logger().info(
            f'{handle.name} -> Charging Dock ({dx:.2f}, {dy:.2f}, yaw={math.degrees(dyaw):.1f} deg)'
        )
        handle.send_goal(pose, -1)

    def _process_robot(self, robot_name):
        if not self.robot_ready.get(robot_name, True):
            return False
        handle = self.handles[robot_name]
        phase = self.robot_phase.get(robot_name, 'PASS1_H')

        if phase in ('DOCKING_ALIGN', 'DOCKED'):
            return phase == 'DOCKED'

        if handle.busy:
            timeout_wall = 45.0 if phase == 'DOCKING_NAV' else 26.0
            if time.time() - handle.goal_sent_wall > timeout_wall:
                self.get_logger().warn(f'{handle.name} goal timed out (>{timeout_wall:.0f}s), canceling.')
                handle.cancel()
                if handle.current_idx is not None and handle.current_idx >= 0:
                    self.release_reservation(handle.current_idx)
                    with self.lock:
                        self._blacklist_patch(handle.current_idx, radius_cells=6)
                handle.current_idx = None
                self.queued_lane_handoff[robot_name] = None
                self.sweep_dirs[robot_name] = -self.sweep_dirs.get(robot_name, 1)
                self.v_sweep_dirs[robot_name] = -self.v_sweep_dirs.get(robot_name, 1)
                handle.busy = False
                handle.cooldown_until = time.time() + 0.8
            else:
                return False

        if phase == 'DOCKING_NAV':
            if handle.current_idx == -1:
                handle.current_idx = None
                dx, dy, dyaw, half = self.dock_stations[robot_name]
                live = self._get_live_pose_xy_yaw(robot_name)
                in_inner = (
                    live is not None
                    and abs(live[0] - dx) <= max(0.14, half - 0.20)
                    and abs(live[1] - dy) <= max(0.14, half - 0.20)
                )
                in_sq = (live is not None and abs(live[0] - dx) <= half and abs(live[1] - dy) <= half)
                if handle.last_status == GoalStatus.STATUS_SUCCEEDED and (in_inner or (in_sq and self.dock_retries[robot_name] >= 1)):
                    self.robot_phase[robot_name] = 'DOCKING_ALIGN'
                    self.align_ok_count[robot_name] = 0
                    self.align_start_wall[robot_name] = time.time()
                    return False
                self.dock_retries[robot_name] += 1
                if self.dock_retries[robot_name] > 3:
                    if in_sq:
                        self.robot_phase[robot_name] = 'DOCKING_ALIGN'
                        self.align_ok_count[robot_name] = 0
                        self.align_start_wall[robot_name] = time.time()
                        return False
                    self.get_logger().warn(f'{handle.name} could not enter dock square after 3 tries, marking DOCKED.')
                    self.robot_phase[robot_name] = 'DOCKED'
                    return True
                handle.cooldown_until = time.time() + 0.5
            if time.time() >= handle.cooldown_until and handle.current_idx is None:
                self._send_dock_goal(robot_name)
            return False

        if handle.current_idx is not None and handle.current_idx >= 0:
            prev_idx = handle.current_idx
            self.release_reservation(prev_idx)
            if handle.last_status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
                if handle.last_status == GoalStatus.STATUS_ABORTED:
                    with self.lock:
                        self._blacklist_patch(prev_idx, radius_cells=5)
                else:
                    self.record_failure(prev_idx)
                self.sweep_dirs[robot_name] = -self.sweep_dirs.get(robot_name, 1)
                self.v_sweep_dirs[robot_name] = -self.v_sweep_dirs.get(robot_name, 1)
                self.queued_cleanup_goals[robot_name] = None
                self.queued_lane_handoff[robot_name] = None
                handle.cooldown_until = time.time() + 0.4
                self._same_goal_streak[robot_name] = 0
            elif handle.last_status == GoalStatus.STATUS_SUCCEEDED:
                handoff_done = self.queued_lane_handoff.get(robot_name)
                if handoff_done is not None and prev_idx == handoff_done[0]:
                    far_idx = handoff_done[1]
                    self.queued_lane_handoff[robot_name] = None
                    handle.current_idx = None
                    mid_pose = self.index_to_pose(prev_idx)
                    with self.lock:
                        self.reserved_indices.add(far_idx)
                    far_pose = self._make_goal_pose(far_idx, (mid_pose.pose.position.x, mid_pose.pose.position.y))
                    self.get_logger().info(
                        f'{handle.name} [{phase}] -> ArcHandoff ({far_pose.pose.position.x:.2f}, {far_pose.pose.position.y:.2f})'
                    )
                    handle.send_goal(far_pose, far_idx)
                    return False
                prev_goal_same = (prev_idx == self._last_goal_idx.get(robot_name))
                streak = (self._same_goal_streak.get(robot_name, 0) + 1) if prev_goal_same else 1
                self._last_goal_idx[robot_name] = prev_idx
                self._same_goal_streak[robot_name] = streak
                with self.lock:
                    target_grid = self.pass2_data if phase in ('PASS2_V', 'PASS2_V_ASSIST') else self.coverage_data
                    uncovered = (
                        target_grid is not None
                        and prev_idx < len(target_grid)
                        and target_grid[prev_idx] == 0
                    )
                if uncovered or streak >= 2:
                    self.record_failure(prev_idx)
                    if streak >= 3:
                        with self.lock:
                            self._blacklist_patch(prev_idx, radius_cells=4)
                        self.sweep_dirs[robot_name] = -self.sweep_dirs.get(robot_name, 1)
                        self.v_sweep_dirs[robot_name] = -self.v_sweep_dirs.get(robot_name, 1)
                        self._same_goal_streak[robot_name] = 0
            handle.current_idx = None

        if time.time() < handle.cooldown_until:
            return False

        other_indices = [
            h.current_idx for r, h in self.handles.items()
            if r != robot_name and h.current_idx is not None and h.current_idx >= 0
        ]
        other_poses = [
            p for r in self.robots if r != robot_name for p in [self._get_live_pose_xy(r)] if p is not None
        ]
        live_pose = self._get_live_pose_xy(robot_name)
        goal, idx = self.get_next_goal(robot_name, live_pose, other_indices, other_poses)
        if goal is not None:
            if not self._is_tf_fresh(robot_name, min_margin_sec=0.25):
                self._refresh_amcl_tf(robot_name)
            cur_phase = self.robot_phase.get(robot_name, 'PASS1_H')
            tag = 'ArcEntry' if self.queued_lane_handoff.get(robot_name) is not None else 'Goal'
            self.get_logger().info(
                f'{handle.name} [{cur_phase}] -> {tag} ({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f})'
            )
            handle.send_goal(goal, idx)
            return False

        # All sweeping & cleanup finished for this robot -> return to Charging Dock
        self.robot_phase[robot_name] = 'DOCKING_NAV'
        self.dock_retries[robot_name] = 0
        self._send_dock_goal(robot_name)
        return False

    def control_loop(self):
        if not self.nav_initialized or self.mission_done:
            return

        now_wall = time.time()
        if now_wall - self.last_dock_pub_wall >= 2.0:
            self.last_dock_pub_wall = now_wall
            self._publish_dock_markers()

        with self.lock:
            robots_snap = list(self.robots)
        for r in robots_snap:
            if self.robot_ready.get(r, True) and (now_wall - self._last_tf_refresh.get(r, 0.0) >= 1.5) and not self._is_tf_fresh(r, min_margin_sec=0.35):
                self._last_tf_refresh[r] = now_wall
                self._refresh_amcl_tf(r)
        if now_wall - self.last_log_wall >= 5.0:
            self.last_log_wall = now_wall
            covered, total, ratio, r_covered, r_total, r_ratio, p2_cov, p2_tot, p2_ratio = self.get_coverage_stats()
            if total > 0:
                phases = ', '.join(
                    f'{self.handles[r].name}={"INIT" if not self.robot_ready.get(r, True) else self.robot_phase[r]}'
                    for r in robots_snap
                )
                self.get_logger().info(
                    f'Coverage Progress: {ratio * 100.0:.2f}% ({covered}/{total} floor) | '
                    f'Reachable: {r_ratio * 100.0:.2f}% ({r_covered}/{r_total}) | '
                    f'Pass2(V): {p2_ratio * 100.0:.2f}% | {phases}'
                )

        docked_flags = [self._process_robot(r) for r in robots_snap]
        if all(docked_flags):
            self._finish_mission('MISSION COMPLETE (Pass 1 H + Pass 2 V + Row/Col Cleanup + All Robots Docked)')


def main(args=None):
    rclpy.init(args=args)
    node = MultiRobotDispatcher()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
