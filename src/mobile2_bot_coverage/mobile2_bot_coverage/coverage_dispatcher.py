from collections import deque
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
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid

DEFAULT_INITIAL_POSES = {
    'robot1': (0.0, 0.0),
    'robot2': (1.5, 1.0),
    'robot3': (4.5, 1.5),
    'robot4': (4.5, 7.0),
}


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

    def send_goal(self, pose_stamped, idx):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose_stamped
        self.current_idx = idx
        self.goal_handle = None
        self.result_future = None
        self.last_status = None
        self.goal_sent_wall = time.time()
        self.busy = True
        self.send_future = self.client.send_goal_async(goal_msg)
        self.send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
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
        self.result_future.add_done_callback(self._on_result)

    def _on_result(self, future):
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

        self.sub_cb_group = ReentrantCallbackGroup()
        self.ctrl_cb_group = MutuallyExclusiveCallbackGroup()

        map_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.create_subscription(
            OccupancyGrid, '/coverage_grid', self.coverage_cb, map_qos, callback_group=self.sub_cb_group
        )
        self.create_subscription(
            OccupancyGrid, '/map', self.static_map_cb, map_qos, callback_group=self.sub_cb_group
        )

        self.handles = {}
        self.poses = {}
        self.headings = {}
        self.init_pubs = {}
        for i, r in enumerate(self.robots):
            short_name = f'R{i + 1}'
            self.handles[r] = RobotNavHandle(self, short_name, r, self.sub_cb_group)
            self.poses[r] = None
            self.headings[r] = None
            self.init_pubs[r] = self.create_publisher(PoseWithCovarianceStamped, f'/{r}/initialpose', 10)
            self.create_subscription(
                PoseWithCovarianceStamped,
                f'/{r}/amcl_pose',
                lambda msg, name=r: self._pose_cb(name, msg),
                map_qos,
                callback_group=self.sub_cb_group,
            )

        self.coverage_data = None
        self.static_map_data = None
        self.floor_indices = []
        self.safe_goal_mask = []
        self.map_info = None

        self.lock = threading.RLock()
        self.reserved_indices = set()
        self.fail_counts = {}
        self.blacklisted = set()

        self.mission_done = False
        self.last_log_wall = 0.0

        self.nav_initialized = False
        self._lifecycle_clients = {}
        self._stack_node_clients = {}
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

        self.timer = self.create_timer(0.8, self.control_loop, callback_group=self.ctrl_cb_group)
        self.get_logger().info(
            f'Swarm Dispatcher Started for robots={self.robots} (async ActionClient, use_sim_time=True).'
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
        client, change_client = self._lifecycle_clients[service_name]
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
            if ready and all(self.poses[r] is not None for r in self.robots):
                break
            if ready:
                for r in self.robots:
                    if self.poses[r] is None and r in DEFAULT_INITIAL_POSES:
                        ix, iy = DEFAULT_INITIAL_POSES[r]
                        self.publish_initial_pose(self.init_pubs[r], ix, iy)
            time.sleep(0.5)

        self.nav_initialized = True
        self.get_logger().info('All robots Nav2, AMCL poses, and Coverage Grid Ready! Starting swarm coverage.')

    def publish_initial_pose(self, publisher, x, y):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.w = 1.0
        publisher.publish(msg)
        self.get_logger().info(f'Published Initial Pose at ({x}, {y})')

    def coverage_cb(self, msg):
        with self.lock:
            self.coverage_data = list(msg.data)
            if self.map_info is None:
                self.map_info = msg.info

    def static_map_cb(self, msg):
        with self.lock:
            self.static_map_data = list(msg.data)
            self.floor_indices = [i for i, v in enumerate(self.static_map_data) if v == 0]
            self.map_info = msg.info
            w, h = msg.info.width, msg.info.height
            buf = 3
            sdata = self.static_map_data
            mask = [False] * (w * h)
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
            self.safe_goal_mask = mask

    def _pose_cb(self, robot_name, msg):
        self.poses[robot_name] = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.headings[robot_name] = (math.cos(yaw), math.sin(yaw))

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

    def _is_far_from_other_goals(self, idx, other_indices, min_sep_m=1.2):
        if not other_indices or self.map_info is None:
            return True
        w = self.map_info.width
        res = self.map_info.resolution
        cx, cy = idx % w, idx // w
        min_sq = min_sep_m ** 2
        res_sq = res ** 2
        for o_idx in other_indices:
            if o_idx is None:
                continue
            ox, oy = o_idx % w, o_idx // w
            if ((cx - ox) ** 2 + (cy - oy) ** 2) * res_sq < min_sq:
                return False
        return True

    def get_nearest_unvisited_goal(self, robot_pose_xy, other_indices=None, heading_xy=None):
        with self.lock:
            if (
                self.coverage_data is None
                or self.static_map_data is None
                or self.map_info is None
                or not self.safe_goal_mask
            ):
                return None, None
            width = self.map_info.width
            height = self.map_info.height
            res = self.map_info.resolution
            cov_data = self.coverage_data
            static_data = self.static_map_data
            safe_mask = self.safe_goal_mask
            reserved = set(self.reserved_indices)
            blacklisted = set(self.blacklisted)

        if robot_pose_xy is None:
            return self.get_nearest_fallback(None, other_indices)

        start_idx = self.pose_to_index(robot_pose_xy[0], robot_pose_xy[1])
        if start_idx is None:
            return self.get_nearest_fallback(robot_pose_xy, other_indices)

        start_cx = start_idx % width
        start_cy = start_idx // width
        min_dist_sq = (0.35 / res) ** 2

        queue = deque([start_idx])
        visited_bfs = {start_idx}
        iterations = 0
        max_iterations = 100000
        stop_iter = None
        candidates = []
        fallback_close_idx = None

        while queue:
            curr_idx = queue.popleft()
            iterations += 1
            if iterations > max_iterations:
                break
            if stop_iter is not None and iterations > stop_iter:
                break

            curr_cx = curr_idx % width
            curr_cy = curr_idx // width
            dx_c = curr_cx - start_cx
            dy_c = curr_cy - start_cy
            dist_sq = dx_c * dx_c + dy_c * dy_c

            if (
                cov_data[curr_idx] == 0
                and static_data[curr_idx] == 0
                and curr_idx not in reserved
                and curr_idx not in blacklisted
                and safe_mask[curr_idx]
            ):
                if self._is_far_from_other_goals(curr_idx, other_indices):
                    if dist_sq >= min_dist_sq:
                        dist_cells = math.sqrt(dist_sq)
                        dist_m = dist_cells * res
                        heading_bonus = 0.0
                        if heading_xy is not None and dist_cells > 1e-6:
                            dot = (dx_c * heading_xy[0] + dy_c * heading_xy[1]) / dist_cells
                            heading_bonus = 0.35 * dot
                        candidates.append((dist_m - heading_bonus, curr_idx))
                        if stop_iter is None:
                            stop_iter = iterations + 350
                        if len(candidates) >= 24:
                            break
                    elif fallback_close_idx is None:
                        fallback_close_idx = curr_idx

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

        if candidates:
            _, best_idx = min(candidates, key=lambda item: item[0])
            with self.lock:
                self.reserved_indices.add(best_idx)
                return self.index_to_pose(best_idx), best_idx

        if fallback_close_idx is not None:
            with self.lock:
                self.reserved_indices.add(fallback_close_idx)
                return self.index_to_pose(fallback_close_idx), fallback_close_idx

        return self.get_nearest_fallback(robot_pose_xy, other_indices)

    def get_nearest_fallback(self, robot_pose_xy, other_indices=None):
        with self.lock:
            if (
                self.coverage_data is None
                or not self.floor_indices
                or not self.safe_goal_mask
                or self.map_info is None
            ):
                return None, None
            width = self.map_info.width
            best_idx = None
            best_dist = float('inf')

            rx, ry = (None, None)
            if robot_pose_xy is not None:
                r_idx = self.pose_to_index(robot_pose_xy[0], robot_pose_xy[1])
                if r_idx is not None:
                    rx, ry = r_idx % width, r_idx // width

            cov_data = self.coverage_data
            safe_mask = self.safe_goal_mask
            for idx in self.floor_indices:
                if (
                    cov_data[idx] == 0
                    and idx not in self.reserved_indices
                    and idx not in self.blacklisted
                    and safe_mask[idx]
                ):
                    if not self._is_far_from_other_goals(idx, other_indices, min_sep_m=0.35):
                        continue
                    if rx is None:
                        self.reserved_indices.add(idx)
                        return self.index_to_pose(idx), idx
                    cx, cy = idx % width, idx // width
                    d = (cx - rx) ** 2 + (cy - ry) ** 2
                    if d < best_dist:
                        best_dist = d
                        best_idx = idx

            if best_idx is not None:
                self.reserved_indices.add(best_idx)
                return self.index_to_pose(best_idx), best_idx
        return None, None

    def is_safe_goal(self, idx, buffer_radius_cells=3):
        with self.lock:
            if self.static_map_data is None or self.map_info is None:
                return False
            width = self.map_info.width
            height = self.map_info.height
            cy = idx // width
            cx = idx % width

            for dy in range(-buffer_radius_cells, buffer_radius_cells + 1):
                for dx in range(-buffer_radius_cells, buffer_radius_cells + 1):
                    nx = cx + dx
                    ny = cy + dy
                    if not (0 <= nx < width and 0 <= ny < height):
                        return False
                    if self.static_map_data[ny * width + nx] != 0:
                        return False
            return True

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

    def _blacklist_patch(self, idx, radius_cells=2):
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
                self._blacklist_patch(idx, radius_cells=2)

    def get_coverage_stats(self):
        with self.lock:
            if self.coverage_data is None or not self.floor_indices:
                return 0, 0, 0.0
            total = len(self.floor_indices)
            cov_data = self.coverage_data
            covered = sum(1 for i in self.floor_indices if cov_data[i] == 100)
            ratio = (covered / total) if total > 0 else 0.0
            return covered, total, ratio

    def _finish_mission(self, status_msg):
        if self.mission_done:
            return
        self.mission_done = True
        for h in self.handles.values():
            h.cancel()
        covered, total, ratio = self.get_coverage_stats()
        self.get_logger().info(
            f'{status_msg} | Final Coverage: {ratio * 100.0:.2f}% ({covered}/{total} cells)'
        )
        self.timer.cancel()

    def _process_robot(self, robot_name):
        handle = self.handles[robot_name]
        if handle.busy:
            if time.time() - handle.goal_sent_wall > 25.0:
                self.get_logger().warn(f'{handle.name} goal timed out (>25s), canceling and blacklisting patch.')
                handle.cancel()
                if handle.current_idx is not None:
                    self.release_reservation(handle.current_idx)
                    with self.lock:
                        self._blacklist_patch(handle.current_idx, radius_cells=2)
                    handle.current_idx = None
                handle.busy = False
                handle.cooldown_until = time.time() + 1.5
            else:
                return False

        if handle.current_idx is not None:
            prev_idx = handle.current_idx
            self.release_reservation(prev_idx)
            if handle.last_status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
                self.record_failure(prev_idx)
                handle.cooldown_until = time.time() + 1.5
            elif handle.last_status == GoalStatus.STATUS_SUCCEEDED:
                with self.lock:
                    uncovered = (
                        self.coverage_data is not None
                        and prev_idx < len(self.coverage_data)
                        and self.coverage_data[prev_idx] == 0
                    )
                if uncovered:
                    self.record_failure(prev_idx)
            handle.current_idx = None

        if time.time() < handle.cooldown_until:
            return False

        other_indices = [
            h.current_idx for r, h in self.handles.items() if r != robot_name and h.current_idx is not None
        ]
        goal, idx = self.get_nearest_unvisited_goal(
            self.poses[robot_name], other_indices, self.headings.get(robot_name)
        )
        if goal is not None:
            self.get_logger().info(
                f'{handle.name} -> Goal ({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f})'
            )
            handle.send_goal(goal, idx)
            return False
        return True

    def control_loop(self):
        if not self.nav_initialized or self.mission_done:
            return

        now_wall = time.time()
        if now_wall - self.last_log_wall >= 5.0:
            self.last_log_wall = now_wall
            covered, total, ratio = self.get_coverage_stats()
            if total > 0:
                self.get_logger().info(
                    f'Coverage Progress: {ratio * 100.0:.2f}% ({covered}/{total} cells)'
                )
                if ratio >= 0.98:
                    self._finish_mission('MISSION COMPLETE (>= 98% coverage achieved)')
                    return

        no_goals = [self._process_robot(r) for r in self.robots]
        if all(no_goals) and all(not h.busy for h in self.handles.values()):
            self._finish_mission('MISSION FINISHED (no further feasible coverage goals remain)')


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
