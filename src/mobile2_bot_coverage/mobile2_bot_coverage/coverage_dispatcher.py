from collections import deque
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid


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
        self.create_subscription(
            PoseWithCovarianceStamped, '/robot1/amcl_pose', self.r1_pose_cb, map_qos, callback_group=self.sub_cb_group
        )
        self.create_subscription(
            PoseWithCovarianceStamped, '/robot2/amcl_pose', self.r2_pose_cb, map_qos, callback_group=self.sub_cb_group
        )

        self.r1_init_pub = self.create_publisher(PoseWithCovarianceStamped, '/robot1/initialpose', 10)
        self.r2_init_pub = self.create_publisher(PoseWithCovarianceStamped, '/robot2/initialpose', 10)

        self.r1 = RobotNavHandle(self, 'R1', 'robot1', self.sub_cb_group)
        self.r2 = RobotNavHandle(self, 'R2', 'robot2', self.sub_cb_group)

        self.coverage_data = None
        self.static_map_data = None
        self.map_info = None

        self.r1_pose = None
        self.r2_pose = None

        self.lock = threading.RLock()
        self.reserved_indices = set()
        self.fail_counts = {}
        self.blacklisted = set()

        self.mission_done = False
        self.last_log_wall = 0.0

        self.nav_initialized = False
        threading.Thread(target=self._wait_for_nav2, daemon=True).start()

        self.timer = self.create_timer(0.5, self.control_loop, callback_group=self.ctrl_cb_group)
        self.get_logger().info('Intelligent Dispatcher Started (async ActionClient, use_sim_time=True).')

    def _wait_for_lifecycle_active(self, service_name):
        client = self.create_client(GetState, service_name, callback_group=self.sub_cb_group)
        try:
            while rclpy.ok():
                if not client.wait_for_service(timeout_sec=1.0):
                    self.get_logger().info(f'Waiting for service {service_name}...', throttle_duration_sec=5.0)
                    continue
                req = GetState.Request()
                future = client.call_async(req)
                deadline = time.time() + 2.0
                while rclpy.ok() and not future.done() and time.time() < deadline:
                    time.sleep(0.05)
                if future.done() and future.result() is not None:
                    state = future.result().current_state.label
                    if state == 'active':
                        self.get_logger().info(f'{service_name} is active')
                        return
                    self.get_logger().info(
                        f'{service_name} state={state}, waiting for active...',
                        throttle_duration_sec=5.0,
                    )
                time.sleep(0.5)
        finally:
            self.destroy_client(client)

    def _wait_for_nav2(self):
        self.get_logger().info('Waiting for robot1 and robot2 AMCL, Nav2, and action servers...')
        for srv in (
            '/map_server/get_state',
            '/robot1/amcl/get_state',
            '/robot1/bt_navigator/get_state',
            '/robot2/amcl/get_state',
            '/robot2/bt_navigator/get_state',
        ):
            self._wait_for_lifecycle_active(srv)

        while rclpy.ok():
            if (
                self.r1.client.wait_for_server(timeout_sec=1.0)
                and self.r2.client.wait_for_server(timeout_sec=1.0)
            ):
                break
            self.get_logger().info('Waiting for navigate_to_pose action servers...', throttle_duration_sec=5.0)

        while rclpy.ok():
            with self.lock:
                ready = (
                    self.static_map_data is not None
                    and self.coverage_data is not None
                    and self.map_info is not None
                )
            if ready and self.r1_pose is not None and self.r2_pose is not None:
                break
            if ready and self.r1_pose is None:
                self.publish_initial_pose(self.r1_init_pub, 0.0, 0.0)
            if ready and self.r2_pose is None:
                self.publish_initial_pose(self.r2_init_pub, 1.5, 1.0)
            time.sleep(0.5)

        self.nav_initialized = True
        self.get_logger().info('Nav2, AMCL poses, and Coverage Grid Ready! Starting autonomous coverage.')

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
            if self.map_info is None:
                self.map_info = msg.info

    def r1_pose_cb(self, msg):
        self.r1_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def r2_pose_cb(self, msg):
        self.r2_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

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

    def _is_far_from_other_goal(self, idx, other_idx, min_sep_m=0.6):
        if other_idx is None or self.map_info is None:
            return True
        w = self.map_info.width
        res = self.map_info.resolution
        cx, cy = idx % w, idx // w
        ox, oy = other_idx % w, other_idx // w
        return ((cx - ox) ** 2 + (cy - oy) ** 2) * (res ** 2) >= (min_sep_m ** 2)

    def get_nearest_unvisited_goal(self, robot_pose_xy, other_goal_idx=None):
        with self.lock:
            if self.coverage_data is None or self.static_map_data is None or self.map_info is None:
                return None, None
            width = self.map_info.width
            height = self.map_info.height
            res = self.map_info.resolution

        if robot_pose_xy is None:
            return self.get_nearest_fallback(None, other_goal_idx)

        start_idx = self.pose_to_index(robot_pose_xy[0], robot_pose_xy[1])
        if start_idx is None:
            return self.get_nearest_fallback(robot_pose_xy, other_goal_idx)

        start_cx = start_idx % width
        start_cy = start_idx // width
        min_dist_sq = (0.75 / res) ** 2

        queue = deque([start_idx])
        visited_bfs = {start_idx}
        iterations = 0
        max_iterations = 100000
        fallback_close_idx = None

        while queue:
            curr_idx = queue.popleft()
            iterations += 1
            if iterations > max_iterations:
                break

            curr_cx = curr_idx % width
            curr_cy = curr_idx // width
            dist_sq = (curr_cx - start_cx) ** 2 + (curr_cy - start_cy) ** 2

            with self.lock:
                if (
                    self.coverage_data[curr_idx] == 0
                    and self.static_map_data[curr_idx] == 0
                    and curr_idx not in self.reserved_indices
                    and curr_idx not in self.blacklisted
                    and self.is_safe_goal(curr_idx)
                ):
                    if self._is_far_from_other_goal(curr_idx, other_goal_idx):
                        if dist_sq >= min_dist_sq:
                            self.reserved_indices.add(curr_idx)
                            return self.index_to_pose(curr_idx), curr_idx
                        if fallback_close_idx is None:
                            fallback_close_idx = curr_idx

                for nx, ny in (
                    (curr_cx + 1, curr_cy),
                    (curr_cx - 1, curr_cy),
                    (curr_cx, curr_cy + 1),
                    (curr_cx, curr_cy - 1),
                ):
                    if 0 <= nx < width and 0 <= ny < height:
                        n_idx = ny * width + nx
                        if n_idx not in visited_bfs and self.static_map_data[n_idx] == 0:
                            visited_bfs.add(n_idx)
                            queue.append(n_idx)

        if fallback_close_idx is not None:
            with self.lock:
                self.reserved_indices.add(fallback_close_idx)
                return self.index_to_pose(fallback_close_idx), fallback_close_idx

        return self.get_nearest_fallback(robot_pose_xy, other_goal_idx)

    def get_nearest_fallback(self, robot_pose_xy, other_goal_idx=None):
        with self.lock:
            if self.coverage_data is None or self.static_map_data is None or self.map_info is None:
                return None, None
            width = self.map_info.width
            best_idx = None
            best_dist = float('inf')

            rx, ry = (None, None)
            if robot_pose_xy is not None:
                r_idx = self.pose_to_index(robot_pose_xy[0], robot_pose_xy[1])
                if r_idx is not None:
                    rx, ry = r_idx % width, r_idx // width

            for idx, cov in enumerate(self.coverage_data):
                if (
                    cov == 0
                    and self.static_map_data[idx] == 0
                    and idx not in self.reserved_indices
                    and idx not in self.blacklisted
                    and self.is_safe_goal(idx)
                ):
                    if not self._is_far_from_other_goal(idx, other_goal_idx, min_sep_m=0.35):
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

    def is_safe_goal(self, idx, buffer_radius_cells=4):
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
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.pose.position.x = (x_idx * r) + ox + (r * 0.5)
            goal.pose.position.y = (y_idx * r) + oy + (r * 0.5)
            goal.pose.orientation.w = 1.0
            return goal

    def release_reservation(self, idx):
        if idx is None:
            return
        with self.lock:
            self.reserved_indices.discard(idx)

    def _blacklist_patch(self, idx, radius_cells=4):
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
            if self.coverage_data is None or self.static_map_data is None:
                return 0, 0, 0.0
            total = 0
            covered = 0
            for i, v in enumerate(self.static_map_data):
                if v == 0:
                    total += 1
                    if self.coverage_data[i] == 100:
                        covered += 1
            ratio = (covered / total) if total > 0 else 0.0
            return covered, total, ratio

    def _finish_mission(self, status_msg):
        if self.mission_done:
            return
        self.mission_done = True
        self.r1.cancel()
        self.r2.cancel()
        covered, total, ratio = self.get_coverage_stats()
        self.get_logger().info(
            f'{status_msg} | Final Coverage: {ratio * 100.0:.2f}% ({covered}/{total} cells)'
        )
        self.timer.cancel()

    def _process_robot(self, handle, pose, other_handle):
        if handle.busy:
            if time.time() - handle.goal_sent_wall > 25.0:
                self.get_logger().warn(f'{handle.name} goal timed out (>25s), canceling and blacklisting patch.')
                handle.cancel()
                if handle.current_idx is not None:
                    self.release_reservation(handle.current_idx)
                    with self.lock:
                        self._blacklist_patch(handle.current_idx, radius_cells=4)
                    handle.current_idx = None
                handle.busy = False
            else:
                return False

        if handle.current_idx is not None:
            self.release_reservation(handle.current_idx)
            if handle.last_status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
                self.record_failure(handle.current_idx)
            handle.current_idx = None

        goal, idx = self.get_nearest_unvisited_goal(pose, other_handle.current_idx)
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

        covered, total, ratio = self.get_coverage_stats()
        now_wall = time.time()
        if now_wall - self.last_log_wall >= 5.0 and total > 0:
            self.last_log_wall = now_wall
            self.get_logger().info(
                f'Coverage Progress: {ratio * 100.0:.2f}% ({covered}/{total} cells)'
            )

        if total > 0 and ratio >= 0.98:
            self._finish_mission('MISSION COMPLETE (>= 98% coverage achieved)')
            return

        r1_no_goal = self._process_robot(self.r1, self.r1_pose, self.r2)
        r2_no_goal = self._process_robot(self.r2, self.r2_pose, self.r1)

        if r1_no_goal and r2_no_goal and not self.r1.busy and not self.r2.busy:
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
