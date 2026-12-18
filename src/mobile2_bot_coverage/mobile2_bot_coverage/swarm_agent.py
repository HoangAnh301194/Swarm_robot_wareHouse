"""One Nav2 client per robot. All robots compute the same strip auction."""
import hashlib
import json
import math
import zlib

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Empty

from .swarm_core import Floor, Rounds, decode, encode


class Agent(Node):
    def __init__(self):
        super().__init__('swarm_agent')
        self.robot = self.declare_parameter('robot', '').value
        self.session = self.declare_parameter('session', '').value
        names = self.declare_parameter('robots', ['robot1']).value
        if not self.session or self.robot not in names or len(set(names)) != len(names):
            raise ValueError('invalid session or roster')
        self.rounds = Rounds(names)
        self.floor = self.previous = self.goal = None
        self.queue = []
        self.busy = self.finished = self.canceling = False
        self.nav2_ready = False
        self.cancel_reason = None
        self.current_task = None
        self.current_wp = None
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.refresh = self.create_client(Empty, 'request_nomotion_update')
        self.refresh_at = 0
        self._lifecycle_nodes = (
            'amcl', 'bt_navigator', 'planner_server', 'controller_server', 'velocity_smoother'
        )
        self.lifecycle_clients = {
            n: self.create_client(GetState, f'{n}/get_state') for n in self._lifecycle_nodes
        }
        self.lifecycle_states = {n: 'unknown' for n in self._lifecycle_nodes}
        self._lifecycle_pending = set()
        self.pub = self.create_publisher(String, '/swarm/rounds', 20)
        self.create_subscription(String, '/swarm/rounds', self.receive, 20)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, latched)
        self.create_timer(.1, self.tick)
        self.create_timer(.5, self.broadcast)
        self.create_timer(.5, self._poll_lifecycle)

    def map_cb(self, msg):
        if self.floor is not None:
            return
        info = msg.info
        p = info.origin.position
        if abs(info.origin.orientation.w) < .999999 or msg.header.frame_id != 'map':
            raise ValueError('expected axis-aligned map')
        self.floor = Floor(msg.data, info.width, info.resolution, (p.x, p.y))
        meta = (info.width, info.height, info.resolution, p.x, p.y, sorted(self.rounds.names))
        self.key = hashlib.sha256(repr(meta).encode() + bytes(msg.data)).hexdigest()
        self.get_logger().info(f'{len(self.floor.tasks)} strips, session={self.session}')

    def broadcast(self):
        if self.floor is None:
            return
        rows = [[i, row[self.robot]] for i, row in self.rounds.rows.items()
                if self.robot in row]
        self.pub.publish(String(data=json.dumps([self.session, self.key, self.robot, rows])))

    def receive(self, msg):
        if self.floor is None or self.finished:
            return
        try:
            session, key, peer, rows = json.loads(msg.data)
            if session != self.session or key != self.key or peer not in self.rounds.names:
                return
            for i, state in rows:
                if peer in self.rounds.rows.get(i, {}):
                    continue
                if len(state['xy']) != 2 or not all(math.isfinite(v) for v in state['xy']):
                    continue
                decode(state['bits'], self.floor.free.size)
                self.rounds.receive(peer, i, state)
        except (ValueError, KeyError, TypeError, zlib.error):
            self.get_logger().warn('Invalid swarm packet', throttle_duration_sec=5.)

    def _poll_lifecycle(self):
        if self.finished:
            return
        for name, client in self.lifecycle_clients.items():
            if self.lifecycle_states[name] == 'active' or name in self._lifecycle_pending:
                continue
            if not client.service_is_ready():
                self.lifecycle_states[name] = 'unavailable'
                continue
            self._lifecycle_pending.add(name)
            fut = client.call_async(GetState.Request())
            fut.add_done_callback(lambda f, n=name: self._on_lifecycle_state(n, f))

    def _on_lifecycle_state(self, name, future):
        self._lifecycle_pending.discard(name)
        try:
            res = future.result()
            self.lifecycle_states[name] = res.current_state.label
        except Exception:
            self.lifecycle_states[name] = 'error'
        now_ready = all(s == 'active' for s in self.lifecycle_states.values())
        if now_ready and not self.nav2_ready:
            self.nav2_ready = True
            self.get_logger().info(f'Nav2 lifecycle ACTIVE for {self.robot}: {self.lifecycle_states}')
        elif not now_ready:
            self.nav2_ready = False

    def tick(self):
        if self.floor is None or self.finished:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if self.busy and self.goal is not None and now > self.deadline and not self.canceling:
            self.canceling = True
            self.cancel_reason = 'TIMEOUT'
            self.get_logger().warn(
                f'[{self.robot}] round={self.current_task[0] if self.current_task else -1} '
                f'strip={self.current_task[1] if self.current_task else -1} '
                f'wp={self.current_wp} status=TIMEOUT_CANCELING')
            self.goal.cancel_goal_async()  # Wait for a terminal result before releasing.
        try:
            tf = self.tf.lookup_transform('map', self.robot + 'base_link', Time())
            t = tf.transform.translation
            stamp = Time.from_msg(tf.header.stamp).nanoseconds / 1e9
            if now - stamp > 1.5:
                raise LookupError
        except (tf2_ros.TransformException, LookupError):
            self.previous = None
            if now >= self.refresh_at and self.refresh.service_is_ready():
                self.refresh.call_async(Empty.Request())
                self.refresh_at = now + 1.
            return
        xy = (t.x, t.y)
        if self.previous is not None:
            old, ts = self.previous
            if 0 < stamp - ts <= .6 and math.dist(old, xy) <= .5 * (stamp - ts) + .06:
                self.floor.sweep(old, xy)
        self.floor.paint(xy)
        self.previous = xy, stamp
        if not self.nav2_ready or not self.nav.server_is_ready():
            not_ready = {k: v for k, v in self.lifecycle_states.items() if v != 'active'}
            self.get_logger().info(
                f'Waiting for Nav2 readiness ({self.robot}): lifecycle={not_ready}, '
                f'action_ready={self.nav.server_is_ready()}',
                throttle_duration_sec=5.)
            return
        if self.busy:
            return
        if self.queue:
            self.send(xy)
            return
        r = self.rounds
        if self.robot not in r.rows.get(r.index, {}):
            r.receive(self.robot, r.index, {'xy': list(xy), 'bits': encode(self.floor.covered)})
            self.broadcast()
        if not r.ready():
            missing = sorted(r.names - r.rows[r.index].keys())
            self.get_logger().info(f'Round {r.index} waiting for {missing}', throttle_duration_sec=10.)
            return
        round_idx = r.index
        plan, missed = r.advance(self.floor)
        self.get_logger().info(f'Round {round_idx} assignments={plan}')
        if not plan:
            self.finished = True
            status = 'PARTIAL' if missed or not self.floor.tasks else 'STRIPS_FINISHED'
            free = self.floor.free.sum()
            self.get_logger().info(
                f'{status} remaining_strips={missed} floor={self.floor.covered.sum()}/{free}')
        elif self.robot in plan:
            task_id, a, b = plan[self.robot]
            self.current_task = (round_idx, task_id, a, b)
            self.queue = [a] if a == b else [a, b]

    def send(self, xy):
        idx = self.queue.pop(0)
        self.current_wp = idx
        target = self.floor.xy(idx)
        direction = self.floor.xy(self.queue[0]) if self.queue else target
        origin = target if self.queue else xy
        yaw = math.atan2(direction[1] - origin[1], direction[0] - origin[0])
        request = NavigateToPose.Goal()
        pose = request.pose
        pose.header.frame_id = 'map'
        pose.pose.position.x, pose.pose.position.y = target
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        self.busy = True
        self.cancel_reason = None
        self.nav.send_goal_async(request).add_done_callback(self.accepted)

    def accepted(self, future):
        self.goal = future.result()
        if not self.goal.accepted:
            self.done('REJECTED')
            return
        self.deadline = self.get_clock().now().nanoseconds / 1e9 + 120.
        self.goal.get_result_async().add_done_callback(self.result)

    def result(self, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            label = 'SUCCEEDED'
        elif status == GoalStatus.STATUS_CANCELED:
            label = 'TIMEOUT' if self.cancel_reason == 'TIMEOUT' else 'CANCELED'
        elif status == GoalStatus.STATUS_ABORTED:
            label = 'ABORTED'
        else:
            label = f'STATUS_{status}'
        self.done(label)

    def done(self, status_label):
        r_idx = self.current_task[0] if self.current_task else -1
        t_id = self.current_task[1] if self.current_task else -1
        if status_label == 'SUCCEEDED':
            self.get_logger().info(
                f'[{self.robot}] round={r_idx} strip={t_id} wp={self.current_wp} status=SUCCEEDED')
        else:
            self.queue.clear()
            self.get_logger().warn(
                f'[{self.robot}] round={r_idx} strip={t_id} wp={self.current_wp} '
                f'status={status_label} -> Strip interrupted, remaining cells return to auction')
        self.busy = self.canceling = False
        self.cancel_reason = None
        self.goal = None


def main(args=None):
    rclpy.init(args=args)
    node = Agent()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node.busy and node.goal is not None and rclpy.ok():
            node.goal.cancel_goal_async()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
