"""One Nav2 client per robot. All robots compute the same strip auction."""
import hashlib
import json
import math
import zlib

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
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
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.refresh = self.create_client(Empty, 'request_nomotion_update')
        self.refresh_at = 0
        self.pub = self.create_publisher(String, '/swarm/rounds', 20)
        self.create_subscription(String, '/swarm/rounds', self.receive, 20)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, latched)
        self.create_timer(.1, self.tick)
        self.create_timer(.5, self.broadcast)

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

    def tick(self):
        if self.floor is None or self.finished:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if self.busy and self.goal is not None and now > self.deadline and not self.canceling:
            self.canceling = True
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
        if self.busy or not self.nav.server_is_ready():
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
        plan, missed = r.advance(self.floor)
        self.get_logger().info(f'Round {r.index - 1} assignments={plan}')
        if not plan:
            self.finished = True
            status = 'PARTIAL' if missed or not self.floor.tasks else 'STRIPS_FINISHED'
            free = self.floor.free.sum()
            self.get_logger().info(
                f'{status} remaining_strips={missed} floor={self.floor.covered.sum()}/{free}')
        elif self.robot in plan:
            _, a, b = plan[self.robot]
            self.queue = [a] if a == b else [a, b]

    def send(self, xy):
        target = self.floor.xy(self.queue.pop(0))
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
        self.nav.send_goal_async(request).add_done_callback(self.accepted)

    def accepted(self, future):
        self.goal = future.result()
        if not self.goal.accepted:
            self.done(False)
            return
        self.deadline = self.get_clock().now().nanoseconds / 1e9 + 120.
        self.goal.get_result_async().add_done_callback(self.result)

    def result(self, future):
        self.done(future.result().status == GoalStatus.STATUS_SUCCEEDED)

    def done(self, success):
        if not success:
            self.queue.clear()
            self.get_logger().warn('Strip interrupted, remaining cells return to auction')
        self.busy = self.canceling = False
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
