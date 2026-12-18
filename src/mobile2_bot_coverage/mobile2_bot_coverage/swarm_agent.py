"""One Nav2 client per robot. All robots compute the same strip auction."""
import hashlib
import json
import math
import random
import time
import uuid
import zlib

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Empty

from .swarm_auction import available_tasks, compute_bid, conflicts as strip_conflicts, select_winner
from .swarm_core import Floor, Rounds, decode, encode
from .swarm_protocol import (
    ClaimKey,
    GrantRecord,
    PeerTracker,
    compute_claim_digest,
    make_envelope,
    validate_envelope,
)
from .swarm_reservation import ReservationState, ReservationTable


class Agent(Node):
    def __init__(self):
        super().__init__('swarm_agent')
        self.robot = self.declare_parameter('robot', '').value
        self.session = self.declare_parameter('session', '').value
        self.auction_mode = self.declare_parameter('auction_mode', 'synchronous').value
        if self.auction_mode not in ('synchronous', 'asynchronous'):
            raise ValueError(f'invalid auction_mode: {self.auction_mode}')
        names = self.declare_parameter('robots', ['robot1']).value
        if not self.session or self.robot not in names or len(set(names)) != len(names):
            raise ValueError('invalid session or roster')
        self.rounds = Rounds(names)
        self.boot_id = uuid.uuid4().hex[:12]
        self.epoch = 0
        self.msg_seq = 0
        self.cov_seq = 0
        self.last_xy = None
        self.last_yaw = 0.0
        self.tf_fresh = False
        self.table = None
        self.peer_tracker = PeerTracker(names)
        self.async_claim_key = None
        self.async_claim_task = None
        self.async_exec_waypoints = []
        self.last_claim_tx_mono = 0.0
        self.async_backoff_until = 0.0
        self.last_renew_mono = 0.0
        self.renew_seq = 0
        self.floor = self.previous = self.goal = None
        self.queue = []
        self.busy = self.finished = self.canceling = False
        self.nav2_ready = False
        self.action_state = 'IDLE'
        self._action_gen = 0
        self.accept_deadline = 0.0
        self.cancel_deadline = 0.0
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
        self.lifecycle_updated_at = {n: 0.0 for n in self._lifecycle_nodes}
        self.lifecycle_last_poll = {n: 0.0 for n in self._lifecycle_nodes}
        self._lifecycle_pending = {}
        self._lifecycle_gen = 0
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        if self.auction_mode == 'synchronous':
            self.pub = self.create_publisher(String, '/swarm/rounds', 20)
            self.create_subscription(String, '/swarm/rounds', self.receive, 20)
            self.create_timer(.5, self.broadcast)
        else:
            self.status_pub = self.create_publisher(String, '/swarm/status', 50)
            self.res_pub = self.create_publisher(String, '/swarm/reservations', 50)
            self.cov_pub = self.create_publisher(String, '/swarm/coverage', 50)
            self.create_subscription(String, '/swarm/status', self._on_status, 50)
            self.create_subscription(String, '/swarm/reservations', self._on_reservation, 50)
            self.create_subscription(String, '/swarm/coverage', self._on_coverage, 50)
            self.create_timer(.5, self._async_heartbeat, clock=self._steady_clock)
            self.create_timer(.5, self._async_publish_coverage)
            self.create_timer(.1, self._async_coord_tick, clock=self._steady_clock)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, latched)
        self.create_timer(.1, self.tick)
        self.create_timer(.5, self._poll_lifecycle, clock=self._steady_clock)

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
        if self.auction_mode == 'asynchronous':
            self.table = ReservationTable(
                self.rounds.names,
                self.floor,
                session=self.session,
                map_key=self.key,
                local_robot_id=self.robot,
                local_boot_id=self.boot_id,
            )
        self.get_logger().info(
            f'{len(self.floor.tasks)} strips, session={self.session}, mode={self.auction_mode}')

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

    def _recompute_nav2_ready(self, now_mono=None):
        if now_mono is None:
            now_mono = time.monotonic()
        all_active = all(s == 'active' for s in self.lifecycle_states.values())
        all_fresh = all(
            (now_mono - self.lifecycle_updated_at[n]) <= 5.0
            for n in self._lifecycle_nodes
        )
        action_ready = self.nav.server_is_ready()
        now_ready = all_active and all_fresh and action_ready
        if now_ready and not self.nav2_ready:
            self.nav2_ready = True
            self.get_logger().info(f'Nav2 lifecycle ACTIVE for {self.robot}: {self.lifecycle_states}')
        elif not now_ready and self.nav2_ready:
            self.nav2_ready = False
            self.get_logger().warn(
                f'Nav2 readiness LOST for {self.robot}: states={self.lifecycle_states}, '
                f'action_ready={action_ready}')
        else:
            self.nav2_ready = now_ready
        return self.nav2_ready

    def _poll_lifecycle(self):
        if self.finished:
            return
        now_mono = time.monotonic()
        # Expire timed-out pending GetState requests (E2)
        for name, info in list(self._lifecycle_pending.items()):
            if now_mono - info['sent_at'] > 2.0:
                fut = info['future']
                if hasattr(fut, 'cancel'):
                    try:
                        fut.cancel()
                    except Exception:
                        pass
                self._lifecycle_pending.pop(name, None)
                self.lifecycle_states[name] = 'timeout'
                self.lifecycle_updated_at[name] = now_mono

        interval = 2.0 if self.nav2_ready else 0.5
        for name, client in self.lifecycle_clients.items():
            if not client.service_is_ready():
                self.lifecycle_states[name] = 'unavailable'
                self.lifecycle_updated_at[name] = now_mono
                self._lifecycle_pending.pop(name, None)
                continue
            if name in self._lifecycle_pending:
                continue
            if now_mono - self.lifecycle_last_poll[name] < interval:
                continue
            self._lifecycle_gen += 1
            gen = self._lifecycle_gen
            self.lifecycle_last_poll[name] = now_mono
            fut = client.call_async(GetState.Request())
            self._lifecycle_pending[name] = {
                'future': fut,
                'sent_at': now_mono,
                'generation': gen,
            }
            fut.add_done_callback(lambda f, n=name, g=gen: self._on_lifecycle_state(n, g, f))
        self._recompute_nav2_ready(now_mono)

    def _on_lifecycle_state(self, name, gen, future):
        pending = self._lifecycle_pending.get(name)
        if pending is None or pending['generation'] != gen:
            return
        self._lifecycle_pending.pop(name, None)
        now_mono = time.monotonic()
        try:
            res = future.result()
            self.lifecycle_states[name] = res.current_state.label
        except Exception:
            self.lifecycle_states[name] = 'error'
        self.lifecycle_updated_at[name] = now_mono
        self._recompute_nav2_ready(now_mono)

    def tick(self):
        if self.floor is None or self.finished:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        now_mono = time.monotonic()
        # Action watchdogs (E3 / E3.1): acceptance timeout (5s), execution timeout (120s sim), cancel timeout (5s)
        if self.action_state == 'SENDING_GOAL' and now_mono > self.accept_deadline:
            self._action_gen += 1
            self._enter_recovery('ACCEPT_TIMEOUT')
        elif self.action_state == 'EXECUTING' and self.goal is not None and now > self.deadline:
            self.action_state = 'CANCELING'
            self.canceling = True
            self.cancel_reason = 'TIMEOUT'
            self.cancel_deadline = now_mono + 5.0
            self.get_logger().warn(
                f'[{self.robot}] round={self.current_task[0] if self.current_task else -1} '
                f'strip={self.current_task[1] if self.current_task else -1} '
                f'wp={self.current_wp} status=TIMEOUT_CANCELING')
            try:
                self.goal.cancel_goal_async()
            except Exception as exc:
                self.get_logger().warn(f'[{self.robot}] cancel_goal_async comm error: {exc}')
                self._action_gen += 1
                self._enter_recovery('COMM_ERROR')
        elif self.action_state == 'CANCELING' and now_mono > self.cancel_deadline:
            self._action_gen += 1
            self._enter_recovery('CANCEL_TIMEOUT')
        try:
            tf = self.tf.lookup_transform('map', self.robot + 'base_link', Time())
            t = tf.transform.translation
            stamp = Time.from_msg(tf.header.stamp).nanoseconds / 1e9
            if now - stamp > 1.5:
                raise LookupError
        except (tf2_ros.TransformException, LookupError):
            self.tf_fresh = False
            self.previous = None
            if now >= self.refresh_at and self.refresh.service_is_ready():
                self.refresh.call_async(Empty.Request())
                self.refresh_at = now + 1.
            return
        xy = (t.x, t.y)
        q = tf.transform.rotation
        self.last_xy = xy
        self.last_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.tf_fresh = True
        if self.previous is not None:
            old, ts = self.previous
            if 0 < stamp - ts <= .6 and math.dist(old, xy) <= .5 * (stamp - ts) + .06:
                self.floor.sweep(old, xy)
        self.floor.paint(xy)
        self.previous = xy, stamp
        if not self._recompute_nav2_ready(now_mono):
            not_ready = {k: v for k, v in self.lifecycle_states.items() if v != 'active'}
            self.get_logger().info(
                f'Waiting for Nav2 readiness ({self.robot}): lifecycle={not_ready}, '
                f'action_ready={self.nav.server_is_ready()}',
                throttle_duration_sec=5.)
            return
        if self.action_state == 'RECOVERY_REQUIRED':
            self.get_logger().warn(
                f'[{self.robot}] in RECOVERY_REQUIRED; blocking auction and new goals',
                throttle_duration_sec=5.)
            return
        if self.busy:
            return
        if self.queue:
            if self.auction_mode == 'asynchronous':
                res = self.table.reservations.get(self.async_claim_key) if self.table and self.async_claim_key else None
                if res is None or res.state != ReservationState.EXECUTING:
                    self.get_logger().warn(
                        f'[{self.robot}] blocking next waypoint: reservation not EXECUTING ({res.state if res else None})')
                    self.queue.clear()
                    return
            self.send(xy)
            return
        if self.auction_mode == 'asynchronous':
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
        self.action_state = 'SENDING_GOAL'
        self._action_gen += 1
        gen = self._action_gen
        self.accept_deadline = time.monotonic() + 5.0
        self.cancel_reason = None
        try:
            self.nav.send_goal_async(request).add_done_callback(lambda f, g=gen: self.accepted(f, g))
        except Exception as exc:
            self.get_logger().warn(f'[{self.robot}] send_goal_async sync comm error: {exc}')
            self._action_gen += 1
            self._enter_recovery('COMM_ERROR')

    def _enter_recovery(self, reason):
        r_idx = self.current_task[0] if self.current_task else -1
        t_id = self.current_task[1] if self.current_task else -1
        self.get_logger().warn(
            f'[{self.robot}] round={r_idx} strip={t_id} wp={self.current_wp} '
            f'status={reason} -> RECOVERY_REQUIRED')
        self.action_state = 'RECOVERY_REQUIRED'
        self.busy = True
        self.canceling = False
        self.cancel_reason = None
        self.queue.clear()
        self.goal = None

    def accepted(self, future, gen=None):
        if gen is not None and gen != self._action_gen:
            try:
                late_goal = future.result()
                if late_goal is not None and late_goal.accepted:
                    self.get_logger().warn(
                        f'[{self.robot}] late goal acceptance for stale gen={gen}, canceling')
                    late_goal.cancel_goal_async()
            except Exception:
                pass
            return
        try:
            self.goal = future.result()
        except Exception as exc:
            self.get_logger().warn(f'[{self.robot}] send_goal_async comm error: {exc}')
            self._action_gen += 1
            self._enter_recovery('COMM_ERROR')
            return
        if self.goal is None or not self.goal.accepted:
            self.done('REJECTED')
            return
        self.action_state = 'EXECUTING'
        self.deadline = self.get_clock().now().nanoseconds / 1e9 + 120.
        try:
            self.goal.get_result_async().add_done_callback(lambda f, g=gen: self.result(f, g))
        except Exception as exc:
            self.get_logger().warn(f'[{self.robot}] get_result_async sync comm error: {exc}')
            self._action_gen += 1
            self._enter_recovery('COMM_ERROR')

    def result(self, future, gen=None):
        if gen is not None and gen != self._action_gen:
            return
        try:
            status = future.result().status
        except Exception as exc:
            self.get_logger().warn(f'[{self.robot}] get_result_async comm error: {exc}')
            self._action_gen += 1
            self._enter_recovery('COMM_ERROR')
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            label = 'SUCCEEDED'
        elif status == GoalStatus.STATUS_CANCELED:
            label = 'TIMEOUT' if self.cancel_reason == 'TIMEOUT' else 'CANCELED'
        elif status == GoalStatus.STATUS_ABORTED:
            label = 'ABORTED'
        else:
            self._action_gen += 1
            self._enter_recovery(f'UNKNOWN_STATUS_{status}')
            return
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
        self.action_state = 'IDLE'
        self.cancel_reason = None
        self.goal = None
        if self.auction_mode == 'asynchronous' and self.async_claim_key is not None:
            if status_label == 'SUCCEEDED' and not self.queue:
                outcome = 'COMPLETED'
                if self.async_claim_task is not None and self.floor is not None:
                    tid, a, b = self.async_claim_task
                    mask = (
                        ~self.floor.covered
                        if tid < len(self.floor.tasks)
                        else self.floor.cleanup_targets(self.floor.covered)
                    )
                    if mask[a:b + 1].any():
                        outcome = 'NO_PROGRESS'
                self._async_release_current(outcome)
            elif status_label != 'SUCCEEDED':
                self._async_release_current('FAILED')

    # --- Asynchronous P1b Coordination Engine ---
    def _next_seq(self):
        self.msg_seq += 1
        return self.msg_seq

    def _publish_env(self, pub, msg_type, payload):
        if self.floor is None:
            return
        env = make_envelope(
            self.session, self.key, self.robot, self.boot_id,
            self._next_seq(), msg_type, payload,
        )
        pub.publish(String(data=json.dumps(env)))

    def _async_heartbeat(self):
        if self.floor is None or self.last_xy is None or self.finished:
            return
        t_id = self.async_claim_task[0] if self.async_claim_task else None
        self._publish_env(self.status_pub, 'STATUS', {
            'xy': [float(self.last_xy[0]), float(self.last_xy[1])],
            'yaw': float(self.last_yaw),
            'state': self.action_state,
            'nav_ready': bool(self.nav2_ready),
            'task_id': t_id,
        })

    def _async_publish_coverage(self):
        if self.floor is None or self.finished:
            return
        self.cov_seq += 1
        self._publish_env(self.cov_pub, 'COVERAGE', {
            'coverage_seq': self.cov_seq,
            'bits': encode(self.floor.covered),
        })

    def _on_status(self, msg):
        if self.floor is None:
            return
        ok, env = validate_envelope(msg.data, self.session, self.key, self.rounds.names)
        if not ok:
            return
        if env['type'] != 'STATUS':
            return
        self.peer_tracker.update_status(
            env['sender'], env['boot_id'], env['seq'], env['payload'], time.monotonic()
        )

    def _on_coverage(self, msg):
        if self.floor is None or self.finished:
            return
        ok, env = validate_envelope(msg.data, self.session, self.key, self.rounds.names)
        if not ok or env['type'] != 'COVERAGE':
            return
        try:
            bits = decode(env['payload']['bits'], self.floor.free.size)
            self.floor.covered |= bits
        except (ValueError, zlib.error):
            pass

    def _on_reservation(self, msg):
        if self.floor is None or self.table is None:
            return
        num_tasks = len(self.floor.tasks) + len(self.floor.cleanup)
        ok, env = validate_envelope(
            msg.data, self.session, self.key, self.rounds.names,
            floor_size=self.floor.free.size, num_tasks=num_tasks,
        )
        if not ok:
            return
        mtype = env['type']
        p = env['payload']
        sender = env['sender']
        sender_boot = env['boot_id']
        now_mono = time.monotonic()

        if mtype == 'CLAIM':
            key = ClaimKey.from_dict(p['key'])
            if sender != key.owner:
                return
            # BUG-016: If both robots simultaneously self-proposed conflicting claims,
            # yield deterministically to lower (task_id, owner) if we have no peer grants yet.
            if (
                sender != self.robot
                and self.async_claim_key is not None
                and self.async_claim_task is not None
                and self.action_state == 'IDLE'
            ):
                my_res = self.table.reservations.get(self.async_claim_key)
                my_recv = self.table.received_grants.get(self.async_claim_key, {})
                if (
                    my_res is not None
                    and my_res.state in (ReservationState.PROPOSING, ReservationState.GRANTED)
                    and set(my_recv.keys()).issubset({self.robot})
                    and (
                        p['task_id'] == self.async_claim_task[0]
                        or strip_conflicts(self.floor, (p['task_id'], p['start'], p['end']), self.async_claim_task)
                    )
                    and (p['task_id'], sender) < (self.async_claim_task[0], self.robot)
                ):
                    self.get_logger().info(
                        f'[{self.robot}] yielding uncommitted claim strip={self.async_claim_task[0]} '
                        f'to higher-priority peer {sender} strip={p["task_id"]}')
                    self._async_release_current('WITHDRAWN')
                    self.async_backoff_until = now_mono + random.uniform(0.15, 0.35)
            ok_g, res_g = self.table.grant(
                key, p['task_id'], p['start'], p['end'],
                self.robot, now_mono, voter_boot_id=self.boot_id,
            )
            if ok_g:
                self._publish_env(self.res_pub, 'GRANT', {
                    'key': key.to_dict(),
                    'task_id': p['task_id'],
                    'voter': self.robot,
                    'voter_boot_id': self.boot_id,
                    'claim_digest': res_g.claim_digest,
                })
            else:
                self._publish_env(self.res_pub, 'DENY', {
                    'key': key.to_dict(),
                    'task_id': p['task_id'],
                    'reason': str(res_g),
                })
        elif mtype == 'GRANT':
            key = ClaimKey.from_dict(p['key'])
            rec = GrantRecord(
                voter=str(p['voter']),
                voter_boot_id=str(p.get('voter_boot_id', sender_boot)),
                key=key,
                task_id=int(p['task_id']),
                claim_digest=str(p['claim_digest']),
            )
            self.table.record_received_grant(sender, sender_boot, rec)
        elif mtype == 'COMMIT':
            key = ClaimKey.from_dict(p['key'])
            grants = [GrantRecord.from_dict(g) for g in p['grants']]
            if self.table.observe_commit(key, p['task_id'], p['start'], p['end'], grants, now_mono):
                if key.owner != self.robot:
                    self.table.start_executing(key, now_mono)
        elif mtype == 'RENEW':
            key = ClaimKey.from_dict(p['key'])
            self.table.renew(key, int(p['renewal_seq']), now_mono)
        elif mtype == 'RELEASE':
            key = ClaimKey.from_dict(p['key'])
            if self.table.release(key, p['outcome'], now_mono, sender=sender, event_id=p['event_id']):
                self._publish_env(self.res_pub, 'RELEASE_ACK', {
                    'key': key.to_dict(),
                    'task_id': p['task_id'],
                    'voter': self.robot,
                })

    def _async_release_current(self, outcome):
        if self.table is None or self.async_claim_key is None:
            return
        key = self.async_claim_key
        task_id = self.async_claim_task[0] if self.async_claim_task else -1
        ev_id = f'{self.boot_id}_{key.epoch}_{outcome}'
        now_mono = time.monotonic()
        self.table.release(key, outcome, now_mono, sender=self.robot, event_id=ev_id)
        self._publish_env(self.res_pub, 'RELEASE', {
            'key': key.to_dict(),
            'task_id': task_id,
            'outcome': outcome,
            'event_id': ev_id,
        })
        self.async_claim_key = None
        self.async_claim_task = None
        self.async_exec_waypoints = []
        self.last_claim_tx_mono = 0.0

    def _async_coord_tick(self):
        if self.floor is None or self.table is None or self.finished:
            return
        now_mono = time.monotonic()
        # Renew active lease every 1.0s
        if self.async_claim_key is not None and self.action_state in ('SENDING_GOAL', 'EXECUTING'):
            if now_mono - self.last_renew_mono >= 1.0:
                self.last_renew_mono = now_mono
                self.renew_seq += 1
                self.table.renew(self.async_claim_key, self.renew_seq, now_mono)
                self._publish_env(self.res_pub, 'RENEW', {
                    'key': self.async_claim_key.to_dict(),
                    'task_id': self.async_claim_task[0],
                    'renewal_seq': self.renew_seq,
                })

        # Expire timed-out proposals or stale peer leases
        expired = self.table.expire(now_mono)
        for exp_key, exp_status in expired:
            if exp_key == self.async_claim_key and exp_status == 'WITHDRAWN':
                self.get_logger().warn(
                    f'[{self.robot}] claim {exp_key.claim_id} timed out waiting quorum -> WITHDRAWN')
                self._publish_env(self.res_pub, 'RELEASE', {
                    'key': exp_key.to_dict(),
                    'task_id': self.async_claim_task[0] if self.async_claim_task else -1,
                    'outcome': 'WITHDRAWN',
                    'event_id': f'{self.boot_id}_{exp_key.epoch}_WITHDRAWN',
                })
                self.async_claim_key = None
                self.async_claim_task = None
                self.async_backoff_until = now_mono + random.uniform(0.1, 0.4)

        if not self.nav2_ready or not self.tf_fresh or not self.table.reconciled:
            return
        if self.action_state != 'IDLE' or self.busy or self.queue:
            return
        if self.last_xy is None or now_mono < self.async_backoff_until:
            return

        # If we have a pending claim, check for quorum
        if self.async_claim_key is not None:
            key = self.async_claim_key
            task = self.async_claim_task
            recv = self.table.received_grants.get(key, {})
            if len(recv) >= self.table.quorum:
                grants = list(recv.values())
                if self.table.observe_commit(key, *task, grants, now_mono):
                    if self.table.authorize_local_execution(key, now_mono):
                        self._publish_env(self.res_pub, 'COMMIT', {
                            'key': key.to_dict(),
                            'task_id': task[0],
                            'start': task[1],
                            'end': task[2],
                            'grants': [g.to_dict() for g in grants],
                        })
                        self.last_renew_mono = now_mono
                        self.current_task = (key.epoch, task[0], task[1], task[2])
                        self.queue = list(self.async_exec_waypoints)
                        self.get_logger().info(
                            f'[{self.robot}] async COMMITTED strip={task[0]} ({self.queue[0]}->{self.queue[-1]}) '
                            f'quorum={len(grants)}/{len(self.rounds.names)}')
                        self.send(self.last_xy)
            elif now_mono - self.last_claim_tx_mono >= 0.4:
                self.last_claim_tx_mono = now_mono
                self._publish_env(self.res_pub, 'CLAIM', {
                    'key': key.to_dict(),
                    'task_id': task[0],
                    'start': task[1],
                    'end': task[2],
                })
                if self.robot in recv:
                    self._publish_env(self.res_pub, 'GRANT', {
                        'key': key.to_dict(),
                        'task_id': task[0],
                        'voter': self.robot,
                        'voter_boot_id': self.boot_id,
                        'claim_digest': recv[self.robot].claim_digest,
                    })
            return

        # BUG-017: Wait for enough live peers to form quorum before proposing CLAIM
        alive_peers = sum(
            1 for r in self.rounds.names
            if r != self.robot and self.peer_tracker.is_alive(r, now_mono)
        )
        if alive_peers + 1 < self.table.quorum:
            self.get_logger().info(
                f'[{self.robot}] waiting for peers ({alive_peers + 1}/{self.table.quorum} alive) before claiming',
                throttle_duration_sec=5.)
            return

        # Otherwise pick best available strip and propose CLAIM
        avail = available_tasks(
            self.floor, self.floor.covered, self.table.active_tuples(),
            self.table.failures, quarantined=self.table.quarantined_tasks,
        )
        if not avail:
            if not self.table.has_incomplete_work():
                self.finished = True
                free = int(self.floor.free.sum())
                cov = int(self.floor.covered.sum())
                status = 'STRIPS_FINISHED' if not self.table.failures else 'PARTIAL'
                self.get_logger().info(f'[{self.robot}] ASYNC {status} floor={cov}/{free}')
            return

        self.epoch += 1
        cid = f'c_{self.epoch}'
        robot_snap = {
            'robot_id': self.robot,
            'boot_id': self.boot_id,
            'epoch': self.epoch,
            'claim_id': cid,
            'xy': self.last_xy,
            'yaw': self.last_yaw,
        }
        bids = [
            compute_bid(self.floor, robot_snap, t, self.table.failures.get(t[0], 0))
            for t in avail
        ]
        winner = select_winner(bids)
        if winner is None:
            return
        t_obj = next(t for t in avail if t[0] == winner.task_id)
        key = winner.key
        if self.table.request(key, *t_obj, now=now_mono) is None:
            return
        ok_g, rec = self.table.grant(
            key, *t_obj, self.robot, now_mono, voter_boot_id=self.boot_id
        )
        if ok_g:
            self.table.record_received_grant(self.robot, self.boot_id, rec)
        self.async_claim_key = key
        self.async_claim_task = t_obj
        self.async_exec_waypoints = [winner.start] if winner.start == winner.end else [winner.start, winner.end]
        self.last_claim_tx_mono = now_mono
        self._publish_env(self.res_pub, 'CLAIM', {
            'key': key.to_dict(),
            'task_id': t_obj[0],
            'start': t_obj[1],
            'end': t_obj[2],
        })
        if ok_g:
            self._publish_env(self.res_pub, 'GRANT', {
                'key': key.to_dict(),
                'task_id': t_obj[0],
                'voter': self.robot,
                'voter_boot_id': self.boot_id,
                'claim_digest': rec.claim_digest,
            })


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
