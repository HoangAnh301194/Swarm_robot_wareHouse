import time
import unittest
import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState

from mobile2_bot_coverage.swarm_agent import Agent


class FakeFuture:
    def __init__(self, result_obj=None, exc=None):
        self._cb = None
        self._res = result_obj
        self._exc = exc
        self.canceled = False

    def add_done_callback(self, cb):
        self._cb = cb

    def cancel(self):
        self.canceled = True

    def result(self):
        if self._exc is not None:
            raise self._exc
        return self._res

    def resolve(self, result_obj=None, exc=None):
        self._res = result_obj
        self._exc = exc
        if self._cb is not None:
            self._cb(self)


class FakeLifecycleClient:
    def __init__(self, ready=True):
        self.ready = ready
        self.futures = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, req):
        f = FakeFuture()
        self.futures.append(f)
        return f


class FakeNavClient:
    def __init__(self, ready=True):
        self.ready = ready
        self.futures = []

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, req):
        f = FakeFuture()
        self.futures.append(f)
        return f


def make_state_res(label):
    res = GetState.Response()
    res.current_state = State(id=3 if label == 'active' else 2, label=label)
    return res


class TestSwarmLifecycle(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if rclpy.ok():
            rclpy.shutdown()
        rclpy.init(args=['--ros-args', '-p', 'robot:=robot1', '-p', 'session:=test_sess'])

    @classmethod
    def tearDownClass(cls):
        if rclpy.ok():
            rclpy.shutdown()

    def _make_agent(self):
        node = Agent()
        node.lifecycle_clients = {
            n: FakeLifecycleClient(ready=True) for n in node._lifecycle_nodes
        }
        node.nav = FakeNavClient(ready=True)
        return node

    def test_e1_service_disappears_mid_run(self):
        node = self._make_agent()
        try:
            node._poll_lifecycle()
            for n, c in node.lifecycle_clients.items():
                c.futures[-1].resolve(make_state_res('active'))
            self.assertTrue(node.nav2_ready)

            # Service disappears mid-run (e.g. planner_server crash)
            node.lifecycle_clients['planner_server'].ready = False
            node._poll_lifecycle()
            self.assertFalse(node.nav2_ready)
            self.assertEqual(node.lifecycle_states['planner_server'], 'unavailable')
        finally:
            node.destroy_node()

    def test_e2_pending_request_timeout_and_retry(self):
        node = self._make_agent()
        try:
            node._poll_lifecycle()
            self.assertIn('bt_navigator', node._lifecycle_pending)
            # Simulate hung GetState > 2s
            node._lifecycle_pending['bt_navigator']['sent_at'] = time.monotonic() - 2.5
            stale_fut = node.lifecycle_clients['bt_navigator'].futures[-1]
            node._poll_lifecycle()
            self.assertTrue(stale_fut.canceled)
            self.assertEqual(node.lifecycle_states['bt_navigator'], 'timeout')
            self.assertFalse(node.nav2_ready)

            # Allow retry after poll interval
            node.lifecycle_last_poll['bt_navigator'] = time.monotonic() - 1.0
            node._poll_lifecycle()
            self.assertEqual(len(node.lifecycle_clients['bt_navigator'].futures), 2)
            # Old stale callback must be ignored
            stale_fut.resolve(make_state_res('active'))
            self.assertEqual(node.lifecycle_states['bt_navigator'], 'timeout')
            # New callback activates
            for n, c in node.lifecycle_clients.items():
                if n in node._lifecycle_pending:
                    c.futures[-1].resolve(make_state_res('active'))
            self.assertTrue(node.nav2_ready)
        finally:
            node.destroy_node()

    def test_e3_acceptance_timeout_and_stale_callback(self):
        node = self._make_agent()
        try:
            from geometry_msgs.msg import TransformStamped
            from unittest.mock import Mock
            from mobile2_bot_coverage.swarm_core import Floor
            node.floor = Floor([0] * 400, 20, 0.05, (0.0, 0.0))
            node.tf = Mock()
            node.tf.lookup_transform.return_value = TransformStamped()
            node.lifecycle_states = dict.fromkeys(node._lifecycle_nodes, 'active')
            node.lifecycle_updated_at = dict.fromkeys(node._lifecycle_nodes, time.monotonic())
            node.queue = [105]
            node.send((0.5, 0.5))
            self.assertTrue(node.busy)
            self.assertEqual(node.action_state, 'SENDING_GOAL')
            sent_gen = node._action_gen

            # Simulate acceptance timeout > 5s with healthy TF & Nav2
            node.accept_deadline = time.monotonic() - 0.1
            node.tick()
            self.assertTrue(node.busy)
            self.assertEqual(node.action_state, 'RECOVERY_REQUIRED')
            self.assertEqual(node.queue, [])

            # Subsequent tick must NOT send new goals or join auction
            sent_before = len(node.nav.futures)
            node.tick()
            self.assertEqual(len(node.nav.futures), sent_before)
            self.assertEqual(node.action_state, 'RECOVERY_REQUIRED')

            # Late acceptance for stale generation must cancel the late goal
            late_goal = Mock(accepted=True)
            node.nav.futures[-1].resolve(late_goal)
            late_goal.cancel_goal_async.assert_called_once()
        finally:
            node.destroy_node()

    def test_e3_1_cancel_timeout_and_comm_error(self):
        node = self._make_agent()
        try:
            from geometry_msgs.msg import TransformStamped
            from unittest.mock import Mock
            from mobile2_bot_coverage.swarm_core import Floor
            node.floor = Floor([0] * 400, 20, 0.05, (0.0, 0.0))
            node.tf = Mock()
            node.tf.lookup_transform.return_value = TransformStamped()
            node.lifecycle_states = dict.fromkeys(node._lifecycle_nodes, 'active')
            node.lifecycle_updated_at = dict.fromkeys(node._lifecycle_nodes, time.monotonic())

            # Cancel timeout must hold RECOVERY_REQUIRED
            node.action_state = 'CANCELING'
            node.busy = True
            node.canceling = True
            node.cancel_deadline = time.monotonic() - 0.1
            node.tick()
            self.assertEqual(node.action_state, 'RECOVERY_REQUIRED')
            self.assertTrue(node.busy)

            # Comm exception on send_goal_async -> RECOVERY_REQUIRED
            node.action_state = 'IDLE'
            node.busy = False
            node.queue = [105]
            node.send((0.5, 0.5))
            node.nav.futures[-1].resolve(exc=RuntimeError('dds error'))
            self.assertEqual(node.action_state, 'RECOVERY_REQUIRED')
            self.assertTrue(node.busy)

            # E3.2: STATUS_UNKNOWN -> RECOVERY_REQUIRED
            node.action_state = 'EXECUTING'
            node.busy = True
            node._action_gen += 1
            res_fut = Mock()
            res_fut.result.return_value = Mock(status=0)  # GoalStatus.STATUS_UNKNOWN
            node.result(res_fut, gen=node._action_gen)
            self.assertEqual(node.action_state, 'RECOVERY_REQUIRED')
            self.assertTrue(node.busy)

            # E3.2: synchronous send_goal_async exception -> RECOVERY_REQUIRED
            node.action_state = 'IDLE'
            node.busy = False
            node.queue = [105]
            node.nav.send_goal_async = Mock(side_effect=RuntimeError('sync dds error'))
            node.send((0.5, 0.5))
            self.assertEqual(node.action_state, 'RECOVERY_REQUIRED')
            self.assertTrue(node.busy)

            # BUG-015: synchronous get_result_async exception -> RECOVERY_REQUIRED
            node.action_state = 'SENDING_GOAL'
            node.busy = True
            node._action_gen += 1
            bad_goal = Mock(accepted=True)
            bad_goal.get_result_async.side_effect = RuntimeError('sync result error')
            goal_fut = Mock()
            goal_fut.result.return_value = bad_goal
            node.accepted(goal_fut, gen=node._action_gen)
            self.assertEqual(node.action_state, 'RECOVERY_REQUIRED')
            self.assertTrue(node.busy)
        finally:
            node.destroy_node()


if __name__ == '__main__':
    unittest.main()
