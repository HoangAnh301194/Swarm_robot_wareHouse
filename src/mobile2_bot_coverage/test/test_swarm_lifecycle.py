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
            from mobile2_bot_coverage.swarm_core import Floor
            node.floor = Floor([0] * 100, 10, 0.5, (0.0, 0.0))
            node.queue = [55]
            node.send((0.5, 0.5))
            self.assertTrue(node.busy)
            self.assertEqual(node.action_state, 'SENDING_GOAL')
            sent_gen = node._action_gen

            # Simulate acceptance timeout > 5s
            node.accept_deadline = time.monotonic() - 0.1
            # Bypass TF lookup by calling watchdog condition directly via tick? Let's test watchdog:
            # Instead set nav2_ready and call tick with mocked tf or check watchdog block:
            # Let's resolve accepted with exception first? No, test timeout path:
            node.tick()
            self.assertFalse(node.busy)
            self.assertEqual(node.action_state, 'IDLE')
            self.assertEqual(node.queue, [])

            # Stale accepted callback from old generation must be ignored
            node.busy = True
            node.action_state = 'SENDING_GOAL'
            node._action_gen += 1
            node.accepted(node.nav.futures[-1], gen=sent_gen)
            self.assertEqual(node.action_state, 'SENDING_GOAL')
        finally:
            node.destroy_node()


if __name__ == '__main__':
    unittest.main()
