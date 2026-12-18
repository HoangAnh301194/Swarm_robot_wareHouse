import json
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import rclpy

from mobile2_bot_coverage.swarm_agent import Agent
from mobile2_bot_coverage.swarm_core import Rounds
from mobile2_bot_coverage.swarm_protocol import PeerTracker
from mobile2_bot_coverage.swarm_reservation import ReservationState


def make_grid_msg(w=120, h=120):
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.width = w
    msg.info.height = h
    msg.info.resolution = 0.05
    msg.info.origin.orientation.w = 1.0
    msg.data = [0] * (w * h)
    return msg


def make_mock_agent(robot, roster, bus):
    a = NS(
        robot=robot,
        session='sess1',
        auction_mode='asynchronous',
        rounds=Rounds(roster),
        boot_id=f'boot_{robot}',
        epoch=0,
        msg_seq=0,
        cov_seq=0,
        last_xy=(1.0, 1.0) if robot == 'robot1' else (4.8, 5.0),
        last_yaw=0.0,
        tf_fresh=True,
        table=None,
        peer_tracker=PeerTracker(roster),
        async_claim_key=None,
        async_claim_task=None,
        async_exec_waypoints=[],
        last_claim_tx_mono=0.0,
        async_backoff_until=0.0,
        last_renew_mono=0.0,
        renew_seq=0,
        floor=None,
        previous=None,
        goal=None,
        queue=[],
        busy=False,
        finished=False,
        canceling=False,
        nav2_ready=True,
        action_state='IDLE',
        _action_gen=0,
        accept_deadline=0.0,
        cancel_deadline=0.0,
        cancel_reason=None,
        current_task=None,
        current_wp=None,
        refresh_at=0.0,
        _lifecycle_nodes=('amcl', 'bt_navigator', 'planner_server', 'controller_server', 'velocity_smoother'),
        lifecycle_states={n: 'active' for n in ('amcl', 'bt_navigator', 'planner_server', 'controller_server', 'velocity_smoother')},
        lifecycle_updated_at={n: time.monotonic() for n in ('amcl', 'bt_navigator', 'planner_server', 'controller_server', 'velocity_smoother')},
        lifecycle_last_poll={n: 0.0 for n in ('amcl', 'bt_navigator', 'planner_server', 'controller_server', 'velocity_smoother')},
        _lifecycle_pending={},
        _lifecycle_gen=0,
        tf=Mock(),
        nav=Mock(),
        refresh=Mock(),
        get_clock=Mock(),
        get_logger=Mock(),
        status_pub=NS(publish=lambda m: bus['status'].append((robot, m))),
        res_pub=NS(publish=lambda m: bus['res'].append((robot, m))),
        cov_pub=NS(publish=lambda m: bus['cov'].append((robot, m))),
    )
    a.nav.server_is_ready.return_value = True
    a.nav.send_goal_async.return_value = Mock()
    a.get_clock.return_value.now.return_value.nanoseconds = int(1e9)
    ts = TransformStamped()
    ts.header.stamp.sec = 1
    ts.transform.translation.x, ts.transform.translation.y = a.last_xy
    ts.transform.rotation.w = 1.0
    a.tf.lookup_transform.return_value = ts
    for name in (
        'map_cb', '_recompute_nav2_ready', '_enter_recovery', 'tick', 'send', 'done',
        '_next_seq', '_publish_env', '_async_heartbeat', '_on_status', '_on_reservation',
        '_async_release_current', '_async_coord_tick',
    ):
        setattr(a, name, getattr(Agent, name).__get__(a))
    a.map_cb(make_grid_msg())
    return a


def pump_bus(agents, bus, drop_first_claim=False):
    dropped = False
    while bus['status'] or bus['res']:
        while bus['status']:
            _, msg = bus['status'].pop(0)
            for ag in agents.values():
                ag._on_status(msg)
        while bus['res']:
            _, msg = bus['res'].pop(0)
            env = json.loads(msg.data)
            if drop_first_claim and not dropped and env['type'] == 'CLAIM':
                dropped = True
                continue
            for ag in agents.values():
                ag._on_reservation(msg)


class TestSwarmP1b(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not rclpy.ok():
            rclpy.init()

    def test_s08_simultaneous_same_strip_claims_yield_no_deadlock(self):
        bus = {'status': [], 'res': [], 'cov': []}
        agents = {
            'robot1': make_mock_agent('robot1', ['robot1', 'robot2'], bus),
            'robot2': make_mock_agent('robot2', ['robot1', 'robot2'], bus),
        }
        # Put both at same position so both bid same strip
        agents['robot2'].last_xy = (1.0, 1.0)
        for ag in agents.values():
            ag._async_heartbeat()
        pump_bus(agents, bus)

        # Both propose CLAIM simultaneously before delivering
        agents['robot1']._async_coord_tick()
        agents['robot2']._async_coord_tick()
        self.assertEqual(agents['robot1'].async_claim_task[0], agents['robot2'].async_claim_task[0])
        pump_bus(agents, bus)

        # Run coord tick: robot1 (lower owner) commits & starts executing; robot2 yielded cleanly
        agents['robot1']._async_coord_tick()
        agents['robot2']._async_coord_tick()
        pump_bus(agents, bus)
        self.assertEqual(agents['robot1'].action_state, 'SENDING_GOAL')
        self.assertIsNone(agents['robot2'].async_claim_key)

        # After backoff expires, robot2 claims a non-conflicting strip and commits cleanly
        agents['robot2'].async_backoff_until = 0.0
        agents['robot2']._async_coord_tick()
        pump_bus(agents, bus)
        agents['robot2']._async_coord_tick()
        self.assertEqual(agents['robot2'].action_state, 'SENDING_GOAL')
        self.assertNotEqual(agents['robot1'].current_task[1], agents['robot2'].current_task[1])

    def test_s10_staggered_startup_no_quarantine(self):
        bus = {'status': [], 'res': [], 'cov': []}
        r1 = make_mock_agent('robot1', ['robot1', 'robot2'], bus)
        agents = {'robot1': r1}
        # Robot1 ticks before robot2 exists -> waits for peer heartbeat, does NOT quarantine
        r1._async_coord_tick()
        self.assertIsNone(r1.async_claim_key)
        self.assertEqual(r1.table.quarantined_tasks, set())

        # Robot2 boots later and sends heartbeat
        r2 = make_mock_agent('robot2', ['robot1', 'robot2'], bus)
        agents['robot2'] = r2
        r1._async_heartbeat()
        r2._async_heartbeat()
        pump_bus(agents, bus)

        r1._async_coord_tick()
        r2._async_coord_tick()
        pump_bus(agents, bus)
        r1._async_coord_tick()
        r2._async_coord_tick()
        self.assertEqual(r1.action_state, 'SENDING_GOAL')
        self.assertEqual(r2.action_state, 'SENDING_GOAL')

    def test_s11_lost_initial_claim_retransmits_and_recovers(self):
        bus = {'status': [], 'res': [], 'cov': []}
        agents = {
            'robot1': make_mock_agent('robot1', ['robot1', 'robot2'], bus),
            'robot2': make_mock_agent('robot2', ['robot1', 'robot2'], bus),
        }
        agents['robot1']._async_heartbeat()
        agents['robot2']._async_heartbeat()
        pump_bus(agents, bus)

        agents['robot1']._async_coord_tick()
        pump_bus(agents, bus, drop_first_claim=True)
        # Still pending without peer grant
        self.assertEqual(agents['robot1'].action_state, 'IDLE')
        # Force retransmit interval
        agents['robot1'].last_claim_tx_mono = time.monotonic() - 1.0
        agents['robot1']._async_coord_tick()
        pump_bus(agents, bus)
        agents['robot1']._async_coord_tick()
        self.assertEqual(agents['robot1'].action_state, 'SENDING_GOAL')

    def test_s13_quarantined_between_waypoints_blocks_next_goal(self):
        bus = {'status': [], 'res': [], 'cov': []}
        agents = {
            'robot1': make_mock_agent('robot1', ['robot1', 'robot2'], bus),
            'robot2': make_mock_agent('robot2', ['robot1', 'robot2'], bus),
        }
        agents['robot1']._async_heartbeat()
        agents['robot2']._async_heartbeat()
        pump_bus(agents, bus)
        agents['robot1']._async_coord_tick()
        pump_bus(agents, bus)
        agents['robot1']._async_coord_tick()
        self.assertEqual(agents['robot1'].action_state, 'SENDING_GOAL')
        # Simulate first waypoint succeeded, second waypoint remains in queue, but lease quarantined!
        agents['robot1'].busy = False
        agents['robot1'].action_state = 'IDLE'
        agents['robot1'].queue = [3912]
        agents['robot1'].table.quarantine(agents['robot1'].async_claim_key, 'stale', time.monotonic())
        agents['robot1'].lifecycle_updated_at = {n: time.monotonic() for n in agents['robot1']._lifecycle_nodes}
        agents['robot1'].tick()
        self.assertEqual(agents['robot1'].action_state, 'IDLE')
        self.assertEqual(agents['robot1'].queue, [])

    def test_bug022_no_progress_strip_capped_at_3_attempts(self):
        bus = {'status': [], 'res': [], 'cov': []}
        agents = {
            'robot1': make_mock_agent('robot1', ['robot1', 'robot2'], bus),
            'robot2': make_mock_agent('robot2', ['robot1', 'robot2'], bus),
        }
        r1 = agents['robot1']
        # Leave only strip 0 uncovered so r1 retries strip 0 until capped at 3
        r1.floor.covered[:] = True
        a0, b0 = r1.floor.tasks[0]
        r1.floor.covered[a0:b0 + 1] = False
        r1._async_heartbeat()
        agents['robot2']._async_heartbeat()
        pump_bus(agents, bus)
        for _ in range(3):
            r1._async_coord_tick()
            pump_bus(agents, bus)
            r1._async_coord_tick()
            pump_bus(agents, bus)
            tid = r1.async_claim_task[0]
            r1.queue.clear()
            r1.done('SUCCEEDED')  # Floor cells not painted -> NO_PROGRESS
            pump_bus(agents, bus)
        self.assertEqual(r1.table.failures.get(tid), 3)
        r1._async_coord_tick()
        self.assertNotEqual(r1.async_claim_task[0] if r1.async_claim_task else None, tid)


if __name__ == '__main__':
    unittest.main()
