import unittest

from mobile2_bot_coverage.swarm_auction import (
    available_tasks,
    compute_bid,
    select_winner,
)
from mobile2_bot_coverage.swarm_core import Floor


def make_test_floor():
    # 40x40 open floor @ 0.05m (2m x 2m)
    return Floor([0] * (40 * 40), 40, 0.05, (0.0, 0.0))


class TestSwarmAuction(unittest.TestCase):
    def setUp(self):
        self.floor = make_test_floor()

    def test_a01_equal_bid_costs_deterministic_winner(self):
        task = (0, *self.floor.tasks[0])
        p = self.floor.xy(task[1])
        r1 = {'robot_id': 'robot1', 'boot_id': 'b1', 'epoch': 1, 'claim_id': 'c1', 'xy': p, 'yaw': 0.0}
        r2 = {'robot_id': 'robot2', 'boot_id': 'b2', 'epoch': 1, 'claim_id': 'c2', 'xy': p, 'yaw': 0.0}
        b1 = compute_bid(self.floor, r1, task, failures=0)
        b2 = compute_bid(self.floor, r2, task, failures=0)
        self.assertEqual(b1.cost_ms, b2.cost_ms)
        self.assertEqual(select_winner([b2, b1]).key.owner, 'robot1')

    def test_a02_reverse_bid_arrival_order_same_winner(self):
        t0 = (0, *self.floor.tasks[0])
        t1 = (1, *self.floor.tasks[1])
        r1 = {'robot_id': 'robot1', 'boot_id': 'b1', 'epoch': 1, 'claim_id': 'c1', 'xy': (0.2, 0.2), 'yaw': 0.0}
        r2 = {'robot_id': 'robot2', 'boot_id': 'b2', 'epoch': 1, 'claim_id': 'c2', 'xy': (1.5, 1.5), 'yaw': 0.0}
        bids = [
            compute_bid(self.floor, r1, t0, 0),
            compute_bid(self.floor, r2, t0, 0),
            compute_bid(self.floor, r1, t1, 0),
            compute_bid(self.floor, r2, t1, 0),
        ]
        self.assertEqual(select_winner(bids), select_winner(list(reversed(bids))))

    def test_a03_reserved_adjacent_strip_excluded(self):
        t0 = (0, *self.floor.tasks[0])
        avail = available_tasks(self.floor, self.floor.covered, [t0], failures={})
        avail_ids = {t[0] for t in avail}
        # Strip 0 and adjacent strips within 0.65m (spacing 0.20m -> strips 0, 1, 2, 3) excluded
        self.assertNotIn(0, avail_ids)
        self.assertNotIn(1, avail_ids)
        self.assertNotIn(2, avail_ids)
        self.assertNotIn(3, avail_ids)
        if len(self.floor.tasks) > 4:
            self.assertIn(4, avail_ids)

    def test_a04_retry_accounting_only_execution_failure(self):
        task = (0, *self.floor.tasks[0])
        r1 = {'robot_id': 'robot1', 'boot_id': 'b1', 'epoch': 1, 'claim_id': 'c1', 'xy': (0.5, 0.5), 'yaw': 0.0}
        b_fail0 = compute_bid(self.floor, r1, task, failures=0)
        b_fail1 = compute_bid(self.floor, r1, task, failures=1)
        self.assertEqual(b_fail1.cost_ms - b_fail0.cost_ms, 5000)
        # Task excluded once failures == 3
        avail = available_tasks(self.floor, self.floor.covered, [], failures={0: 3})
        self.assertNotIn(0, {t[0] for t in avail})


if __name__ == '__main__':
    unittest.main()
