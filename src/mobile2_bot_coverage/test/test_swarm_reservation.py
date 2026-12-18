import unittest

from mobile2_bot_coverage.swarm_core import Floor
from mobile2_bot_coverage.swarm_protocol import ClaimKey
from mobile2_bot_coverage.swarm_reservation import ReservationState, ReservationTable


def make_floor():
    return Floor([0] * (40 * 40), 40, 0.05, (0.0, 0.0))


class TestSwarmReservation(unittest.TestCase):
    def setUp(self):
        self.floor = make_floor()
        self.roster = {'robot1', 'robot2', 'robot3'}
        self.t0 = (0, *self.floor.tasks[0])
        self.t1 = (1, *self.floor.tasks[1])
        self.t_far = (len(self.floor.tasks) - 1, *self.floor.tasks[-1])

    def _tbl(self, roster=None):
        return ReservationTable(roster or self.roster, self.floor, session='s1', map_key='m1')

    def test_r01_simultaneous_same_task_claims(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        k2 = ClaimKey('robot2', 'b2', 1, 'c2')
        self.assertIsNotNone(tbl.request(k1, *self.t0, now=1.0))
        # Second claim on same task rejected locally
        self.assertIsNone(tbl.request(k2, *self.t0, now=1.0))
        ok1, _ = tbl.grant(k1, *self.t0, 'robot1', now=1.0)
        ok2, _ = tbl.grant(k1, *self.t0, 'robot2', now=1.0)
        self.assertTrue(ok1 and ok2)
        self.assertTrue(tbl.commit(k1, *self.t0, {'robot1', 'robot2'}, now=1.1))
        self.assertFalse(tbl.commit(k2, *self.t0, {'robot2', 'robot3'}, now=1.1))

    def test_r02_conflicting_geometry_claims(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        k2 = ClaimKey('robot2', 'b2', 1, 'c2')
        tbl.grant(k1, *self.t0, 'robot1', now=1.0)
        # Adjacent strip t1 conflicts with pending grant for t0
        ok, reason = tbl.grant(k2, *self.t1, 'robot1', now=1.0)
        self.assertFalse(ok)
        self.assertEqual(reason, 'conflict')

    def test_r03_duplicate_grant_does_not_increase_votes(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        tbl.grant(k1, *self.t0, 'robot1', now=1.0)
        tbl.grant(k1, *self.t0, 'robot1', now=1.0)
        self.assertEqual(len(tbl.reservations[k1].voters), 1)
        self.assertFalse(tbl.commit(k1, *self.t0, {'robot1'}, now=1.1))

    def test_r04_insufficient_quorum(self):
        tbl = self._tbl({'robot1', 'robot2', 'robot3', 'robot4'})  # quorum = 3
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        tbl.grant(k1, *self.t0, 'robot1', now=1.0)
        tbl.grant(k1, *self.t0, 'robot2', now=1.0)
        self.assertFalse(tbl.commit(k1, *self.t0, {'robot1', 'robot2'}, now=1.1))

    def test_r05_delayed_release_does_not_clear_new_claim(self):
        tbl = self._tbl()
        k_old = ClaimKey('robot1', 'b1', 1, 'c_old')
        k_new = ClaimKey('robot1', 'b1', 2, 'c_new')
        tbl.grant(k_old, *self.t0, 'robot1', now=1.0)
        tbl.grant(k_old, *self.t0, 'robot2', now=1.0)
        tbl.commit(k_old, *self.t0, {'robot1', 'robot2'}, now=1.1)
        tbl.release(k_old, 'COMPLETED', now=2.0, event_id='ev1')

        tbl.grant(k_new, *self.t0, 'robot1', now=3.0)
        tbl.grant(k_new, *self.t0, 'robot2', now=3.0)
        tbl.commit(k_new, *self.t0, {'robot1', 'robot2'}, now=3.1)
        # Delayed release for k_old must not affect k_new
        self.assertFalse(tbl.release(k_old, 'COMPLETED', now=4.0, event_id='ev1'))
        self.assertEqual(tbl.reservations[k_new].state, ReservationState.COMMITTED)

    def test_r06_delayed_commit_cannot_resurrect_closed_claim(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        tbl.grant(k1, *self.t0, 'robot1', now=1.0)
        tbl.release(k1, 'WITHDRAWN', now=1.5, event_id='w1')
        self.assertFalse(tbl.commit(k1, *self.t0, {'robot1', 'robot2'}, now=2.0))
        ok, _ = tbl.grant(k1, *self.t0, 'robot2', now=2.0)
        self.assertFalse(ok)

    def test_r07_lease_expired_quarantines(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        tbl.grant(k1, *self.t0, 'robot1', now=1.0)
        tbl.grant(k1, *self.t0, 'robot2', now=1.0)
        tbl.commit(k1, *self.t0, {'robot1', 'robot2'}, now=1.0)
        tbl.start_executing(k1, now=1.0)
        actions = tbl.expire(now=8.0)  # > stale_timeout 6.0
        self.assertIn((k1, 'QUARANTINED'), actions)
        self.assertEqual(tbl.reservations[k1].state, ReservationState.QUARANTINED)
        # Late RENEW cannot un-quarantine
        self.assertFalse(tbl.renew(k1, seq=1, now=9.0))

    def test_r08_restart_voter_prevents_double_grant(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        tbl.grant(k1, *self.t0, 'robot2', now=1.0)
        snap = tbl.snapshot()

        restored = self._tbl()
        restored.restore(snap)
        k2 = ClaimKey('robot3', 'b3', 1, 'c2')
        ok, reason = restored.grant(k2, *self.t1, 'robot2', now=2.0)
        self.assertFalse(ok)
        self.assertEqual(reason, 'conflict')

    def test_r09_split_vote_withdraw_and_retry(self):
        tbl = self._tbl({'robot1', 'robot2', 'robot3', 'robot4'})  # quorum = 3
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        tbl.request(k1, *self.t0, now=1.0)
        tbl.grant(k1, *self.t0, 'robot1', now=1.0)
        actions = tbl.expire(now=2.5)  # > claim_timeout 1.0
        self.assertIn((k1, 'WITHDRAWN'), actions)
        # Retry with new epoch/claim_id succeeds
        k1_retry = ClaimKey('robot1', 'b1', 2, 'c2')
        self.assertIsNotNone(tbl.request(k1_retry, *self.t0, now=3.0))

    def test_r10_network_partition_2_plus_2_no_quorum(self):
        tbl = self._tbl({'robot1', 'robot2', 'robot3', 'robot4'})  # quorum = 3
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        tbl.grant(k1, *self.t0, 'robot1', now=1.0)
        tbl.grant(k1, *self.t0, 'robot2', now=1.0)
        self.assertFalse(tbl.commit(k1, *self.t0, {'robot1', 'robot2'}, now=1.1))

    def test_r11_network_partition_3_plus_1_majority_continues(self):
        tbl = self._tbl({'robot1', 'robot2', 'robot3', 'robot4'})  # quorum = 3
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        tbl.grant(k1, *self.t0, 'robot1', now=1.0)
        tbl.grant(k1, *self.t0, 'robot2', now=1.0)
        tbl.grant(k1, *self.t0, 'robot3', now=1.0)
        self.assertTrue(tbl.commit(k1, *self.t0, {'robot1', 'robot2', 'robot3'}, now=1.1))

    def test_r12_duplicate_failure_event_counted_once(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        tbl.grant(k1, *self.t0, 'robot1', now=1.0)
        tbl.grant(k1, *self.t0, 'robot2', now=1.0)
        tbl.commit(k1, *self.t0, {'robot1', 'robot2'}, now=1.1)
        self.assertTrue(tbl.release(k1, 'FAILED', now=2.0, event_id='fail_1'))
        self.assertFalse(tbl.release(k1, 'FAILED', now=2.1, event_id='fail_1'))
        self.assertEqual(tbl.failures[self.t0[0]], 1)


if __name__ == '__main__':
    unittest.main()
