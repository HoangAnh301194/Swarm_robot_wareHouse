import unittest

from mobile2_bot_coverage.swarm_core import Floor
from mobile2_bot_coverage.swarm_protocol import ClaimKey, GrantRecord, PeerTracker
from mobile2_bot_coverage.swarm_reservation import ReservationState, ReservationTable


def make_floor():
    return Floor([0] * (120 * 120), 120, 0.05, (0.0, 0.0))


class TestSwarmReservation(unittest.TestCase):
    def setUp(self):
        self.floor = make_floor()
        self.roster = {'robot1', 'robot2', 'robot3'}
        self.t0 = (0, *self.floor.tasks[0])
        self.t1 = (1, *self.floor.tasks[1])

    def _tbl(self, roster=None, is_restart=False):
        return ReservationTable(
            roster or self.roster, self.floor, session='s1', map_key='m1', is_restart=is_restart
        )

    def _grant(self, tbl, key, task, voter, now):
        ok, rec = tbl.grant(key, *task, voter, now=now, voter_boot_id=f'boot_{voter}')
        self.assertTrue(ok, f'Expected grant ok for {voter}, got {rec}')
        return rec

    def test_r01_simultaneous_same_task_claims(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        k2 = ClaimKey('robot2', 'b2', 1, 'c2')
        self.assertIsNotNone(tbl.request(k1, *self.t0, now=1.0))
        self.assertIsNone(tbl.request(k2, *self.t0, now=1.0))
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 1.0)
        g2 = self._grant(tbl, k1, self.t0, 'robot2', 1.0)
        self.assertTrue(tbl.commit(k1, *self.t0, [g1, g2], now=1.1))
        self.assertFalse(tbl.commit(k2, *self.t0, [g2], now=1.1))

    def test_r02_conflicting_geometry_claims(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        k2 = ClaimKey('robot2', 'b2', 1, 'c2')
        self._grant(tbl, k1, self.t0, 'robot1', 1.0)
        ok, reason = tbl.grant(k2, *self.t1, 'robot1', now=1.0)
        self.assertFalse(ok)
        self.assertEqual(reason, 'conflict')

    def test_r03_duplicate_grant_does_not_increase_votes(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 1.0)
        g1_dup = self._grant(tbl, k1, self.t0, 'robot1', 1.0)
        self.assertEqual(len(tbl.reservations[k1].voters), 1)
        self.assertFalse(tbl.commit(k1, *self.t0, [g1, g1_dup], now=1.1))

    def test_r04_insufficient_quorum(self):
        tbl = self._tbl({'robot1', 'robot2', 'robot3', 'robot4'})  # quorum = 3
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 1.0)
        g2 = self._grant(tbl, k1, self.t0, 'robot2', 1.0)
        self.assertFalse(tbl.commit(k1, *self.t0, [g1, g2], now=1.1))

    def test_r05_delayed_release_does_not_clear_new_claim(self):
        tbl = self._tbl()
        k_old = ClaimKey('robot1', 'b1', 1, 'c_old')
        k_new = ClaimKey('robot1', 'b1', 2, 'c_new')
        g1 = self._grant(tbl, k_old, self.t0, 'robot1', 1.0)
        g2 = self._grant(tbl, k_old, self.t0, 'robot2', 1.0)
        tbl.commit(k_old, *self.t0, [g1, g2], now=1.1)
        tbl.release(k_old, 'COMPLETED', now=2.0, event_id='ev1', sender='robot1')

        g1n = self._grant(tbl, k_new, self.t0, 'robot1', 3.0)
        g2n = self._grant(tbl, k_new, self.t0, 'robot2', 3.0)
        tbl.commit(k_new, *self.t0, [g1n, g2n], now=3.1)
        self.assertFalse(tbl.release(k_old, 'COMPLETED', now=4.0, event_id='ev1', sender='robot1'))
        self.assertEqual(tbl.reservations[k_new].state, ReservationState.COMMITTED)

    def test_r06_delayed_commit_cannot_resurrect_closed_claim(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 1.0)
        tbl.release(k1, 'WITHDRAWN', now=1.5, event_id='w1', sender='robot1')
        self.assertFalse(tbl.commit(k1, *self.t0, [g1], now=2.0))
        ok, _ = tbl.grant(k1, *self.t0, 'robot2', now=2.0)
        self.assertFalse(ok)

    def test_r07_lease_expired_quarantines(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 1.0)
        g2 = self._grant(tbl, k1, self.t0, 'robot2', 1.0)
        tbl.commit(k1, *self.t0, [g1, g2], now=1.0)
        tbl.start_executing(k1, now=1.0)
        actions = tbl.expire(now=8.0)
        self.assertIn((k1, 'QUARANTINED'), actions)
        self.assertEqual(tbl.reservations[k1].state, ReservationState.QUARANTINED)
        self.assertFalse(tbl.renew(k1, seq=1, now=9.0))

    def test_r08_restart_voter_prevents_double_grant(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        self._grant(tbl, k1, self.t0, 'robot2', 1.0)
        snap = tbl.snapshot()

        restored = self._tbl(is_restart=True)
        self.assertTrue(restored.restore(snap))
        k2 = ClaimKey('robot3', 'b3', 1, 'c2')
        ok, reason = restored.grant(k2, *self.t1, 'robot2', now=2.0)
        self.assertFalse(ok)
        self.assertEqual(reason, 'conflict')

    def test_r09_split_vote_withdraw_and_retry(self):
        tbl = self._tbl({'robot1', 'robot2', 'robot3', 'robot4'})
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        tbl.request(k1, *self.t0, now=1.0)
        # Un-granted proposal times out locally as WITHDRAWN
        actions = tbl.expire(now=2.5)
        self.assertIn((k1, 'WITHDRAWN'), actions)
        k1_retry = ClaimKey('robot1', 'b1', 2, 'c2')
        self.assertIsNotNone(tbl.request(k1_retry, *self.t0, now=3.0))

    def test_r10_network_partition_2_plus_2_no_quorum(self):
        tbl = self._tbl({'robot1', 'robot2', 'robot3', 'robot4'})
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 1.0)
        g2 = self._grant(tbl, k1, self.t0, 'robot2', 1.0)
        self.assertFalse(tbl.commit(k1, *self.t0, [g1, g2], now=1.1))

    def test_r11_network_partition_3_plus_1_majority_continues(self):
        tbl = self._tbl({'robot1', 'robot2', 'robot3', 'robot4'})
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 1.0)
        g2 = self._grant(tbl, k1, self.t0, 'robot2', 1.0)
        g3 = self._grant(tbl, k1, self.t0, 'robot3', 1.0)
        self.assertTrue(tbl.commit(k1, *self.t0, [g1, g2, g3], now=1.1))

    def test_r12_duplicate_failure_event_counted_once(self):
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 1.0)
        g2 = self._grant(tbl, k1, self.t0, 'robot2', 1.0)
        tbl.commit(k1, *self.t0, [g1, g2], now=1.1)
        self.assertTrue(tbl.release(k1, 'FAILED', now=2.0, event_id='fail_1', sender='robot1'))
        self.assertFalse(tbl.release(k1, 'FAILED', now=2.1, event_id='fail_1', sender='robot1'))
        self.assertEqual(tbl.failures[self.t0[0]], 1)

    def test_r13_lost_commit_prevents_double_execution(self):
        """BUG-005: B grants A, COMMIT to B is lost; B must NOT release on timeout."""
        tbl_a = self._tbl()
        tbl_b = self._tbl()
        k_a = ClaimKey('robot1', 'ba', 1, 'ca')
        ga = self._grant(tbl_a, k_a, self.t0, 'robot1', 0.0)
        gb = self._grant(tbl_b, k_a, self.t0, 'robot2', 0.0)
        self.assertTrue(tbl_a.commit(k_a, *self.t0, [ga, gb], now=0.1))
        self.assertTrue(tbl_a.start_executing(k_a, now=0.2))

        # B never gets COMMIT; even past claim_timeout (1.1s) and stale_timeout (7.0s), B quarantines, never releases
        tbl_b.expire(now=1.5)
        self.assertEqual(tbl_b.reservations[k_a].state, ReservationState.GRANTED)
        tbl_b.expire(now=7.0)
        self.assertEqual(tbl_b.reservations[k_a].state, ReservationState.QUARANTINED)

        k_c = ClaimKey('robot3', 'bc', 1, 'cc')
        ok, reason = tbl_b.grant(k_c, *self.t0, 'robot2', now=7.1)
        self.assertFalse(ok)
        self.assertEqual(reason, 'conflict')

    def test_r14_commit_rejects_unverified_grants(self):
        """BUG-006: Plain string names or forged GrantRecord must be rejected."""
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        tbl.request(k1, *self.t0, now=0.0)
        self.assertFalse(tbl.commit(k1, *self.t0, ['robot1', 'robot2'], now=0.1))
        forged = GrantRecord('robot2', 'b2', k1, self.t0[0], 'bad_digest')
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 0.0)
        self.assertFalse(tbl.commit(k1, *self.t0, [g1, forged], now=0.1))

    def test_r15_non_owner_release_rejected(self):
        """BUG-007"""
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 0.0)
        g2 = self._grant(tbl, k1, self.t0, 'robot2', 0.0)
        tbl.commit(k1, *self.t0, [g1, g2], now=0.1)
        self.assertFalse(tbl.release(k1, 'COMPLETED', now=1.0, event_id='e1', sender='robot2'))
        self.assertEqual(tbl.reservations[k1].state, ReservationState.COMMITTED)

    def test_r16_duplicate_commit_during_executing_preserves_executing(self):
        """BUG-008"""
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 0.0)
        g2 = self._grant(tbl, k1, self.t0, 'robot2', 0.0)
        tbl.commit(k1, *self.t0, [g1, g2], now=0.1)
        tbl.start_executing(k1, now=0.2)
        self.assertTrue(tbl.commit(k1, *self.t0, [g1, g2], now=0.3))
        self.assertEqual(tbl.reservations[k1].state, ReservationState.EXECUTING)

    def test_r17_quarantined_blocks_mission_completion(self):
        """BUG-009"""
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 0.0)
        g2 = self._grant(tbl, k1, self.t0, 'robot2', 0.0)
        tbl.commit(k1, *self.t0, [g1, g2], now=0.1)
        tbl.quarantine(k1, 'lost_owner', now=1.0)
        self.assertTrue(tbl.has_incomplete_work())

    def test_r18_confirmed_release_clears_quarantined_tasks(self):
        """BUG-010"""
        tbl = self._tbl()
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, self.t0, 'robot1', 0.0)
        g2 = self._grant(tbl, k1, self.t0, 'robot2', 0.0)
        tbl.commit(k1, *self.t0, [g1, g2], now=0.1)
        tbl.quarantine(k1, 'stale', now=1.0)
        self.assertIn(self.t0[0], tbl.quarantined_tasks)
        self.assertTrue(tbl.release(k1, 'COMPLETED', now=2.0, event_id='rel1', sender='robot1'))
        self.assertNotIn(self.t0[0], tbl.quarantined_tasks)

    def test_r19_restart_without_valid_snapshot_blocks_voting(self):
        """BUG-011"""
        tbl = self._tbl(is_restart=True)
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        ok, reason = tbl.grant(k1, *self.t0, 'robot2', now=1.0)
        self.assertFalse(ok)
        self.assertEqual(reason, 'not_reconciled')
        self.assertFalse(tbl.restore({'version': 1, 'session': 'wrong'}))
        self.assertFalse(tbl.reconciled)

    def test_r20_delayed_status_from_previous_boot_rejected(self):
        tracker = PeerTracker(self.roster)
        p = {'xy': [1.0, 1.0], 'state': 'IDLE', 'nav_ready': True, 'task_id': None}
        self.assertTrue(tracker.update_status('robot1', 'boot1', 5, p, 1.0))
        self.assertTrue(tracker.update_status('robot1', 'boot2', 0, p, 2.0))
        # Delayed packet from boot1 must be rejected
        self.assertFalse(tracker.update_status('robot1', 'boot1', 6, p, 3.0))


if __name__ == '__main__':
    unittest.main()
