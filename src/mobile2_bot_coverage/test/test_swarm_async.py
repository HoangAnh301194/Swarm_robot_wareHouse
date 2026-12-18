import random
import unittest

from mobile2_bot_coverage.swarm_auction import available_tasks, conflicts
from mobile2_bot_coverage.swarm_core import Floor
from mobile2_bot_coverage.swarm_protocol import ClaimKey
from mobile2_bot_coverage.swarm_reservation import ReservationState, ReservationTable


def make_floor():
    return Floor([0] * (120 * 120), 120, 0.05, (0.0, 0.0))


class TestSwarmAsync(unittest.TestCase):
    def setUp(self):
        self.floor = make_floor()

    def _grant(self, tbl, key, task, voter, now):
        ok, rec = tbl.grant(key, *task, voter, now=now, voter_boot_id=f'boot_{voter}')
        self.assertTrue(ok)
        return rec

    def test_s01_busy_peer_receives_claim_still_grants(self):
        roster = {'robot1', 'robot2'}
        tbl = ReservationTable(roster, self.floor)
        t0 = (0, *self.floor.tasks[0])
        t_far = (len(self.floor.tasks) - 1, *self.floor.tasks[-1])

        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, t0, 'robot1', 0.0)
        g2 = self._grant(tbl, k1, t0, 'robot2', 0.0)
        tbl.commit(k1, *t0, [g1, g2], now=0.0)
        tbl.start_executing(k1, now=0.0)

        k2 = ClaimKey('robot2', 'b2', 1, 'c2')
        ok, _ = tbl.grant(k2, *t_far, 'robot1', now=1.0)
        self.assertTrue(ok)

    def test_s02_unequal_strip_execution_times_no_barrier(self):
        """Reproduces live observation: R2 finishes at t=12s and starts next strip before R1 finishes at t=19s."""
        roster = {'robot1', 'robot2'}
        tbl = ReservationTable(roster, self.floor)
        strip_5 = (5, *self.floor.tasks[5])
        strip_37 = (len(self.floor.tasks) - 1, *self.floor.tasks[-1])
        strip_34 = (len(self.floor.tasks) - 4, *self.floor.tasks[-4])

        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        k2 = ClaimKey('robot2', 'b2', 1, 'c2')
        for k, s in ((k1, strip_5), (k2, strip_37)):
            g1 = self._grant(tbl, k, s, 'robot1', 0.0)
            g2 = self._grant(tbl, k, s, 'robot2', 0.0)
            self.assertTrue(tbl.commit(k, *s, [g1, g2], now=0.0))
            self.assertTrue(tbl.start_executing(k, now=0.0))

        r2_finished_at = 12.0
        tbl.release(k2, 'COMPLETED', now=r2_finished_at, event_id='r2_done_1', sender='robot2')
        k2_next = ClaimKey('robot2', 'b2', 2, 'c3')
        g1n = self._grant(tbl, k2_next, strip_34, 'robot1', 13.0)
        g2n = self._grant(tbl, k2_next, strip_34, 'robot2', 13.0)
        self.assertTrue(tbl.commit(k2_next, *strip_34, [g1n, g2n], now=13.1))
        self.assertTrue(tbl.start_executing(k2_next, now=13.2))
        r2_next_started_at = 13.2
        r1_finished_at = 19.0

        self.assertLess(r2_next_started_at, r1_finished_at)
        self.assertLess(r2_next_started_at - r2_finished_at, 2.0)

        active = [
            r for r in tbl.active_entries()
            if r.state in (ReservationState.COMMITTED, ReservationState.EXECUTING)
        ]
        self.assertEqual(len(active), 2)
        self.assertFalse(
            conflicts(self.floor, (active[0].task_id, active[0].start, active[0].end),
                      (active[1].task_id, active[1].start, active[1].end))
        )

    def test_s03_all_tasks_reserved_not_mission_complete(self):
        tbl = ReservationTable({'robot1', 'robot2'}, self.floor)
        t0 = (0, *self.floor.tasks[0])
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        g1 = self._grant(tbl, k1, t0, 'robot1', 1.0)
        g2 = self._grant(tbl, k1, t0, 'robot2', 1.0)
        tbl.commit(k1, *t0, [g1, g2], now=1.0)
        self.assertTrue(tbl.has_incomplete_work())

    def test_s06_multi_replica_fault_injection_100_seeds(self):
        """Independent ReservationTable per robot under message loss, delay, duplicate, reorder."""
        for seed in range(100):
            rng = random.Random(seed)
            n_rob = (seed % 4) + 1
            roster = sorted(f'robot{i + 1}' for i in range(n_rob))
            tables = {r: ReservationTable(roster, self.floor) for r in roster}
            epochs = {r: 0 for r in roster}
            executing_by_robot = {r: None for r in roster}
            now = 0.0

            for step in range(35):
                now += rng.uniform(0.05, 0.4)
                proposer = rng.choice(roster)
                if executing_by_robot[proposer] is None:
                    tbl_p = tables[proposer]
                    avail = available_tasks(
                        self.floor, self.floor.covered, tbl_p.active_tuples(), tbl_p.failures,
                        quarantined=tbl_p.quarantined_tasks,
                    )
                    if avail:
                        epochs[proposer] += 1
                        task = rng.choice(avail)
                        key = ClaimKey(proposer, f'b_{proposer}', epochs[proposer], f'c_{seed}_{step}')
                        if tbl_p.request(key, *task, now=now) is not None:
                            grants = []
                            for voter in roster:
                                # Simulate 20% message loss on CLAIM
                                if voter != proposer and rng.random() < 0.20:
                                    continue
                                ok, rec = tables[voter].grant(
                                    key, *task, voter, now=now, voter_boot_id=f'b_{voter}'
                                )
                                if ok:
                                    grants.append(rec)
                            # Simulate duplicate grant delivery
                            if grants and rng.random() < 0.3:
                                grants.append(grants[0])
                            if tbl_p.commit(key, *task, grants, now=now):
                                tbl_p.start_executing(key, now=now)
                                executing_by_robot[proposer] = (key, task)
                                # Deliver COMMIT to peers with 25% packet loss
                                for peer in roster:
                                    if peer != proposer and rng.random() >= 0.25:
                                        tables[peer].commit(key, *task, grants, now=now + rng.uniform(0.01, 0.1))
                                        tables[peer].start_executing(key, now=now + 0.1)

                # Random renewals & releases
                for r in roster:
                    if executing_by_robot[r] is not None and rng.random() < 0.35:
                        key, _ = executing_by_robot[r]
                        outcome = rng.choice(['COMPLETED', 'FAILED'])
                        ev = f'rel_{seed}_{step}_{r}'
                        for peer in roster:
                            if peer == r or rng.random() >= 0.20:
                                tables[peer].release(key, outcome, now=now, event_id=ev, sender=r)
                        executing_by_robot[r] = None
                    tables[r].expire(now=now)

                # Global invariant across ALL independent robot replicas:
                # No two robots may simultaneously execute same or conflicting strips,
                # and every executing robot must have verified quorum!
                active_exec = [
                    (r, k_t[0], k_t[1]) for r, k_t in executing_by_robot.items() if k_t is not None
                ]
                for r, k, _ in active_exec:
                    res = tables[r].reservations.get(k)
                    self.assertIsNotNone(res)
                    self.assertGreaterEqual(len(res.grant_records), tables[r].quorum)
                for i in range(len(active_exec)):
                    for j in range(i + 1, len(active_exec)):
                        r1, k1, t1 = active_exec[i]
                        r2, k2, t2 = active_exec[j]
                        self.assertNotEqual(t1[0], t2[0], f'Seed {seed} step {step}: duplicate task {r1} vs {r2}')
                        self.assertFalse(
                            conflicts(self.floor, t1, t2),
                            f'Seed {seed} step {step}: conflicting execution {r1}:{t1} vs {r2}:{t2}',
                        )


if __name__ == '__main__':
    unittest.main()
