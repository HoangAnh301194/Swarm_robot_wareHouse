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

    def test_s01_busy_peer_receives_claim_still_grants(self):
        roster = {'robot1', 'robot2'}
        tbl = ReservationTable(roster, self.floor)
        t0 = (0, *self.floor.tasks[0])
        t_far = (len(self.floor.tasks) - 1, *self.floor.tasks[-1])

        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        tbl.grant(k1, *t0, 'robot1', now=0.0)
        tbl.grant(k1, *t0, 'robot2', now=0.0)
        tbl.commit(k1, *t0, {'robot1', 'robot2'}, now=0.0)
        tbl.start_executing(k1, now=0.0)

        # While robot1 is EXECUTING, robot1 still grants non-conflicting claim from robot2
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

        # t=0s: R1 starts strip 5 (19s), R2 starts strip 37 (12s)
        k1 = ClaimKey('robot1', 'b1', 1, 'c1')
        k2 = ClaimKey('robot2', 'b2', 1, 'c2')
        for k, s in ((k1, strip_5), (k2, strip_37)):
            self.assertTrue(tbl.grant(k, *s, 'robot1', now=0.0)[0])
            self.assertTrue(tbl.grant(k, *s, 'robot2', now=0.0)[0])
            self.assertTrue(tbl.commit(k, *s, {'robot1', 'robot2'}, now=0.0))
            self.assertTrue(tbl.start_executing(k, now=0.0))

        # t=12s: R2 finishes strip 37 and claims strip 34
        r2_finished_at = 12.0
        tbl.release(k2, 'COMPLETED', now=r2_finished_at, event_id='r2_done_1')
        k2_next = ClaimKey('robot2', 'b2', 2, 'c3')
        # t=13s: R1 grants while still executing strip 5; R2 commits & starts at t=13.2s
        self.assertTrue(tbl.grant(k2_next, *strip_34, 'robot1', now=13.0)[0])
        self.assertTrue(tbl.grant(k2_next, *strip_34, 'robot2', now=13.0)[0])
        self.assertTrue(tbl.commit(k2_next, *strip_34, {'robot1', 'robot2'}, now=13.1))
        self.assertTrue(tbl.start_executing(k2_next, now=13.2))
        r2_next_started_at = 13.2
        r1_finished_at = 19.0

        self.assertLess(r2_next_started_at, r1_finished_at)
        self.assertLess(r2_next_started_at - r2_finished_at, 2.0)

        # Verify no conflicting committed/executing reservations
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
        tbl.grant(k1, *t0, 'robot1', now=1.0)
        tbl.grant(k1, *t0, 'robot2', now=1.0)
        tbl.commit(k1, *t0, {'robot1', 'robot2'}, now=1.0)
        self.assertTrue(tbl.has_incomplete_work())

    def test_s04_randomized_fault_injection_100_seeds(self):
        """100-seed randomized simulation for 1-4 robots checking mutual exclusion after every event."""
        for seed in range(100):
            rng = random.Random(seed)
            n_rob = (seed % 4) + 1
            roster = {f'robot{i + 1}' for i in range(n_rob)}
            tbl = ReservationTable(roster, self.floor)
            epochs = {r: 0 for r in roster}
            now = 0.0
            for step in range(40):
                now += rng.uniform(0.05, 0.5)
                avail = available_tasks(
                    self.floor, self.floor.covered, tbl.active_tuples(), tbl.failures,
                    quarantined=tbl.quarantined_tasks,
                )
                if avail:
                    r = rng.choice(sorted(roster))
                    epochs[r] += 1
                    t = rng.choice(avail)
                    k = ClaimKey(r, f'b_{r}', epochs[r], f'c_{seed}_{step}')
                    if tbl.request(k, *t, now=now) is not None:
                        voters = rng.sample(sorted(roster), rng.randint(1, n_rob))
                        granted = set()
                        for v in voters:
                            ok, _ = tbl.grant(k, *t, v, now=now)
                            if ok:
                                granted.add(v)
                        # Simulate duplicate grant
                        if granted and rng.random() < 0.3:
                            v_dup = next(iter(granted))
                            tbl.grant(k, *t, v_dup, now=now)
                        if tbl.commit(k, *t, granted, now=now):
                            tbl.start_executing(k, now=now)
                if rng.random() < 0.35:
                    active = [
                        res for res in tbl.active_entries()
                        if res.state == ReservationState.EXECUTING
                    ]
                    if active:
                        victim = rng.choice(active)
                        outcome = rng.choice(['COMPLETED', 'FAILED'])
                        tbl.release(victim.key, outcome, now=now, event_id=f'rel_{seed}_{step}')
                tbl.expire(now=now)

                # Invariant: no two COMMITTED/EXECUTING/QUARANTINED reservations conflict
                locked = [
                    res for res in tbl.active_entries()
                    if res.state in (
                        ReservationState.COMMITTED,
                        ReservationState.EXECUTING,
                        ReservationState.QUARANTINED,
                    )
                ]
                for i in range(len(locked)):
                    for j in range(i + 1, len(locked)):
                        a, b = locked[i], locked[j]
                        self.assertNotEqual(a.task_id, b.task_id)
                        self.assertFalse(
                            conflicts(self.floor, (a.task_id, a.start, a.end), (b.task_id, b.start, b.end)),
                            f'Seed {seed} step {step}: conflict between {a.key} and {b.key}',
                        )


if __name__ == '__main__':
    unittest.main()
