import math
import unittest

from mobile2_bot_coverage.swarm_protocol import (
    PeerTracker,
    make_envelope,
    validate_envelope,
)


class TestSwarmProtocol(unittest.TestCase):
    def setUp(self):
        self.roster = {'robot1', 'robot2', 'robot3'}
        self.session = 'mission_test'
        self.map_key = 'abc123'

    def test_p01_wrong_session_map_roster_version(self):
        valid = make_envelope(
            self.session, self.map_key, 'robot1', 'b1', 1, 'STATUS',
            {'xy': [1.0, 2.0], 'state': 'IDLE', 'nav_ready': True, 'task_id': None},
        )
        ok, _ = validate_envelope(valid, self.session, self.map_key, self.roster)
        self.assertTrue(ok)

        for field, bad_val in [
            ('version', 1),
            ('session', 'other_mission'),
            ('map_key', 'wrong_hash'),
            ('sender', 'rogue_robot'),
        ]:
            bad = dict(valid, **{field: bad_val})
            ok, _ = validate_envelope(bad, self.session, self.map_key, self.roster)
            self.assertFalse(ok, f'Expected reject for {field}={bad_val}')

    def test_p02_duplicate_and_stale_status(self):
        tracker = PeerTracker(self.roster)
        p1 = {'xy': [1.0, 1.0], 'state': 'IDLE', 'nav_ready': True, 'task_id': None}
        self.assertTrue(tracker.update_status('robot1', 'bootA', 5, p1, 10.0))
        # Duplicate seq
        self.assertFalse(tracker.update_status('robot1', 'bootA', 5, p1, 11.0))
        # Stale seq
        self.assertFalse(tracker.update_status('robot1', 'bootA', 4, p1, 12.0))
        # Newer seq accepted
        self.assertTrue(tracker.update_status('robot1', 'bootA', 6, p1, 13.0))
        # New boot_id accepted even with seq=0
        self.assertTrue(tracker.update_status('robot1', 'bootB', 0, p1, 14.0))

    def test_p03_invalid_payload_nan_out_of_range(self):
        bad_nan = make_envelope(
            self.session, self.map_key, 'robot1', 'b1', 1, 'STATUS',
            {'xy': [math.nan, 1.0], 'state': 'IDLE', 'nav_ready': True, 'task_id': None},
        )
        ok, _ = validate_envelope(bad_nan, self.session, self.map_key, self.roster)
        self.assertFalse(ok)

        bad_range = make_envelope(
            self.session, self.map_key, 'robot1', 'b1', 2, 'CLAIM',
            {'key': {'owner': 'robot1', 'boot_id': 'b1', 'epoch': 1, 'claim_id': 'c1'},
             'task_id': 999, 'start': 10, 'end': 20},
        )
        ok, _ = validate_envelope(
            bad_range, self.session, self.map_key, self.roster, floor_size=100, num_tasks=10
        )
        self.assertFalse(ok)


if __name__ == '__main__':
    unittest.main()
