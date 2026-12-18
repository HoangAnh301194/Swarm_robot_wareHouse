import unittest
from pathlib import Path

import numpy as np

from mobile2_bot_coverage.swarm_core import Floor, Rounds, encode, decode


def floor_map(name):
    path = Path(__file__).resolve().parents[2] / 'mobile2_bot_description' / 'maps'
    with (path / (name + '.pgm')).open('rb') as f:
        assert f.readline().strip() == b'P5'
        w, h = map(int, f.readline().split())
        assert int(f.readline()) == 255
        pixels = np.frombuffer(f.read(), dtype=np.uint8).reshape(h, w)[::-1]
    threshold = .25 if name == 'small_map' else .196
    return Floor(np.where(pixels > 255 * (1 - threshold), 0, -1), w, .05, (0., 0.))


class TestSwarm(unittest.TestCase):
    def test_barrier(self):
        r = Rounds(['a', 'b'])
        r.receive('stranger', 0, {})
        r.receive('a', 0, {})
        r.receive('a', 0, {})
        r.receive('b', 1, {})
        self.assertFalse(r.ready())
        with self.assertRaises(RuntimeError):
            r.advance(None)
        r.receive('b', 0, {})
        self.assertTrue(r.ready())

    def test_retries(self):
        f = Floor([0] * 17**2, 17, .05, (0, 0))
        r = Rounds(['a'])
        limit = 3 * (len(f.tasks) + len(f.cleanup))
        for i in range(limit + 1):
            r.receive('a', i, dict(xy=[0., 0.], bits=encode(f.covered)))
            plan, missed = r.advance(f)
            self.assertTrue(missed)
            self.assertEqual(bool(plan), i < limit)

    def test_consensus(self):
        for name in ['small_map', 'global_map']:
            for n in range(1, 5):
                names = list('abcd'[:n])
                floors = {k: floor_map(name) for k in names}
                agents = {k: Rounds(names) for k in names}
                pos = {k: [i * 2., i * 2.] for i, k in enumerate(names)}
                for i in range(300):
                    rows = {k: dict(xy=pos[k], bits=encode(f.covered))
                            for k, f in floors.items()}
                    plans = []
                    for k, r in agents.items():
                        for peer in (names if k == 'a' else reversed(names)):
                            r.receive(peer, i, rows[peer])
                        plan, missed = r.advance(floors[k])
                        plans.append(plan)
                        self.assertEqual(plan, plans[0])
                    self.assertEqual(len(plan), len({t for t, _, _ in plan.values()}))
                    if not plan:
                        self.assertEqual(missed, 0)
                        break
                    for k, (_, a, b) in plan.items():
                        f = floors[k]
                        f.sweep(f.xy(a), f.xy(b))
                        pos[k] = f.xy(b)
                else:
                    self.fail('did not terminate')
                for f in floors.values():
                    self.assertFalse(f.cleanup_targets(f.covered).any())
                    self.assertFalse(np.any(f.covered & ~f.free.ravel()))
                    self.assertTrue(np.array_equal(f.covered, floors['a'].covered))
                print(name, n, 'rounds', i, 'floor', round(f.covered.sum()/f.free.sum(), 4))

    def test_encode(self):
        b = np.array([True, False, True])
        self.assertTrue(np.array_equal(decode(encode(b), 3), b))
