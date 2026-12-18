"""Deterministic replicated sweep auction. No ROS dependencies."""
import base64
import math
import zlib

import numpy as np


def encode(mask):
    return base64.b64encode(zlib.compress(np.packbits(mask).tobytes())).decode()


def decode(payload, size):
    raw = zlib.decompress(base64.b64decode(payload, validate=True))
    if len(raw) != (size + 7) // 8:
        raise ValueError('coverage shape mismatch')
    return np.unpackbits(np.frombuffer(raw, np.uint8))[:size].astype(bool)


class Floor:
    def __init__(self, data, width, resolution, origin):
        self.free = np.asarray(data).reshape(-1, width) == 0
        self.res = resolution
        self.origin = origin
        self.width = width
        self.covered = np.zeros(self.free.size, dtype=bool)
        # Conservative square clearance around each possible brush centre.
        pad = math.ceil(.30 / resolution - 1e-6)
        blocked = np.pad(~self.free, pad, constant_values=True)
        integral = np.pad(blocked.astype(int), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
        k = 2 * pad + 1
        self.safe = (integral[k:, k:] - integral[:-k, k:]
                     - integral[k:, :-k] + integral[:-k, :-k]) == 0
        self.offsets = []
        radius = math.sqrt(10) * .05
        cells = int(radius / resolution)
        for y in range(-cells, cells + 1):
            for x in range(-cells, cells + 1):
                if math.hypot(x, y) * resolution <= radius + 1e-7:
                    self.offsets.append((x, y))
        self.tasks = []
        spacing = max(1, round(.20 / resolution))
        rows = list(range(0, len(self.free), spacing))
        for y in rows:
            edges = np.flatnonzero(np.diff(np.r_[False, self.safe[y], False]))
            for a, b in edges.reshape(-1, 2):
                self.tasks.append((int(y * width + a), int(y * width + b - 1)))

        self.cleanup = []
        for y in range(len(self.free)):
            edges = np.flatnonzero(np.diff(np.r_[False, self.safe[y], False]))
            for a, b in edges.reshape(-1, 2):
                self.cleanup.append((int(y * width + a), int(y * width + b - 1)))

    def cleanup_targets(self, seen):
        # A safe centre earns credit only if its brush can touch a missed floor cell.
        gap = self.free & ~seen.reshape(self.free.shape)
        targets = np.zeros_like(gap)
        for x, y in self.offsets:
            targets |= np.roll(gap, (y, x), axis=(0, 1))
        return (targets & self.safe).ravel()

    def xy(self, idx):
        return (self.origin[0] + (idx % self.width + .5) * self.res,
                self.origin[1] + (idx // self.width + .5) * self.res)

    def paint(self, xy):
        x, y = [math.floor((v - o) / self.res) for v, o in zip(xy, self.origin)]
        for dx, dy in self.offsets:
            i, j = x + dx, y + dy
            if 0 <= i < self.width and 0 <= j < len(self.free) and self.free[j, i]:
                self.covered[j * self.width + i] = True

    def sweep(self, start, end):
        n = max(1, math.ceil(math.dist(start, end) / (.5 * self.res)))
        for i in range(n + 1):
            self.paint(tuple(a + (b - a) * i / n for a, b in zip(start, end)))


def allocate(floor, snapshots, attempts):
    """Every participant computes identical bids from immutable round inputs."""
    seen = np.zeros_like(floor.covered)
    for state in snapshots.values():
        seen |= decode(state['bits'], seen.size)
    chosen, missed = match(floor, snapshots, attempts, floor.tasks, ~seen, 0)
    if not chosen:
        chosen, missed = match(floor, snapshots, attempts, floor.cleanup,
                               floor.cleanup_targets(seen), len(floor.tasks))
    return chosen, missed, seen


def match(floor, snapshots, attempts, tasks, targets, offset):
    bids = []
    missed = 0
    for task, (a, b) in enumerate(tasks, offset):
        gaps = np.flatnonzero(targets[a:b + 1])
        if not gaps.size:
            continue
        missed += 1
        if attempts.get(task, 0) >= 3:
            continue
        lo, hi = a + int(gaps[0]), a + int(gaps[-1])
        for name, state in snapshots.items():
            da, db = (math.dist(state['xy'], floor.xy(i)) for i in (lo, hi))
            start, end = (lo, hi) if da <= db else (hi, lo)
            cost = min(da, db) + 1.5 * attempts.get(task, 0)
            bids.append((round(cost, 5), name, task, start, end))
    chosen = {}
    used = set()
    for _, name, task, start, end in sorted(bids):
        if name in chosen or task in used:
            continue
        # Avoid giving adjacent overlapping strips to two robots in one round.
        if any(abs(start // floor.width - s // floor.width) * floor.res < .65
               and max(min(start, end) % floor.width, min(s, e) % floor.width)
               <= min(max(start, end) % floor.width, max(s, e) % floor.width)
               + .65 / floor.res for _, s, e in chosen.values()):
            continue
        chosen[name] = (task, start, end)
        used.add(task)
    return chosen, missed


class Rounds:
    """Keep last round for lagging peers. A fixed roster forms a barrier."""
    def __init__(self, names):
        self.names = frozenset(names)
        self.index = 0
        self.rows = {}
        self.attempts = {}

    def receive(self, name, index, state):
        if name not in self.names or not self.index - 1 <= index <= self.index + 1:
            return
        bucket = self.rows.setdefault(index, {})
        if name in bucket and bucket[name] != state:
            raise ValueError('conflicting immutable snapshot')
        bucket[name] = state

    def ready(self):
        return self.rows.get(self.index, {}).keys() == self.names

    def advance(self, floor):
        if not self.ready():
            raise RuntimeError('waiting for peer snapshots')
        chosen, missed, seen = allocate(floor, self.rows[self.index], self.attempts)
        floor.covered |= seen
        for task, _, _ in chosen.values():
            self.attempts[task] = self.attempts.get(task, 0) + 1
        self.index += 1
        self.rows.pop(self.index - 2, None)
        return chosen, missed
