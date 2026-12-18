"""Pure Python deterministic bid evaluation and conflict detection for async auction."""
import math
from typing import Any

import numpy as np

from .swarm_protocol import Bid, ClaimKey

DEFAULT_AUCTION_CONFIG = {
    'travel_speed': 0.30,
    'sweep_speed': 0.25,
    'angular_speed': 0.80,
    'failure_penalty_s': 5.0,
    'max_failures': 3,
    'clearance_m': 0.65,
}


def _strip_endpoints(floor, task_id: int) -> tuple[int, int]:
    if task_id < len(floor.tasks):
        return floor.tasks[task_id]
    return floor.cleanup[task_id - len(floor.tasks)]


def _normalize_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def conflicts(floor, first: tuple[int, int, int], second: tuple[int, int, int], clearance: float = 0.65) -> bool:
    """Check whether two strip intervals (task_id, start, end) overlap within clearance."""
    _, s1, e1 = first
    _, s2, e2 = second
    y1 = s1 // floor.width
    y2 = s2 // floor.width
    if abs(y1 - y2) * floor.res >= clearance:
        return False
    x1_lo = min(s1 % floor.width, e1 % floor.width)
    x1_hi = max(s1 % floor.width, e1 % floor.width)
    x2_lo = min(s2 % floor.width, e2 % floor.width)
    x2_hi = max(s2 % floor.width, e2 % floor.width)
    pad_cells = clearance / floor.res
    return max(x1_lo, x2_lo) <= min(x1_hi, x2_hi) + pad_cells


def compute_bid(
    floor,
    robot: dict[str, Any],
    task: tuple[int, int, int],
    failures: int,
    config: dict[str, float] | None = None,
) -> Bid:
    """Compute deterministic Bid(cost_ms) for robot on (task_id, lo, hi)."""
    cfg = {**DEFAULT_AUCTION_CONFIG, **(config or {})}
    task_id, lo, hi = task
    r_xy = tuple(robot['xy'])
    r_yaw = float(robot.get('yaw', 0.0))
    p_lo = floor.xy(lo)
    p_hi = floor.xy(hi)
    d_lo = math.dist(r_xy, p_lo)
    d_hi = math.dist(r_xy, p_hi)
    if d_lo <= d_hi:
        start, end = lo, hi
        p_start, p_end = p_lo, p_hi
        travel_distance = d_lo
    else:
        start, end = hi, lo
        p_start, p_end = p_hi, p_lo
        travel_distance = d_hi

    remaining_length = math.dist(p_start, p_end)
    if travel_distance > 1e-4:
        target_heading = math.atan2(p_start[1] - r_xy[1], p_start[0] - r_xy[0])
    elif remaining_length > 1e-4:
        target_heading = math.atan2(p_end[1] - p_start[1], p_end[0] - p_start[0])
    else:
        target_heading = r_yaw
    heading_error = abs(_normalize_angle(target_heading - r_yaw))

    cost_s = (
        travel_distance / cfg['travel_speed']
        + remaining_length / cfg['sweep_speed']
        + heading_error / cfg['angular_speed']
        + cfg['failure_penalty_s'] * int(failures)
    )
    cost_ms = max(0, round(cost_s * 1000))
    key = ClaimKey(
        owner=str(robot['robot_id']),
        boot_id=str(robot['boot_id']),
        epoch=int(robot['epoch']),
        claim_id=str(robot['claim_id']),
    )
    return Bid(key=key, task_id=int(task_id), start=int(start), end=int(end), cost_ms=cost_ms)


def select_winner(bids: list[Bid]) -> Bid | None:
    if not bids:
        return None
    return min(
        bids,
        key=lambda b: (
            b.cost_ms,
            b.key.owner,
            b.task_id,
            b.key.boot_id,
            b.key.epoch,
            b.key.claim_id,
        ),
    )


def available_tasks(
    floor,
    covered: np.ndarray,
    reservations: list[tuple[int, int, int]],
    failures: dict[int, int],
    max_failures: int = 3,
    clearance: float = 0.65,
    quarantined: set[int] | None = None,
) -> list[tuple[int, int, int]]:
    """Return uncompleted, non-exhausted, non-conflicting strip segments."""
    quar = quarantined or set()
    targets = ~covered

    def _scan(task_list, mask, offset):
        out = []
        for idx, (a, b) in enumerate(task_list, offset):
            if idx in quar or failures.get(idx, 0) >= max_failures:
                continue
            gaps = np.flatnonzero(mask[a:b + 1])
            if not gaps.size:
                continue
            lo, hi = a + int(gaps[0]), a + int(gaps[-1])
            cand = (idx, lo, hi)
            if any(res[0] == idx or conflicts(floor, cand, res, clearance=clearance) for res in reservations):
                continue
            out.append(cand)
        return out

    primary = _scan(floor.tasks, targets, 0)
    if primary:
        return primary
    return _scan(floor.cleanup, floor.cleanup_targets(covered), len(floor.tasks))
