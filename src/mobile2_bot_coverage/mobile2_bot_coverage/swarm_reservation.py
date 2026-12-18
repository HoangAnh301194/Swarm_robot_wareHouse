"""Pure Python quorum-based reservation table with lease, quarantine, and persistence."""
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Any

from .swarm_auction import conflicts as strip_conflicts
from .swarm_protocol import ClaimKey, compute_claim_digest


class ReservationState(Enum):
    PENDING = auto()
    COMMITTED = auto()
    EXECUTING = auto()
    QUARANTINED = auto()
    RELEASED = auto()


@dataclass
class Reservation:
    key: ClaimKey
    task_id: int
    start: int
    end: int
    state: ReservationState
    voters: set[str] = field(default_factory=set)
    last_renewed: float = 0.0
    renewal_seq: int = 0
    created_at: float = 0.0
    digest: str = ''


class ReservationTable:
    """Deterministic quorum reservation state machine driven by external `now` clock."""

    def __init__(
        self,
        roster: set[str] | frozenset[str],
        floor,
        session: str = 'mission',
        map_key: str = 'map',
        claim_timeout: float = 1.0,
        stale_timeout: float = 6.0,
        clearance: float = 0.65,
    ):
        self.roster = frozenset(roster)
        self.quorum = len(self.roster) // 2 + 1
        self.floor = floor
        self.session = session
        self.map_key = map_key
        self.claim_timeout = float(claim_timeout)
        self.stale_timeout = float(stale_timeout)
        self.clearance = float(clearance)

        self.reservations: dict[ClaimKey, Reservation] = {}
        self.closed_keys: dict[ClaimKey, str] = {}
        self.seen_events: set[str] = set()
        self.failures: dict[int, int] = {}
        self.quarantined_tasks: set[int] = set()
        self.voted_for_local: dict[ClaimKey, str] = {}
        self.reconciled: bool = True

    def active_entries(self) -> list[Reservation]:
        return [
            r for r in self.reservations.values()
            if r.state in (
                ReservationState.PENDING,
                ReservationState.COMMITTED,
                ReservationState.EXECUTING,
                ReservationState.QUARANTINED,
            )
        ]

    def active_tuples(self) -> list[tuple[int, int, int]]:
        return [(r.task_id, r.start, r.end) for r in self.active_entries()]

    def conflicts(self, task_id: int, start: int, end: int, exclude_key: ClaimKey | None = None) -> bool:
        cand = (task_id, start, end)
        for r in self.active_entries():
            if exclude_key is not None and r.key == exclude_key:
                continue
            if r.task_id == task_id or strip_conflicts(self.floor, cand, (r.task_id, r.start, r.end), self.clearance):
                return True
        return False

    def request(self, key: ClaimKey, task_id: int, start: int, end: int, now: float) -> Reservation | None:
        if key.owner not in self.roster:
            return None
        if key in self.closed_keys:
            return None
        if key in self.reservations:
            return self.reservations[key]
        # One owner may hold at most one active pending/committed/executing reservation.
        for r in self.active_entries():
            if r.key.owner == key.owner and r.state in (
                ReservationState.PENDING, ReservationState.COMMITTED, ReservationState.EXECUTING
            ):
                return None
        if self.conflicts(task_id, start, end):
            return None
        digest = compute_claim_digest(self.session, self.map_key, key, task_id, start, end)
        res = Reservation(
            key=key,
            task_id=int(task_id),
            start=int(start),
            end=int(end),
            state=ReservationState.PENDING,
            voters=set(),
            last_renewed=float(now),
            created_at=float(now),
            digest=digest,
        )
        self.reservations[key] = res
        return res

    def grant(
        self,
        key: ClaimKey,
        task_id: int,
        start: int,
        end: int,
        voter: str,
        now: float,
        claim_digest: str | None = None,
    ) -> tuple[bool, str]:
        """Voter grants a claim if reconciled, not closed, and no conflicting active/granted claim."""
        if not self.reconciled:
            return False, 'not_reconciled'
        if voter not in self.roster or key.owner not in self.roster:
            return False, 'invalid_roster'
        if key in self.closed_keys:
            return False, 'claim_closed'
        digest = compute_claim_digest(self.session, self.map_key, key, task_id, start, end)
        if claim_digest is not None and claim_digest != digest:
            return False, 'digest_mismatch'

        res = self.reservations.get(key)
        if res is None:
            # Check owner uniqueness and geometric conflict before recording external grant
            for active in self.active_entries():
                if active.key.owner == key.owner and active.state in (
                    ReservationState.PENDING, ReservationState.COMMITTED, ReservationState.EXECUTING
                ):
                    return False, 'owner_busy'
            if self.conflicts(task_id, start, end):
                return False, 'conflict'
            res = Reservation(
                key=key,
                task_id=int(task_id),
                start=int(start),
                end=int(end),
                state=ReservationState.PENDING,
                voters=set(),
                last_renewed=float(now),
                created_at=float(now),
                digest=digest,
            )
            self.reservations[key] = res
        elif res.state == ReservationState.RELEASED or res.state == ReservationState.QUARANTINED:
            return False, 'not_pending'
        elif res.digest != digest:
            return False, 'digest_mismatch'

        # Distinct voter counting: duplicate GRANT from same voter is idempotent
        res.voters.add(voter)
        self.voted_for_local[key] = digest
        return True, digest

    def commit(self, key: ClaimKey, task_id: int, start: int, end: int, grants: set[str] | list[str], now: float) -> bool:
        if key in self.closed_keys:
            return False
        res = self.reservations.get(key)
        if res is None:
            return False
        if res.state in (ReservationState.QUARANTINED, ReservationState.RELEASED):
            return False
        digest = compute_claim_digest(self.session, self.map_key, key, task_id, start, end)
        if res.digest != digest:
            return False
        distinct_grants = {v for v in grants if v in self.roster}
        res.voters.update(distinct_grants)
        if len(res.voters) < self.quorum:
            return False
        # Verify no other committed/executing reservation conflicts
        for other in self.active_entries():
            if other.key == key:
                continue
            if other.state in (ReservationState.COMMITTED, ReservationState.EXECUTING, ReservationState.QUARANTINED):
                if other.task_id == task_id or strip_conflicts(
                    self.floor, (task_id, start, end), (other.task_id, other.start, other.end), self.clearance
                ):
                    return False
        res.state = ReservationState.COMMITTED
        res.last_renewed = float(now)
        return True

    def start_executing(self, key: ClaimKey, now: float) -> bool:
        res = self.reservations.get(key)
        if res is None or res.state != ReservationState.COMMITTED:
            return False
        res.state = ReservationState.EXECUTING
        res.last_renewed = float(now)
        return True

    def renew(self, key: ClaimKey, seq: int, now: float) -> bool:
        res = self.reservations.get(key)
        if res is None:
            return False
        if res.state in (ReservationState.QUARANTINED, ReservationState.RELEASED):
            return False
        if seq <= res.renewal_seq:
            return False
        res.renewal_seq = int(seq)
        res.last_renewed = float(now)
        return True

    def release(self, key: ClaimKey, outcome: str, now: float, event_id: str | None = None) -> bool:
        if event_id is not None:
            if event_id in self.seen_events:
                return False
            self.seen_events.add(event_id)
        if key in self.closed_keys:
            return False
        res = self.reservations.get(key)
        if res is None:
            # Record tombstone so delayed COMMIT/GRANT cannot resurrect it
            self.closed_keys[key] = outcome
            return False
        res.state = ReservationState.RELEASED
        res.last_renewed = float(now)
        self.closed_keys[key] = outcome
        self.voted_for_local.pop(key, None)
        if outcome == 'FAILED':
            self.failures[res.task_id] = self.failures.get(res.task_id, 0) + 1
        return True

    def quarantine(self, key: ClaimKey, reason: str, now: float) -> bool:
        res = self.reservations.get(key)
        if res is None or res.state == ReservationState.RELEASED:
            return False
        res.state = ReservationState.QUARANTINED
        self.quarantined_tasks.add(res.task_id)
        return True

    def expire(self, now: float) -> list[tuple[ClaimKey, str]]:
        """Expire timed-out PENDING claims (withdrawn) and stale COMMITTED/EXECUTING leases (quarantined)."""
        actions = []
        for key, res in list(self.reservations.items()):
            if res.state == ReservationState.PENDING and (now - res.created_at) > self.claim_timeout:
                res.state = ReservationState.RELEASED
                self.closed_keys[key] = 'WITHDRAWN'
                self.voted_for_local.pop(key, None)
                actions.append((key, 'WITHDRAWN'))
            elif res.state in (ReservationState.COMMITTED, ReservationState.EXECUTING):
                if (now - res.last_renewed) > self.stale_timeout:
                    res.state = ReservationState.QUARANTINED
                    self.quarantined_tasks.add(res.task_id)
                    actions.append((key, 'QUARANTINED'))
        return actions

    def has_incomplete_work(self) -> bool:
        return any(
            r.state in (ReservationState.PENDING, ReservationState.COMMITTED, ReservationState.EXECUTING)
            for r in self.reservations.values()
        )

    def snapshot(self) -> dict[str, Any]:
        return {
            'reservations': [
                {
                    'key': r.key.to_dict(),
                    'task_id': r.task_id,
                    'start': r.start,
                    'end': r.end,
                    'state': r.state.name,
                    'voters': sorted(r.voters),
                    'last_renewed': r.last_renewed,
                    'renewal_seq': r.renewal_seq,
                    'created_at': r.created_at,
                    'digest': r.digest,
                }
                for r in self.reservations.values()
            ],
            'closed_keys': [{'key': k.to_dict(), 'outcome': v} for k, v in self.closed_keys.items()],
            'seen_events': sorted(self.seen_events),
            'failures': dict(self.failures),
            'quarantined_tasks': sorted(self.quarantined_tasks),
            'voted_for_local': [{'key': k.to_dict(), 'digest': v} for k, v in self.voted_for_local.items()],
        }

    def restore(self, snap: dict[str, Any]) -> None:
        self.reservations.clear()
        for item in snap['reservations']:
            k = ClaimKey.from_dict(item['key'])
            self.reservations[k] = Reservation(
                key=k,
                task_id=int(item['task_id']),
                start=int(item['start']),
                end=int(item['end']),
                state=ReservationState[item['state']],
                voters=set(item['voters']),
                last_renewed=float(item['last_renewed']),
                renewal_seq=int(item['renewal_seq']),
                created_at=float(item['created_at']),
                digest=str(item['digest']),
            )
        self.closed_keys = {ClaimKey.from_dict(x['key']): x['outcome'] for x in snap['closed_keys']}
        self.seen_events = set(snap['seen_events'])
        self.failures = {int(k): int(v) for k, v in snap['failures'].items()}
        self.quarantined_tasks = set(snap['quarantined_tasks'])
        self.voted_for_local = {ClaimKey.from_dict(x['key']): x['digest'] for x in snap['voted_for_local']}
        self.reconciled = True
