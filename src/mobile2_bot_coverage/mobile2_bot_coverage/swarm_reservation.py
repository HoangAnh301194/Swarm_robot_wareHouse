"""Pure Python quorum-based reservation table with GrantRecord provenance, lease, quarantine, and persistence."""
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Any

from .swarm_auction import conflicts as strip_conflicts
from .swarm_protocol import PROTOCOL_VERSION, ClaimKey, GrantRecord, compute_claim_digest


class ReservationState(Enum):
    PROPOSING = auto()
    GRANTED = auto()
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
    grant_records: dict[str, GrantRecord] = field(default_factory=dict)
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
        is_restart: bool = False,
        local_robot_id: str | None = None,
        local_boot_id: str | None = None,
    ):
        self.roster = frozenset(roster)
        self.quorum = len(self.roster) // 2 + 1
        self.floor = floor
        self.session = session
        self.map_key = map_key
        self.claim_timeout = float(claim_timeout)
        self.stale_timeout = float(stale_timeout)
        self.clearance = float(clearance)
        self.local_robot_id = local_robot_id
        self.local_boot_id = local_boot_id

        self.reservations: dict[ClaimKey, Reservation] = {}
        self.closed_keys: dict[ClaimKey, str] = {}
        self.seen_events: set[str] = set()
        self.failures: dict[int, int] = {}
        self.quarantined_tasks: set[int] = set()
        self.issued_grants: dict[ClaimKey, GrantRecord] = {}
        self.received_grants: dict[ClaimKey, dict[str, GrantRecord]] = {}
        self.reconciled: bool = not bool(is_restart)

    def active_entries(self) -> list[Reservation]:
        return [
            r for r in self.reservations.values()
            if r.state in (
                ReservationState.PROPOSING,
                ReservationState.GRANTED,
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
        if not self.reconciled or key.owner not in self.roster:
            return None
        if key in self.closed_keys:
            return None
        if key in self.reservations:
            return self.reservations[key]
        for r in self.active_entries():
            if r.key.owner == key.owner and r.state in (
                ReservationState.PROPOSING,
                ReservationState.GRANTED,
                ReservationState.COMMITTED,
                ReservationState.EXECUTING,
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
            state=ReservationState.PROPOSING,
            voters=set(),
            grant_records={},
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
        voter_boot_id: str = 'boot_default',
    ) -> tuple[bool, GrantRecord | str]:
        """Voter grants a claim if reconciled, not closed, and no conflicting active/granted claim."""
        if not self.reconciled:
            return False, 'not_reconciled'
        if voter not in self.roster or key.owner not in self.roster or not voter_boot_id:
            return False, 'invalid_roster'
        if key in self.closed_keys:
            return False, 'claim_closed'
        digest = compute_claim_digest(self.session, self.map_key, key, task_id, start, end)
        if claim_digest is not None and claim_digest != digest:
            return False, 'digest_mismatch'

        res = self.reservations.get(key)
        if res is None:
            for active in self.active_entries():
                if active.key.owner == key.owner and active.state in (
                    ReservationState.PROPOSING,
                    ReservationState.GRANTED,
                    ReservationState.COMMITTED,
                    ReservationState.EXECUTING,
                ):
                    return False, 'owner_busy'
            if self.conflicts(task_id, start, end):
                return False, 'conflict'
            res = Reservation(
                key=key,
                task_id=int(task_id),
                start=int(start),
                end=int(end),
                state=ReservationState.GRANTED,
                voters=set(),
                grant_records={},
                last_renewed=float(now),
                created_at=float(now),
                digest=digest,
            )
            self.reservations[key] = res
        elif res.state in (ReservationState.RELEASED, ReservationState.QUARANTINED):
            return False, 'not_grantable'
        elif res.digest != digest:
            return False, 'digest_mismatch'
        elif res.state == ReservationState.PROPOSING:
            res.state = ReservationState.GRANTED

        rec = GrantRecord(
            voter=voter,
            voter_boot_id=str(voter_boot_id),
            key=key,
            task_id=int(task_id),
            claim_digest=digest,
        )
        res.voters.add(voter)
        res.grant_records[voter] = rec
        self.issued_grants[key] = rec
        self.received_grants.setdefault(key, {})[voter] = rec
        return True, rec

    def record_received_grant(self, sender: str, sender_boot_id: str, rec: GrantRecord) -> bool:
        """Store a GRANT only when envelope provenance matches the GrantRecord."""
        if not self.reconciled:
            return False
        if not isinstance(rec, GrantRecord):
            return False
        if sender not in self.roster or sender != rec.voter or sender_boot_id != rec.voter_boot_id:
            return False
        if rec.key in self.closed_keys:
            return False
        res = self.reservations.get(rec.key)
        if res is not None and res.digest != rec.claim_digest:
            return False
        self.received_grants.setdefault(rec.key, {})[sender] = rec
        if res is not None and res.state in (ReservationState.PROPOSING, ReservationState.GRANTED):
            res.grant_records[sender] = rec
            res.voters.add(sender)
        return True

    def observe_commit(
        self,
        key: ClaimKey,
        task_id: int,
        start: int,
        end: int,
        grants: list[GrantRecord] | tuple[GrantRecord, ...],
        now: float,
    ) -> bool:
        if not self.reconciled:
            return False
        if key in self.closed_keys:
            return False
        digest = compute_claim_digest(self.session, self.map_key, key, task_id, start, end)

        verified: dict[str, GrantRecord] = {}
        for g in grants:
            if not isinstance(g, GrantRecord):
                return False
            if g.voter not in self.roster or not g.voter_boot_id:
                continue
            if g.key != key or g.task_id != task_id or g.claim_digest != digest:
                continue
            verified[g.voter] = g

        if len(verified) < self.quorum:
            return False

        res = self.reservations.get(key)
        if res is not None:
            if res.state in (ReservationState.QUARANTINED, ReservationState.RELEASED):
                return False
            if res.digest != digest:
                return False
            if res.state in (ReservationState.COMMITTED, ReservationState.EXECUTING):
                res.grant_records.update(verified)
                res.voters.update(verified.keys())
                return True

        for other in self.active_entries():
            if other.key == key:
                continue
            if other.state in (
                ReservationState.GRANTED,
                ReservationState.COMMITTED,
                ReservationState.EXECUTING,
                ReservationState.QUARANTINED,
            ):
                if other.task_id == task_id or strip_conflicts(
                    self.floor, (task_id, start, end), (other.task_id, other.start, other.end), self.clearance
                ):
                    return False

        if res is None:
            res = Reservation(
                key=key,
                task_id=int(task_id),
                start=int(start),
                end=int(end),
                state=ReservationState.COMMITTED,
                voters=set(verified.keys()),
                grant_records=dict(verified),
                last_renewed=float(now),
                created_at=float(now),
                digest=digest,
            )
            self.reservations[key] = res
        else:
            res.grant_records.update(verified)
            res.voters.update(verified.keys())
            res.state = ReservationState.COMMITTED
            res.last_renewed = float(now)
        return True

    def commit(
        self,
        key: ClaimKey,
        task_id: int,
        start: int,
        end: int,
        grants: list[GrantRecord] | tuple[GrantRecord, ...],
        now: float,
    ) -> bool:
        return self.observe_commit(key, task_id, start, end, grants, now)

    def authorize_local_execution(
        self,
        key: ClaimKey,
        now: float,
        local_robot_id: str | None = None,
        local_boot_id: str | None = None,
    ) -> bool:
        if not self.reconciled:
            return False
        rid = local_robot_id if local_robot_id is not None else self.local_robot_id
        bid = local_boot_id if local_boot_id is not None else self.local_boot_id
        if rid is not None and key.owner != rid:
            return False
        if bid is not None and key.boot_id != bid:
            return False
        res = self.reservations.get(key)
        if res is None or res.state != ReservationState.COMMITTED:
            return False
        recv = self.received_grants.get(key, {})
        valid_recv = {
            v: g for v, g in recv.items()
            if g.key == key and g.task_id == res.task_id and g.claim_digest == res.digest
        }
        if len(valid_recv) < self.quorum:
            return False
        res.state = ReservationState.EXECUTING
        res.last_renewed = float(now)
        return True

    def start_executing(
        self,
        key: ClaimKey,
        now: float,
        local_robot_id: str | None = None,
        local_boot_id: str | None = None,
    ) -> bool:
        if not self.reconciled:
            return False
        rid = local_robot_id if local_robot_id is not None else self.local_robot_id
        bid = local_boot_id if local_boot_id is not None else self.local_boot_id
        if rid is not None and key.owner != rid:
            return False
        if bid is not None and key.boot_id != bid:
            return False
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

    def _recompute_quarantined_tasks(self) -> None:
        self.quarantined_tasks = {
            r.task_id for r in self.reservations.values()
            if r.state == ReservationState.QUARANTINED
        }

    def release(
        self,
        key: ClaimKey,
        outcome: str,
        now: float,
        sender: str,
        event_id: str | None = None,
    ) -> bool:
        if not sender or sender != key.owner:
            return False
        if event_id is not None:
            if event_id in self.seen_events:
                return False
            self.seen_events.add(event_id)
        if key in self.closed_keys:
            return False
        res = self.reservations.get(key)
        if res is None:
            self.closed_keys[key] = outcome
            return False
        res.state = ReservationState.RELEASED
        res.last_renewed = float(now)
        self.closed_keys[key] = outcome
        self.issued_grants.pop(key, None)
        self.received_grants.pop(key, None)
        self._recompute_quarantined_tasks()
        if outcome in ('FAILED', 'NO_PROGRESS'):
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
        """Expire un-quorumed local proposals safely; peer GRANTED/COMMITTED/EXECUTING never release unilaterally."""
        actions = []
        for key, res in list(self.reservations.items()):
            only_self_voted = (
                self.quorum >= 2
                and self.local_robot_id is not None
                and key.owner == self.local_robot_id
                and set(res.grant_records.keys()).issubset({self.local_robot_id})
            )
            if res.state == ReservationState.PROPOSING and (now - res.created_at) > self.claim_timeout:
                if not res.grant_records or only_self_voted:
                    res.state = ReservationState.RELEASED
                    self.closed_keys[key] = 'WITHDRAWN'
                    self.issued_grants.pop(key, None)
                    self.received_grants.pop(key, None)
                    actions.append((key, 'WITHDRAWN'))
                else:
                    res.state = ReservationState.QUARANTINED
                    self.quarantined_tasks.add(res.task_id)
                    actions.append((key, 'QUARANTINED'))
            elif res.state == ReservationState.GRANTED and only_self_voted and (now - res.created_at) > self.claim_timeout:
                res.state = ReservationState.RELEASED
                self.closed_keys[key] = 'WITHDRAWN'
                self.issued_grants.pop(key, None)
                self.received_grants.pop(key, None)
                actions.append((key, 'WITHDRAWN'))
            elif res.state in (
                ReservationState.GRANTED,
                ReservationState.COMMITTED,
                ReservationState.EXECUTING,
            ):
                if (now - res.last_renewed) > self.stale_timeout:
                    res.state = ReservationState.QUARANTINED
                    self.quarantined_tasks.add(res.task_id)
                    actions.append((key, 'QUARANTINED'))
        return actions

    def has_incomplete_work(self) -> bool:
        return any(
            r.state in (
                ReservationState.PROPOSING,
                ReservationState.GRANTED,
                ReservationState.COMMITTED,
                ReservationState.EXECUTING,
                ReservationState.QUARANTINED,
            )
            for r in self.reservations.values()
        )

    def snapshot(self) -> dict[str, Any]:
        return {
            'version': PROTOCOL_VERSION,
            'session': self.session,
            'map_key': self.map_key,
            'roster': sorted(self.roster),
            'reservations': [
                {
                    'key': r.key.to_dict(),
                    'task_id': r.task_id,
                    'start': r.start,
                    'end': r.end,
                    'state': r.state.name,
                    'voters': sorted(r.voters),
                    'grant_records': [g.to_dict() for g in r.grant_records.values()],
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
            'issued_grants': [g.to_dict() for g in self.issued_grants.values()],
        }

    def restore(self, snap: dict[str, Any]) -> bool:
        if not isinstance(snap, dict):
            return False
        if (
            snap.get('version') != PROTOCOL_VERSION
            or snap.get('session') != self.session
            or snap.get('map_key') != self.map_key
            or frozenset(snap.get('roster', ())) != self.roster
        ):
            return False
        self.reservations.clear()
        self.received_grants.clear()
        for item in snap['reservations']:
            k = ClaimKey.from_dict(item['key'])
            recs = {g['voter']: GrantRecord.from_dict(g) for g in item.get('grant_records', [])}
            self.reservations[k] = Reservation(
                key=k,
                task_id=int(item['task_id']),
                start=int(item['start']),
                end=int(item['end']),
                state=ReservationState[item['state']],
                voters=set(item['voters']),
                grant_records=recs,
                last_renewed=float(item['last_renewed']),
                renewal_seq=int(item['renewal_seq']),
                created_at=float(item['created_at']),
                digest=str(item['digest']),
            )
            if recs:
                self.received_grants[k] = dict(recs)
        self.closed_keys = {ClaimKey.from_dict(x['key']): x['outcome'] for x in snap['closed_keys']}
        self.seen_events = set(snap['seen_events'])
        self.failures = {int(k): int(v) for k, v in snap['failures'].items()}
        self._recompute_quarantined_tasks()
        self.issued_grants = {
            GrantRecord.from_dict(g).key: GrantRecord.from_dict(g)
            for g in snap.get('issued_grants', [])
        }
        self.reconciled = True
        return True
