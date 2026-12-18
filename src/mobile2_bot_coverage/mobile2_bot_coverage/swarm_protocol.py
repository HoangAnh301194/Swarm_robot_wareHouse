"""Pure Python protocol, message validation, and peer tracking for async swarm."""
from dataclasses import dataclass
import hashlib
import json
import math
from typing import Any

PROTOCOL_VERSION = 2

REQUIRED_PAYLOAD_FIELDS = {
    'STATUS': ('xy', 'state', 'nav_ready', 'task_id'),
    'BID': ('key', 'task_id', 'start', 'end', 'cost_ms'),
    'CLAIM': ('key', 'task_id', 'start', 'end'),
    'GRANT': ('key', 'task_id', 'voter', 'claim_digest'),
    'DENY': ('key', 'task_id', 'reason'),
    'COMMIT': ('key', 'task_id', 'start', 'end', 'grants'),
    'RENEW': ('key', 'task_id', 'renewal_seq'),
    'RELEASE': ('key', 'task_id', 'outcome', 'event_id'),
    'RELEASE_ACK': ('key', 'task_id', 'voter'),
    'QUARANTINE': ('key', 'task_id', 'reason'),
    'COVERAGE': ('coverage_seq', 'bits'),
}


@dataclass(frozen=True)
class ClaimKey:
    owner: str
    boot_id: str
    epoch: int
    claim_id: str

    def to_dict(self) -> dict[str, Any]:
        return {
            'owner': self.owner,
            'boot_id': self.boot_id,
            'epoch': self.epoch,
            'claim_id': self.claim_id,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> 'ClaimKey':
        return cls(
            owner=str(data['owner']),
            boot_id=str(data['boot_id']),
            epoch=int(data['epoch']),
            claim_id=str(data['claim_id']),
        )


@dataclass(frozen=True)
class Bid:
    key: ClaimKey
    task_id: int
    start: int
    end: int
    cost_ms: int


@dataclass(frozen=True)
class GrantRecord:
    voter: str
    voter_boot_id: str
    key: ClaimKey
    task_id: int
    claim_digest: str

    def to_dict(self) -> dict[str, Any]:
        return {
            'voter': self.voter,
            'voter_boot_id': self.voter_boot_id,
            'key': self.key.to_dict(),
            'task_id': self.task_id,
            'claim_digest': self.claim_digest,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> 'GrantRecord':
        return cls(
            voter=str(data['voter']),
            voter_boot_id=str(data['voter_boot_id']),
            key=ClaimKey.from_dict(data['key']),
            task_id=int(data['task_id']),
            claim_digest=str(data['claim_digest']),
        )


@dataclass
class PeerState:
    robot_id: str
    boot_id: str
    seq: int
    xy: tuple[float, float]
    state: str
    nav_ready: bool
    task_id: int | None
    last_seen: float
    yaw: float = 0.0


def compute_claim_digest(
    session: str,
    map_key: str,
    key: ClaimKey,
    task_id: int,
    start: int,
    end: int,
) -> str:
    canonical = json.dumps(
        {
            'session': session,
            'map_key': map_key,
            'key': key.to_dict(),
            'task_id': int(task_id),
            'start': int(start),
            'end': int(end),
        },
        sort_keys=True,
        separators=(',', ':'),
    )
    return hashlib.sha256(canonical.encode('utf-8')).hexdigest()


def make_envelope(
    session: str,
    map_key: str,
    sender: str,
    boot_id: str,
    seq: int,
    msg_type: str,
    payload: dict[str, Any],
) -> dict[str, Any]:
    return {
        'version': PROTOCOL_VERSION,
        'session': session,
        'map_key': map_key,
        'sender': sender,
        'boot_id': boot_id,
        'seq': int(seq),
        'type': msg_type,
        'payload': payload,
    }


def _valid_xy(xy: Any) -> bool:
    return (
        isinstance(xy, (list, tuple))
        and len(xy) == 2
        and all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in xy)
    )


def validate_envelope(
    raw: dict[str, Any] | str,
    expected_session: str,
    expected_map_key: str,
    roster: set[str] | frozenset[str],
    floor_size: int | None = None,
    num_tasks: int | None = None,
) -> tuple[bool, dict[str, Any] | str]:
    try:
        env = json.loads(raw) if isinstance(raw, str) else raw
    except (ValueError, TypeError):
        return False, 'invalid_json'
    if not isinstance(env, dict):
        return False, 'invalid_envelope'
    if env.get('version') != PROTOCOL_VERSION:
        return False, 'bad_version'
    if env.get('session') != expected_session:
        return False, 'bad_session'
    if env.get('map_key') != expected_map_key:
        return False, 'bad_map_key'
    sender = env.get('sender')
    if sender not in roster:
        return False, 'bad_roster'
    boot_id = env.get('boot_id')
    if not isinstance(boot_id, str) or not boot_id:
        return False, 'bad_boot_id'
    seq = env.get('seq')
    if not isinstance(seq, int) or isinstance(seq, bool) or seq < 0:
        return False, 'bad_seq'
    msg_type = env.get('type')
    if msg_type not in REQUIRED_PAYLOAD_FIELDS:
        return False, 'bad_type'
    payload = env.get('payload')
    if not isinstance(payload, dict):
        return False, 'bad_payload'
    for req in REQUIRED_PAYLOAD_FIELDS[msg_type]:
        if req not in payload:
            return False, f'missing_{req}'

    if msg_type == 'STATUS':
        if not _valid_xy(payload['xy']):
            return False, 'bad_xy'
        yaw = payload.get('yaw', 0.0)
        if not isinstance(yaw, (int, float)) or isinstance(yaw, bool) or not math.isfinite(yaw):
            return False, 'bad_yaw'
        if not isinstance(payload['nav_ready'], bool):
            return False, 'bad_nav_ready'
        tid = payload['task_id']
        if tid is not None and (not isinstance(tid, int) or isinstance(tid, bool) or tid < 0):
            return False, 'bad_task_id'

    if 'task_id' in payload and payload['task_id'] is not None:
        tid = payload['task_id']
        if not isinstance(tid, int) or isinstance(tid, bool) or tid < 0:
            return False, 'bad_task_id'
        if num_tasks is not None and tid >= num_tasks:
            return False, 'task_out_of_range'

    for ep in ('start', 'end'):
        if ep in payload:
            val = payload[ep]
            if not isinstance(val, int) or isinstance(val, bool) or val < 0:
                return False, f'bad_{ep}'
            if floor_size is not None and val >= floor_size:
                return False, f'{ep}_out_of_range'

    if 'cost_ms' in payload:
        c = payload['cost_ms']
        if not isinstance(c, int) or isinstance(c, bool) or c < 0:
            return False, 'bad_cost_ms'

    return True, env


class PeerTracker:
    """Tracks peer liveness, monotonic sequence per boot_id, and event deduplication."""

    def __init__(self, roster: set[str] | frozenset[str]):
        self.roster = frozenset(roster)
        self.peers: dict[str, PeerState] = {}
        self.retired_boots: dict[str, set[str]] = {}
        self.seen_events: set[str] = set()
        self.reconciled_boots: set[tuple[str, str]] = set()

    def update_status(self, sender: str, boot_id: str, seq: int, payload: dict[str, Any], now_mono: float) -> bool:
        if sender not in self.roster:
            return False
        if boot_id in self.retired_boots.get(sender, ()):
            return False
        prev = self.peers.get(sender)
        if prev is not None:
            if prev.boot_id == boot_id and seq <= prev.seq:
                return False
            if prev.boot_id != boot_id:
                self.retired_boots.setdefault(sender, set()).add(prev.boot_id)
        self.peers[sender] = PeerState(
            robot_id=sender,
            boot_id=boot_id,
            seq=seq,
            xy=(float(payload['xy'][0]), float(payload['xy'][1])),
            state=str(payload['state']),
            nav_ready=bool(payload['nav_ready']),
            task_id=payload['task_id'],
            last_seen=float(now_mono),
            yaw=float(payload.get('yaw', 0.0)),
        )
        return True

    def is_alive(self, robot_id: str, now_mono: float, suspect_timeout: float = 3.0) -> bool:
        p = self.peers.get(robot_id)
        return p is not None and (now_mono - p.last_seen) <= suspect_timeout

    def dedup_event(self, event_id: str) -> bool:
        if event_id in self.seen_events:
            return False
        self.seen_events.add(event_id)
        return True
