"""Bounded, change-only input state history owned by the collection server."""
from collections import deque
import json
from pathlib import Path
import time

from dexstation.control.teleop_status import arm_input_status
from dexstation.runtime.health import CHANNELS, STALE_S


MAX_BYTES = 16 * 1024 * 1024


def freshness(row):
    age = row.get('age_s')
    return 'missing' if age is None else 'stale' if age > STALE_S or row.get('warning') else 'fresh'


def input_states(status):
    """Separate changing samples from the states used for transition detection."""
    chain = status.get('input_chain', {})
    health = status.get('input_health', {})
    gloves = status.get('glove_health', {})
    return dict(session_state=status.get('session_state'), source=status.get('source'),
        signal_source=status.get('signal_source'),
        input_chain={key: chain.get(key) for key in ('state', 'error', 'ownership', 'retarget', 'components')},
        raw_gloves={side: dict(state=gloves.get(side, {}).get('state'),
            freshness=freshness(gloves.get(side, {})), sample=gloves.get(side, {})) for side in ('left', 'right')},
        channels={key: dict(freshness=freshness(health.get(key, {})), sample=health.get(key, {})) for key in CHANNELS},
        arm_input=arm_input_status(health), takeover=status.get('takeover', {}),
        arm_clamps=status.get('arm_clamps', {}), real_robot=status.get('real_robot', {}))


def state_signature(value):
    # Ages and rate/count telemetry are retained in the emitted sample, but do
    # not constitute transitions. All takeover reasons/details remain compared.
    if isinstance(value, dict):
        return {key: state_signature(item) for key, item in value.items()
                if key not in ('sample', 'age_s', 'hz', 'count', 'decode_errors')}
    if isinstance(value, list):
        return [state_signature(item) for item in value]
    return value


class InputStateJournal:
    def __init__(self, directory, *, max_bytes=MAX_BYTES):
        self.path = Path(directory) / 'input_states.jsonl'
        self.max_bytes = max_bytes
        self.pending = deque()
        self.size = 0
        self.previous = None
        self.stopped = False
        # Reserve space for the terminal marker, including timestamps.
        self.marker_reserve = 512
        if max_bytes < self.marker_reserve:
            raise ValueError('input journal bound must be at least 512 bytes')

    @staticmethod
    def encode(kind, **fields):
        return (json.dumps(dict(event=kind,
            wall_time_ns=time.time_ns(), monotonic_ns=time.monotonic_ns(), **fields),
            sort_keys=True, ensure_ascii=False, separators=(',', ':'), allow_nan=False)+'\n').encode('utf-8')

    def observe(self, status):
        if not self.stopped:
            states = input_states(status)
            signature = state_signature(states)
            if signature != self.previous:
                row = self.encode('change', states=states)
                if self.size + len(row) > self.max_bytes - self.marker_reserve:
                    row = self.encode('stopped', reason='size_limit', max_bytes=self.max_bytes)
                    self.stopped = True
                else:
                    self.previous = signature
                self.pending.append(row)
                self.size += len(row)
        self.flush()

    def flush(self):
        # Session owns directory creation. Retain bounded early transitions in
        # memory until it creates the directory; never create a sibling session.
        if self.pending and self.path.parent.is_dir():
            with self.path.open('ab') as stream:
                while self.pending:
                    stream.write(self.pending[0])
                    self.pending.popleft()
