"""Reconstruct gamepad state from committed OS-input frames."""

import json
from pathlib import Path

import numpy as np

from ..inventory import CHANNELS

TICK_NS = 1_000_000
EVENT_DTYPE = np.dtype([('seq', '<i8'), ('mono_ns', '<i8'), ('channel', '<i2'), ('value', '<f8')])


class GamepadLedger:
    def __init__(self):
        self.synced_through_ns = None
        self.first_state_ns = None
        self._last_seq = None
        self._last_event_ns = None
        self._events = []
        self._channels = [[] for _ in CHANNELS]
        self._gaps = {}
        self._seq_gap = None

    def ingest(self, snapshot):
        for seq, stamp, channel, value in snapshot['events']:
            previous_seq = self._last_seq
            if previous_seq is not None and seq <= previous_seq:
                continue
            missing = seq > 1 if previous_seq is None else seq != previous_seq + 1
            if missing and self._seq_gap is None:
                previous = (self.synced_through_ns, self._last_event_ns)
                start = max((time for time in previous if time is not None), default=stamp)
                self._seq_gap = dict(from_ns=start, to_ns=None, reason='ledger_seq_gap')
                self._gaps[self._seq_gap['from_ns'], 'ledger_seq_gap'] = self._seq_gap
            if previous_seq is None and not missing:
                self.first_state_ns = stamp
            self._last_seq, self._last_event_ns = seq, stamp
            self._events.append((seq, stamp, channel, value))
            self._channels[channel].append((stamp, value))

        for gap in snapshot['gaps']:
            # Use the reason as a tie breaker when distinct defects open together.
            self._gaps[gap['from_ns'], gap['reason']] = dict(gap)
        cover = snapshot['synced_through_ns']
        if cover is not None:
            if self.synced_through_ns is None or cover > self.synced_through_ns:
                self.synced_through_ns = cover
        if self._seq_gap is not None and snapshot['valid'] and cover is not None:
            # After a lost prefix, only the current snapshot provides a full
            # state. Record that checkpoint so the saved ledger is replayable.
            resume = max(self._last_event_ns, cover)
            values = list(snapshot['values'])
            self._seq_gap.update(to_ns=resume, resume_values=values)
            for channel, value in zip(self._channels, values, strict=True):
                channel.append((resume, value))
            if self.first_state_ns is None:
                self.first_state_ns = resume
            self._seq_gap = None

    def grid(self, origin_ns, through_tick):
        ticks = origin_ns + np.arange(through_tick + 1, dtype=np.int64) * TICK_NS
        signals = np.zeros((len(ticks), len(CHANNELS)), dtype=np.float64)
        for index, events in enumerate(self._channels):
            if not events:
                continue
            times, values = zip(*events)
            times = np.asarray(times, dtype=np.int64)
            values = np.asarray(values, dtype=np.float64)
            order = np.argsort(times, kind='stable') if np.any(times[1:] < times[:-1]) else None
            if order is not None:
                rows = np.searchsorted(times[order], ticks, side='right') - 1
                # The last eligible event in sequence order wins.
                rows = np.where(rows >= 0, np.maximum.accumulate(order)[rows], -1)
            else:
                rows = np.searchsorted(times, ticks, side='right') - 1
            known = rows >= 0
            signals[known, index] = values[rows[known]]

        valid = np.zeros(len(ticks), dtype=bool)
        if self.first_state_ns is not None and self.synced_through_ns is not None:
            valid = (ticks >= self.first_state_ns) & (ticks <= self.synced_through_ns)
            for gap in self._gaps.values():
                first = ticks.searchsorted(gap['from_ns'])
                end = gap['to_ns']
                last = len(ticks) if end is None else ticks.searchsorted(end, side='right')
                valid[first:last] = False
        return signals, valid

    def save(self, directory):
        path = Path(directory)
        np.save(path / 'gamepad_events.npy', np.array(self._events, dtype=EVENT_DTYPE))
        gaps = sorted(self._gaps.values(), key=lambda gap: (gap['from_ns'], gap['reason']))
        (path / 'gamepad_gaps.json').write_text(json.dumps(gaps, indent=2) + '\n', encoding='utf-8')
