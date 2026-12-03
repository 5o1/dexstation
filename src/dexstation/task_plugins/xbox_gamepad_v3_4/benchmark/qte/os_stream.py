"""Reconstruct gamepad state from committed OS-input frames."""

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np

from ..inventory import CHANNELS

TICK_NS = 1_000_000
EVENT_DTYPE = np.dtype([('seq', '<i8'), ('mono_ns', '<i8'), ('channel', '<i2'), ('value', '<f8')])


class _ChannelEvents:
    def __init__(self):
        self.times = np.empty(16, dtype=np.int64)
        self.values = np.empty(len(self.times), dtype=np.float64)
        self.count = 0
        self.ordered = True

    def append(self, stamp, value):
        if self.count == len(self.times):
            self.times = np.concatenate((self.times, np.empty_like(self.times)))
            self.values = np.concatenate((self.values, np.empty_like(self.values)))
        if self.count and stamp < self.times[self.count - 1]:
            self.ordered = False
        self.times[self.count] = stamp
        self.values[self.count] = value
        self.count += 1

    def arrays(self, through_ns):
        times = self.times[:self.count]
        count = times.searchsorted(through_ns, side='right') if self.ordered else self.count
        return times[:count], self.values[:count], self.ordered


@dataclass(frozen=True)
class _GridEvidence:
    channels: tuple
    gaps: tuple
    first_state_ns: int | None
    synced_through_ns: int | None

    def grid(self, origin_ns, through_tick):
        count = through_tick + 1
        signals = np.zeros((count, len(CHANNELS)), dtype=np.float64)
        for index, (times, values, ordered) in enumerate(self.channels):
            if not len(times):
                continue
            if not ordered:
                order = np.argsort(times, kind='stable')
                times = times[order]
                # The last eligible event in sequence order wins.
                values = values[np.maximum.accumulate(order)]
            borders = np.clip((times - origin_ns + TICK_NS - 1) // TICK_NS, 0, count)
            signals[:, index] = np.repeat(np.r_[0., values], np.diff(np.r_[0, borders, count]))

        valid = np.zeros(count, dtype=bool)
        if self.first_state_ns is not None and self.synced_through_ns is not None:
            ticks = origin_ns + np.arange(count, dtype=np.int64) * TICK_NS
            valid = (ticks >= self.first_state_ns) & (ticks <= self.synced_through_ns)
            for start, end in self.gaps:
                first = ticks.searchsorted(start)
                last = count if end is None else ticks.searchsorted(end, side='right')
                valid[first:last] = False
        return signals, valid


class GamepadLedger:
    def __init__(self):
        self.synced_through_ns = None
        self.first_state_ns = None
        self._last_seq = None
        self._last_event_ns = None
        self._events = []
        self._channels = [_ChannelEvents() for _ in CHANNELS]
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
            self._channels[channel].append(stamp, value)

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
                channel.append(resume, value)
            if self.first_state_ns is None:
                self.first_state_ns = resume
            self._seq_gap = None

    def _evidence(self, through_ns, *, copy):
        channels = []
        for channel in self._channels:
            times, values, ordered = channel.arrays(through_ns)
            if copy:
                times, values = times.copy(), values.copy()
                times.flags.writeable = values.flags.writeable = False
            channels.append((times, values, ordered))
        gaps = tuple((gap['from_ns'], gap['to_ns']) for gap in self._gaps.values())
        return _GridEvidence(tuple(channels), gaps, self.first_state_ns, self.synced_through_ns)

    def freeze(self, origin_ns, through_tick):
        """Take an immutable view of the evidence for a queued verdict."""
        return self._evidence(origin_ns + through_tick * TICK_NS, copy=True)

    def grid(self, origin_ns, through_tick):
        evidence = self._evidence(origin_ns + through_tick * TICK_NS, copy=False)
        return evidence.grid(origin_ns, through_tick)

    def save(self, directory):
        path = Path(directory)
        np.save(path / 'gamepad_events.npy', np.array(self._events, dtype=EVENT_DTYPE))
        gaps = sorted(self._gaps.values(), key=lambda gap: (gap['from_ns'], gap['reason']))
        (path / 'gamepad_gaps.json').write_text(json.dumps(gaps, indent=2) + '\n', encoding='utf-8')
