"""Causal, cumulative task revelation on the caller's task clock.

The controller must receive only ``visible`` output, never this evaluator object.
IDs must be opaque caller-assigned cue IDs, not schedule hashes or seed values.
"""
from dataclasses import dataclass
from math import isfinite
from typing import Sequence


@dataclass(frozen=True)
class Event:
    id: str
    group: str
    control: str
    action: str
    start_s: float
    end_s: float
    direction: str | None = None
    amount: float | None = None


@dataclass(frozen=True)
class Condition:
    kind: str
    lead_s: float | None = None
    window_s: float | None = None

    def __post_init__(self):
        if self.kind == 'no_preview':
            if self.window_s is not None or self.lead_s is None:
                raise ValueError('no_preview requires explicit lead_s and no window_s')
            value, positive = self.lead_s, False
        elif self.kind == 'preview':
            if self.lead_s is not None:
                raise ValueError('preview cannot have lead_s')
            if self.window_s is None:
                # Named versioned O7 default, loaded lazily to keep the fixed API.
                from .profiles import load_profile
                object.__setattr__(self, 'window_s', load_profile()['O7']['value']['preview_window_s'])
            value, positive = self.window_s, True
        else:
            raise ValueError('unknown revelation condition')
        if not isfinite(value) or value < 0 or (positive and value == 0):
            raise ValueError('invalid revelation duration')


class Revelation:
    def __init__(self, events: Sequence[Event], condition: Condition):
        self._events = tuple(sorted(events, key=lambda e: (e.start_s, e.id)))
        self._condition = condition
        from .inventory import CONTROLS, DIRECTIONS
        seen, groups = set(), {}
        for event in self._events:
            if event.id in seen:
                raise ValueError('duplicate event ID')
            seen.add(event.id)
            if not event.id or not event.group or event.control not in CONTROLS or event.action not in ('press','hold','tilt','pull','click'):
                raise ValueError('invalid cue identity, control, or action')
            if event.control in ('ls','rs') and event.direction not in DIRECTIONS:
                raise ValueError('stick cue requires a canonical sector name')
            if not (isfinite(event.start_s) and isfinite(event.end_s)
                    and 0 <= event.start_s < event.end_s):
                raise ValueError('invalid event interval')
            groups.setdefault(event.group, []).append(event)
        if any(len({e.start_s for e in group}) != 1 for group in groups.values()):
            raise ValueError('a revelation group must have one scheduled onset')

    def visible(self, now_s: float) -> tuple[Event, ...]:
        """Return all instructions revealed by this time, including prior groups.

        This is a pure clock query: calls may be skipped or replayed without
        changing information. Preview uses a strict right boundary. Completion
        never erases a revealed instruction. The adapter may discard completed
        cues after recording delivery; it must not expose the hidden schedule.
        """
        if not isfinite(now_s):
            raise ValueError('now_s must be finite')
        c = self._condition
        if c.kind == 'no_preview':
            return tuple(e for e in self._events if e.start_s - c.lead_s <= now_s)
        return tuple(e for e in self._events if e.start_s < now_s + c.window_s)
