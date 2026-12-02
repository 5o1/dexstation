"""Coordinate live camera exposures on the station's monotonic clock."""
import fcntl
import math
from struct import Struct
from typing import NamedTuple

MAIN_TIMING = Struct('<QQQQ')  # start, GPU ready (zero while busy), next due, GPU estimate
MARGIN_NS = 750_000


class MainSlot(NamedTuple):
    start: int
    ready: int
    due: int
    busy: int


def completed_slot(timing, now):
    if timing is not None:
        start, ready, due, busy = MAIN_TIMING.unpack(timing[1])
        if due and 0 < ready <= now:
            return MainSlot(start, ready, due, busy)
    return None


def time_left(slot, now, period):
    """Bound spare GPU time by the live deadline as well as the slot budget."""
    return max(0, min(period - slot.busy, slot.due - now)) if slot else 0


class FrameTurn:
    """Serialize live GPU capture while a positive auxiliary minimum is enabled."""
    def __init__(self, run, enabled):
        self.file = (run/'frame-turn.lock').open('a+b') if enabled else None

    def acquire(self, *, wait=True):
        if self.file is not None:
            flags = fcntl.LOCK_EX | (0 if wait else fcntl.LOCK_NB)
            try:
                fcntl.flock(self.file, flags)
            except BlockingIOError:
                return False
        return True

    def release(self):
        if self.file is not None:
            fcntl.flock(self.file, fcntl.LOCK_UN)

    def close(self):
        if self.file is not None:
            self.file.close()


class AuxiliaryBudget:
    def __init__(self, rates, minimum_fps=0):
        self.periods = {name: math.ceil(1_000_000_000 / fps) for name, fps in rates.items()}
        self.minimum_periods = {name: math.ceil(1_000_000_000 / min(fps, minimum_fps))
                                for name, fps in rates.items()} if minimum_fps else {}
        self.minimum_due = {}
        self.last_start = {}
        self.cost = {}

    def fits(self, key, remaining):
        return key in self.cost and self.cost[key] + MARGIN_NS <= remaining

    def seed(self, key, wait, main_period):
        # The first device wait can include lazy allocations. Give that sample
        # at most a quarter slot until a regular exposure can refine it.
        self.cost[key] = min(wait, main_period // 4)

    def due(self, name, now, *, interval=0):
        start = self.last_start.get(name)
        return start is None or now - start >= max(self.periods[name], interval)

    def needs_minimum(self, name, now):
        return name in self.minimum_periods and now >= self.minimum_due.get(name, 0)

    def captured(self, name, start):
        self.last_start[name] = start
        if name in self.minimum_periods:
            period = self.minimum_periods[name]
            deadline = min(start, self.minimum_due.get(name, start)) + period
            self.minimum_due[name] = deadline if deadline > start else start + period

    def observed(self, key, start, sample):
        self.captured(key[0], start)
        self.cost[key] = round(.75 * self.cost.get(key, sample) + .25 * sample)
