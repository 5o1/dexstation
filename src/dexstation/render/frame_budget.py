"""Coordinate live camera exposures on the station's monotonic clock."""
import fcntl
import math
from struct import Struct

MAIN_TIMING = Struct('<QQQ')  # start, end (zero while busy), next due (zero during recording)
MARGIN_NS = 750_000
INITIAL_EXPOSURE_NS = 6_000_000


def completed_slot(timing, now):
    if timing is not None:
        start, end, due = MAIN_TIMING.unpack(timing[1])
        if due and 0 < end <= now:
            return start, due
    return None


def time_left(timing, now):
    """Only a completed main frame can release the rest of its current slot."""
    slot = completed_slot(timing, now)
    return max(0, slot[1] - now) if slot else 0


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
        return self.cost.get(key, INITIAL_EXPOSURE_NS) + MARGIN_NS <= remaining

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

    def observed(self, key, start, end):
        self.captured(key[0], start)
        sample = end - start
        self.cost[key] = round(.75 * self.cost.get(key, sample) + .25 * sample)
