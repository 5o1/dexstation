"""Coordinate live camera exposures on the station's monotonic clock."""
import math
from struct import Struct

MAIN_TIMING = Struct('<QQQ')  # start, end (zero while busy), next due (zero during recording)
MARGIN_NS = 750_000
INITIAL_EXPOSURE_NS = 6_000_000


def time_left(timing, now):
    """Only a completed main frame can release the rest of its current slot."""
    if timing is None:
        return 0
    _, end, due = MAIN_TIMING.unpack(timing[1])
    return due - now if 0 < end <= now < due else 0


class AuxiliaryBudget:
    def __init__(self, rates):
        self.periods = {name: math.ceil(1_000_000_000 / fps) for name, fps in rates.items()}
        self.last_start = {}
        self.cost = {}

    def fits(self, key, remaining):
        return self.cost.get(key, INITIAL_EXPOSURE_NS) + MARGIN_NS <= remaining

    def due(self, name, now, *, interval=0):
        start = self.last_start.get(name)
        return start is None or now - start >= max(self.periods[name], interval)

    def observed(self, key, start, end):
        self.last_start[key[0]] = start
        sample = end - start
        self.cost[key] = round(.75 * self.cost.get(key, sample) + .25 * sample)
