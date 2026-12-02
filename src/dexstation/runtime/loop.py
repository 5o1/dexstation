"""Deterministic fixed-rate workstation collection loop."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from fractions import Fraction
from math import ceil


LIVE_INPUT_MAX_DELAY_S = .100


class LatestInput:
    """Live targets are sample-and-hold values, sampled before each native step.

    Receipt stamps remain untouched in the journal. The optional scheduling and
    discard fields let replay reproduce the decisions on the simulation clock.
    Silence holds the last target; it does not manufacture a fresh input.
    """
    def __init__(self, max_delay_s=LIVE_INPUT_MAX_DELAY_S, *, required_channels=()):
        self.max_delay_s = max_delay_s
        self.dropped = 0
        self.stale_drops = 0
        self.required_channels = set(required_channels)
        self.receipt_ns = {}
        self.invalid_channels = set()
        self.tick_breaks = set()
        self.applied_received_ns = {}
        self.selected = {}
        self.applied_sequences = {}
        self.max_applied_delay_s = 0.

    def select(self, events, now_ns, sim_time_s, *, measure=False):
        latest = {}
        for event in events:
            if event.get('converted_command') is not None and not event.get('error'):
                latest[event['channel']] = event
        selected = []
        journal = []
        for original in events:
            event = dict(original, scheduled_sim_time_s=sim_time_s)
            if original.get('converted_command') is not None and not original.get('error'):
                age = max(0., (now_ns-original['received_monotonic_ns'])/1e9)
                superseded = latest[original['channel']] is not original
                stale = age > self.max_delay_s
                discard = superseded or stale
                event['realtime_discarded'] = discard
                if not superseded:
                    self.receipt_ns[event['channel']] = original['received_monotonic_ns']
                    self.invalid_channels.discard(event['channel'])
                    if stale and measure:
                        self.stale_drops += 1
                if discard:
                    self.dropped += 1
                else:
                    selected.append(event)
                    self.selected[event['channel']] = (event['sequence'],original['received_monotonic_ns'])
            elif event['channel'] in self.required_channels or event['channel'] in self.receipt_ns:
                self.invalid_channels.add(event['channel'])
            journal.append(event)
        if measure:
            for channel in self.required_channels | self.receipt_ns.keys():
                receipt_ns = self.receipt_ns.get(channel)
                if channel in self.invalid_channels or receipt_ns is None:
                    self.tick_breaks.add(('live_input_missing', channel))
                elif (now_ns - receipt_ns) / 1e9 > self.max_delay_s:
                    self.tick_breaks.add(('live_input_stale', channel))
        return selected, journal

    def mark_applied(self, sequences, now_ns):
        for channel,(sequence,received_ns) in self.selected.items():
            if sequences.get(channel)==sequence and self.applied_sequences.get(channel)!=sequence:
                self.applied_sequences[channel]=sequence
                self.applied_received_ns[channel]=received_ns
                self.max_applied_delay_s=max(self.max_applied_delay_s,max(0.,(now_ns-received_ns)/1e9))

    def status(self, now_ns):
        ages = {k: max(0., (now_ns-v)/1e9) for k,v in self.applied_received_ns.items()}
        fresh = [age for age in ages.values() if age <= self.max_delay_s]
        return dict(input_delay_s=max(fresh) if fresh else None, input_age_s=ages,
                    stale_channels=[k for k,v in ages.items() if v > self.max_delay_s],
                    dropped_inputs=self.dropped, stale_input_drops=self.stale_drops,
                    input_delay_limit_s=self.max_delay_s,
                    max_applied_input_delay_s=self.max_applied_delay_s)


class RealtimeFactor:
    """Trailing one-second wall-clock window, including pacing and Python work."""
    def __init__(self, wall_s, sim_s):
        self.samples = deque([(wall_s, sim_s)])
        self.value = None

    def update(self, wall_s, sim_s):
        self.samples.append((wall_s, sim_s))
        while len(self.samples) > 2 and self.samples[1][0] <= wall_s-1.:
            self.samples.popleft()
        wall0, sim0 = self.samples[0]
        self.value = (sim_s-sim0)/(wall_s-wall0) if wall_s > wall0 else None
        return self.value


class RealtimeSchedule:
    """One control period per wall-time slot, with no debt after an overrun."""

    def __init__(self, origin_ns, sim_origin_s, rate_hz):
        self.origin_ns = origin_ns
        self.sim_origin_s = sim_origin_s
        self.period = 1 / Fraction(rate_hz).limit_denominator(10**9)
        self.period_ns = ceil(self.period * 10**9)

    def deadline(self, anchor_ns):
        return anchor_ns + self.period_ns

    def sample(self, tick, started_ns, finished_ns, paced_ns, previous_sim_s, sim_s, command_age_s,
               *, wall_start_ns=None):
        wall_start_ns = started_ns if wall_start_ns is None else wall_start_ns
        return dict(tick=tick, start_sim_time_s=previous_sim_s, end_sim_time_s=sim_s,
            wall_duration_s=(paced_ns - wall_start_ns)/1e9, sim_duration_s=sim_s - previous_sim_s,
            command_age_s=command_age_s, tick_compute_s=(finished_ns - started_ns)/1e9)


class RealtimeSource:
    """Own a computed source on one worker and allow one observation in flight."""

    def __init__(self, source):
        self.source = source
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='realtime-input')
        self.future = None
        self.status = {}

    def _compute(self, observation, sim_time_s):
        if hasattr(self.source, 'observe'):
            self.source.observe(observation)
        self.source.poll(sim_time_s)
        if hasattr(self.source, 'status_fields'):
            self.status = self.source.status_fields()

    def ready(self):
        return self.future is None or self.future.done()

    def check(self):
        if self.future is not None and self.future.done():
            self.wait()

    def wait(self):
        if self.future is not None:
            future, self.future = self.future, None
            future.result()

    def submit(self, observation, sim_time_s):
        self.check()
        self.future = self.executor.submit(self._compute, observation, sim_time_s)

    def close(self):
        self.executor.shutdown(wait=True)
        self.wait()
