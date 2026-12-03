"""Feedback for model-timed button and trigger release, sampled at QTE polls."""

from dataclasses import dataclass, field, replace
import math

from ..benchmark.inventory import INDICES
from ..benchmark.qte.decode import PRESS_POINT
from ..benchmark.qte.trials import PHYSICS_DT, PHYSICS_HZ, read_period, seconds
from .constants import CLOSURE_RESIDUAL_BOUND_S, TRANSIT_S
from .library import STICK_CONTROLS, TRIGGERS
from .planner import Outcome, Timing, step_ramp
from .primitives import release_duration


@dataclass
class ReleaseState:
    planned: Timing
    onsets: list
    completed: list = field(default_factory=list)
    fallback: dict[int, str] = field(default_factory=dict)
    qualified: list = field(default_factory=list)
    started: bool = False
    high_since: float | None = None
    lateness_s: float | None = None

    def record(self):
        return dict(measured_onsets_s=self.onsets,
                    measured_releases_s=[step.end for step in self.completed]
                    + [None] * (len(self.onsets) - len(self.completed)),
                    release_fallback=dict(count=len(self.fallback), press_indices=list(self.fallback),
                                          reasons=list(self.fallback.values())))


def _hard_deadline(no_rise_deadline, first_high, required):
    if first_high is None:
        return no_rise_deadline
    return max(no_rise_deadline, seconds(first_high) + required + seconds(CLOSURE_RESIDUAL_BOUND_S))


def _schedule_step(job, planned, preceding, samples):
    """Apply the modeled switch and finger recovery constraints to the live timeline."""
    start = planned.start
    off_s = samples / PHYSICS_HZ
    if preceding:
        last = preceding[-1]
        opens = last.end + last.opening_delay_s
        start = max(start, opens, opens + off_s - planned.closure_delay_s)
    previous = next((step for step in reversed(preceding) if step.finger == planned.finger), None)
    if previous is not None:
        primitive = next(job.primitives[entry] for entry in job.entries if entry.finger == planned.finger)
        train = primitive.trains[samples]
        earliest = previous.end + release_duration(step_ramp(previous), previous.opening_delay_s, off_s)
        start = max(start, earliest, previous.start + train.cycle_min_s)
        if train.phase_ticks > 1:
            period = train.phase_ticks / PHYSICS_HZ
            start = previous.start + math.ceil((start - previous.start) / period - 1e-9) * period
    start = math.ceil(start * PHYSICS_HZ - 1e-9) / PHYSICS_HZ
    return replace(planned, start=start, end=planned.end + (start - planned.start))


class EventRelease:
    """Change release times while retaining the modeled press order and recovery gaps."""

    def __init__(self, trigger_press_point=PRESS_POINT):
        self.trigger_press_point = trigger_press_point

    def update_timing(self, job, now, signals):
        if job.timing.outcome is None or job.cue.control in STICK_CONTROLS:
            return
        if job.release_state is None:
            job.release_state = ReleaseState(job.timing, [None] * len(job.timing.steps))
        state = job.release_state
        schedule = state.planned
        close = seconds(job.cue.t_c) + seconds(job.cue.T_w)
        period = read_period(job.cue.T_s)
        samples = math.ceil(period * PHYSICS_HZ)
        index = len(state.completed)
        estimate = 0.
        if index < len(schedule.steps):
            step = _schedule_step(job, schedule.steps[index], state.completed, samples)
            onset = seconds(step.start) + seconds(step.closure_delay_s)
            if not state.started and onset - close > seconds(1e-12):
                state.lateness_s = float(onset - close)
            elif now >= step.start:
                required = period + seconds(job.cue.t or 0)
                deadline = onset + required + seconds(CLOSURE_RESIDUAL_BOUND_S)
                if state.started:
                    if self._release(job, state, step, index, now, signals, deadline, required, close):
                        index += 1
                else:
                    # This poll's observation precedes the first press command.
                    state.started = True
                if state.started:
                    expected = _hard_deadline(deadline, state.onsets[index], required)
                    if state.high_since is not None:
                        expected = min(expected, seconds(state.high_since) + required)
                    estimate = max(0., float(expected) - step.end, now + PHYSICS_DT - step.end)
        self._project(job, state, index, estimate, close, samples)

    def _release(self, job, state, step, index, now, signals, deadline, required, close):
        channel, = INDICES[step.control]
        threshold = self.trigger_press_point if step.control in TRIGGERS else PRESS_POINT
        if signals is not None and signals[channel] >= threshold:
            if state.onsets[index] is None:
                state.onsets[index] = now
            if state.high_since is None:
                state.high_since = now
        else:
            state.high_since = None
        qualified = (state.high_since is not None and seconds(now) - seconds(state.high_since) >= required
                     and now - step.start + 1e-12 >= step_ramp(step))
        first_high = state.onsets[index]
        deadline = _hard_deadline(deadline, first_high, required)
        fallback = not qualified and seconds(now) >= deadline
        if not (qualified or fallback):
            return False
        if fallback:
            state.fallback[step.index] = "no_rise" if first_high is None else "not_sustained"
        elif seconds(state.high_since) <= close:
            state.qualified.append(state.high_since)
        elif state.lateness_s is None:
            state.lateness_s = float(seconds(state.high_since) - close)
        state.completed.append(replace(step, end=now))
        state.started = False
        state.high_since = None
        job.release = now
        return True

    def _project(self, job, state, index, estimate, close, samples):
        schedule = state.planned
        steps = list(state.completed)
        for order, planned in enumerate(schedule.steps[index:]):
            step = _schedule_step(job, planned, steps, samples)
            if order == 0 and not state.started and (
                seconds(step.start) + seconds(step.closure_delay_s) - close > seconds(1e-12)
            ):
                if state.lateness_s is None:
                    state.lateness_s = float(seconds(step.start) + seconds(step.closure_delay_s) - close)
                break
            # A pending release reserves time ahead of the current poll. Only
            # actual releases commit a delay to the following presses.
            steps.append(replace(step, end=step.end + estimate) if order == 0 else step)
        off_s = samples / PHYSICS_HZ
        free = {step.finger: step.end + release_duration(step_ramp(step), step.opening_delay_s, off_s) + TRANSIT_S
                for step in steps}
        missing = (job.cue.n or 1) - len(state.qualified)
        outcome = Outcome(tuple(state.qualified), missing, state.lateness_s if missing else 0., (), ())
        job.timing = Timing(schedule.materialized, tuple(steps), free, outcome)
