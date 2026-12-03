"""Cue allocation, timing and queue policy shared by the runtime and offline plan."""

from dataclasses import dataclass, field, replace
import math

from ..autopilot_tasks import Step
from . import constants as c
from .library import FINGERS, STICKS, TRIGGERS, cue_state
from .primitives import NO_FEASIBLE_RAMP

EXPIRED = "expired: window closed before the first step"


def cue_order(cue):
    return cue.t_c, cue.id


def close_time(cue):
    return cue.t_c + cue.T_w


def ramp_duration(control):
    if control in STICKS:
        return c.TILT_RAMP_S
    return c.TRIGGER_RAMP_S if control in TRIGGERS else c.RAMP_S


def step_ramps(step, following):
    """Use the full final return, and fit intermediate ramps in the available gap."""
    ramp = step_ramp(step)
    gap = math.inf if following is None else following.start - step.end
    return min(ramp, step.end - step.start), min(ramp, gap)


@dataclass(frozen=True)
class ScheduledStep(Step):
    ramp_s: float | None = None
    closure_delay_s: float = 0.


def step_ramp(step):
    override = getattr(step, "ramp_s", None)
    return ramp_duration(step.control) if override is None else override


@dataclass(frozen=True)
class Timing:
    materialized: float
    steps: tuple
    finger_free: dict

    @property
    def first_start(self):
        return self.steps[0].start if self.steps else None

    @property
    def predicted_closure(self):
        if not self.steps:
            return None
        step = self.steps[0]
        if step.ramp_s is not None and (
                step.start + max(step.ramp_s, step.closure_delay_s) > step.end + 1e-12):
            # The per-entry trace certifies an isolated held press. It
            # cannot certify a first-pulse edge after ramp-down has begun
            # or when the scheduled pulse clips the certified ramp.
            return None
        return step.start + step.closure_delay_s

    @property
    def release(self):
        return self.steps[-1].end if self.steps else None

    @property
    def finish(self):
        return max(self.finger_free.values(), default=self.materialized)


def translate(cue, side, entries, ready, serial, primitives=None):
    close = close_time(cue)
    sticks = cue.control in STICKS
    first = max(cue.t_c, ready + c.TRANSIT_S + (c.LAND_S if sticks else 0.))
    if first >= close:
        return Timing(close, (), {})
    if cue.kind == "press_n":
        period = (close - first) / cue.n
        duration = period * c.PRESS_PERIOD_FRACTION
        if cue.n == 1:
            duration = max(duration, c.MIN_SINGLE_PRESS_S)
        pairs = [(first + index * period, first + index * period + duration) for index in range(cue.n)]
    else:
        pairs = [(first, close + cue.t)]
    action = "tilt" if sticks else "press" if cue.kind == "press_n" else "hold"
    direction = (math.cos(cue.target_theta_rad), math.sin(cue.target_theta_rad)) if sticks else None
    amount = cue.target_r if sticks else 1.
    steps = []
    for index, (start, end) in enumerate(pairs):
        entry = entries[index % len(entries)]
        primitive = primitives.get(entry) if primitives is not None else None
        steps.append(ScheduledStep(serial, index, cue.control, side, entry.finger,
                                   action, start, end, direction, amount,
                                   primitive.ramp_s if primitive else None,
                                   (primitive.closure_delay_s or 0.) if primitive else 0.))
    # Each finger's final step has the full outbound ramp, even if another finger presses next.
    free = {step.finger: step.end + step_ramps(step, None)[1] + (c.RAMP_S if sticks else 0.) + c.TRANSIT_S
            for step in steps}
    return Timing(ready, tuple(steps), free)


@dataclass
class Job:
    cue: object
    delivered: float
    serial: int
    side: str | None = None
    posture: str | None = None
    entries: tuple = ()
    decision: str = "assigned"
    reason: str | None = None
    reverse: bool = False
    planned_move: bool = False
    planned_ready: float | None = None
    predicted: Timing | None = None
    timing: Timing | None = None
    move_start: float | None = None
    arm_ready: float | None = None
    first_contact: float | None = None
    release: float | None = None
    final: bool = False
    primitives: dict | None = None


@dataclass(frozen=True)
class Projection:
    posture: str
    move_end: float
    arm_ready: float
    finish: float
    arm_move: bool
    finger_free: dict = field(default_factory=dict)


def project_cue(job, side_library, projection, now, settle_s):
    """Project one queue entry from the previous posture and resource release times."""
    if job.posture == projection.posture:
        ready = projection.arm_ready
        free = projection.finger_free
        move_end = projection.move_end
        arm_move = projection.arm_move
    else:
        start = max(now, projection.move_end, projection.finish)
        if start >= close_time(job.cue):
            return projection, Timing(close_time(job.cue), (), {})
        ready = start + side_library.travel(projection.posture, job.posture)
        move_end, free = ready - settle_s, {}
        arm_move = True
    materialized = max(now, ready, *(free.get(entry.finger, now) for entry in job.entries))
    timing = job.timing if job.timing is not None else translate(job.cue, job.side, job.entries,
                                                                 materialized, job.serial, job.primitives)
    return (Projection(job.posture, move_end, ready, max(projection.finish, timing.finish), arm_move,
                       {**free, **timing.finger_free}), timing)


def side_projection(arm, now, *, reverse=False):
    if reverse:
        end = now + arm.travel_elapsed
        return Projection(arm.origin, end, end + arm.settle_s, now, True)
    return Projection(arm.posture, min(now, arm.move_end) if arm.state != "moving" else arm.move_end,
                      arm.predicted_ready(now), now, arm.state != "ready")


def _predict(job, side_library, arm, queue, now, reverse):
    projection = side_projection(arm, now, reverse=reverse)
    active = [item for item in queue if item.timing is not None]
    waiting = [item for item in queue if item.timing is None and cue_order(item.cue) < cue_order(job.cue)]
    earlier = active + waiting
    for item in earlier:
        projection, _ = project_cue(item, side_library, projection, now, arm.settle_s)
    same = projection.posture == job.posture
    ready = projection.arm_ready if same else (
        max(now, projection.move_end, projection.finish) + side_library.travel(projection.posture, job.posture))
    materialized = max(now, ready, *(projection.finger_free.get(e.finger, now) if same else now
                                     for e in job.entries))
    arrival = materialized + c.TRANSIT_S
    move = not same or projection.arm_move
    timing = translate(job.cue, job.side, job.entries, materialized, job.serial, job.primitives)
    return arrival, move, ready, timing


def _entry_order(entry):
    return -entry.margin, FINGERS.index(entry.finger)


def allocate(cue, serial, library, arms, queues, now, control_hz):
    job = Job(cue, now, serial)
    if cue.kind not in ("press_n", "hold_t"):
        return replace(job, decision="rejected", reason=f"unknown cue kind {cue.kind!r}")
    state = cue_state(cue)
    if state is None:
        return replace(job, decision="unreachable", reason=f"{cue.control}: target is outside the A7 stick grid")

    candidates = []
    unavailable = False
    for side, side_library in library.sides.items():
        arm, queue = arms[side], queues[side]
        for posture in side_library.postures.values():
            matching = posture.matches(cue.control, state)
            primitives = None
            if library.primitives is not None:
                primitives = {entry: library.primitives.get(side, posture.id, entry) for entry in matching}
                usable = tuple(entry for entry in matching if primitives[entry].model != NO_FEASIBLE_RAMP)
                unavailable |= len(usable) < len(matching)
                matching = usable
            for entry in matching:
                assigned = replace(job, side=side, posture=posture.id, entries=(entry,), primitives=primitives)
                options = (False, True) if arm.state == "moving" and arm.returning and not queue else (False,)
                arrival, reverse = min((_predict(assigned, side_library, arm, queue, now, r)[0], r)
                                       for r in options)
                candidates.append((arrival, assigned, reverse, matching))
    if not candidates:
        pending = "; ".join(f"side {side} pending" for side in library.pending_sides)
        reason = (f"{cue.control}: no feasible model-derived ramp" if unavailable else
                  pending or f"no reach entry for {cue.control}/{':'.join(map(str, state))}")
        return replace(job, decision="unreachable", reason=reason)

    earliest = min(item[0] for item in candidates)
    tied = (item for item in candidates if item[0] - earliest <= 1. / control_hz)
    _, job, reverse, matching = min(
        tied, key=lambda item: (not queues[item[1].side], -item[1].entries[0].margin,
                                item[1].side, item[1].posture, FINGERS.index(item[1].entries[0].finger)))
    job.reverse = reverse
    best_by_finger = {}
    if cue.kind == "press_n" and cue.n > 1:
        for entry in sorted(matching, key=_entry_order):
            best_by_finger.setdefault(entry.finger, entry)
    if len(best_by_finger) >= 2:
        job.entries = tuple(best_by_finger.values())[:2]
    _, job.planned_move, ready, job.predicted = _predict(job, library.sides[job.side], arms[job.side],
                                                        queues[job.side], now, job.reverse)
    job.planned_ready = ready if job.planned_move else None
    return job


class QueueController:
    """Drive arm and cue state using the same policy with real or predicted arms."""

    def __init__(self, library, arms, control_hz, on_record=None):
        self.library, self.arms, self.control_hz, self.on_record = library, arms, control_hz, on_record
        self.queues = {side: [] for side in arms}
        self.jobs = {}

    def _record(self, job, final):
        job.final = final
        if self.on_record is not None:
            self.on_record(job, final)

    def _expire(self, job):
        job.reason = EXPIRED
        self._record(job, True)

    def tick(self, now, cues):
        for side, arm in self.arms.items():
            arm.advance(now)
            queue = self.queues[side]
            for job in queue[:]:
                if job.timing is None and now >= close_time(job.cue):
                    if job.move_start == arm.move_start and arm.state == "ready":
                        job.arm_ready = arm.ready_at
                    self._expire(job)
                elif job.timing is not None and now >= job.timing.finish:
                    self._record(job, True)
                else:
                    continue
                queue.remove(job)
        for cue in cues:
            if cue.id in self.jobs:
                continue
            job = allocate(cue, len(self.jobs), self.library, self.arms, self.queues, now, self.control_hz)
            self.jobs[cue.id] = job
            self._record(job, False)
            if job.decision != "assigned":
                self._record(job, True)
                continue
            if now >= close_time(job.cue):
                self._expire(job)
                continue
            if job.reverse:
                self.arms[job.side].reverse(now)
            queue = self.queues[job.side]
            arm = self.arms[job.side]
            if arm.posture == job.posture and arm.state != "ready":
                job.move_start = arm.move_start
            queue.append(job)
            queue.sort(key=lambda item: cue_order(item.cue))
        for side, arm in self.arms.items():
            self._drive(side, arm, now)

    def _drive(self, side, arm, now):
        queue = self.queues[side]
        if arm.state == "moving":
            return
        active = [job for job in queue if job.timing is not None]
        waiting = [job for job in queue if job.timing is None]
        if arm.state == "ready":
            busy = {finger for job in active for finger, end in job.timing.finger_free.items() if now < end}
            for job in waiting:
                if job.posture != arm.posture or any(entry.finger in busy for entry in job.entries):
                    break
                if job.move_start == arm.move_start or arm.ready_at > job.delivered:
                    job.move_start, job.arm_ready = arm.move_start, arm.ready_at
                timing = translate(job.cue, side, job.entries, now, job.serial, job.primitives)
                if not timing.steps:
                    self._expire(job)
                    queue.remove(job)
                    continue
                job.timing = timing
                active.append(job)
                busy.update(timing.finger_free)
        if active:
            return
        if queue and queue[0].posture != arm.posture:
            arm.switch(queue[0].posture, now)
            queue[0].move_start = now
        neutral = self.library.sides[side].neutral
        if not queue and arm.posture != neutral:
            arm.switch(neutral, now, returning=True)

    def finish(self):
        for job in self.jobs.values():
            if not job.final:
                self._record(job, True)


class PredictedArm:
    """Advance along the declared path duration, with ideal settle and no physics."""

    def __init__(self, side_library, settle_s, home_duration):
        self.side_library, self.settle_s = side_library, settle_s
        self._start("home", side_library.neutral, 0., home_duration, False)
        self.now = 0.

    def _start(self, origin, destination, now, duration, returning):
        self.origin, self.posture, self.move_start = origin, destination, now
        self.move_end, self.ready_at = now + duration, now + duration + self.settle_s
        self.returning, self.state = returning, "moving"

    def predicted_ready(self, now):
        return self.ready_at

    @property
    def travel_elapsed(self):
        return min(self.move_end, self.now) - self.move_start

    def advance(self, now):
        self.now = now
        if now >= self.ready_at:
            self.state = "ready"
        elif now >= self.move_end:
            self.state = "settle"

    def switch(self, destination, now, *, returning=False):
        duration = self.side_library.travel(self.posture, destination) - self.settle_s
        self._start(self.posture, destination, now, duration, returning)

    def reverse(self, now):
        self._start(self.posture, self.origin, now, self.travel_elapsed, False)


def offline_plan(library, control_hz, polls, home_durations):
    arms = {side: PredictedArm(record, library.settle_s, home_durations[side])
            for side, record in library.sides.items()}
    controller = QueueController(library, arms, control_hz)
    for now, cues in polls:
        controller.tick(now, cues)
    return list(controller.jobs.values())
