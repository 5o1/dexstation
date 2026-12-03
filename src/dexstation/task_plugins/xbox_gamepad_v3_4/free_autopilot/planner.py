"""Cue allocation, timing and queue policy shared by the runtime and offline plan."""

from dataclasses import dataclass, field, replace
from itertools import combinations
import math

from ..autopilot_tasks import Step
from ..benchmark.qte.trials import PHYSICS_HZ, read_period, seconds
from . import constants as c
from .library import FINGERS, STICKS, TRIGGERS, cue_state
from .motion import RESTING_STATES, poll_at_or_after, startup_finger_duration
from .primitives import entry_key, press_duration, release_duration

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
    opening_delay_s: float = 0.


def step_ramp(step):
    override = getattr(step, "ramp_s", None)
    return ramp_duration(step.control) if override is None else override


@dataclass(frozen=True)
class Timing:
    materialized: float
    steps: tuple
    finger_free: dict
    outcome: "Outcome | None" = None

    @property
    def first_start(self):
        return self.steps[0].start if self.steps else None

    @property
    def predicted_closure(self):
        if self.outcome is not None:
            return self.outcome.onsets[0] if self.outcome.onsets else None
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


@dataclass(frozen=True)
class Outcome:
    onsets: tuple
    missing_edges: int
    lateness_s: float | None
    press_on_s: tuple
    press_off_s: tuple

    @property
    def satisfied(self):
        return self.missing_edges == 0

    @property
    def shortfall(self):
        return dict(missing_edges=self.missing_edges, lateness_s=self.lateness_s)

    def record(self):
        return dict(predicted_onset_s=self.onsets[0] if self.onsets else None,
                    predicted_satisfied=self.satisfied,
                    predicted_shortfall=self.shortfall,
                    press_on_s=list(self.press_on_s), press_off_s=list(self.press_off_s),
                    predicted_infeasible_cadence=not self.satisfied and bool(self.onsets),
                    predicted_infeasible_late=not self.satisfied and not self.onsets)

    def rank(self):
        if self.satisfied:
            return (0, self.onsets[0])
        return (1, self.missing_edges, math.inf if self.lateness_s is None else self.lateness_s)


def modeled_timing(cue, side, entries, ready, serial, primitives):
    """Plan a shared electrical timeline and one recovery clock per finger."""
    hz = PHYSICS_HZ
    first = max(math.ceil(seconds(cue.t_c) * hz), math.ceil((ready + c.TRANSIT_S) * hz - 1e-9))
    close = math.floor((seconds(cue.t_c) + seconds(cue.T_w)) * hz)
    reads = math.ceil(read_period(cue.T_s) * hz)
    hold = cue.kind == "hold_t"
    high = math.ceil(seconds(cue.t) * hz) + reads if hold else reads
    count = 1 if hold else cue.n
    steps, onsets, opens, free = [], [], [], {}
    previous = {}
    late = None
    for index in range(count):
        options = []
        for order, entry in enumerate(entries):
            primitive = primitives[entry]
            ramp = round(primitive.ramp_s * hz)
            train = primitive.trains.get(reads)
            start = first
            closing = round(primitive.closure_delay_s * hz)
            opening = math.ceil(primitive.fall_delay_s * hz - 1e-9)
            if not hold and train is not None and train.first_opening_delay_s is not None:
                opening = round(train.first_opening_delay_s * hz)
            if entry in previous:
                if train is None:
                    continue
                prior_start, prior_end, prior_opening = previous[entry]
                start = max(prior_start + math.ceil(train.cycle_min_s * hz - 1e-9),
                            prior_end + release_duration(ramp, prior_opening, reads))
                closing = round(train.closure_delay_s * hz)
                opening = round(train.opening_delay_s * hz)
            if steps:
                # A new approach starts after the shared switch has opened
                # and keeps a full low interval before its predicted rise.
                start = max(start, opens[-1], opens[-1] + reads - closing)
            if entry in previous:
                start = prior_start - (-(start - prior_start) // train.phase_ticks) * train.phase_ticks
            options.append((start + closing, order, start, opening, ramp, entry))
        if not options:
            break
        onset, _, start, opening, ramp, entry = min(options)
        if onset > close:
            late = (onset - close) / hz
            break
        end = start + press_duration(ramp, onset - start, high)
        steps.append(ScheduledStep(serial, index, cue.control, side, entry.finger, "hold" if hold else "press",
                                   start / hz, end / hz, ramp_s=ramp / hz,
                                   closure_delay_s=(onset - start) / hz, opening_delay_s=opening / hz))
        onsets.append(onset)
        opens.append(end + opening)
        previous[entry] = (start, end, opening)
        free[entry.finger] = (end + release_duration(ramp, opening, reads)) / hz + c.TRANSIT_S
    # Electrical intervals, including the terminal low budget.
    on = tuple((end - onset) / hz for onset, end in zip(onsets, opens))
    off = tuple((onset - end) / hz for onset, end in zip(onsets[1:], opens))
    if steps:
        off += (reads / hz,)
    return Timing(ready, tuple(steps), free, Outcome(tuple(tick / hz for tick in onsets),
                  count - len(steps), 0. if len(steps) == count else late, on, off))


def translate(cue, side, entries, ready, serial, primitives=None):
    if primitives and primitives[entries[0]].trains is not None:
        return modeled_timing(cue, side, entries, ready, serial, primitives)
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
    steps = []
    for index, (start, end) in enumerate(pairs):
        entry = entries[index % len(entries)]
        primitive = primitives.get(entry) if primitives is not None else None
        theta = math.radians(entry.state[1]) if sticks else None
        direction = (math.cos(theta), math.sin(theta)) if sticks else None
        amount = entry.state[2] if sticks else 1.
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
    arm_deflected: bool = False
    arm_deflection_deg: tuple | None = None
    first_contact: float | None = None
    release: float | None = None
    final: bool = False
    primitives: dict | None = None
    runner_up: dict | None = None
    model_plan: bool = False
    minimum_predicted_fingers: int | None = None
    release_state: object = None


@dataclass(frozen=True)
class Projection:
    posture: str
    move_end: float
    arm_ready: float
    finish: float
    arm_move: bool
    finger_free: dict = field(default_factory=dict)


def project_cue(job, side_library, projection, now):
    """Project one queue entry from the previous posture and resource release times."""
    if job.posture == projection.posture:
        ready = projection.arm_ready
        free = projection.finger_free
        move_end = projection.move_end
        arm_move = projection.arm_move
    else:
        start = max(now, projection.move_end, projection.finish)
        cost = side_library.travel(projection.posture, job.posture)
        if cost is None or start >= close_time(job.cue):
            return projection, Timing(close_time(job.cue), (), {})
        ready = start + cost
        move_end, free = start + side_library.stream_duration(projection.posture, job.posture), {}
        arm_move = True
    materialized = max(now, ready, *(free.get(entry.finger, now) for entry in job.entries))
    timing = job.timing if job.timing is not None else translate(job.cue, job.side, job.entries,
                                                                 materialized, job.serial, job.primitives)
    return (Projection(job.posture, move_end, ready, max(projection.finish, timing.finish), arm_move,
                       {**free, **timing.finger_free}), timing)


def side_projection(arm, now, *, reverse=False):
    if reverse:
        cost = arm.side_library.travel(arm.posture, arm.origin)
        if cost is None:
            return None
        end = now + arm.travel_elapsed
        return Projection(arm.origin, end, now + cost, now, True)
    return Projection(arm.posture, arm.move_end, arm.predicted_ready(now), now, arm.state not in RESTING_STATES)


def _predict(job, side_library, arm, queue, now, reverse):
    projection = side_projection(arm, now, reverse=reverse)
    if projection is None:
        return None
    active = [item for item in queue if item.timing is not None]
    waiting = [item for item in queue if item.timing is None and cue_order(item.cue) < cue_order(job.cue)]
    earlier = active + waiting
    for item in earlier:
        projection, _ = project_cue(item, side_library, projection, now)
    same = projection.posture == job.posture
    ready = projection.arm_ready
    if not same:
        cost = side_library.travel(projection.posture, job.posture)
        if cost is None:
            return None
        ready = max(now, projection.move_end, projection.finish) + cost
    materialized = max(now, ready, *(projection.finger_free.get(e.finger, now) if same else now
                                     for e in job.entries))
    arrival = materialized + c.TRANSIT_S
    move = not same or projection.arm_move
    timing = translate(job.cue, job.side, job.entries, materialized, job.serial, job.primitives)
    return arrival, move, ready, timing


def _entry_order(entry):
    return -entry.margin, FINGERS.index(entry.finger)


def _modeled_candidates(job, matching, side_library, arm, queue, now, options):
    """Retain the smallest satisfying sets, or all usable fingers as fallback."""
    fingers = len({entry.finger for entry in matching})
    limit = min(fingers, job.cue.n) if job.cue.kind == "press_n" else 1
    matching = sorted(matching, key=_entry_order)
    for count in range(1, fingers + 1):
        if count > limit and count != fingers:
            continue
        if job.cue.kind == "hold_t" and count > 1:
            break
        candidates = []
        for entries in combinations(matching, count):
            if len({entry.finger for entry in entries}) != count:
                continue
            candidate = replace(job, entries=entries)
            ranked = []
            for reverse in options:
                prediction = _predict(candidate, side_library, arm, queue, now, reverse)
                if prediction is None:
                    continue
                _, move, ready, timing = prediction
                ranked.append(replace(candidate, predicted=timing, reverse=reverse, planned_move=move,
                                      planned_ready=ready if move else None))
            if ranked:
                candidates.append(min(ranked, key=lambda item: item.predicted.outcome.rank()))
        passing = [item for item in candidates if item.predicted.outcome.satisfied]
        if passing:
            return passing
    return candidates


def _model_rank(job, queues):
    return (*job.predicted.outcome.rank(), not queues[job.side],
            tuple(_entry_order(entry) for entry in job.entries), job.side, job.posture)


def allocate(cue, serial, library, arms, queues, now, control_hz, *, stick_neutral=None):
    job = Job(cue, now, serial, model_plan=getattr(library.primitives, "timed", False))
    if cue.kind not in ("press_n", "hold_t"):
        return replace(job, decision="rejected", reason=f"unknown cue kind {cue.kind!r}")
    state = cue_state(cue)
    if state is None:
        return replace(job, decision="unreachable", reason=f"{cue.control}: tilt target is missing")

    candidates, model_candidates = [], []
    excluded, unavailable = [], set()
    neutral = 0. if stick_neutral is None else stick_neutral.get(cue.control, 0.)
    for side, side_library in library.sides.items():
        arm, queue = arms[side], queues[side]
        for posture in side_library.postures.values():
            matching = posture.matches_cue(cue, state, neutral)
            if matching and arm.state == "unavailable":
                unavailable.add(f"{side}/home->{side_library.neutral}: no timing certificate")
                continue
            primitives = None
            if library.primitives is not None:
                primitives = {entry: library.primitives.get(side, posture.id, entry) for entry in matching}
                usable = []
                for entry, primitive in primitives.items():
                    if (reason := primitive.exclusion_reason) is None:
                        usable.append(entry)
                    else:
                        excluded.append(f"{entry_key(side, posture.id, entry)}: {reason}")
                matching = tuple(usable)
            options = (False, True) if arm.state == "moving" and arm.returning and not queue else (False,)
            if matching and primitives and primitives[matching[0]].trains is not None:
                seed = replace(job, side=side, posture=posture.id, primitives=primitives)
                modeled = _modeled_candidates(seed, matching, side_library, arm, queue, now, options)
                if not modeled:
                    unavailable.add(f"{side}/{posture.id}: no timing certificate for the projected transition")
                model_candidates.extend(modeled)
                continue
            for entry in matching:
                assigned = replace(job, side=side, posture=posture.id, entries=(entry,), primitives=primitives)
                predictions = [(result[0], reverse) for reverse in options
                               if (result := _predict(assigned, side_library, arm, queue, now, reverse)) is not None]
                if predictions:
                    arrival, reverse = min(predictions)
                    candidates.append((arrival, assigned, reverse, matching))
                else:
                    unavailable.add(f"{side}/{posture.id}: no timing certificate for the projected transition")
    if model_candidates:
        ordered = sorted(model_candidates, key=lambda item: _model_rank(item, queues))
        winner = ordered[0]
        winner.minimum_predicted_fingers = min((len(item.entries) for item in ordered
                                                if item.predicted.outcome.satisfied), default=None)
        runner = next((item for item in ordered[1:] if
                       (item.side, item.posture, tuple(e.finger for e in item.entries)) !=
                       (winner.side, winner.posture, tuple(e.finger for e in winner.entries))), None)
        if runner is not None:
            result = runner.predicted.outcome.record()
            winner.runner_up = dict(side=runner.side, posture=runner.posture,
                                    fingers=[entry.finger for entry in runner.entries],
                                    **{key: result[key] for key in ("predicted_satisfied", "predicted_onset_s",
                                                                   "predicted_shortfall")})
        return winner
    if not candidates:
        # Name every cause, side by side: a pending side, a side without an entry, and excluded entries.
        label = f"{cue.control}/{':'.join(map(str, state))}"
        causes = []
        for side in sorted(set(library.sides) | set(library.pending_sides)):
            if side in library.pending_sides:
                causes.append(f"side {side} pending")
            elif not any(posture.matches_cue(cue, state, neutral)
                         for posture in library.sides[side].postures.values()):
                causes.append(f"side {side}: no entry for {label}")
        if excluded:
            causes.append(f"excluded reach entries ({', '.join(excluded)})")
        causes.extend(sorted(unavailable))
        return replace(job, decision="unreachable", reason="; ".join(causes) or f"no reach entry for {label}")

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

    def __init__(self, library, arms, control_hz, on_record=None, *, feedback=None, stick_neutral=None):
        table_hz = getattr(library.primitives, "control_hz", None)
        if getattr(library.primitives, "timed", False) and table_hz is not None and table_hz != control_hz:
            raise ValueError("primitive table poll rate differs from the QTE control rate")
        for side, record in library.sides.items():
            for (origin, destination), path in record.paths.items():
                if path.switch_model is not None and path.switch_model["command_hz"] != control_hz:
                    raise ValueError(f"{side}/{origin}->{destination}: switch_model.command_hz differs from control_hz")
        self.library, self.arms, self.control_hz, self.on_record = library, arms, control_hz, on_record
        self.stick_neutral = stick_neutral
        self.queues = {side: [] for side in arms}
        self.jobs = {}
        self.update_timing = getattr(feedback, "update_timing", None)

    def _record(self, job, final):
        job.final = final
        if self.on_record is not None:
            self.on_record(job, final)

    def _expire(self, job):
        job.reason = EXPIRED
        self._record(job, True)

    def _record_arm_rest(self, job, arm):
        job.arm_deflected = arm.state == "deflected"
        if job.move_start is not None:
            job.arm_ready = arm.ready_at
            job.arm_deflection_deg = getattr(arm, "deflection_deg", None)

    def tick(self, now, cues, *, signals=None):
        for side, arm in self.arms.items():
            arm.advance(now)
            queue = self.queues[side]
            for job in queue[:]:
                if self.update_timing is not None and job.timing is not None and arm.state in RESTING_STATES:
                    self.update_timing(job, now, signals)
                if job.timing is None and now >= close_time(job.cue):
                    if job.move_start == arm.move_start and arm.state in RESTING_STATES:
                        self._record_arm_rest(job, arm)
                    self._expire(job)
                elif job.timing is not None and now >= job.timing.finish:
                    self._record(job, True)
                else:
                    continue
                queue.remove(job)
        for cue in cues:
            if cue.id in self.jobs:
                continue
            job = allocate(cue, len(self.jobs), self.library, self.arms, self.queues, now, self.control_hz,
                           stick_neutral=self.stick_neutral)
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
            if arm.posture == job.posture and arm.state not in RESTING_STATES:
                job.move_start = arm.move_start
            queue.append(job)
            queue.sort(key=lambda item: cue_order(item.cue))
        for side, arm in self.arms.items():
            self._drive(side, arm, now, signals)

    def _drive(self, side, arm, now, signals, *, allow_switch=True):
        queue = self.queues[side]
        if arm.state in ("moving", "unavailable"):
            return
        active = [job for job in queue if job.timing is not None]
        waiting = [job for job in queue if job.timing is None]
        if arm.state in RESTING_STATES:
            busy = {finger for job in active for finger, end in job.timing.finger_free.items() if now < end}
            for job in waiting:
                if job.posture != arm.posture or any(entry.finger in busy for entry in job.entries):
                    break
                if job.move_start == arm.move_start or arm.ready_at > job.delivered:
                    job.move_start = arm.move_start
                self._record_arm_rest(job, arm)
                timing = translate(job.cue, side, job.entries, now, job.serial, job.primitives)
                if not timing.steps:
                    self._expire(job)
                    queue.remove(job)
                    continue
                job.timing = timing
                if self.update_timing is not None:
                    self.update_timing(job, now, signals)
                active.append(job)
                busy.update(job.timing.finger_free)
        if active or now < arm.move_end or not allow_switch:
            return
        side_library = self.library.sides[side]
        if queue and queue[0].posture != arm.posture:
            job = queue[0]
            if side_library.travel(arm.posture, job.posture) is None:
                job.decision = "unreachable"
                job.reason = f"{side}/{arm.posture}->{job.posture}: no timing certificate"
                self._record(job, True)
                queue.pop(0)
                return
            arm.switch(queue[0].posture, now)
            job.move_start = now
            if arm.state in RESTING_STATES:
                self._drive(side, arm, now, signals, allow_switch=False)
            return
        neutral = side_library.neutral
        if not queue and arm.posture != neutral and side_library.travel(arm.posture, neutral) is not None:
            arm.switch(neutral, now, returning=True)

    def finish(self):
        for job in self.jobs.values():
            if not job.final:
                self._record(job, True)


class PredictedArm:
    """Project streaming and readiness on their separately declared clocks."""

    def __init__(self, side_library, settle_s, home_duration):
        self.side_library, self.settle_s = side_library, settle_s
        finger_s = startup_finger_duration(side_library)
        self.staging_fingers = bool(finger_s)
        self.home_ready_cost = side_library.switch_s.get("home", {}).get(
            side_library.neutral, home_duration + settle_s)
        home_path = side_library.paths.get(("home", side_library.neutral))
        home_start = finger_s
        if home_path is not None and home_path.switch_model is not None:
            home_start = poll_at_or_after(finger_s, home_path.switch_model["command_hz"])
        self._start("home", side_library.neutral, home_start, home_duration, False, ready_cost=self.home_ready_cost)
        if self.home_ready_cost is None:
            self.state, self.staging_fingers = "unavailable", False
        self.now = 0.

    def _start(self, origin, destination, now, duration, returning, *, ready_cost=None):
        self.origin, self.posture, self.move_start = origin, destination, now
        cost = duration + self.settle_s if ready_cost is None else ready_cost
        self.move_end, self.ready_at = now + duration, now + cost
        self.returning = returning
        self.state = "ready" if cost == 0. and not self.staging_fingers else "moving"

    def predicted_ready(self, now):
        return None if self.state == "unavailable" else self.ready_at

    @property
    def travel_elapsed(self):
        return 0. if self.staging_fingers else min(self.move_end, self.now) - self.move_start

    def advance(self, now):
        self.now = now
        if self.state == "unavailable":
            return
        if self.staging_fingers:
            if now < self.move_start:
                return
            self.staging_fingers = False
            self._start("home", self.posture, now, self.move_end - self.move_start, False,
                        ready_cost=self.home_ready_cost)
        if now >= self.ready_at:
            self.state = "ready"
        elif now >= self.move_end:
            self.state = "settle"

    def switch(self, destination, now, *, returning=False):
        cost = self.side_library.travel(self.posture, destination)
        if cost is not None:
            duration = self.side_library.stream_duration(self.posture, destination)
            self._start(self.posture, destination, now, duration, returning, ready_cost=cost)

    def reverse(self, now):
        cost = self.side_library.travel(self.posture, self.origin)
        if cost is not None:
            self._start(self.posture, self.origin, now, self.travel_elapsed, False, ready_cost=cost)


def offline_plan(library, control_hz, polls, home_durations, *, stick_neutral=None):
    arms = {side: PredictedArm(record, library.settle_s, home_durations[side])
            for side, record in library.sides.items()}
    controller = QueueController(library, arms, control_hz, stick_neutral=stick_neutral)
    for now, cues in polls:
        controller.tick(now, cues)
    return list(controller.jobs.values())
