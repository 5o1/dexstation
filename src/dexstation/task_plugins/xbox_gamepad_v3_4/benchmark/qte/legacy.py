"""Translate delivered QTE cues into the unchanged legacy IK autopilot's steps."""

from math import cos, sin

from dexstation.contracts.versions import QTE_LEGACY_VERSION

from ...autopilot_plan import ASSIGNMENT, CONTROL_SIDE
from ...autopilot_source import IkAutopilotSource
from ...autopilot_tasks import SCHEMA, STICKS, TRIGGERS, Step, validate
from ..runner.legacy_controller import ExternalTimeline, LegacyController


def _translate(cue, index):
    hand = CONTROL_SIDE[cue.control]
    finger = ASSIGNMENT[hand][cue.control]
    if cue.kind == "press_n":
        period = cue.T_w / cue.n
        duration = period / 2 if cue.n > 1 else max(period / 2, 0.2)
        starts = (cue.t_c + k * period for k in range(cue.n))
        return [
            Step(0, index + k, cue.control, hand, finger, "press", start, start + duration)
            for k, start in enumerate(starts)
        ]
    end = cue.t_c + cue.T_w + cue.t
    if cue.control in STICKS:
        direction = (cos(cue.target_theta_rad), sin(cue.target_theta_rad))
        return [Step(0, index, cue.control, hand, finger, "tilt", cue.t_c, end,
                     direction, cue.target_r)]
    return [Step(0, index, cue.control, hand, finger, "hold", cue.t_c, end)]


def _catalog_step(step):
    record = dict(control=step.control, hand=step.hand, finger=step.finger,
                  action=step.action, t=step.start, duration=step.end - step.start)
    if step.direction is not None:
        record["direction"] = list(step.direction)
    if step.direction is not None or step.control in TRIGGERS:
        record["amount"] = step.amount
    return record


class QteLegacyTimeline(ExternalTimeline):
    """A fixed evaluator origin and an append-only view of accepted cues."""

    def __init__(self, *, origin_s=0.0, end_s):
        if origin_s != 0.0:
            raise ValueError("QTE origin must be zero")
        super().__init__(origin_s=origin_s, end_s=end_s)
        self._next_index = 0
        self._scheduled = {}
        self._covered_controls = CONTROL_SIDE.keys()
        self.cue_results = {}

    def deliver(self, cues, *, origin_s):
        if origin_s != self.origin:
            raise ValueError("origin mismatch")
        for cue in cues:
            if cue.id in self._seen:
                continue
            self._seen.add(cue.id)
            if cue.control not in self._covered_controls:
                self.cue_results[cue.id] = dict(status="not_actuated", step_count=0,
                                                reason="unsupported_control", detail=cue.control)
                continue
            steps = _translate(cue, self._next_index)
            self._next_index += len(steps)
            records = [_catalog_step(step) for step in steps]
            task = self.doc["tasks"][0]
            # Validate as a legacy catalog, allowing the cue's release to be
            # later than the episode horizon. The evaluator still owns that horizon.
            candidate = dict(task, steps=task["steps"] + records, duration=max(
                self.end_s, steps[-1].end, *(step.end for step in self._steps)
            ))
            try:
                validate(dict(self.doc, schema=SCHEMA, tasks=[candidate]))
            except ValueError as error:
                detail = str(error)
                reason = "same_finger_gap" if "has overlapping steps" in detail else "schedule_rejected"
                self.cue_results[cue.id] = dict(status="not_actuated", step_count=len(steps),
                                                reason=reason, detail=detail)
                continue
            self._steps.extend(steps)
            task["steps"].extend(records)
            self._scheduled[cue.id] = steps
            self.cue_results[cue.id] = dict(status="scheduled", step_count=len(steps))

    def record_source_error(self, error, *, now, phase):
        # The legacy arm planner considers future steps and a 0.25 s release
        # tail. With no exact failing Step from the source, record every live
        # candidate and retain the traceback when there is no candidate.
        live = [cue_id for cue_id, steps in self._scheduled.items() if steps[-1].end + 0.25 >= now]
        if not live:
            return False
        discarded = set()
        for cue_id in live:
            steps = self._scheduled.pop(cue_id)
            discarded.update(steps)
            self.cue_results[cue_id] = dict(
                status="not_actuated", step_count=len(steps), reason="legacy_source_error",
                detail=f"{phase} at {now:.3f} s: {type(error).__name__}: {error}",
            )
        self._steps[:] = [step for step in self._steps if step not in discarded]
        self.doc["tasks"][0]["steps"][:] = [_catalog_step(step) for step in self._steps]
        return True


class _QteLegacyController(LegacyController):
    def __init__(self, source, timeline, flatten, contact_force):
        super().__init__(source, timeline, flatten)
        self._contact_force = contact_force
        self._observation_error = None

    def observe(self, observation):
        self._observation_error = None
        self.source.sense_contacts(self._contact_force)
        flat = self.flatten(observation)
        try:
            self.source.observe(flat)
        except Exception as error:
            self._observation_error = error

    def poll(self, now):
        if self._observation_error is not None:
            error = self._observation_error
            if not self.timeline.record_source_error(error, now=now, phase="observe"):
                raise error
            return ()
        try:
            return super().poll(now)
        except Exception as error:
            if not self.timeline.record_source_error(error, now=now, phase="poll"):
                raise
            return ()

    def actuation_record(self):
        return {"version": QTE_LEGACY_VERSION, "cues": self.timeline.cue_results}


def make_legacy_controller(scene, backend, *, end_s, flatten):
    timeline = QteLegacyTimeline(end_s=end_s)
    source = IkAutopilotSource(scene.spec, None, scene=scene, external_clock=timeline)
    timeline._covered_controls = {
        control for control, side in CONTROL_SIDE.items()
        if control in source.controls and any(control in mode["controls"] for mode in source.modes[side])
    }
    return _QteLegacyController(source, timeline, flatten, source.contact_reader(backend))
