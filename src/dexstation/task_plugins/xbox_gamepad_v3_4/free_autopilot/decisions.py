"""Write decision snapshots and authoritative final cue records."""

import json

from .library import STICK_CONTROLS
from .planner import EXPIRED, Outcome


def prediction_fields(job):
    timing = job.predicted
    if timing is not None and timing.outcome is not None:
        return {**timing.outcome.record(), "runner_up": job.runner_up,
                "minimum_predicted_fingers": job.minimum_predicted_fingers}
    unavailable = job.model_plan and job.cue.control not in STICK_CONTROLS and job.decision == "unreachable"
    return dict(predicted_onset_s=None, predicted_satisfied=False if unavailable else None,
                predicted_shortfall=dict(missing_edges=job.cue.n or 1, lateness_s=None) if unavailable else None,
                predicted_infeasible_late=False, predicted_infeasible_cadence=False,
                press_on_s=[], press_off_s=[], runner_up=None, minimum_predicted_fingers=None)


def final_prediction_fields(job):
    """Report the allocator's outcome for the materialized schedule."""
    if job.arm_deflected:
        return dict(final_predicted_satisfied=False,
                    final_predicted_shortfall=dict(missing_edges=job.cue.n or 1, lateness_s=None,
                                                   reason="arm_deflected"))
    timing = job.timing
    outcome = timing.outcome if timing is not None else None
    modeled = ((job.predicted is not None and job.predicted.outcome is not None)
               or (job.model_plan and job.cue.control not in STICK_CONTROLS))
    if job.reason == EXPIRED or (timing is None and modeled):
        outcome = Outcome((), job.cue.n or 1, None, (), ())
    return dict(final_predicted_satisfied=outcome.satisfied if outcome is not None else None,
                final_predicted_shortfall=outcome.shortfall if outcome is not None else None)


def decision_record(job, final):
    row = dict(cue_id=job.cue.id, control=job.cue.control, kind=job.cue.kind,
               delivered_s=job.delivered, decision=job.decision, reason=job.reason,
               side=job.side, posture=job.posture, finger=job.entries[0].finger if job.entries else None,
               contact=job.entries[0].contact if job.entries else None,
               arm_move=job.move_start is not None if final else job.planned_move,
               arm_move_start_s=job.move_start if final else None, arm_ready_s=job.arm_ready if final else None,
               planned_arm_ready_s=job.planned_ready,
               first_contact_s=job.first_contact if final else None,
               release_s=job.release if final else None,
               predicted_closure_s=job.predicted.predicted_closure if job.predicted else None)
    if job.model_plan or (job.predicted is not None and job.predicted.outcome is not None):
        row.update(prediction_fields(job))
    if final:
        row.update(arm_deflected=job.arm_deflected, arm_deflection_deg=job.arm_deflection_deg,
                   **final_prediction_fields(job))
        if job.release_state is not None:
            row.update(job.release_state.record())
    if len(job.entries) > 1:
        row["fingers"] = [entry.finger for entry in job.entries]
    return row


class DecisionLog:
    def __init__(self, path):
        self.file = open(path, "w", encoding="utf-8") if path is not None else None

    def write(self, job, final):
        if self.file is not None:
            self.file.write(json.dumps(decision_record(job, final), allow_nan=False) + "\n")
            self.file.flush()

    def close(self):
        if self.file is not None:
            self.file.close()
            self.file = None
