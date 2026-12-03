"""Write decision snapshots and authoritative final cue records."""

import json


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
