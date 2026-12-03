"""The arm-only workspace and mechanical goal predicate shared by replay."""
import numpy as np


def assess_replay_arm_goals(limits, mechanical_bounds, arm_q, hand_q, *, report=None):
    if report is None and limits is not None:
        report = limits.check(arm_q, hand_q)
    accepted = {}
    for side, bounds in mechanical_bounds.items():
        violated = report is not None and not report.ok and (
            any(v.side == side for v in [*report.spatial, *report.angular]) or
            not all(report.joint.get(side, [])) or not (report.spatial or report.angular or report.joint))
        q = np.asarray(arm_q[side])
        accepted[side] = not violated and bool(np.isfinite(q).all() and
            np.all(q >= bounds['lower_rad']) and np.all(q <= bounds['upper_rad']))
    return report, accepted
