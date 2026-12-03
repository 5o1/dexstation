"""Offline policies for certified arm rollouts."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class DeadbandAdmission:
    decision: str
    joint: int
    change_rad: float


def assess_deadband(goal, last_admitted, threshold_deg, ambiguity_band_deg):
    """Use the native writer's maximum absolute joint delta in radians."""
    deltas = [abs(target - previous) for target, previous in zip(goal, last_admitted, strict=True)]
    joint, change = max(enumerate(deltas, 1), key=lambda item: item[1])
    if change == 0:
        return DeadbandAdmission('hold', joint, change)
    lower = math.radians(threshold_deg - ambiguity_band_deg)
    upper = math.radians(threshold_deg + ambiguity_band_deg)
    # Converting a requested boundary to radians and subtracting a seed can
    # round either endpoint outward. Keep those binary64 endpoints inclusive.
    roundoff = 2 * math.ulp(max(1., abs(goal[joint - 1]), abs(last_admitted[joint - 1])))
    if lower - roundoff <= change <= upper + roundoff:
        return DeadbandAdmission('rollout_deadband_ambiguous', joint, change)
    if change < lower:
        return DeadbandAdmission('held_below_deadband', joint, change)
    return DeadbandAdmission('move', joint, change)


SIDES = ('left', 'right')
ARMS = tuple(side + '_arm' for side in SIDES)
DEFAULT_BAND_DEG = .01
DEFAULT_SETTLE_MS = 200
DEFAULT_START_TOLERANCE_DEG = .03


class RolloutError(ValueError):
    def __init__(self, code, message, **details):
        super().__init__(message)
        self.code, self.details = code, details


def segment_commands(segment):
    from dexstation.control.commands import ArmCommand
    return [ArmCommand(side, tuple(segment[side + '_arm']), segment['start_ms'] / 1000)
            for side in SIDES]


def deadband_plan(rollout, seed, threshold_deg, band_deg):
    """Return the path's effective goals and all suppressed small changes."""
    last = dict(seed)
    warnings, goals = [], []
    for ordinal, segment in enumerate(rollout['segments']):
        for side, arm in zip(SIDES, ARMS):
            verdict = assess_deadband(segment[arm], last[arm], threshold_deg, band_deg)
            detail = dict(segment=ordinal, tick=segment['start_ms'], side=side, joint=verdict.joint)
            if verdict.decision == 'rollout_deadband_ambiguous':
                raise RolloutError(verdict.decision,
                    f'Segment {ordinal}, {side} J{verdict.joint}: goal change is within the writer deadband ambiguity band.',
                    **detail)
            if verdict.decision == 'held_below_deadband':
                warnings.append(dict(code=verdict.decision,
                    message='The arm will not move for this segment.', **detail))
            if verdict.decision == 'move':
                last[arm] = segment[arm]
        goals.append(dict(last))
    return goals, warnings


def _check_pose(limits, bounds, arms, hands, ordinal, tick, *, commanded):
    from dexstation.control.replay_admission import assess_replay_arm_goals
    if commanded:
        report, accepted = assess_replay_arm_goals(limits, bounds, arms, hands)
    else:
        report = limits.check(arms, hands)
        accepted = {side: all(report.joint[side]) and
                    not any(v.side == side for v in report.spatial)
                    for side in arms}
    for side, ok in accepted.items():
        if ok:
            continue
        spatial = next((v for v in report.spatial if v.side == side), None)
        angular = next((v for v in report.angular if v.side == side), None) if commanded else None
        detail = dict(segment=ordinal, tick=tick, side=side)
        if spatial or angular:
            issue = spatial or angular
            link = getattr(issue, 'link', None) or getattr(issue, 'joint', None)
            reason = 'spatial clearance' if spatial else issue.reason
            raise RolloutError('rollout_workspace_limit',
                f'Segment {ordinal}, tick {tick}: {side} {link} violates {reason}.', link=link, reason=reason, **detail)
        joint = next((i for i, q in enumerate(arms[side], 1)
                      if not bounds[side]['lower_rad'][i - 1] <= q <= bounds[side]['upper_rad'][i - 1]), None)
        raise RolloutError('rollout_joint_limit',
            f'Segment {ordinal}, tick {tick}: {side} arm exceeds the configured soft limits.',
            joint=joint, reason='soft limit', **detail)
    return report


def _note_facing(summary, report, tick, angular):
    if not report.angular:
        return
    summary['facing_outside_refs'] += 1
    if summary['first_tick'] is None:
        summary['first_tick'] = tick
    summary['last_tick'] = tick
    for issue in report.angular:
        lo, hi = report.angular_range[issue.side]
        midpoint = (lo + hi) / 2
        az = midpoint + (issue.azimuth_deg - midpoint + 180) % 360 - 180
        if issue.reason == 'azimuth':
            margin = angular['azimuth']['margin_deg']
            excess = max(lo + margin - az, az - (hi - margin))
        else:
            elevation = angular['elevation']
            excess = issue.elevation_deg - (elevation['max_up_deg'] - elevation['margin_deg'])
        if summary['worst'] is None or excess > summary['worst']['excess_deg']:
            summary['worst'] = dict(side=issue.side, joint=issue.joint, azimuth_deg=issue.azimuth_deg,
                                    elevation_deg=issue.elevation_deg, excess_deg=excess, reason=issue.reason, tick=tick)


def compile_rollout(rollout, start_pose, *, scene, limits, profile, settle_margin_ms, band_deg, progress=lambda ticks: None):
    """Validate every paired filtered reference, plus sparse goals and the seed."""
    import numpy as np
    from dexstation.control.joint_motion import JointMotion
    from dexstation.model.mechanics import command_limits

    bounds = {side: command_limits(scene.spec, side) for side in SIDES}
    hands = {side: getattr(scene.spec, side + '_hand').home_q for side in SIDES}
    def check(arms, ordinal, tick, *, commanded=False):
        return _check_pose(limits, bounds, {s: arms[arm] for s, arm in zip(SIDES, ARMS)},
                           hands, ordinal, tick, commanded=commanded)

    check(start_pose, 0, 0)
    goals, warnings = deadband_plan(rollout, start_pose, profile['arm']['deadband_deg'], band_deg)
    player = JointMotion(scene.spec, profile)
    player.reset(dict(start_pose, **{s + '_hand': q for s, q in hands.items()}))
    segments = rollout['segments']
    ends = [segment['start_ms'] for segment in segments[1:]] + [rollout['duration_ms']]
    arrivals, facing = [], []
    for ordinal, (segment, end, effective) in enumerate(zip(segments, ends, goals, strict=True)):
        start = segment['start_ms']
        check(segment, ordinal, start, commanded=True)
        summary = dict(segment=ordinal, facing_outside_refs=0, first_tick=None, last_tick=None, worst=None)
        for command in segment_commands(segment):
            player.schedule(command, start / 1000)
        reached = {}
        for tick in range(start, end):
            player.advance_to(tick / 1000, return_commands=False)
            report = check(player.filtered, ordinal, tick)
            _note_facing(summary, report, tick, limits.parameters['angular'])
            for part in ARMS:
                if part not in reached and np.array_equal(player.reference[part], effective[part]):
                    reached[part] = tick
            if tick % 1000 == 999:
                progress(tick + 1)
        for side, part in zip(SIDES, ARMS):
            if part not in reached or reached[part] + settle_margin_ms > end:
                raise RolloutError('rollout_settle_margin',
                    f'Segment {ordinal}, {side} arm does not reach its goal with {settle_margin_ms} ms left.',
                    segment=ordinal, side=side, tick=end, arrival_ms=reached.get(part))
        arrivals.append(reached)
        facing.append(summary)
    progress(rollout['duration_ms'])
    return arrivals, warnings, facing
