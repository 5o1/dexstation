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


def checked_rollout_ticks(rollout, settle_ms):
    return rollout['duration_ms'] + (settle_ms if rollout.get('interpolation') == 'arm_init' else 0)


class RolloutError(ValueError):
    def __init__(self, code, message, **details):
        super().__init__(message)
        self.code, self.details = code, details


def segment_commands(segment):
    from dexstation.control.commands import ArmCommand
    return [ArmCommand(side, tuple(segment[side + '_arm']), segment['start_ms'] / 1000)
            for side in SIDES]


def moving_arms(rollout, start, deadband_deg):
    threshold = math.radians(deadband_deg)
    return tuple(part for part in ARMS if any(
        abs(goal - initial) > threshold
        for segment in rollout['segments']
        for goal, initial in zip(segment[part], start[part], strict=True)))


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


def _check_pose(limits, bounds, arms, hands, ordinal, tick, *, commanded=(), previous=None):
    report = limits.check(arms, hands)
    distances = {(v.side, v.link, v.obstacle): v.distance_m for v in report.spatial}
    for side in commanded or arms:
        spatial = next((v for v in report.spatial if v.side == side and
                        (commanded or previous is not None and v.distance_m <
                         previous.get((v.side, v.link, v.obstacle), math.inf))), None)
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
        if joint is not None or not all(report.joint.get(side, ())):
            raise RolloutError('rollout_joint_limit',
                f'Segment {ordinal}, tick {tick}: {side} arm exceeds the configured soft limits.',
                joint=joint, reason='soft limit', **detail)
    return report, distances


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
    def check(arms, ordinal, tick, **policy):
        return _check_pose(limits, bounds, {s: arms[arm] for s, arm in zip(SIDES, ARMS)},
                           hands, ordinal, tick, **policy)

    _, previous = check(start_pose, 0, 0)
    deadband = profile['arm']['deadband_deg']
    moving = moving_arms(rollout, start_pose, deadband)
    commanded = tuple(side for side, part in zip(SIDES, ARMS) if part in moving)
    goals, warnings = deadband_plan(rollout, start_pose, deadband, band_deg)
    if previous:
        warnings.append(dict(code='rollout_start_spatial', severity='info',
                             message='The start pose is inside the workspace clearance margin.'))
    player = JointMotion(scene.spec, profile)
    player.reset(dict(start_pose, **{s + '_hand': q for s, q in hands.items()}))
    if rollout.get('interpolation') == 'arm_init':
        player.synchronized_arm_duration_ms = rollout['duration_ms']
    segments = rollout['segments']
    ticks = checked_rollout_ticks(rollout, settle_margin_ms)
    ends = [segment['start_ms'] for segment in segments[1:]] + [ticks]
    arrivals, facing = [], []
    for ordinal, (segment, end, effective) in enumerate(zip(segments, ends, goals, strict=True)):
        start = segment['start_ms']
        if commanded:
            check({part: segment[part] if part in moving else start_pose[part] for part in ARMS},
                  ordinal, start, commanded=commanded)
        summary = dict(segment=ordinal, facing_outside_refs=0, first_tick=None, last_tick=None, worst=None)
        for command in segment_commands(segment):
            player.schedule(command, start / 1000)
        reached = {}
        for tick in range(start, end):
            player.advance_to(tick / 1000, return_commands=False)
            report, previous = check(player.filtered, ordinal, tick, previous=previous)
            if previous:
                summary['spatial_outside_refs'] = summary.get('spatial_outside_refs', 0) + 1
            if report.angular:
                _note_facing(summary, report, tick, limits.parameters['angular'])
            for part in ARMS:
                if part not in reached and np.array_equal(player.reference[part], effective[part]):
                    reached[part] = tick
            if tick % 1000 == 999:
                progress(tick + 1)
        for side, part in zip(SIDES, ARMS):
            if part not in reached or reached[part] + settle_margin_ms > end:
                warnings.append(dict(code='rollout_settle_margin',
                    message=f'Segment {ordinal}, {side} arm does not reach its goal with {settle_margin_ms} ms left.',
                    segment=ordinal, side=side, tick=end, arrival_ms=reached.get(part)))
                reached.setdefault(part, None)
        arrivals.append(reached)
        facing.append(summary)
    progress(ticks)
    return arrivals, warnings, facing
