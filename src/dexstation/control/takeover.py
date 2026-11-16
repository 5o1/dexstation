"""Pure pose-space arm takeover; callers own freshness, FK and certificates."""
import copy
import json
from pathlib import Path

import numpy as np

from dexstation.contracts.versions import TAKEOVER_SNAPSHOT_VERSION
from dexstation.contracts.takeover import PoseArmDecision, ArmState


class ArmTakeover:
    def __init__(self, parameters):
        keys = ('match_position_m', 'match_orientation_rad', 'match_dwell_s', 'deviation_budget_m')
        if parameters.get('schema', 'dexhand-takeover-v2') != 'dexhand-takeover-v2' or any(
                key in parameters for key in ('match_tolerance_deg', 'deviation_budget_deg')):
            raise ValueError('dexhand-takeover-v1 cannot enable pose takeover; configure '
                             'dexhand-takeover-v2: ' + ', '.join(keys))
        self.parameters = copy.deepcopy(parameters)
        for key in keys:
            value = parameters.get(key)
            if value is None:
                raise ValueError(f'takeover not configured: {key} is null')
            if not np.isfinite(value) or value < 0:
                raise ValueError(f'{key} must be finite and nonnegative')
        self._arms = {s: dict(state='waiting', reason='input_not_fresh', aligned_since=None, time=None)
                      for s in ('left', 'right')}

    def _time(self, t, side):
        t, arm = float(t), self._arms[side]
        if not np.isfinite(t) or (arm['time'] is not None and t < arm['time']):
            raise ValueError('takeover timestamps must be finite and monotonic per side')
        arm['time'] = t
        return arm

    def waiting(self, t, side, reason='input_not_fresh'):
        self._time(t, side).update(state='waiting', reason=reason, aligned_since=None)
        return PoseArmDecision(ArmState.WAITING, False, [], reason)

    def hold(self, t, side, reason):
        self._time(t, side).update(state='hold', reason=reason, aligned_since=None)
        return PoseArmDecision(ArmState.HOLD, False, [], reason)

    def update(self, t, side, gaps_m, orientation_rad, limit_ok=True, *,
               command_gaps_m=None, sweep_ok=True, sweep_limit_m=.02):
        arm = self._time(t, side)
        if gaps_m is None or orientation_rad is None:
            return self.waiting(t, side)
        if not isinstance(gaps_m, dict):
            raise ValueError('pose takeover requires elbow/wrist/palm gaps_m and orientation_rad; '
                             'joint-angle takeover is no longer supported')
        gaps = {k: float(gaps_m[k]) for k in ('elbow', 'wrist', 'palm')}
        command_gaps = gaps if command_gaps_m is None else command_gaps_m
        values = [*gaps.values(), orientation_rad, *command_gaps.values(), sweep_limit_m]
        if not np.isfinite(values).all() or min(values) < 0:
            raise ValueError('pose gaps and sweep limit must be finite and nonnegative')
        p, state, progress = self.parameters, ArmState(arm['state']), 0.
        aligned = (max(gaps.values()) <= p['match_position_m']
                   and orientation_rad <= p['match_orientation_rad'])
        reason = None
        if not limit_ok:
            state, reason = ArmState.HOLD, 'limit/unreachable'
            arm['aligned_since'] = None
        elif state is ArmState.FOLLOWING:
            if max(gaps.values()) > p['deviation_budget_m']:
                state, reason = ArmState.HOLD, 'deviation_budget'
            elif not sweep_ok:
                state, reason = ArmState.HOLD, 'sweep'
            arm['aligned_since'] = None
        elif state is ArmState.CAPTURE:
            if not aligned:
                state = ArmState.MATCHING
                arm['aligned_since'] = None
            elif max(command_gaps.values()) <= sweep_limit_m and sweep_ok:
                state = ArmState.FOLLOWING
                arm['aligned_since'] = None
        else:
            was_hold = state is ArmState.HOLD
            state = ArmState.MATCHING
            if aligned:
                if arm['aligned_since'] is None:
                    arm['aligned_since'] = float(t)
                dwell = p['match_dwell_s']
                progress = 1. if dwell == 0 else min(1., (t-arm['aligned_since'])/dwell)
                if not was_hold and progress >= 1.:
                    state = ArmState.CAPTURE
            else:
                arm['aligned_since'] = None
        arm['state'], arm['reason'] = state.value, reason
        return PoseArmDecision(state, state in (ArmState.CAPTURE, ArmState.FOLLOWING), [], reason,
                           gaps, float(orientation_rad), float(progress))

    def snapshot(self):
        return dict(version=TAKEOVER_SNAPSHOT_VERSION, parameters=copy.deepcopy(self.parameters),
                    arms=copy.deepcopy(self._arms))

    def restore(self, state):
        if state['version'] != TAKEOVER_SNAPSHOT_VERSION or state['parameters'] != self.parameters:
            raise ValueError('takeover snapshot parameters/version mismatch')
        for side in ('left', 'right'):
            ArmState(state['arms'][side]['state'])
        self._arms = copy.deepcopy(state['arms'])


def load_takeover(path):
    return ArmTakeover(json.loads(Path(path).read_text()))
