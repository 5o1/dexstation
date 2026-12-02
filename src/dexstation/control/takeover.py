"""Project WP12 acceptance into arm states without an alignment policy."""
import copy
import json
from pathlib import Path

import numpy as np

from dexstation.contracts.backend import ControlTickError
from dexstation.contracts.versions import TAKEOVER_SCHEMA, TAKEOVER_SNAPSHOT_VERSION
from dexstation.contracts.takeover import ArmDecision, ArmState


class ArmTakeover:
    def __init__(self, parameters):
        if parameters.get('schema') != TAKEOVER_SCHEMA:
            raise ValueError('Older takeover profiles are not supported; explicitly replace '
                             'with dexhand-takeover-v3 without alignment thresholds; no conversion')
        if set(parameters) != {'schema', 'parts'} or parameters['parts'] != ['left_arm', 'right_arm']:
            raise ValueError('dexhand-takeover-v3 requires only schema and parts; no thresholds')
        self.parameters = copy.deepcopy(parameters)
        self._arms = {s: dict(state='waiting', reason='input_not_fresh', time=None)
                      for s in ('left', 'right')}

    def _set(self, t, side, state, reason):
        t, arm = float(t), self._arms[side]
        if not np.isfinite(t) or (arm['time'] is not None and t < arm['time']):
            raise ControlTickError('takeover timestamps must be finite and monotonic per side')
        arm.update(time=t, state=state.value, reason=reason)
        return ArmDecision(state, state is ArmState.FOLLOWING, [], reason)

    def waiting(self, t, side, reason='input_not_fresh'):
        return self._set(t, side, ArmState.WAITING, reason)

    def hold(self, t, side, reason):
        return self._set(t, side, ArmState.HOLD, reason)

    def update(self, t, side, result):
        """Input/reference validity is handled by waiting()."""
        if result is None:
            return self.waiting(t, side)
        return self._set(t, side, ArmState.FOLLOWING if result.reachable else ArmState.HOLD,
                         None if result.reachable else result.hold_reason)

    def snapshot(self):
        return dict(version=TAKEOVER_SNAPSHOT_VERSION, parameters=copy.deepcopy(self.parameters),
                    arms=copy.deepcopy(self._arms))

    def restore(self, state):
        if state['version'] != TAKEOVER_SNAPSHOT_VERSION or state['parameters'] != self.parameters:
            raise ValueError('takeover snapshot parameters/version mismatch')
        for side in ('left', 'right'):
            if state['arms'][side]['state'] not in ('waiting', 'following', 'hold'):
                raise ValueError('takeover snapshot contains a removed alignment state')
        self._arms = copy.deepcopy(state['arms'])


def load_takeover(path):
    return ArmTakeover(json.loads(Path(path).read_text()))
