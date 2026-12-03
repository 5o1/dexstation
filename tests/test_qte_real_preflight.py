from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from dexstation.control.rollout_preflight import RolloutError
from dexstation.runtime.rollouts import validate_submission
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.motion import PlayPose


SCRIPT = Path(__file__).parents[1] / 'scripts/tasks/xbox_gamepad_v3_4/free_postures/preflight_real.py'
MODULE_SPEC = spec_from_file_location('preflight_real', SCRIPT)
preflight = module_from_spec(MODULE_SPEC)
MODULE_SPEC.loader.exec_module(preflight)


def test_preflight_enumerates_streamed_paths_and_reports_each_rollout_error(monkeypatch):
    right = NS(home_q=np.zeros(7))
    spec = NS(left_arm=NS(home_q=np.full(7, .1)), right_arm=right)
    scene = NS(spec=spec)
    poses = {'R0': PlayPose(np.radians([2.4, 0., 0., 0., 0., 0., 0.]), ()),
             'R1': PlayPose(np.radians([3.4, 0., 0., 0., 0., 0., 0.]), ())}
    switch_s = {'home': {'R0': .48},
                'R0': {'R1': .4 + 1. / 30.},
                'R1': {'R0': .4 + 1. / 30.}}
    data = NS(neutral='R0', postures=poses, paths={}, switch_s=switch_s)
    library = NS(path='library.json', sha256='test', sides={'right': data}, arm_speed_deg_s=30., settle_s=.4)
    arm = NS(home=right.home_q)

    monkeypatch.setattr(preflight, 'load_control_limits', lambda _: ('limits', dict(enabled=True)))
    monkeypatch.setattr(preflight, 'scene_geometry', lambda *_: 'geometry')
    monkeypatch.setattr(preflight, 'ArmModel', lambda *_: arm)
    monkeypatch.setattr(preflight, 'prepare_play_pose', lambda _, geometry, posture: posture)
    calls = []

    def compile_rollout(rollout, seed, **kwargs):
        validate_submission(dict(rollout=rollout, start_pose_rad=seed))
        calls.append((rollout, seed))
        assert kwargs['scene'] is scene and kwargs['limits'] == 'limits'
        assert kwargs['band_deg'] == .01 and kwargs['settle_margin_ms'] == 200
        profile = kwargs['profile']['arm']
        assert (profile['max_speed_deg_s'], profile['speed_ramp_s'], profile['deadband_deg']) == (40., 1., .5)
        if len(calls) == 2:
            raise RolloutError('rollout_workspace_limit', 'blocked', segment=2)
        return [], [dict(code='rollout_settle_margin'), dict(code='rollout_settle_margin')], []

    monkeypatch.setattr(preflight, 'compile_rollout', compile_rollout)
    results = preflight.preflight(scene, library)['paths']
    assert [path['id'] for path in results] == ['right:home->R0', 'right:R0->R1', 'right:R1->R0']
    for (rollout, seed), result in zip(calls, results, strict=True):
        segments = rollout['segments']
        assert [segment['start_ms'] for segment in segments[:4]] == [0, 17, 34, 50]
        assert result['target_count'] == len(segments)
        assert all(segment['left_arm'] == seed['left_arm'] == [.1] * 7 for segment in segments)
    startup = calls[0][0]['segments']
    degrees = [np.degrees(row['right_arm'][0]) for row in startup]
    assert [value for i, value in enumerate(degrees) if i == 0 or value != degrees[i - 1]] == pytest.approx(
        [0., .4, 1.4, 2.4])
    assert results[0]['warning_counts'] == {'rollout_settle_margin': 2}
    assert results[1]['error'] == dict(code='rollout_workspace_limit', message='blocked', details=dict(segment=2))
    assert results[1]['warning_counts'] is None
    assert results[2]['ok']
