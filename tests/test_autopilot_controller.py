from helpers import bench_spec
"""IK autopilot through the real controller and JointMotion with a kinematic stand-in for physics.

Needs the scene's arm and hand URDFs from the configured workspace; skipped where they are absent.
"""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.runtime.controller import CollectionController, CollectionOptions
from dexstation.backends.sapien_physics import CollectionSapienBackend
from dexstation.recording.episode import SIDES, Observation
from dexstation.control.joint_motion import JointMotion, load_profile, limits_from_spec
from dexstation.model.spec import load_spec, matrix_to_pose

ROOT = Path(__file__).resolve().parents[1]
TASKS = ROOT / 'src/dexstation/task_plugins/xbox_gamepad_v3_4/data/autopilot/game_combos_v1.json'






def test_input_source_meta_names_the_replay_file_only_for_replay():
    from dexstation.runtime.controller import input_source_meta
    assert input_source_meta('ik_autopilot', '/data/august/states.npz', True) == dict(kind='ik_autopilot', replay=None, loop=False)
    assert input_source_meta('ros2', '/data/august/states.npz', True) == dict(kind='ros2', replay=None, loop=False)
    assert input_source_meta('replay', '/data/a.npz', True) == dict(kind='replay', replay='/data/a.npz', loop=True)


def test_autopilot_observes_runtime_scene_channel_values():
    """Backend-shaped data must survive the controller's real flattening path."""
    import json
    from dexstation.contracts.backend import RobotObservation, StepObservation
    from dexstation.contracts.versions import GAMEPAD_CHANNEL_KIND
    from dexstation.runtime.controller import flatten_observation
    from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import IkAutopilotSource

    task = json.loads((TASKS.parents[1] / 'task.json').read_text())
    channel = next(c['name'] for c in task['observations'] if c['kind'] == GAMEPAD_CHANNEL_KIND)
    pose = np.array([0., 0., 1., 1., 0., 0., 0.])
    robot = RobotObservation(1., 123456, np.zeros((2, 21)), np.zeros((2, 7)),
        np.tile(pose, (2, 1)), np.tile(pose, (2, 5, 1)), False)
    pad = dict(values=[i / 31 for i in range(32)], available_mask=[True] * 32,
               control_joint_positions={'button_a': .001})
    observation = StepObservation(robot, {channel: pad}, {'gamepad': pose.tolist()})
    source = IkAutopilotSource.__new__(IkAutopilotSource)
    source.task_definition = task
    source.palm, source.arm_q = {}, {}
    source.timeline = SimpleNamespace(origin=None)
    # Isolate observation ingestion from motion and IK; no model/assets are loaded.
    source._update_arms = source._update_corrections = lambda t: None
    flat = flatten_observation(observation)
    assert getattr(flat, channel) is pad
    source.observe(flat)
    np.testing.assert_array_equal(source.signals, pad['values'])


def test_gamepad_channel_is_selected_by_kind_with_a_different_name():
    from dexstation.contracts.versions import GAMEPAD_CHANNEL_KIND
    from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import gamepad_signals
    task = dict(observations=[dict(name='gamepad', kind='other'),
                              dict(name='measured_pad', kind=GAMEPAD_CHANNEL_KIND)])
    pad = dict(values=[.25] * 32, available_mask=[False] * 32)
    flat = SimpleNamespace(measured_pad=pad, gamepad=dict(values=[.75] * 32),
                           gamepad_signal=[1.] * 32)
    np.testing.assert_array_equal(gamepad_signals(flat, task), pad['values'])


@pytest.mark.parametrize('payload', [None, {}, {'values': None}])
def test_missing_gamepad_values_raise_instead_of_becoming_zeros(payload):
    from dexstation.contracts.versions import GAMEPAD_CHANNEL_KIND
    from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import gamepad_signals
    task = dict(observations=[dict(name='measured_pad', kind=GAMEPAD_CHANNEL_KIND)])
    with pytest.raises(ValueError, match="gamepad channel 'measured_pad'.*missing values"):
        gamepad_signals(SimpleNamespace(measured_pad=payload, gamepad_signal=[0.] * 32), task)


def test_absent_gamepad_channel_raises_clearly():
    from dexstation.contracts.versions import GAMEPAD_CHANNEL_KIND
    from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import gamepad_signals
    task = dict(observations=[dict(name='measured_pad', kind=GAMEPAD_CHANNEL_KIND)])
    with pytest.raises(ValueError, match="missing gamepad channel 'measured_pad'"):
        gamepad_signals(SimpleNamespace(), task)


def test_legacy_flat_observation_and_bridge_keep_received_signals():
    import json
    from helpers import observation
    from dexstation.recording.episode import as_step_observation
    from dexstation.runtime.controller import flatten_observation
    from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import gamepad_signals
    task = json.loads((TASKS.parents[1] / 'task.json').read_text())
    legacy = observation()
    legacy.gamepad_signal = np.arange(32) / 31
    np.testing.assert_array_equal(gamepad_signals(legacy, task), legacy.gamepad_signal)
    bridged = flatten_observation(as_step_observation(legacy))
    np.testing.assert_array_equal(gamepad_signals(bridged, task), legacy.gamepad_signal)
