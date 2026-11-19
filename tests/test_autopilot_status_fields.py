"""Status-only fixtures: no assets, geometry, IK, renderer, or backend."""
from collections import deque
import json

import numpy as np
import pytest

from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import (
    IkAutopilotSource, Timeline, _arm_status, _timeline_status,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_eval import channel
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_tasks import task_steps
from dexstation.task_plugins.xbox_gamepad_v3_4.signals import SDL3_NAMES


@pytest.fixture
def source():
    # Deliberately bypass the constructor's model preparation, as ingestion tests do.
    src = IkAutopilotSource.__new__(IkAutopilotSource)
    src.tasks = dict(name='Status fixture', tasks=[
        dict(id='first', title='First task', duration=2., steps=[
            dict(control='a', hand='right', finger='thumb', action='press', t=.2, duration=.2),
            dict(control='ls', hand='left', finger='thumb', action='tilt', t=.5, duration=.5,
                 direction='up_right', amount=.8),
        ]),
        dict(id='second', duration=1., steps=[
            dict(control='lt', hand='left', finger='index', action='hold', t=.1, duration=.2, amount=.5),
        ]),
    ], gap_s=1.)
    src.timeline = Timeline(src.tasks, loop=True)
    src.arm_state = dict(left='moving', right='ready')
    src.modes = {side: [dict(name=side+' play')] for side in ('left', 'right')}
    src.mode = dict(left=0, right=0)
    src.path = {side: object() for side in ('left', 'right')}
    src.path_s = dict(left=15., right=60.)
    src.path_length = {side: np.array([0., 30., 60.]) for side in ('left', 'right')}
    src.last_t = 10.25
    src.results, src.false_events, src.task_runs = [], [], 0
    src.ik_times, src.ik_failures, src.transitions = deque(), 0, 0
    src.controls = dict(a=dict(kind='button', channel='south'), b=dict(kind='button', channel='east'),
                        ls=dict(kind='stick'))
    src.axes = dict(ls=dict(x=['left_x', 1], y=['left_y', 1]))
    src.history = deque()
    return src


def test_status_before_start_preserves_existing_fields(source):
    status = source.autopilot_status()
    assert status['now'] == 10.25
    assert status['timeline'] is status['last_task'] is None
    assert status['false_by_control'] == {}
    assert status['task'] is None
    assert status['arms'] == source.arm_state
    assert status['play_pose'] == dict(left='left play', right='right play')
    assert status['steps'] == status['success'] == status['tasks_scored'] == 0
    assert status['arms_detail']['left'] == dict(pose='left play', state='moving', progress=.25,
                                               remaining_s=1.5, next_step_in_s=None, late_s=None, switch_started=9.75)
    json.dumps(status, allow_nan=False)


@pytest.mark.parametrize('now,state', [(10.19, 'upcoming'), ('start', 'active'), ('end', 'active'), (10.41, 'done')])
def test_step_states_include_both_endpoints(source, now, state):
    source.timeline.start(10.)
    if isinstance(now, str):
        now = getattr(task_steps(source.tasks, 0, 10.)[0], now)
    timeline = _timeline_status(source.timeline, now)
    assert timeline['task'] == dict(index=0, id='first', title='First task', cycle=0, start=10., end=12.)
    assert timeline['gap_s'] == 1.
    assert timeline['next_task'] == dict(id='second', title='second', start=13., end=14.)
    assert timeline['steps'][0]['state'] == state
    assert timeline['steps'][0]['direction'] is None
    assert timeline['steps'][1]['direction'] == 'up_right'
    assert timeline['steps'][1]['amount'] == .8


def test_arm_path_distance_and_deadlines(source):
    source.timeline.start(10.)
    status = source.autopilot_status()
    left = status['arms_detail']['left']
    assert left == dict(pose='left play', state='moving', progress=.25, remaining_s=1.5,
                        next_step_in_s=.25, late_s=1.25, switch_started=9.75)
    # An active step keeps its scheduled start, so lateness includes time already lost.
    source.last_t = 10.75
    left = source.autopilot_status()['arms_detail']['left']
    assert left['next_step_in_s'] == -.25
    assert left['late_s'] == 1.75
    source.last_t = 12.5  # Gap: the next task supplies this side's next deadline.
    assert source.autopilot_status()['arms_detail']['left']['next_step_in_s'] == pytest.approx(.6)
    for state in ('settle', 'ready'):
        arm = _arm_status('play', state, 15., 60., 10.25, source.timeline.steps(), 'left')
        assert (arm['progress'], arm['remaining_s'], arm['late_s']) == (1., 0., 0.)
    assert _arm_status('play', 'moving', 0., 0., 0., [], 'left')['progress'] == 1.


def test_last_task_uses_actual_score_results_and_only_last_window(source):
    source.timeline.start(10.)
    # A has no press; LS never reaches its requested tilt; B rises falsely.
    for t in (10., 10.2, 10.3, 10.5, 10.75, 11., 12., 12.4):
        signals = np.zeros(len(SDL3_NAMES))
        signals[channel('east')] = float(t == 10.3)
        source.history.append((t, signals))
    source._score_task(0, 10., 12.)
    source.timeline.advance(13.)
    status = source.autopilot_status()
    last = status['last_task']
    assert (last['id'], last['title'], last['cycle'], last['start'], last['end']) == ('first', 'First task', 0, 10., 12.)
    assert len(last['steps']) == 2
    for step, result in zip(last['steps'], source.results):
        assert {k: v for k, v in step.items() if k not in ('direction', 'amount')} == dict(key=result['step'], **{k: result[k] for k in
                           ('hand', 'finger', 'control', 'action', 'start', 'end', 'success', 'reason', 'latency_s')})
    assert last['steps'][0]['reason'] == 'signal never crossed the threshold'
    assert last['false_triggers'] == [dict(control='b', time=10.3)]
    assert status['false_by_control'] == dict(b=1)
    # The next cycle of the same task replaces the strip, including its false list.
    source.timeline.advance(15.)
    source.history = deque((t+5., np.zeros(len(SDL3_NAMES))) for t in (10., 10.5, 11., 12., 12.4))
    source._score_task(0, 15., 17.)
    source.timeline.advance(18.)
    last = source.autopilot_status()['last_task']
    assert last['cycle'] == 1 and last['start'] == 15.
    assert len(last['steps']) == 2 and last['false_triggers'] == []
    # Skipped scoring windows do not turn the older scored task into a newer cycle.
    source.timeline.advance(30.)
    assert source.autopilot_status()['last_task'] == last
    json.dumps(source.autopilot_status(), allow_nan=False)


def test_final_task_and_loop_next_task(source):
    source.timeline.start(10.)
    source.timeline.advance(13.)
    projected = _timeline_status(source.timeline, 13.)
    assert projected['next_task'] == dict(id='first', title='First task', start=15., end=17.)
    source.timeline.loop = False
    source.timeline.advance(15.)
    final = _timeline_status(source.timeline, 15.)
    assert final['task'] == dict(index=1, id='second', title='second', cycle=0, start=13., end=14.)
    assert final['next_task'] is None
    assert final['steps'][0]['state'] == 'done'
    assert source.autopilot_status()['task'] is None  # Legacy contract is unchanged.


def test_last_task_retains_success_latency_and_survives_unscored_window(source):
    source.timeline.start(10.)
    for t in (10., 10.2, 10.3, 10.5, 11., 12., 12.4):
        signals = np.zeros(len(SDL3_NAMES))
        signals[channel('south')] = float(10.2 <= t <= 10.3)
        source.history.append((t, signals))
    source._score_task(0, 10., 12.)
    last = source.autopilot_status()['last_task']
    assert last['steps'][0]['success'] is True
    assert last['steps'][0]['reason'] is None
    assert last['steps'][0]['latency_s'] == 0.
    assert last['steps'][1]['success'] is False
    source.history.clear()
    source._score_task(1, 13., 14.)
    source.timeline.advance(15.)
    assert source.autopilot_status()['last_task'] == last


def test_next_steps_and_scored_step_labels(source):
    source.timeline.start(10.)
    status = source.autopilot_status()
    step = status['timeline']['next_steps'][0]
    assert (step['control'], step['amount']) == ('lt', .5)
    assert (step['start'], step['end']) == pytest.approx((13.1, 13.3))
    assert step['state'] == 'upcoming'
    source.history = deque((t, np.zeros(len(SDL3_NAMES))) for t in (10., 10.5, 11., 12.4))
    source._score_task(0, 10., 12.)
    scored = source.autopilot_status()['last_task']['steps'][1]
    assert scored['direction'] == 'up_right' and scored['amount'] == .8


def test_switch_start_estimate_survives_settle_and_changes_with_path(source):
    source._last_arm_t = 10.5
    assert source.autopilot_status()['arms_detail']['left']['switch_started'] == 10.
    source.last_t = 12.
    source._last_arm_t = 12.5
    source.path_s['left'] = 60.
    source.arm_state['left'] = 'settle'
    assert source.autopilot_status()['arms_detail']['left']['switch_started'] == 10.
    source.arm_state['left'] = 'ready'
    assert source.autopilot_status()['arms_detail']['left']['switch_started'] is None
    source.path['left'] = object()
    source.path_s['left'] = 3.
    source.arm_state['left'] = 'moving'
    assert source.autopilot_status()['arms_detail']['left']['switch_started'] == pytest.approx(12.4)


def test_client_false_trigger_lanes_match_plugin_assignment():
    import re
    from pathlib import Path
    from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_plan import ASSIGNMENT
    web = (Path(__file__).parents[1] / 'src/dexstation/task_plugins/xbox_gamepad_v3_4/web/autopilot-status.mjs').read_text()
    mapping = json.loads(re.search(r'const controlLanes = (\{[^;]+\});', web).group(1))
    expected = {control: (0 if side == 'left' else 2) + (finger == 'index')
                for side, controls in ASSIGNMENT.items() for control, finger in controls.items()}
    assert mapping == expected
