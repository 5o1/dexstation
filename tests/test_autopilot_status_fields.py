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
                        ls=dict(kind='stick'), lt=dict(kind='trigger', channel='left_trigger'))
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
        assert {k: v for k, v in step.items() if k not in ('direction', 'amount', 'judgment', 'failure', 'false_controls', 'false_times', 'held_until_s', 'release_s', 'measured_direction', 'arm_not_ready', 'arm_state')} == dict(key=result['step'], **{k: result[k] for k in
                           ('hand', 'finger', 'control', 'action', 'start', 'end', 'success', 'reason', 'latency_s')})
    assert last['steps'][0]['reason'] == 'unrequested same-group control pressed'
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


def _sample(source, t, **values):
    signals = np.zeros(len(SDL3_NAMES))
    for name, value in values.items():
        signals[channel(name)] = value
    source.history.append((t, signals))
    source.signals = signals
    source.last_t = t


def test_live_button_pending_hit_and_final_success(source):
    source.timeline.start(10.)
    _sample(source, 10.1, south=1.)  # Before the scorer's 50 ms guard.
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'pending'
    _sample(source, 10.2, south=.499)
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'pending'
    _sample(source, 10.266, south=.5)
    hit = source.autopilot_status()['timeline']['steps'][0]
    assert hit['judgment'] == 'hit'
    assert hit['latency_s'] == pytest.approx(.066)
    _sample(source, 10.5)
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'hit'
    _sample(source, 12.4)
    source._score_task(0, 10., 12.)
    source.timeline.advance(13.)
    final = source.autopilot_status()['last_task']['steps'][0]
    assert final['judgment'] == 'ok'
    assert final['latency_s'] == pytest.approx(.066)
    assert final['reason'] is None


def test_live_hit_is_overridden_by_failed_hold_score(source):
    source.tasks['tasks'][0]['steps'][0]['action'] = 'hold'
    source.timeline.start(10.)
    _sample(source, 10.266, south=.5)
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'hit'
    _sample(source, 10.3)
    _sample(source, 12.4)
    source._score_task(0, 10., 12.)
    final = source.autopilot_status()['last_task']['steps'][0]
    assert final['judgment'] == 'err'
    assert final['reason'] == 'released before the end of the hold'
    assert final['latency_s'] == pytest.approx(.066)


def test_live_miss_after_inclusive_press_window(source):
    from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_eval import PRESS_WINDOW_S
    source.timeline.start(10.)
    close = task_steps(source.tasks, 0, 10.)[0].end + PRESS_WINDOW_S
    _sample(source, close)
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'pending'
    source.last_t = close + .001
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'miss'


def test_live_guard_and_future_sample_cursor(source):
    source.timeline.start(10.)
    _sample(source, 10.16, south=.5)
    hit = source.autopilot_status()['timeline']['steps'][0]
    assert hit['judgment'] == 'hit' and hit['latency_s'] == pytest.approx(-.04)
    source._status_judgment_cache = {}
    source._status_judgment_cursor = float('-inf')
    source.history.clear()
    _sample(source, 10.266, south=.5)
    source.last_t = 10.2
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'pending'
    source.last_t = 10.266
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'hit'


def test_live_trigger_uses_requested_amount_in_next_window(source):
    source.timeline.start(10.)
    source.last_t = 10.
    assert source.autopilot_status()['timeline']['next_steps'][0]['judgment'] == 'pending'
    source.timeline.advance(13.)
    _sample(source, 13.11, left_trigger=.249)
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'pending'
    _sample(source, 13.12, left_trigger=.25)
    hit = source.autopilot_status()['timeline']['steps'][0]
    assert hit['judgment'] == 'hit' and hit['latency_s'] == pytest.approx(.02)


def test_live_stick_requires_direction_and_threshold(source):
    import math
    source.timeline.start(10.)
    angle = math.pi / 4
    def vector(t, delta, along):
        magnitude = along / math.cos(delta)
        _sample(source, t, left_x=magnitude*math.cos(angle+delta), left_y=magnitude*math.sin(angle+delta))
    vector(10.5, 0., .399)
    assert source.autopilot_status()['timeline']['steps'][1]['judgment'] == 'pending'
    vector(10.6, math.radians(26), .6)
    assert source.autopilot_status()['timeline']['steps'][1]['judgment'] == 'pending'
    vector(10.7, math.radians(24), .41)
    assert source.autopilot_status()['timeline']['steps'][1]['judgment'] == 'hit'


def test_live_stick_uses_exact_scheduled_vector_not_display_direction(source):
    import math
    source.tasks['tasks'][0]['steps'][1]['direction'] = [1., .7]
    source.timeline.start(10.)
    angle = math.atan2(.7, 1.) - math.radians(20)
    _sample(source, 10.6, left_x=.8*math.cos(angle), left_y=.8*math.sin(angle))
    hit = source.autopilot_status()['timeline']['steps'][1]
    assert hit['direction'] == 'up_right'  # Display name, not the scoring vector.
    assert hit['judgment'] == 'hit'


def test_live_window_closes_at_next_same_control(source):
    source.tasks['tasks'][0]['steps'].append(dict(control='a', hand='right', finger='thumb', action='press', t=.5, duration=.1))
    source.timeline.start(10.)
    _sample(source, 10.5)
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'pending'
    _sample(source, 10.55, south=1.)
    steps = source.autopilot_status()['timeline']['steps']
    assert steps[0]['judgment'] == 'miss'
    assert steps[2]['judgment'] == 'hit'


def test_judgment_cursor_does_not_rescan_consumed_history(source):
    class CountedHistory(deque):
        reads = 0
        def __reversed__(self):
            for row in super().__reversed__():
                self.reads += 1
                yield row
    source.timeline.start(10.)
    source.history = CountedHistory((i/1000., np.zeros(len(SDL3_NAMES))) for i in range(10101))
    source.last_t = 10.1
    source.autopilot_status()  # One bootstrap scan of retained history.
    source.history.reads = 0
    _sample(source, 10.266, south=.5)
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'hit'
    assert source.history.reads == 2  # New row plus cursor boundary.
    source.history.reads = 0
    source.autopilot_status()
    assert source.history.reads == 1
    source.history.clear()  # A pruned sample does not erase an observed hit.
    source.last_t = 10.8
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'hit'


def test_judgment_projection_preserves_existing_fields_and_control_state(source):
    import copy
    source.timeline.start(10.)
    expected = _timeline_status(source.timeline, source.last_t)
    before = copy.deepcopy((source.results, source.false_events, source.arm_state, source.path_s, source.mode))
    status = source.autopilot_status()
    actual = copy.deepcopy(status['timeline'])
    for step in actual['steps'] + actual['next_steps']:
        assert step.pop('judgment') == 'pending'
        assert step.pop('latency_s') is None
        assert step.pop('reason') is None
        assert step.pop('failure') is None
        assert step.pop('arm_not_ready') is False
        assert step.pop('arm_state') is None
    assert actual == expected
    assert (source.results, source.false_events, source.arm_state, source.path_s, source.mode) == before
    json.dumps(status, allow_nan=False)


def test_live_same_group_failure_is_immediate_irreversible_and_matches_final(source):
    source.timeline.start(10.)
    source._record_step_arm_states(10.2, source.timeline.steps())
    _sample(source, 10.2, south=1.)
    assert source.autopilot_status()['timeline']['steps'][0]['judgment'] == 'hit'
    _sample(source, 10.3, east=.5)
    live = source.autopilot_status()['timeline']['steps'][0]
    assert live['judgment'] == 'err' and live['failure'] == 'same_group_false'
    assert live['false_controls'] == ['b'] and live['false_times'] == [10.3]
    assert live['arm_not_ready'] is False
    _sample(source, 10.4, south=1.)
    assert source.autopilot_status()['timeline']['steps'][0]['failure'] == 'same_group_false'
    _sample(source, 12.4)
    source._score_task(0, 10., 12.)
    final = source.autopilot_status()['last_task']['steps'][0]
    for field in ('failure', 'false_controls', 'false_times', 'arm_not_ready'):
        assert final[field] == live[field]


def test_live_same_group_after_press_window_and_allowance(source):
    source.timeline.start(10.)
    _sample(source, 10.651)
    missed = source.autopilot_status()['timeline']['steps'][0]
    assert missed['failure'] == 'miss'
    _sample(source, 10.7, east=.5)  # In release window, after the press deadline.
    assert source.autopilot_status()['timeline']['steps'][0]['failure'] == 'same_group_false'
    source.tasks['tasks'][0]['steps'].append(dict(control='b', hand='right', finger='thumb', action='press', t=.65, duration=.1))
    source._status_judgment_cache = {}
    source._status_judgment_cursor = float('-inf')
    assert source.autopilot_status()['timeline']['steps'][0]['failure'] == 'miss'


def test_step_start_arm_state_is_retained_and_final_projection_has_marks(source):
    source.timeline.start(10.)
    scheduled = source.timeline.steps()
    source._record_step_arm_states(10.5, scheduled)
    source.arm_state['left'] = 'ready'
    source._record_step_arm_states(10.6, scheduled)
    _sample(source, 10.6)
    live = source.autopilot_status()['timeline']['steps'][1]
    assert live['arm_not_ready'] is True and live['arm_state'] == 'moving'
    _sample(source, 12.4)
    source._score_task(0, 10., 12.)
    final = source.autopilot_status()['last_task']['steps'][1]
    assert final['failure'] == 'miss' and final['arm_not_ready'] is True
    assert final['arm_state'] == 'moving'


def test_authoritative_final_score_clears_provisional_failure_fields(source):
    source.timeline.start(10.)
    _sample(source, 10.3, east=.5)
    provisional = source.autopilot_status()['timeline']['steps'][0]
    assert provisional['failure'] == 'same_group_false'
    _sample(source, 12.4)
    source._score_task(0, 10., 12.)
    # Deliberately supply a corrected final result to exercise precedence, even
    # when it differs from the provisional history retained by status.
    final = source.results[0]
    final.update(success=True, failure=None, reason=None)
    final.pop('false_controls');final.pop('false_times')
    projected = source.autopilot_status()['last_task']['steps'][0]
    assert projected['judgment'] == 'ok' and projected['success'] is True
    assert projected['failure'] is None and projected['reason'] is None
    assert 'false_controls' not in projected and 'false_times' not in projected
