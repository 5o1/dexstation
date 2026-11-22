import copy
import json
import math
from pathlib import Path

import numpy as np
import pytest

from dexstation.task_plugins.xbox_gamepad_v3_4 import autopilot_eval as ev
from dexstation.task_plugins.xbox_gamepad_v3_4 import autopilot_plan as plan
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import Chain, GamepadGeometry, load_asset, pose_error, solve_point
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_tasks import Step, load_tasks, task_steps, validate
from dexstation.task_plugins.xbox_gamepad_v3_4.signals import SDL3_NAMES

ROOT = Path(__file__).resolve().parents[1]
TASKS = ROOT / 'src/dexstation/task_plugins/xbox_gamepad_v3_4/data/autopilot/game_combos_v1.json'
CONTROLS = load_asset('xbox_one_s_controls.json')['controls']
AXES = load_asset('xbox_one_s_controls.json')['signal_axes']


@pytest.mark.parametrize('side', ['left', 'right'])
def test_arm_bounds_are_exactly_the_upstream_command_limits(tmp_path, side):
    from dataclasses import replace
    from mechanics_helpers import physical_spec
    from dexstation.model.mechanics import command_limits, mechanical_parameters
    from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel

    spec = physical_spec(tmp_path / 'robot')
    # Also exercise a different upstream snapshot: the autopilot must read it,
    # rather than copy today's station constants or apply another inset.
    for inset in (13., 17.):
        parameters = mechanical_parameters(spec)
        parameters['soft_limit_margin_deg'] = inset
        spec = replace(spec, mechanics=parameters)
        arm = ArmModel(spec, side)
        bounds = command_limits(spec, side)
        np.testing.assert_array_equal(arm.lower, bounds['lower_rad'])
        np.testing.assert_array_equal(arm.upper, bounds['upper_rad'])
    arm_spec = getattr(spec, side + '_arm')
    spec = replace(spec, **{side + '_arm': replace(arm_spec, joint_names=arm_spec.joint_names[::-1])})
    with pytest.raises(ValueError, match='IK joint order'):
        ArmModel(spec, side)


def test_all_play_and_micro_poses_are_inside_upstream_command_limits():
    from helpers import bench_spec
    from dexstation.model.mechanics import command_limits

    spec = bench_spec()
    asset = load_asset('play_poses.json')
    assert asset['scene'] == spec.name
    assert 'arm_margin_deg' not in json.dumps(asset)
    for side, value in asset['sides'].items():
        bounds = command_limits(spec, side)
        for mode in value['modes']:
            for pose in [mode, *mode.get('micro', {}).values()]:
                q = np.asarray(pose['arm_q'])
                assert q.shape == (7,)
                assert np.all(q >= np.asarray(bounds['lower_rad']) - 1e-12), (side, mode['name'], q)
                assert np.all(q <= np.asarray(bounds['upper_rad']) + 1e-12), (side, mode['name'], q)

ARM = """<robot name="arm">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="l3"/><link name="tip"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0 0 0.2"/><axis xyz="0 1 0"/><limit lower="-3" upper="3"/></joint>
  <joint name="j3" type="revolute"><parent link="l2"/><child link="l3"/>
    <origin xyz="0 0 0.2" rpy="0.3 0 0"/><axis xyz="0 1 0"/><limit lower="-3" upper="3"/></joint>
  <joint name="j4" type="revolute"><parent link="l3"/><child link="tip"/>
    <origin xyz="0 0 0.1"/><axis xyz="1 0 0"/><limit lower="-3" upper="3"/>
    <mimic joint="j3" multiplier="0.5" offset="0.1"/></joint>
</robot>"""


@pytest.fixture
def chain(tmp_path):
    path = tmp_path / 'arm.urdf'
    path.write_text(ARM)
    return Chain(path, 'tip')


def test_point_jacobian_matches_finite_differences(chain):
    base = np.eye(4)
    base[:3, 3] = [.1, -.2, .3]
    q, local, normal = np.array([.3, -.4, .7]), np.array([.01, .02, .03]), np.array([0., 0., 1.])
    point, tip, motion = chain.point(q, base, local)
    jp, jn = Chain.jacobian(motion, point, tip[:3, :3] @ normal, 3)
    for i in range(3):
        dq = np.zeros(3)
        dq[i] = 1e-6
        p2, t2, _ = chain.point(q + dq, base, local)
        np.testing.assert_allclose((p2 - point) / 1e-6, jp[:, i], atol=1e-5)
        np.testing.assert_allclose((t2[:3, :3] @ normal - tip[:3, :3] @ normal) / 1e-6, jn[:, i], atol=1e-5)


def test_point_ik_reaches_a_reachable_target(chain):
    goal_q = np.array([.5, .3, -.6])
    target, tip, _ = chain.point(goal_q, np.eye(4), np.zeros(3))
    result = solve_point(chain, np.zeros(3), np.eye(4), np.zeros(3), None, target, None, iterations=100)
    assert result.error_m < 1e-4


def test_pose_error_is_zero_for_identical_poses_and_small_rotation():
    pose = np.eye(4)
    np.testing.assert_allclose(pose_error(pose, pose), 0)
    turned = np.eye(4)
    turned[:2, :2] = [[math.cos(.1), -math.sin(.1)], [math.sin(.1), math.cos(.1)]]
    np.testing.assert_allclose(pose_error(pose, turned)[3:], [0, 0, .1], atol=1e-9)


class Pad:
    gamepad = type('G', (), dict(root_pose=(0., 0., 0., 1., 0., 0., 0.)))


def test_control_targets_follow_press_tilt_and_pull():
    pad = GamepadGeometry(Pad)
    a, push = pad.target('a', depth=.001)
    np.testing.assert_allclose(a, np.add(CONTROLS['a']['point'], [0, 0, -.001]), atol=1e-7)
    np.testing.assert_allclose(push, [0, 0, -1], atol=1e-4)
    tilted, _ = pad.target('ls', direction=(1., 0.), amount=1.)
    assert tilted[0] > CONTROLS['ls']['point'][0] + .002
    pulled, push = pad.target('rt', amount=1.)
    rest, _ = pad.target('rt')
    assert np.linalg.norm(pulled - rest) > .005 and abs(np.linalg.norm(push) - 1) < 1e-9


def test_game_task_set_is_valid_and_covers_the_requested_operations():
    doc = load_tasks(TASKS)
    steps = [s for i in range(len(doc['tasks'])) for s in task_steps(doc, i, 0.)]
    actions = {(s.action, CONTROLS[s.control]['kind']) for s in steps}
    assert {('press', 'button'), ('hold', 'button'), ('tilt', 'stick'), ('hold', 'trigger'), ('press', 'dpad')} <= actions
    controls = {s.control for s in steps}
    assert {'lb', 'rb', 'l3', 'r3', 'dpad_up', 'dpad_down', 'dpad_left', 'dpad_right', 'lt', 'rt', 'ls', 'rs'} <= controls
    by_task = {}
    for i, task in enumerate(doc['tasks']):
        by_task[task['id']] = task_steps(doc, i, 0.)
    categories = {ev.category(s, by_task[t], CONTROLS) for t, ss in by_task.items() for s in ss}
    assert {'tap', 'hold', 'mash', 'stick_tilt', 'trigger', 'bumper', 'dpad', 'stick_click'} <= categories
    # Both hands at once, and a left-stick tilt while the right thumb presses a face button.
    assert any(a.hand != b.hand and a.start < b.end and b.start < a.end for ss in by_task.values() for a in ss for b in ss)
    assert any(a.control == 'ls' and b.control in 'abxy' and a.start < b.start < a.end
               for ss in by_task.values() for a in ss for b in ss)


@pytest.mark.parametrize('change, message', [
    (lambda s: s.update(finger='index'), 'operated by'),
    (lambda s: s.update(action='tilt'), 'sticks take tilt'),
    (lambda s: s.update(control='warp'), 'unknown control'),
    (lambda s: s.update(t=100.), 'ends after'),
])
def test_invalid_steps_are_rejected(change, message):
    doc = json.loads(TASKS.read_text())
    change(doc['tasks'][0]['steps'][0])
    with pytest.raises(ValueError, match=message):
        validate(doc)


def test_overlapping_steps_of_one_finger_are_rejected_except_a_click_inside_a_tilt():
    doc = json.loads(TASKS.read_text())
    task = doc['tasks'][0]
    base = dict(hand='right', finger='thumb', duration=.3)
    task['steps'] = [dict(base, t=.5, control='a', action='press'), dict(base, t=.6, control='b', action='press')]
    with pytest.raises(ValueError, match='overlapping'):
        validate(doc)
    left = dict(hand='left', finger='thumb')
    task['steps'] = [dict(left, t=.5, control='ls', action='tilt', duration=2., direction='up', amount=.9),
                     dict(left, t=1., control='l3', action='press', duration=.2)]
    validate(doc)


def step(control, action, start, end, **kw):
    side = plan.CONTROL_SIDE[control]
    return Step(0, kw.pop('index', 0), control, side, plan.ASSIGNMENT[side][control], action, start, end, **kw)


def test_press_profile_hovers_presses_and_releases():
    s = step('a', 'press', 1., 1.12)
    hover = plan.finger_target(s.finger, [s], .5, 'a', CONTROLS)
    assert hover['phase'] == 'hover' and hover['depth'] == plan.HOVER_M
    pressed = plan.finger_target(s.finger, [s], 1.08, 'a', CONTROLS)
    assert pressed['phase'] == 'press' and pressed['depth'] == pytest.approx(CONTROLS['a']['travel_m'] + plan.PRESS_EXTRA_M)
    released = plan.finger_target(s.finger, [s], 1.2, 'a', CONTROLS)
    assert released['depth'] == plan.HOVER_M


def test_tilt_lands_first_and_a_nested_click_goes_deeper():
    tilt = step('ls', 'tilt', 1., 3., direction=(0., 1.), amount=.9)
    click = step('l3', 'press', 2., 2.2, index=1)
    landing = plan.finger_target('thumb', [tilt, click], 1. - plan.LAND_S / 2, 'ls', CONTROLS)
    assert landing['phase'] == 'land' and plan.HOVER_M < landing['depth'] < plan.DISH_TILT_M and not landing['rim']
    tilted = plan.finger_target('thumb', [tilt, click], 1.5, 'ls', CONTROLS)
    assert tilted['amount'] == pytest.approx(.9) and tilted['depth'] == plan.DISH_TILT_M and not tilted['rim']
    clicking = plan.finger_target('thumb', [tilt, click], 2.1, 'ls', CONTROLS)
    assert clicking['depth'] == pytest.approx(plan.CLICK_PRESS_M) and clicking['amount'] == pytest.approx(.9)
    assert clicking['step'] is click and not clicking['rim']


def test_side_push_is_horizontal_and_its_contact_turns_with_the_cap():
    pad = GamepadGeometry(Pad)
    c = CONTROLS['ls']
    point, push = pad.rim_target('ls', (0., 1.), 0.)
    assert point[1] == pytest.approx(c['pivot'][1] - c['cap_radius_m']) and c['cap_side_z'][0] < point[2] < c['cap_side_z'][1]
    assert push[1] == pytest.approx(1.) and abs(push[2]) < 1e-9
    tilted, _ = pad.rim_target('ls', (0., 1.), 1.)
    assert tilted[1] > point[1] + .004


def test_trigger_pull_follows_amount():
    s = step('rt', 'hold', 1., 2., amount=.6)
    assert plan.finger_target(s.finger, [s], 1.5, 'rt', CONTROLS)['amount'] == pytest.approx(.6)
    assert plan.finger_target(s.finger, [s], 2.5, 'rt', CONTROLS)['amount'] == 0


def signals_for(times, **channels):
    values = np.zeros((len(times), len(SDL3_NAMES)))
    for name, fn in channels.items():
        values[:, SDL3_NAMES.index(name)] = [fn(t) for t in times]
    return values


def test_scoring_reports_success_latency_and_false_triggers():
    times = np.arange(0, 3, 1 / 60)
    tap = step('a', 'press', 1., 1.12)
    signals = signals_for(times, south=lambda t: 1. if 1.05 <= t < 1.15 else 0.,
                          west=lambda t: 1. if 2. <= t < 2.1 else 0.)
    result = ev.score_step(tap, [tap], times, signals, CONTROLS, AXES)
    assert result['success'] and result['latency_s'] == pytest.approx(times[times >= 1.05][0] - 1.)
    false = ev.false_triggers([tap], times, signals, CONTROLS, AXES, (0., 3.))
    assert [e['control'] for e in false] == ['x']


def test_stick_scoring_uses_the_measured_direction():
    times = np.arange(0, 3, 1 / 60)
    tilt = step('ls', 'tilt', 1., 2., direction=(0., 1.), amount=.8)
    # Pushing up on the gamepad face reads as negative left_y (SDL: +y is down).
    up = signals_for(times, left_y=lambda t: -.8 if 1.1 <= t < 2. else 0.)
    assert ev.score_step(tilt, [tilt], times, up, CONTROLS, AXES)['success']
    right = signals_for(times, left_x=lambda t: .8 if 1.1 <= t < 2. else 0.)
    assert not ev.score_step(tilt, [tilt], times, right, CONTROLS, AXES)['success']


def test_unreleased_hold_and_missed_press_fail():
    times = np.arange(0, 3, 1 / 60)
    hold = step('x', 'hold', 1., 1.5)
    stuck = signals_for(times, west=lambda t: 1. if t >= 1.05 else 0.)
    assert ev.score_step(hold, [hold], times, stuck, CONTROLS, AXES)['reason'] == 'not released in time'
    nothing = signals_for(times)
    assert not ev.score_step(hold, [hold], times, nothing, CONTROLS, AXES)['success']
    summary = ev.summarize([ev.score_step(hold, [hold], times, nothing, CONTROLS, AXES)], [])
    assert summary['categories']['hold']['success_rate'] == 0


def test_leading_contact_puts_the_first_touching_sample_on_target(chain):
    surface = np.array([[0., 0., 0.], [.01, 0., .005], [-.01, .002, .004], [0., .01, .006]])
    push = np.array([0., 0., -1.])
    goal, _ = chain.frames(np.array([.4, .5, -.3]), np.eye(4))
    reached = surface @ goal[:3, :3].T + goal[:3, 3]
    target = reached[np.argmax(reached @ push)]
    result = solve_point(chain, np.array([.3, .4, -.2]), np.eye(4), surface[0], None, target, push,
                         iterations=200, surface=surface)
    tip, _ = chain.frames(result.q, np.eye(4))
    world = surface @ tip[:3, :3].T + tip[:3, 3]
    lowest = world[np.argmax(world @ push)]
    assert result.error_m < 1e-4 and np.linalg.norm(lowest - target) < 1e-4


def test_side_wall_tilt_lands_behind_the_cap(monkeypatch):
    monkeypatch.setattr(plan, 'TILT_SIDE', True)
    tilt = step('ls', 'tilt', 1., 3., direction=(0., 1.), amount=.9)
    landing = plan.finger_target('thumb', [tilt], 1. - plan.LAND_S / 2, 'ls', CONTROLS)
    assert landing['rim'] and plan.RIM_HOVER_M < landing['depth'] < plan.RIM_PUSH_M
    assert plan.finger_target('thumb', [tilt], 1.5, 'ls', CONTROLS)['depth'] == plan.RIM_PUSH_M


@pytest.mark.parametrize('allowed,other_group', [(False, False), (True, False), (False, True)])
def test_same_group_false_press_and_requested_allowance(allowed, other_group):
    times = np.arange(0., 3., .01)
    down = step('dpad_down', 'press', 1., 1.12)
    wrong = 'south' if other_group else 'dpad_right'
    signals = signals_for(times, dpad_down=lambda t: float(1.02 <= t < 1.13),
                          **{wrong: lambda t: float(1.1 <= t < 1.2)})
    steps = [down]
    if allowed:
        steps.append(step('dpad_right', 'press', 1.05, 1.2, index=1))
    result = ev.score_step(down, steps, times, signals, CONTROLS, AXES)
    assert result['category'] == 'dpad'
    assert result['success'] == (allowed or other_group)
    if not allowed and not other_group:
        assert result['failure'] == 'same_group_false'
        assert result['false_controls'] == ['dpad_right']
        assert result['false_times'] == pytest.approx([1.1])
        assert [e['control'] for e in ev.false_triggers(steps, times, signals, CONTROLS, AXES, (0, 3))] == ['dpad_right']


def test_requested_nested_stick_click_is_allowed():
    times = np.arange(0., 3., .01)
    tilt = step('ls', 'tilt', 1., 2., direction=(0., 1.), amount=.8)
    click = step('l3', 'press', 1.3, 1.4, index=1)
    signals = signals_for(times, left_y=lambda t: -.8 if 1.05 <= t < 2. else 0.,
                          left_stick=lambda t: float(1.32 <= t < 1.42))
    assert ev.score_step(tilt, [tilt, click], times, signals, CONTROLS, AXES)['success']
    result = ev.score_step(tilt, [tilt], times, signals, CONTROLS, AXES)
    assert result['failure'] == 'same_group_false'
    assert result['false_controls'] == ['l3']


@pytest.mark.parametrize('failure,control,action,values', [
    ('miss', 'a', 'press', {}),
    ('under_actuated', 'lt', 'hold', {'left_trigger': lambda t: .6 if 1.05 <= t < 2. else 0.}),
    ('not_held', 'a', 'hold', {'south': lambda t: float(1.05 <= t < 1.2)}),
    ('not_released', 'a', 'hold', {'south': lambda t: float(t >= 1.05)}),
    ('wrong_direction', 'ls', 'tilt', {'left_x': lambda t: .8 if 1.05 <= t < 2. else 0.}),
])
def test_failure_codes_priority_and_arm_annotation(failure, control, action, values):
    times = np.arange(0., 3., .01)
    kw = dict(direction=(0., 1.), amount=.8) if action == 'tilt' else {}
    target = step(control, action, 1., 2., **kw)
    signals = signals_for(times, **values)
    result = ev.score_step(target, [target], times, signals, CONTROLS, AXES, arm_state='settle')
    assert result['failure'] == failure
    assert result['arm_not_ready'] is True and result['arm_state'] == 'settle'
    if failure == 'wrong_direction':
        assert result['measured_direction'] == pytest.approx([1., 0.])
    if failure == 'not_held':
        assert result['held_until_s'] == pytest.approx(1.2)
    if failure == 'not_released':
        assert result['release_s'] is None
    # The highest-priority same-group error overrides every existing failure.
    partner = {'a': 'east', 'lt': 'left_shoulder', 'ls': 'left_stick'}[control]
    signals[:, ev.channel(partner)] = (times >= 1.1) & (times < 1.2)
    result = ev.score_step(target, [target], times, signals, CONTROLS, AXES, arm_state='ready')
    assert result['failure'] == 'same_group_false' and result['arm_not_ready'] is False


def test_failure_priority_under_before_hold_before_release_and_direction_before_miss():
    times = np.arange(0., 3., .01)
    target = step('lt', 'hold', 1., 2.)
    low = signals_for(times, left_trigger=lambda t: .6 if 1.05 <= t < 1.1 or t >= 2. else 0.)
    assert ev.score_step(target, [target], times, low, CONTROLS, AXES)['failure'] == 'under_actuated'
    low[:, ev.channel('left_trigger')] *= 1.6
    assert ev.score_step(target, [target], times, low, CONTROLS, AXES)['failure'] == 'not_held'
    tilt = step('ls', 'tilt', 1., 2., direction=(0., 1.), amount=.8)
    for value, expected in [(.39, 'miss'), (.4, 'wrong_direction')]:
        wrong = signals_for(times, left_x=lambda t: value if 1.1 <= t < 1.5 else 0.)
        assert ev.score_step(tilt, [tilt], times, wrong, CONTROLS, AXES)['failure'] == expected
    # A correct onset supersedes an earlier wrong deflection, preserving old signal checks.
    right_then_up = signals_for(times, left_x=lambda t: .8 if 1.05 <= t < 1.1 else 0.,
                               left_y=lambda t: -.8 if 1.1 <= t < 2. else 0.)
    assert ev.score_step(tilt, [tilt], times, right_then_up, CONTROLS, AXES)['failure'] is None


def test_same_group_release_window_next_control_bound_and_hysteresis():
    target = step('dpad_down', 'press', 1., 1.12)
    times = np.array([.95, 1., 1.1, 1.2, 1.3, 1.4, 1.46, 1.48])
    signals = signals_for(times, dpad_down=lambda t: float(t == 1.),
                          dpad_right=lambda t: .6 if t in (1.4, 1.46, 1.48) else .4)
    result = ev.score_step(target, [target], times, signals, CONTROLS, AXES)
    assert result['false_times'] == [1.4]  # .4 is below onset; .6 stays high.
    nxt = step('dpad_down', 'press', 1.3, 1.35, index=1)
    assert ev.score_step(target, [target, nxt], times, signals, CONTROLS, AXES)['success']
    signals[:, ev.channel('dpad_right')] = [0, .6, .4, .6, .2, .6, .6, .6]
    result = ev.score_step(target, [target], times, signals, CONTROLS, AXES)
    assert result['false_times'] == [1., 1.4]


def test_summary_adds_failure_counts_without_replacing_control_categories():
    times = np.arange(0., 3., .01)
    target = step('a', 'press', 1., 1.12)
    results = [ev.score_step(target, [target], times, signals_for(times), CONTROLS, AXES, arm_state=state)
               for state in ('ready', 'moving')]
    summary = ev.summarize(results, [])
    assert summary['categories']['tap']['steps'] == 2
    assert summary['categories']['tap']['failures']['miss'] == 2
    assert summary['categories']['all']['arm_not_ready']['miss'] == 1
    assert summary['failures']['miss'] == 2
    assert sum(summary['failures'].values()) == 2


def test_rescore_script_reproduces_saved_checks_and_splits_arm_states(tmp_path):
    import json
    import runpy
    from pathlib import Path
    script = Path(__file__).parents[1] / 'scripts/tasks/xbox_gamepad_v3_4/rescore_autopilot.py'
    rescore = runpy.run_path(str(script))['rescore']
    recording, output = tmp_path / 'input', tmp_path / 'output'
    recording.mkdir()
    doc = dict(schema='dexhand-autopilot-tasks-v1', name='Fixture', gap_s=1., tasks=[
        dict(id='down', duration=2., steps=[dict(control='dpad_down', hand='left', finger='thumb',
                                              action='press', t=.5, duration=.12)])])
    task_path = tmp_path / 'tasks.json'
    task_path.write_text(json.dumps(doc))
    controls_path = tmp_path / 'controls.json'
    controls_path.write_text(json.dumps(dict(controls=CONTROLS, signal_axes=AXES)))
    times = np.arange(0., 3., .01)
    signals = signals_for(times, dpad_down=lambda t: float(1.02 <= t < 1.13),
                          dpad_right=lambda t: float(1.1 <= t < 1.2))
    np.save(recording / 'signals.npy', np.column_stack([times, signals]))
    target = task_steps(doc, 0, .5)[0]
    legacy = ev._score_signal(target, [target], times, signals, CONTROLS, AXES)
    assert legacy['success']
    (recording / 'results.json').write_text(json.dumps([legacy]))
    (recording / 'arm_states.json').write_text(json.dumps([
        dict(t=0., side='left', state='moving'), dict(t=1., side='left', state='settle'),
        dict(t=1., side='left', state='ready'), dict(t=1.1, side='left', state='moving')]))
    report = rescore(recording, output, task_path, controls_path)
    assert report['legacy_success_reproduced']
    assert report['full']['old_success'] == 1 and report['full']['new_success'] == 0
    assert report['full']['failures']['same_group_false'] == dict(ready=1, arm_not_ready=0)
    assert len(report['sha256']) == 7
    assert json.loads((output / 'results.json').read_text())[0]['arm_state'] == 'ready'


@pytest.mark.parametrize('level,expected', [(.39, 'miss'), (.5, 'under_actuated'), (.74, 'under_actuated'), (.75, None)])
def test_stick_requested_level_splits_under_actuated_from_hold(level, expected):
    times = np.arange(0., 3., .01)
    tilt = step('ls', 'tilt', 1., 2., direction=(0., 1.), amount=1.)
    signals = signals_for(times, left_y=lambda t: -level if 1.05 <= t < 2. else 0.)
    assert ev.score_step(tilt, [tilt], times, signals, CONTROLS, AXES)['failure'] == expected
    if expected is None:
        brief = signals_for(times, left_y=lambda t: -.75 if 1.05 <= t < 1.1 else -.5 if 1.1 <= t < 2. else 0.)
        assert ev.score_step(tilt, [tilt], times, brief, CONTROLS, AXES)['failure'] == 'not_held'


def test_contact_solution_changes_continuously_at_normal_cone(chain):
    """A tiny cone violation must not replace a reached contact with a distant one."""
    q = np.array([.4, .3, -.5])
    local, normal = np.array([.01, .02, .03]), np.array([0., 0., 1.])
    target, tip, _ = chain.point(q, np.eye(4), local)
    n = tip[:3, :3] @ normal
    tangent = np.cross(n, [1., 0., 0.]); tangent /= np.linalg.norm(tangent)
    for angle in (35. - 1e-4, 35. + 1e-4):
        push = math.cos(math.radians(angle)) * n + math.sin(math.radians(angle)) * tangent
        result = solve_point(chain, q, np.eye(4), local, normal, target, push,
                             iterations=1, tolerance_m=1e-8)
        assert result.error_m < 1e-6
