from dataclasses import asdict
import json
from types import SimpleNamespace as NS

import numpy as np
import pytest
from xbox_gamepad_physics.vdev import report

from dexstation.backends import registry as backends
from dexstation.contracts.session_options import resolve_task_options
from dexstation.inputs.registry import SourceContext, source_names
from dexstation.profiles.compose import load_task
from dexstation.task_plugins.xbox_gamepad_v3_4 import qte_source, real_qte
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.generator import QteSchedule, generate, load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial
from dexstation.task_plugins.xbox_gamepad_v3_4.qte_state import project
from dexstation.task_plugins.xbox_gamepad_v3_4.real_gamepad import GamepadReader, ScriptedDevice

from test_qte_page import options
from test_qte_real_gamepad import frame, IDENTITY, KEYS, MS


class Controller:
    def __init__(self):
        self.source = self
        self.observed, self.polls, self.finished, self.events = [], [], [], []

    def deliver(self, cues, *, origin_s):
        assert origin_s == 0

    def observe(self, observation):
        self.observed.append(observation)

    def poll(self, now):
        self.polls.append(now)
        self.events.append(dict(channel='right_arm', sequence=len(self.polls), source='ik_autopilot'))
        return ('commands',)

    def drain_events(self):
        events, self.events = self.events, []
        return events

    def finish(self, now):
        self.finished.append(now)


@pytest.fixture
def run(tmp_path, monkeypatch):
    clock = [1000 * MS]
    device = ScriptedDevice(IDENTITY, KEYS, report.ABS_RANGES)
    reader = GamepadReader(device, lambda: clock[0])
    setup = options(output=tmp_path, seed=1)
    task = load_task(setup.task)
    spec = NS(right_arm=NS(home_q=np.zeros(7)), right_hand=NS(home_q=np.zeros(21)))
    scene = NS(spec=spec, task=task, identity={'code': {'git_commit': 'test-rev'}})
    library = NS(sides=dict(left=NS(postures={}), right=NS(postures={'R0': {}})), settle_s=.4,
                 arm_speed_deg_s=30.)
    plan = NS(block=None, length_deg=0., arcs_deg=(), targets=(), to_record=lambda: {
        'kind': 'zero_length', 'length_deg': 0., 'check': 'clear',
        'settle_residual_deg': None, 'settle_residual_reason': 'waiting for settle',
    })
    built = []

    def build(*args, **kwargs):
        built.append(Controller())
        return built[-1]

    original_generate = real_qte.generate

    def short_schedule(seed, profile, split, *, provenance):
        assert provenance == dict(revision='test-rev', controller_revision='test-rev')
        if split != 'development':
            return original_generate(seed, profile, split, provenance=provenance)
        trials = (
            QteTrial('press1', 'a', 'press_n', .100, .050, lead_L=.05, n=1, stratum=('easy',)),
            QteTrial('press2', 'a', 'press_n', .450, .050, lead_L=.05, n=1, stratum=('easy',)),
        )
        return QteSchedule(trials, .8, 60, 'composed_scene_home', seed, 'test', split,
                           profile.available_channels, 1, profile.frozen_controller_revision)

    monkeypatch.setattr(real_qte, 'make_free_controller', build)
    monkeypatch.setattr(real_qte, 'generate', short_schedule)
    driver = real_qte.RealQteDriver(setup, scene, library=library, clock_ns=lambda: clock[0],
                                     plan_path=lambda *_: plan)
    obs = NS(arm_q=[None, np.zeros(7)], hand_q=[None, np.zeros(21)],
             control={part: dict(state='following', reason=None) for part in ('right_arm', 'right_hand')})

    def tick(stamp_ms, *, sync=True):
        clock[0] = stamp_ms * MS
        if sync:
            reader.read_pending()
            obs.gamepad = reader.snapshot()
        driver.observe(obs)
        return driver.poll(-1000.)

    def start():
        assert tick(1001) == ()
        assert driver.phase == 'announce'
        tick(4001)
        assert driver.phase == 'to_start'
        assert tick(4018) == ()
        assert tick(4417) == ()
        assert tick(4418) == ('commands',)
        assert driver.t0_ns == 4418 * MS
        return 4418

    try:
        yield NS(driver=driver, obs=obs, plan=plan, device=device, reader=reader,
                 tick=tick, start=start, built=built, setup=setup, scene=scene)
    finally:
        reader.close()


@pytest.mark.parametrize(('mutate', 'reason', 'sync'), [
    (lambda obs: setattr(obs, 'arm_q', None), 'arm_unmeasured', True),
    (lambda obs: obs.arm_q.__setitem__(1, None), 'arm_unmeasured', True),
    (lambda obs: obs.hand_q.__setitem__(1, None), 'hand_unmeasured:right', True),
    (lambda obs: obs.control['right_hand'].update(state='off'), 'part_not_enabled:right_hand', True),
    (lambda obs: None, 'gamepad_unbound', False),
])
def test_waiting_never_issues_commands(run, mutate, reason, sync):
    mutate(run.obs)
    assert run.tick(1001, sync=sync) == ()
    assert run.driver.phase == 'waiting'
    assert reason in run.driver.reasons
    assert project()['real']['reasons'] == run.driver.reasons
    assert not run.built


def test_waits_for_sync_capability_and_clear_path(run):
    run.obs.gamepad = run.reader.snapshot()
    assert run.tick(1001, sync=False) == ()
    assert 'gamepad_not_synced' in run.driver.reasons
    run.reader.read_pending()
    run.obs.gamepad = run.reader.snapshot()
    run.obs.gamepad['available_mask'][6] = False
    assert run.tick(1002, sync=False) == ()
    assert 'gamepad_controls_missing:[a]' in run.driver.reasons

    run.plan.block = NS(side='right', link='palm', obstacle='gamepad')
    assert run.tick(1003) == ()
    assert run.driver.reasons == ['start_path_blocked:right:palm:gamepad']
    assert not run.built
    run.plan.block = None
    run.tick(1004)
    assert run.driver.phase == 'announce'
    assert len(run.built) == 1


def test_announcement_and_settle_restart_on_motion(run):
    assert run.tick(1001) == ()
    assert run.tick(4000) == ()
    assert run.driver.phase == 'announce'
    [hand] = run.tick(4001)
    assert hand.side == 'right'
    assert run.driver.phase == 'to_start'
    assert run.tick(4018) == ()
    run.obs.arm_q[1][0] = np.radians(.11)
    assert run.tick(4400) == ()
    assert run.tick(4418) == ()
    assert run.tick(4817) == ()
    assert run.driver.t0_ns is None
    assert run.tick(4818) == ('commands',)
    status = run.driver.status_fields()['qte_real']
    assert status['state'] == 'running' and status['now_s'] == 0
    assert status['t0_monotonic_ns'] == 4818 * MS and status['ledger_synced_age_ms'] == 1
    assert status['device']['product'] == IDENTITY['product']
    assert status['start']['settle_residual_deg']['right'][0] == pytest.approx(.11)
    assert status['aborted_reason'] is None
    assert run.driver.drain_events()[0]['source'] == 'qte'


def test_deliveries_verdict_sync_complete_and_fallback(run, tmp_path):
    t0 = run.start()
    run.tick(t0 + 49)
    assert not run.driver.deliveries
    run.tick(t0 + 57)
    [delivery] = run.driver.deliveries
    assert delivery['nominal_reveal_s'] == .05
    assert delivery['delivered_s'] == .057
    run.device.push(frame((t0 + 120) * MS, (report.EV_KEY, report.BTN_SOUTH, 1)))
    run.device.push(frame((t0 + 161) * MS, (report.EV_KEY, report.BTN_SOUTH, 0)))
    run.tick(t0 + 167)
    run.tick(t0 + 184, sync=False)
    assert not run.driver.state.verdicts
    run.tick(t0 + 185)
    assert run.driver.state.verdicts['press1']['status'] == 'satisfied'
    run.tick(t0 + 600)
    assert run.tick(t0 + 800) == ()
    assert run.driver.complete and run.driver.phase == 'complete'
    assert run.tick(t0 + 801) == ()
    assert len(run.built) == 1
    assert run.built[0].finished == [.8]
    events = [json.loads(line) for line in (tmp_path / 'qte_events.jsonl').read_text().splitlines()]
    assert events[0]['kind'] == 'qte_session'
    assert events[0]['payload']['monotonic_ns'] == t0 * MS
    assert [e['payload']['sim_time_s'] for e in events if e['kind'] == 'qte_verdict'] == [.185, .6]
    assert events[-1]['kind'] == 'qte_complete'
    assert np.load(tmp_path / 'signals.npy').shape == (801, 33)
    assert (tmp_path / 'gamepad_events.npy').is_file()
    assert (tmp_path / 'gamepad_gaps.json').is_file()
    assert json.loads((tmp_path / 'score.json').read_text())['observer'] == 'os_input_stream'


@pytest.mark.parametrize(('cause', 'state', 'phase'), [
    ('part_error', 'error', 'announce'),
    ('part_halted', 'disconnected', 'to_start'),
    ('part_halted', 'off', 'running'),
    ('measured_stale', None, 'running'),
    ('gamepad_lost', None, 'announce'),
    ('gamepad_lost', None, 'running'),
])
def test_abort_is_terminal_with_open_platform_interval(run, tmp_path, cause, state, phase):
    events = []
    run.driver.attach_session(NS(writer=NS(event=lambda *event: events.append(event))))
    if phase == 'announce':
        run.tick(1001)
        stamp = 1030
    elif phase == 'to_start':
        run.tick(1001)
        run.tick(4001)
        stamp = 4018
    else:
        t0 = run.start()
        run.tick(t0 + 250)
        stamp = t0 + 300
    if state is not None:
        run.obs.control['right_arm'].update(state=state, reason='test gate')
    elif cause == 'measured_stale':
        run.obs.arm_q[1] = None
    else:
        import errno
        run.device.push(errno.ENODEV)
    assert run.tick(stamp) == ()
    assert run.driver.complete and run.driver.phase == 'aborted'
    assert run.driver.aborted_reason == cause
    assert run.tick(stamp + 100) == ()
    assert not (tmp_path / 'qte_events.jsonl').exists()
    assert events[-1][:2] == ('task', 'qte_complete')
    data = json.loads((tmp_path / 'score.json').read_text())
    assert data['aborted_reason'] == cause
    assert data['platform_validity']['invalid_intervals'][0]['end_sim_time_s'] is None
    assert all(cause in trial['reasons'] for trial in data['void_trials'])
    assert [trial['id'] for trial in data['void_trials']] == (
        ['press2'] if phase == 'running' else ['press1', 'press2'])


def test_real_registry_and_option_resolution(monkeypatch, run):
    backend = backends.BackendEntry('qte_test_backend', lambda *_: None, modes=('real_robot',))
    monkeypatch.setitem(backends._ENTRIES, backend.name, backend)
    monkeypatch.setattr(qte_source, '_load_free_library', lambda: run.driver.library)
    monkeypatch.setattr(real_qte, '_load_free_library', lambda: run.driver.library)
    assert 'qte' in source_names(mode='real_robot')
    assert 'ik_autopilot' not in source_names(mode='real_robot')
    selection = options(backend=backend.name, clock=None, rate_hz=2)
    qte_source.validate_options(selection)
    assert selection.rate_hz == 60 and selection.seed == 1 and selection.duration is None
    assert isinstance(qte_source.make_source(SourceContext(selection, None, None, run.scene, None)),
                      real_qte.RealQteDriver)
    declarations = run.scene.task['session_options']
    real = resolve_task_options(declarations, {}, source='qte', mode='real_robot')
    assert real == dict(real_controller='free', qte_split='development', qte_frozen_controller_revision='')
    sim = resolve_task_options(declarations, {}, source='qte', mode='simulation')
    assert sim == dict(controller='legacy', qte_split='development', qte_frozen_controller_revision='')
    for mode, invalid in [('simulation', {'real_controller': 'free'}), ('real_robot', {'controller': 'free'})]:
        with pytest.raises(ValueError, match='does not apply'):
            resolve_task_options(declarations, invalid, source='qte', mode=mode)
    assert next(p for p in run.scene.task['panes'] if p['id'] == 'qte')['modes'] == [
        'simulation', 'real_robot']
    assert next(p for p in run.scene.task['panes'] if p['id'] == 'qte_replay')['modes'] == [
        'simulation']


def test_both_drivers_use_the_generator_frozen_revision_validation(run, monkeypatch):
    run.driver.task_options['qte_split'] = 'held_out'
    with pytest.raises(ValueError, match='held-out seeds must be recorded with a frozen controller revision'):
        run.tick(1001)
    available = run.reader.snapshot()['device']['available_channels']
    monkeypatch.setattr(qte_source, 'asset_declarations', lambda gamepad: dict(
        available_channels=available, layout_id='sdl3-gamepad-core-v2', channels=available,
        stick_neutral=dict(left_x=.02, right_x=.02)))
    driver = qte_source.QteSource(run.setup, run.scene, task_options={'qte_split': 'held_out'})
    with pytest.raises(ValueError, match='held-out seeds must be recorded with a frozen controller revision'):
        driver.attach(NS(gamepad=None), None)


def test_development_schedule_is_unchanged(run, monkeypatch, tmp_path):
    monkeypatch.setattr(real_qte, 'generate', generate)
    original_profile = load_profile(run.reader.snapshot()['device']['available_channels'])
    expected = json.dumps(generate(1, original_profile, 'development').to_record(), indent=2) + '\n'
    run.tick(1001)
    assert (tmp_path / 'schedule.json').read_text() == expected
