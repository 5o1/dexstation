import ast
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.backends.channel_types import channel_type
from dexstation.contracts.versions import GAMEPAD_CHANNEL_KIND, SDL3_LAYOUT_ID
from dexstation.inputs.registry import get_source
from dexstation.profiles.compose import load_task
from dexstation.runtime.controller import CollectionController, CollectionOptions, _TaskReplay
from dexstation.runtime.plugins import task_plugin
from dexstation.task_plugins import xbox_gamepad_v3_4 as gamepad_task
from dexstation.task_plugins.xbox_gamepad_v3_4 import cell_state, replay_event, replay_reset
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.generator import QteSchedule
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial
from dexstation.task_plugins.xbox_gamepad_v3_4.gamepad_types import _tick_listeners, _observe_gamepad


def options(**kwargs):
    return CollectionOptions(**(dict(backend='sapien', source='qte', output=Path('.'), duration=None,
        clock='lockstep', workbench='ar5_08_g20_bench_bimanual', task='xbox_gamepad_v3_4') | kwargs))


def test_qte_registry_defaults_and_options():
    entry = get_source('qte')
    assert entry.capabilities.task_declared
    assert (entry.capabilities.clock, entry.capabilities.default_clock) == ('simulation', 'lockstep')
    assert entry.required_workbenches == ['ar5_08_g20_bench_bimanual']
    plugin = task_plugin('xbox_gamepad_v3_4')
    default = plugin.default_task_set('qte')
    assert Path(default).name == 'qte-v3.json'
    assert default in plugin.task_sets('qte')
    selected = options()
    entry.validate(selected)
    assert (str(selected.autopilot_tasks), selected.seed, selected.record) == (default, 1, False)
    # Recording follows the operator's choice; the source never turns it on.
    chosen = options(record=True)
    entry.validate(chosen)
    assert chosen.record is True


@pytest.mark.parametrize('kwargs, message', [
    ({'seed': True}, 'session seed'),
    ({'seed': -1}, 'session seed'),
    ({'autopilot_tasks': Path('/tmp/qte-v3.json')}, 'listed by the task'),
    ({'clock': 'realtime'}, 'lockstep'),
    ({'motion_profile': 'legacy'}, 'station motion profile'),
])
def test_qte_rejects_incompatible_options(kwargs, message):
    with pytest.raises(ValueError, match=message):
        get_source('qte').validate(options(**kwargs))


def test_empty_listener_registry_returns_the_original_gamepad_values():
    reads = []

    def gamepad_state():
        reads.append('state')
        return SimpleNamespace(values=np.arange(32, dtype=float), available_mask=np.arange(32) % 2)

    def joint_positions():
        reads.append('joints')
        return {'button_a': .01}

    obj = SimpleNamespace(gamepad=SimpleNamespace(
        gamepad_state=gamepad_state, joint_positions=joint_positions))
    assert not _tick_listeners
    assert _observe_gamepad(SimpleNamespace(), obj, None, None) == dict(
        values=[float(i) for i in range(32)], available_mask=[bool(i % 2) for i in range(32)],
        control_joint_positions={'button_a': .01})
    assert reads == ['state', 'joints'] and not _tick_listeners


def test_source_listener_lifecycle_on_early_stop_and_error(tmp_path, monkeypatch):
    for error in (None, RuntimeError('step failed'), None):
        controller = CollectionController(options(output=tmp_path))

        def setup(entry, capabilities, progress):
            assert not _tick_listeners
            controller.source = entry.factory(SimpleNamespace(scene=object(), options=controller.options))
            assert _tick_listeners == {controller.source.observe_tick}
            return ()

        def run_steps(*args):
            if error is not None:
                raise error

        monkeypatch.setattr(controller, '_setup_run', setup)
        monkeypatch.setattr(controller, '_run_steps', run_steps)
        if error is None:
            controller.run()
        else:
            with pytest.raises(RuntimeError, match='step failed'):
                controller.run()
        assert not _tick_listeners


def test_native_clock_and_replay_hook_projection(tmp_path, monkeypatch):
    from dexstation.task_plugins.xbox_gamepad_v3_4 import qte_source
    from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte import legacy

    task = load_task('xbox_gamepad_v3_4')
    assert task['observations'] == [dict(name='gamepad', kind=GAMEPAD_CHANNEL_KIND, object='gamepad')]
    observer = channel_type(GAMEPAD_CHANNEL_KIND)
    trial = QteTrial('trial', 'a', 'press_n', t_c=.100, T_w=.050, n=1,
                     lead_L=.050, stratum=('easy',))
    schedule = QteSchedule((trial,), .184, 60, 'composed_scene_home', 1,
                           'test', 'development', tuple(CHANNELS), 1, None)
    monkeypatch.setattr(qte_source, 'generate', lambda *args, **kwargs: schedule)
    monkeypatch.setattr(qte_source, 'asset_declarations', lambda pad: dict(
        layout_id=SDL3_LAYOUT_ID, channels=CHANNELS, available_channels=CHANNELS,
        stick_neutral={'left_x':.1, 'right_x':.1}))
    polls = []
    pad = SimpleNamespace(available_mask=np.ones(len(CHANNELS), dtype=bool), values=np.zeros(len(CHANNELS)))
    gamepad = SimpleNamespace(gamepad_state=lambda: pad, joint_positions=lambda: {'button_a': .01})
    obj = SimpleNamespace(gamepad=gamepad)
    scene = SimpleNamespace(task=task, identity={'code': {'git_commit': 'test'}})

    class Backend(SimpleNamespace):
        pass

    backend = Backend(gamepad=gamepad, _ticks=0, _requested_time=Fraction(0),
        runtime_scene=scene, apply=lambda commands: None)

    def observe_gamepad(backend):
        return observer.observe_sapien(backend, obj, None, None, {})

    backend.observe = lambda: observe_gamepad(backend)

    def native_step(dt):
        assert dt == .001
        backend._ticks += 1
        backend._requested_time += Fraction(1, 1000)
        pad.values[CHANNELS.index('south')] = .120 <= backend._ticks / 1000 < .160

    backend.step = native_step
    controller = SimpleNamespace(deliver=lambda cues, origin_s: None, observe=lambda obs: None,
        poll=lambda now: polls.append(now) or (), source=SimpleNamespace(drain_events=lambda: []))
    monkeypatch.setattr(legacy, 'make_legacy_controller', lambda *args, **kwargs: controller)
    events = []
    session = SimpleNamespace(output=tmp_path, record_inputs=lambda events: None,
        meta={'input_source': {'kind': 'qte'}},
        writer=SimpleNamespace(event=lambda layer, kind, payload: events.append(dict(kind=kind, payload=payload))))
    backend.control_gate = SimpleNamespace(session=session)
    entry = get_source('qte')
    selected = options(rate_hz=60)
    entry.validate(selected)
    source = entry.factory(SimpleNamespace(scene=scene, options=selected))
    assert _tick_listeners == {source.observe_tick}
    assert backend.observe() == dict(values=[0.] * 32, available_mask=[True] * 32,
                                     control_joint_positions={'button_a': .01})
    assert source.backend is backend and backend._ticks == 0
    for _ in range(round(source.options.duration * source.options.rate_hz)):
        backend.step(1 / 60)
        signals = backend.observe()
    task_status = {'channels': {'gamepad': signals}}
    assert source.finished and backend._ticks == 200 and source.count == 185
    live = cell_state(task_status)['qte']
    assert live['complete'] and live['now_s'] == .184 and not live['replay']
    assert polls[:5] == [0, .017, .034, .050, .067]
    assert (np.load(tmp_path / 'physics_clock.npy')[:, :2] == np.arange(185)[:, None]).all()
    expected = [('qte_reveal', .050), ('qte_window_open', .100), ('qte_window_close', .150),
                ('qte_verdict', .184), ('qte_complete', .184)]
    assert [(e['kind'], e['payload']['sim_time_s']) for e in events[2:]] == expected
    source.close()
    assert backend.step == native_step
    assert not _tick_listeners
    replay = Backend(_ticks=5000)
    ctx = SimpleNamespace(backend=replay, replay_event=replay_event, replay_reset=replay_reset)
    journal = SimpleNamespace(meta={}, events=events)
    timeline = _TaskReplay(ctx, journal, recording_origin=0.0, replay_origin=5.0, cycle_s=None)
    assert cell_state(task_status) == {'signals': task_status['channels']}
    for tick in (49, 50, 100, 149, 150, 183, 184):
        replay._ticks = 5000 + tick
        timeline.advance(replay._ticks / 1000)
        actual = cell_state(task_status)['qte']
        assert actual['replay']
        assert actual['now_s'] == pytest.approx(tick / 1000)
        assert actual['window_open'] == (100 <= tick < 150)
        assert bool(actual['reveals']) == (tick >= 50)
        assert bool(actual['verdicts']) == (tick == 184)
    assert actual == dict(live, replay=True)
    assert actual['verdicts'][0]['status'] == 'satisfied'
    assert actual['levels'] == {'easy': {'passed': 1, 'judged': 1}}
    assert actual['false_presses'] == []
    assert not _tick_listeners
    replay_reset(ctx)
    assert cell_state(task_status) == {'signals': task_status['channels']}


@pytest.mark.parametrize('next_tick', [1000, 1500], ids=['rewind', 'loop'])
def test_replay_boundaries_clear_projection(next_tick):
    class Backend(SimpleNamespace):
        pass

    opening = dict(duration_s=.4, sim_time_s=.1, audio=True)
    wrong = {'control': 'rb', 'time_s': .35}
    events = [dict(kind='action', payload=dict(sim_time_s=0.)),
              dict(kind='qte_session', payload=opening),
              dict(kind='qte_verdict', payload=dict(sim_time_s=.4, trial_id='q',
                                                   level='easy', status='failed',
                                                   diagnostics={'wrong_control_edges': [wrong]})),
              dict(kind='qte_complete', payload=dict(sim_time_s=.4))]
    journal = SimpleNamespace(meta={'audio_available': False}, events=events)
    backend = Backend(_ticks=1400)
    ctx = SimpleNamespace(backend=backend, replay_event=replay_event, replay_reset=replay_reset)
    timeline = _TaskReplay(ctx, journal, recording_origin=0., replay_origin=1., cycle_s=.5)
    timeline.advance(1.4)
    completed = cell_state({})['qte']
    assert completed['complete'] and completed['verdicts']
    assert completed['false_presses'] == [wrong]
    assert completed['audio'] is False and opening['audio'] is True
    backend._ticks = next_tick
    timeline.advance(next_tick / 1000)
    assert cell_state({}) == {'signals': {}}
    backend._ticks += 100
    timeline.advance(backend._ticks / 1000)
    restarted = cell_state({})['qte']
    assert restarted['now_s'] == pytest.approx(.1)
    assert not restarted['complete'] and not restarted['verdicts'] and not restarted['false_presses']
    assert not _tick_listeners
    replay_reset(ctx)


def test_verdict_event_carries_scorer_wrong_control_edges():
    from dexstation.task_plugins.xbox_gamepad_v3_4.qte_source import QteSource

    edge = {'control': 'b', 'time_s': .125}
    outcomes = {
        'wrong': dict(status='failed', flags=['wrong_control_edges'],
                      diagnostics=dict(wrong_control_edges=[edge])),
        'clean': dict(status='satisfied', flags=[], diagnostics=dict(wrong_control_edges=[])),
    }
    source = object.__new__(QteSource)
    emitted = []
    source.emit = lambda kind, tick, **payload: emitted.append(payload)
    for name, outcome in outcomes.items():
        source.score = lambda trials, end_s, outcome=outcome: dict(trials=[outcome])
        trial = SimpleNamespace(id=name, control='a', stratum=('easy',), episode=1)
        source.verdict(trial, 200)
    source.score = lambda trials, end_s: {}
    source.verdict(SimpleNamespace(id='void', control='a', stratum=('easy',), episode=1), 200)
    assert [(row['reason'], row['diagnostics']) for row in emitted] == [
        ('Wrong control', {'wrong_control_edges': [edge]}),
        ('', {'wrong_control_edges': []}),
        ('Evidence error', {'wrong_control_edges': []}),
    ]


def test_task_package_has_no_replay_file_reader_references():
    root = Path(gamepad_task.__file__).parent
    for path in root.rglob('*.py'):
        tree = ast.parse(path.read_text(encoding='utf-8'))
        assert not any(
            (isinstance(node, ast.Name) and node.id == 'observe_replay')
            or (isinstance(node, ast.Attribute) and node.attr == 'observe_replay')
            or (isinstance(node, ast.alias) and node.name == 'observe_replay')
            or (isinstance(node, ast.FunctionDef) and node.name == 'observe_replay')
            for node in ast.walk(tree)
        ), path
