from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.inputs.registry import get_source
from dexstation.runtime.controller import CollectionOptions
from dexstation.runtime.plugins import task_plugin
from dexstation.task_plugins.xbox_gamepad_v3_4 import cell_state
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.generator import QteSchedule
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial
from dexstation.task_plugins.xbox_gamepad_v3_4.qte_source import QteSource
from dexstation.task_plugins.xbox_gamepad_v3_4.qte_state import QteReplay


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
    assert (str(selected.autopilot_tasks), selected.seed, selected.record) == (default, 1, True)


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


def test_native_clock_and_recorded_event_projection(tmp_path, monkeypatch):
    from dexstation.task_plugins.xbox_gamepad_v3_4 import qte_source
    from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte import legacy
    from dexstation.contracts.versions import SDL3_LAYOUT_ID

    trial = QteTrial('trial', 'a', 'press_n', t_c=.100, T_w=.050, n=1,
                     lead_L=.050, stratum=('easy',))
    schedule = QteSchedule((trial,), .184, 60, 'composed_scene_home', 1,
                           'test', 'development', tuple(CHANNELS), 1, None)
    monkeypatch.setattr(qte_source, 'generate', lambda *args: schedule)
    monkeypatch.setattr(qte_source, 'asset_declarations', lambda pad: dict(
        layout_id=SDL3_LAYOUT_ID, channels=CHANNELS, available_channels=CHANNELS,
        stick_neutral={'left_x':.1, 'right_x':.1}))
    polls = []
    pad = SimpleNamespace(available_mask=np.ones(len(CHANNELS), dtype=bool), values=np.zeros(len(CHANNELS)))
    gamepad = SimpleNamespace(gamepad_state=lambda: pad)
    scene = SimpleNamespace(identity={'code': {'git_commit': 'test'}})
    backend = SimpleNamespace(gamepad=gamepad, _ticks=0, _requested_time=Fraction(0),
        runtime_scene=scene, observe=lambda: None, apply=lambda commands: None)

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
        writer=SimpleNamespace(event=lambda layer, kind, payload: events.append(dict(kind=kind, payload=payload))))
    source = QteSource(options(rate_hz=60))
    get_source('qte').validate(source.options)
    source.attach(backend, session)
    for _ in range(round(source.options.duration * source.options.rate_hz)):
        backend.step(1 / 60)
    assert source.finished and backend._ticks == 184 and source.count == 185
    assert polls[:5] == [0, .017, .034, .050, .067]
    assert (np.load(tmp_path / 'physics_clock.npy')[:, :2] == np.arange(185)[:, None]).all()
    expected = [('qte_reveal', .050), ('qte_window_open', .100), ('qte_window_close', .150),
                ('qte_verdict', .184), ('qte_complete', .184)]
    assert [(e['kind'], e['payload']['sim_time_s']) for e in events[2:]] == expected
    replay = QteReplay(events)
    for tick in (49, 50, 100, 149, 150, 183, 184):
        saved = replay.advance(tick)
        actual = cell_state({'channels': {'qte_clock': [saved.token, tick]}})['qte']
        assert actual['replay']
        assert actual['window_open'] == (100 <= tick < 150)
        assert bool(actual['reveals']) == (tick >= 50)
        assert bool(actual['verdicts']) == (tick == 184)
    assert actual['verdicts'][0]['status'] == 'satisfied'
    assert actual['levels'] == {'easy': {'passed': 1, 'judged': 1}}
    assert replay.advance(50).at(.050)['verdicts'] == []
    source.close()
    assert backend.step == native_step
