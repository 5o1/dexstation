from fractions import Fraction
import json

import pytest

from dexstation.recording.episode import FILES, read_episode_manifest
from dexstation.contracts.session_clock import ClockStats
from dexstation.runtime.loop import RealtimeSchedule
from session_helpers import session_for
from helpers import load_schema, validate_instance


def test_fake_clock_rebases_after_slow_ticks_and_never_catches_up():
    schedule = RealtimeSchedule(0, 5., 50)
    stats = ClockStats('test', 2)  # short intervals make the summary boundary visible
    assert schedule.period == Fraction(1, 50)

    now_ns = schedule.deadline(schedule.origin_ns)
    starts = []
    for tick, compute_ns in enumerate((5_000_000, 120_000_000, 5_000_000, 5_000_000), 1):
        starts.append(now_ns)
        finished_ns = now_ns + compute_ns
        paced_ns = max(schedule.deadline(now_ns), finished_ns)
        stats.add(schedule.sample(tick, now_ns, finished_ns, paced_ns,
                                  5. + (tick-1)*.02, 5. + tick*.02, {}))
        now_ns = paced_ns

    assert starts == [20_000_000, 40_000_000, 160_000_000, 180_000_000]
    assert all((start / 1e9) >= tick*.02 for tick, start in enumerate(starts, 1))
    assert stats.validity() == dict(run_id='test', status='valid', ticks=4, invalid_intervals=[])
    scale = stats.time_scale()
    assert scale['mean'] == pytest.approx(.08 / .18)
    assert scale['min'] == pytest.approx(1/6)
    assert scale['p5'] == pytest.approx(1/6 + .15*(1 - 1/6))
    assert [(v['first_tick'], v['last_tick']) for v in scale['intervals']] == [(1, 2), (3, 4)]
    assert [v['mean'] for v in scale['intervals']] == pytest.approx([.04/.14, 1.])


def test_episode_carries_clock_validity_and_tick_journal(tmp_path, monkeypatch):
    from dexstation.recording import session as module

    class SavePool:
        def __init__(self, **kwargs):
            pass

        def submit(self, *args):
            return None

    monkeypatch.setattr(module, 'ProcessPoolExecutor', SavePool)
    session = session_for(tmp_path/'session-clock')
    session.meta['session'] = dict(clock='realtime')
    session.control(dict(action='start'))
    path = session.writer.path
    schedule = RealtimeSchedule(0, 0., 50)
    sample = schedule.sample(1, 20_000_000, 41_000_000, 41_000_000, 0., .02, {'left_arm':.005})
    session.record_clock_tick(sample)
    session.finish()

    meta = json.loads((path/FILES['episode']).read_text())
    assert meta['session']['clock'] == 'realtime'
    assert meta['platform_validity']['run_id'] == meta['episode_id']
    assert meta['platform_validity']['status'] == 'valid'
    assert meta['time_scale']['mean'] == pytest.approx(.02 / .021)
    assert meta['time_scale']['intervals'][0]['ticks'] == 1
    assert meta['realtime_metrics']['control_ticks']['tick_compute_s']['max'] == pytest.approx(.021)
    validate_instance(meta, load_schema('episode'))
    assert json.loads((path/'workbench'/FILES['events']).read_text()) == dict(kind='clock_tick', payload=sample)
    session.control_log.close()


def test_legacy_deadline_accounting_is_read_without_invalidating_old_episode(tmp_path):
    path = tmp_path / FILES['episode']
    original = dict(format='dexhand-episode-v3', platform_validity=dict(
        status='invalid', ticks=2, deadline_misses=1, invalid_intervals=[
            dict(reason='realtime_deadline_miss', first_tick=2, last_tick=2, count=1)]))
    path.write_text(json.dumps(original))
    read = read_episode_manifest(tmp_path)
    assert read['platform_validity'] == dict(status='valid', ticks=2, invalid_intervals=[],
        legacy_deadline_accounting=dict(count=1, intervals=[dict(first_tick=2, last_tick=2, count=1)]))
    assert json.loads(path.read_text()) == original
    original['platform_validity']['invalid_intervals'].append(dict(reason='session_failure', first_tick=3))
    path.write_text(json.dumps(original))
    read = read_episode_manifest(tmp_path)
    assert read['platform_validity']['status'] == 'invalid'
    assert read['platform_validity']['invalid_intervals'] == [dict(reason='session_failure', first_tick=3)]
