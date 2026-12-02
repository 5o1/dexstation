from fractions import Fraction
import json

import pytest

from dexstation.recording.episode import FILES
from dexstation.contracts.session_clock import ClockStats
from dexstation.runtime.loop import RealtimeSchedule
from session_helpers import session_for


def test_exact_deadlines_and_lag_with_fake_clock():
    now_ns = 10_000_000_000
    schedule = RealtimeSchedule(now_ns, 5., 50)
    stats = ClockStats('test')
    assert schedule.period == Fraction(1, 50)

    now_ns = schedule.deadline(1)
    first = schedule.sample(1, now_ns, now_ns + 20_000_000, 5., 5.02, {})
    assert first['tick_compute_s'] == pytest.approx(.02)
    assert first['lag_s'] == pytest.approx(.02)
    assert not first['deadline_missed']  # equality at the one-period threshold
    stats.add(first)

    now_ns = schedule.deadline(2)
    second = schedule.sample(2, now_ns, now_ns + 20_000_001, 5.02, 5.04, {'left_arm':.007})
    assert second['deadline_missed']
    stats.add(second)

    now_ns = schedule.deadline(3) + 1
    third = schedule.sample(3, now_ns, now_ns + 20_000_000, 5.04, 5.06, {'left_arm':.028})
    stats.add(third)
    assert stats.summary()['command_age_s']['mean'] == pytest.approx(.0175)
    assert stats.validity() == dict(run_id='test', status='invalid', ticks=3, deadline_misses=2,
        invalid_intervals=[dict(reason='realtime_deadline_miss', count=2, first_tick=2,
                               last_tick=3, start_sim_time_s=5.02, end_sim_time_s=5.06)])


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
    sample = schedule.sample(1, 20_000_000, 41_000_000, 0., .02, {'left_arm':.005})
    session.record_clock_tick(sample)
    session.finish()

    meta = json.loads((path/FILES['episode']).read_text())
    assert meta['session']['clock'] == 'realtime'
    assert meta['platform_validity']['run_id'] == meta['episode_id']
    assert meta['platform_validity']['deadline_misses'] == 1
    assert meta['realtime_metrics']['control_ticks']['lag_s']['max'] == pytest.approx(.021)
    assert json.loads((path/'workbench'/FILES['events']).read_text()) == dict(kind='clock_tick', payload=sample)
    session.control_log.close()
