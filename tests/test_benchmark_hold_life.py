"""Ruling 2: judged-head holds use resetting life on the 60 Hz game stream."""
import numpy as np
import pytest

from dexstation.contracts.versions import SDL3_LAYOUT_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Event
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import score_episode


def score_hold(*, start=1., end=3., active=((1.,3.),), profile=None, source_hz=60):
    times=np.arange(5*source_hz+1)/source_hz
    values=np.zeros((len(times),32))
    for lo,hi in active:
        values[(times>=lo)&(times<hi),6]=1
    return score_episode([Event('s','g','a','hold',start,end,None,None)],times,values,
        contract_id=SDL3_LAYOUT_ID,fixture=True,end_s=5.,y_down=False,physics_rate_hz=source_hz,
        profile=load_profile('owner-same-group-tiers-v1') if profile is None else profile,
        telemetry={'coverage':['engine_clamp','non_finite','penetration']})


def test_late_head_short_hold_has_no_double_penalty():
    # A literal 120 ms scheduled hold; actual head is four game ticks late.
    r=score_hold(end=1.12,active=((1+4/60,68/60),))
    s=r['step_results'][0]
    assert r['event_counts']['tp']==2
    assert s['occupancy']<.5  # Scheduled-window diagnostic is retained.
    assert 'not_held' not in s['flags']
    assert s['success'] is True
    assert s['continuous']['hold_start']['value']==pytest.approx(1+4/60)
    assert s['continuous']['hold_final_life']['value']==1.


@pytest.mark.parametrize('gap,failed',[(.249,False),(.250,True),(.251,True)])
def test_absent_gap_boundary_on_clipped_60hz_stream(gap,failed):
    # The body ends between game ticks. The final clipped interval makes the
    # observed absent duration exactly 249/250/251 ms, with no 1 kHz life clock.
    r=score_hold(end=2+gap,active=((1.,2.),))
    s=r['step_results'][0]
    assert ('not_held' in s['flags']) is failed
    assert s['continuous']['hold_absent_max']['value']==pytest.approx(gap)
    assert s['continuous']['hold_game_rate']['value']==60.


def test_repress_restores_full_life_not_cumulative_budget():
    r=score_hold(active=((1.,1.5),(1.7,2.),(2.2,3.)))
    s=r['step_results'][0]
    # Two 200 ms interruptions total 400 ms, but each re-press resets life.
    assert s['max_internal_interruption_s']==pytest.approx(.2)
    assert 'not_held' not in s['flags']
    assert s['continuous']['hold_final_life']['value']==1.
    assert s['continuous']['hold_min_life']['value']==pytest.approx(.2)
    # Chatter stays an independent failure; resetting life does not hide edges.
    assert s['success'] is False and 'extra_on_target' in s['flags']


def test_let_go_is_latched_even_after_reacquisition():
    r=score_hold(active=((1.,1.5),(1.8,3.)))
    s=r['step_results'][0]
    assert 'not_held' in s['flags']
    assert s['continuous']['hold_let_go_time']['value']==pytest.approx(1.75)
    assert s['continuous']['hold_final_life']['value']==0.


@pytest.mark.parametrize('active',[(),((1.3,3.),)])
def test_unmatched_head_is_miss_without_hold_failure(active):
    r=score_hold(active=active)
    s=r['step_results'][0]
    assert r['onset_counts']['tp']==0
    assert 'miss' in s['flags']
    assert 'not_held' not in s['flags']
    assert s['continuous']['hold_start']['value'] is None
    assert s['continuous']['hold_final_life']['value'] is None


def test_new_hold_does_not_read_retired_occupancy_parameters():
    p=load_profile('owner-same-group-tiers-v1')
    p['O1']['value'].pop('occupancy_min',None)
    p['O1']['value'].pop('interruption_intervals',None)
    assert score_hold(end=1.12,active=((1+4/60,68/60),),profile=p)['step_results'][0]['success']


def test_hold_window_is_profile_driven():
    p=load_profile('owner-same-group-tiers-v1')
    # This also detects a hard-coded 250 ms threshold.
    p['O1']['value']['hold']={'policy':'stepmania-life-v1','window_s':.15,'sampling':'game_stream'}
    r=score_hold(end=2.2,active=((1.,2.),),profile=p)
    assert 'not_held' in r['step_results'][0]['flags']
    assert r['step_results'][0]['continuous']['hold_let_go_time']['value']==pytest.approx(2.15)


def test_life_uses_game_stream_not_raw_physics_pulses():
    # Raw 1 kHz interruptions between game ticks disappear from the game stream.
    baseline=score_hold(source_hz=1000)
    interrupted=score_hold(source_hz=1000,active=((1.,1.501),(1.510,3.)))
    assert interrupted['actual_events']==baseline['actual_events']
    assert interrupted['step_results'][0]['continuous']['hold_final_life']['value']==1.
    assert interrupted['step_results'][0]['continuous']['hold_absent_max']['value']==0.


def test_historical_profiles_keep_scheduled_hold_thresholds():
    for name in ('owner-same-group-draft-v1','all-false-draft-v1'):
        r=score_hold(end=1.12,active=((1+4/60,68/60),),profile=load_profile(name))
        assert 'not_held' in r['step_results'][0]['flags']
        assert not any(k.startswith('hold_') for k in r['step_results'][0]['continuous'])
