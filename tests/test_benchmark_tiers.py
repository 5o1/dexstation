"""Timing tiers use profile values and the existing absolute comparison tolerance."""

import numpy as np
import pytest

from dexstation.contracts.versions import SDL3_LAYOUT_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import INDICES
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.matching import match
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Event
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import score_episode


def score(onset_error=0., release_error=0., *, profile=None, control='a'):
    # Actual edges lie exactly on the 60 Hz grid. Shift references to exercise
    # non-grid timing boundaries without inventing a different sampling rate.
    times=np.arange(301)/60
    values=np.zeros((len(times),32))
    values[np.ix_((times>=1)&(times<3),INDICES[control])]=[1,0] if control=='ls' else 1
    event=Event('s','g',control,'tilt' if control=='ls' else 'hold',
                1-onset_error,3-release_error,'right' if control=='ls' else None,
                1. if control=='ls' else None)
    return score_episode([event],times,values,contract_id=SDL3_LAYOUT_ID,fixture=True,end_s=5.,y_down=False,physics_rate_hz=60,
                         telemetry={'coverage':['engine_clamp','non_finite','penetration']},
                         profile=load_profile('owner-same-group-tiers-v1') if profile is None else profile)


@pytest.mark.parametrize('sign',[-1,1])
@pytest.mark.parametrize('boundary,tier',[(.0225,'W1'),(.045,'W2'),(.09,'W3'),(.135,'W4'),(.18,'W5')])
@pytest.mark.parametrize('excess',[0.,.5e-12,2e-12])
def test_tier_boundaries(sign,boundary,tier,excess):
    r=score(sign*(boundary+excess))
    onset=[a for a in r['actual_events'] if a['kind']=='down'][0]
    expected=tier
    if excess>1e-12:
        expected={'W1':'W2','W2':'W3','W3':'W4','W4':'W5','W5':None}[tier]
    assert onset['timing_tier']==expected
    assert r['onset_counts']['tp']==int(expected is not None)
    assert sum(r['timing']['tier_counts']['onsets'].values())==int(expected is not None)
    if expected: assert r['timing']['tier_counts']['onsets'][expected]==1
    if expected is not None:
        assert 'miss' not in r['step_results'][0]['flags']
        assert ('timing_error' in r['step_results'][0]['flags'])==(boundary+excess>.09+1e-12)
    elif sign<0:
        assert 'miss' in r['step_results'][0]['flags']


def test_quantized_onset_matches_and_hold_starts_at_judged_head():
    r=score(4/60)  # 66.7 ms, outside the historical 50 ms association.
    assert r['event_counts']['tp']==2
    assert r['timing']['tier_counts']['onsets']['W3']==1
    assert r['timing']['tier_counts']['releases']['W1']==1
    assert 'timing_error' not in r['step_results'][0]['flags']
    assert r['step_results'][0]['success'] is True
    assert 'not_held' not in r['step_results'][0]['flags']
    assert r['step_results'][0]['continuous']['hold_start']['value']==1.
    old=score(4/60,profile=load_profile())
    assert old['event_counts']['tp']==1
    assert 'tier_counts' not in old['timing']


@pytest.mark.parametrize('control',['a','ls'])
def test_w4_w5_onsets_are_tp_but_fail_timing(control):
    r=score(-.12,profile=None,control=control)
    assert r['event_counts']['tp']==2
    assert r['step_results'][0]['occupancy']==pytest.approx(1.)
    assert r['step_results'][0]['flags']==['timing_error']
    assert r['step_results'][0]['primary_failure']=='timing_error'
    assert r['step_results'][0]['success'] is False


def test_profile_values_drive_tiers_and_step_onset_gate():
    p=load_profile('owner-same-group-tiers-v1')
    p['O1']['value']['event_tiers_s']['W1']=.03
    assert score(-.025,profile=p)['actual_events'][0]['timing_tier']=='W1'
    p['O1']['value']['edge_on_time_tier']='W4'
    assert score(-.12,profile=p)['step_results'][0]['success'] is True


@pytest.mark.parametrize('sign',[-1,1])
@pytest.mark.parametrize('boundary,tier',[(.09,'W3'),(.18,'W5')])
@pytest.mark.parametrize('excess',[0.,.5e-12,2e-12])
def test_release_tiers_and_association_boundaries(sign,boundary,tier,excess):
    r=score(release_error=sign*(boundary+excess))
    if excess>1e-12: tier='W4' if tier=='W3' else None
    assert r['actual_events'][-1]['timing_tier']==tier
    assert r['offset_counts']['tp']==int(tier is not None)
    assert sum(r['timing']['tier_counts']['releases'].values())==int(tier is not None)
    assert ('timing_error' in r['step_results'][0]['flags'])==(boundary+excess>.09+1e-12)
    if sign>0:
        assert ('not_released' in r['step_results'][0]['flags'])==(boundary+excess>.09+1e-12)


def test_widening_changes_assignment_without_reusing_actual_events():
    def ev(i,t): return dict(id=i,control='a',kind='down',sector=None,time_s=t)
    refs=[ev('r0',1.),ev('r1',1.16)]
    actual=[ev('a0',.90),ev('a1',1.02)]
    old=load_profile()['O1']['value']['event_tolerance_s']
    new=load_profile('owner-same-group-tiers-v1')['O1']['value']['event_tolerance_s']
    assert match(refs,actual,old)==[('r0','a1')]
    for _ in range(3):
        pairs=match(refs,actual,new)
        assert pairs==[('r0','a0'),('r1','a1')]
        assert len({a for _,a in pairs})==len(pairs)
        assert len({r for r,_ in pairs})==len(pairs)


def test_optional_schema_fields_keep_old_reports_valid():
    from test_benchmark_generator import schemas,validate_schema
    docs,registry=schemas()
    schema=next(d for d in docs if d['$id'].endswith('score-report:draft-b0'))
    validate_schema(score(),schema,registry)
    validate_schema(score(profile=load_profile()),schema,registry)


def test_early_w3_preguard_and_o6_global_false_activations():
    from test_benchmark_scorer import fixture
    case=dict(requests=[['a',60,120,1,None]],
              actual=[['a',55,120,1],['lb',90,91,1]])
    events,times,values,kwargs=fixture(case)
    kwargs['profile']=load_profile('owner-same-group-tiers-v1')
    r=score_episode(events,times,values,**kwargs)
    assert r['step_results'][0]['success'] is True
    assert r['step_results'][0]['flags']==['other_group_false']
    assert r['summary']['false_activations']==1
    assert r['event_counts']['fp']==2
    assert r['actual_events'][0]['timing_tier']=='W3'
    # An unrequested face button is in the target's same false-press group.
    case['actual'][1][0]='b'
    events,times,values,kwargs=fixture(case)
    kwargs['profile']=load_profile('owner-same-group-tiers-v1')
    r=score_episode(events,times,values,**kwargs)
    assert r['step_results'][0]['success'] is False
    assert 'same_group_false' in r['step_results'][0]['flags']
    assert r['summary']['false_activations']==1
