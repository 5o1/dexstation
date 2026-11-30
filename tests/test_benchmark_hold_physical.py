"""Owner option C: no release or analog-band tolerance on physics samples."""
from copy import deepcopy
import numpy as np
import pytest
from dexstation.contracts.versions import SDL3_LAYOUT_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Event
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import score_episode


def physical_profile():
    # Inline the policy so these regressions exercise main's scorer, even
    # before the new profile exists. window_s is old-code compatibility bait:
    # C must never read it or accept it as a release allowance.
    p=load_profile('owner-same-group-frozen-candidate-v1')
    p['O1']['value']['hold']={'policy':'physical-every-sample-v1',
        'sampling':'physics_stream','rate_hz':1000,'window_s':.25}
    p['O1']['value'].pop('require_analog_attainment')
    return p


def score(*,control='a',channel=6,start=1.,end=3.,onset=1.,hz=1000,bad=None,drop=None,profile=None,available=None):
    t=np.arange(5001)/1000 if hz==1000 else np.arange(301)/60
    v=np.zeros((len(t),32)); amount=.75 if control in ('ls','lt') else 1.
    v[(t>=onset)&(t<end),channel]=amount
    if bad is not None: v[bad[0],channel]=bad[1]
    if drop is not None: t=np.delete(t,drop); v=np.delete(v,drop,axis=0)
    e=Event('s','g',control,'tilt' if control=='ls' else 'pull' if control=='lt' else 'hold',start,end,'right' if control=='ls' else None,amount if control in ('ls','lt') else None)
    return score_episode([e],t,v,contract_id=SDL3_LAYOUT_ID,fixture=True,end_s=5.,y_down=False,physics_rate_hz=hz,
        profile=physical_profile() if profile is None else profile,available=available,
        telemetry={'coverage':['engine_clamp','non_finite','penetration']})


def test_one_ms_release_fails():
    s=score(bad=(1500,0.))['step_results'][0]
    assert 'not_held' in s['flags']
    assert s['success'] is False


def test_release_hidden_between_game_samples_fails():
    baseline=score(); r=score(bad=(1501,0.))
    assert baseline['actual_events']==r['actual_events']
    s=r['step_results'][0]
    assert 'not_held' in s['flags']
    assert s['success'] is False
    assert s['continuous']['hold_release_max']['value']==pytest.approx(.001)
    assert s['continuous']['hold_release_start']['value']==pytest.approx(1.501)


def test_late_onset_without_release_passes():
    s=score(end=1.12,onset=1.060)['step_results'][0]
    assert s['success'] is True
    assert s['continuous']['hold_start']['value']==pytest.approx(1+4/60)
    assert 'not_held' not in s['flags']


@pytest.mark.parametrize('control,channel,value',[('ls',0,.5),('lt',4,.5)])
def test_one_ms_analog_amount_excursion_fails(control,channel,value):
    s=score(control=control,channel=channel,bad=(1501,value))['step_results'][0]
    assert 'not_held' in s['flags']
    assert s['success'] is False


def test_one_ms_stick_direction_excursion_fails():
    # Still active, wrong sector for exactly one physics sample.
    s=score(control='ls',channel=0,bad=(1501,-.75))['step_results'][0]
    assert 'not_held' in s['flags']


@pytest.mark.parametrize('kwargs',[{'hz':60},{'drop':1501},{'bad':(1501,float('nan'))}])
def test_missing_physics_evidence_is_unknown(kwargs):
    s=score(**kwargs)['step_results'][0]
    assert s.get('hold_result',{}).get('status')=='unknown'
    assert s['success'] is None
    assert s['outcome']=='unverified'
    assert 'not_held' not in s['flags']


def test_release_at_scheduled_end_is_excluded():
    s=score()['step_results'][0]
    assert s['success'] is True
    assert s['hold_result']['status']=='held'
    assert s['continuous']['hold_sample_count']['value']==2000


def test_profile_changes_only_hold_and_its_provenance():
    old=load_profile('owner-same-group-frozen-candidate-v1')
    new=load_profile('owner-same-group-frozen-candidate-v2')
    a=deepcopy(old); b=deepcopy(new)
    for p in (a,b):
        for k in ('id','version','authority'): p.pop(k)
        for k in ('id','version','status','hold_decision'): p['O1'].pop(k)
        p['O1']['value'].pop('hold')
        p['O1']['value'].pop('require_analog_attainment',None)
    assert a==b
    assert 'require_analog_attainment' not in new['O1']['value']
    assert new['O2']['value']['debounce_s']==new['O2']['value']['hysteresis']==0
    assert score(profile=new)['step_results'][0]['success']
    assert 'hold judged on the physical signal' in score(profile=new)['hold_judgment']


def test_physical_report_and_unknown_report_validate_schema():
    import json
    from pathlib import Path
    jsonschema=pytest.importorskip('jsonschema')
    from referencing import Registry, Resource
    folder=Path(__file__).resolve().parents[1]/'docs/benchmark/schemas'
    schemas=[json.loads(p.read_text()) for p in folder.glob('*.json')]
    schema=next(s for s in schemas if s['$id'].endswith('score-report:draft-b0'))
    validator=jsonschema.Draft202012Validator(schema,registry=Registry().with_resources(
        (s['$id'],Resource.from_contents(s)) for s in schemas))
    validator.validate(score())
    validator.validate(score(hz=60))


def test_optional_unsupported_control_keeps_existing_coverage_semantics():
    available=np.ones(32,bool); available[21]=False
    r=score(control='share',channel=21,available=available)
    s=r['step_results'][0]
    assert s['outcome']=='unsupported_asset'
    assert s['hold_result']['status']=='unknown'
    assert s['success'] is None
    assert r['evidence_status']=='complete'
    assert r['coverage']['unsupported_asset_steps']==1
