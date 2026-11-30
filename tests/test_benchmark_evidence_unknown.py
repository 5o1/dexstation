"""Evidence controls change one condition at a time; main ad10f08 must fail."""
import json
from pathlib import Path
from copy import deepcopy
import numpy as np
import pytest
from dexstation.contracts.versions import SDL3_LAYOUT_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import score_episode, digest
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Event
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.physical.evidence import load_evidence

PHYSICAL=('hardware_speed_peak','hardware_speed_exceedance_duration','joint_margin',
          'contact_force_peak','contact_impulse','forbidden_contact_duration',
          'drive_tracking_error','penetration_peak')


def inputs():
    t=np.arange(301)/60; v=np.zeros((301,32)); v[(t>=1)&(t<2),6]=1
    profile=load_profile()
    # Isolate episode, adapter, clock and publication checks from V04. This
    # test-only contract requires no penetration detector; production does.
    profile['O3']['value']['required_diagnostics']=['engine_clamp','non_finite']
    profile['O9']['value']['required_physical_fields']=list(PHYSICAL)
    telemetry=dict(coverage=['engine_clamp','non_finite','penetration'],native_clock_complete=True,
        diagnostics={k:dict(value=0.,unit='fixture',source='analytic control',unavailable_reason=None) for k in PHYSICAL})
    kw=dict(contract_id=SDL3_LAYOUT_ID,end_s=5.,y_down=False,physics_rate_hz=60,profile=profile,
        available=np.ones(32,bool),task_mask=np.ones(32,bool),telemetry=telemetry,
        metadata=dict(mode='lockstep',clock_status='lockstep',observation_track='privileged_simulation',
            condition=dict(mode='preview',lead_s=None,window_s=1.,cue_rate_hz=60.),
            wall_elapsed_s=1.,deadline_misses=0,physics_overruns=0))
    return [Event('s','g','a','hold',1.,2.,None,None)],t,v,kw


def run(kw_change=None):
    e,t,v,kw=inputs()
    if kw_change: kw_change(kw)
    return score_episode(e,t,v,**kw)


def test_abort_with_complete_looking_prefix_gets_no_official_credit():
    control=run(); r=run(lambda k:k.update(aborted=True))
    assert control['summary']['official_step_success']==1.
    assert r['step_results']==control['step_results']
    assert r['summary']['official_step_success']==0.
    assert r['summary']['valid_only_step_success'] is None
    assert r['summary']['task_success']==0.
    assert not r['summary']['clean_episode_success']


def test_unavailable_competing_same_group_channel_is_unverified():
    control=run(); r=run(lambda k:k['available'].__setitem__(7,False))
    assert control['step_results'][0]['success'] is True
    assert r['step_results'][0]['outcome']=='unverified'
    assert r['summary']['official_step_success']==0.


def test_native_clock_gates_summary_with_distinct_reason():
    control=run()
    r=run(lambda k:k['telemetry'].update(native_clock_complete=False,evidence_reasons=['native_clock_nonunit_step']))
    assert r['numerical_validity']['status']=='valid'
    assert r['evidence_status']=='incomplete'
    assert r['summary']['official_step_success']==0.
    assert not r['summary']['clean_episode_success']
    assert any(x['code']=='native_clock_nonunit_step' for x in r['evidence_reasons'])
    assert control['summary']['clean_episode_success']


@pytest.mark.parametrize('channel,value',[(0,-1.001),(1,1.001),(4,-.001),(5,1.001),(6,1.001)])
def test_per_channel_range_fault_withholds_credit(channel,value):
    e,t,v,kw=inputs(); v[90,channel]=value
    r=score_episode(e,t,v,**kw)
    assert r['physical_diagnostics']['input_range_violations']['value']==1
    assert r['summary']['official_step_success']==0.
    assert r['evidence_status']=='incomplete'


def test_legal_diagonal_is_not_a_range_fault():
    e,t,v,kw=inputs(); v[90,:2]=1.
    r=score_episode(e,t,v,**kw)
    assert r['physical_diagnostics']['input_range_violations']['value']==0
    assert r['evidence_status']=='complete'


@pytest.mark.parametrize('field',PHYSICAL)
@pytest.mark.parametrize('absent',[False,True])
def test_missing_or_null_required_publication_field_prevents_complete(field,absent):
    e,t,v,kw=inputs()
    if absent: del kw['telemetry']['diagnostics'][field]
    else: kw['telemetry']['diagnostics'][field]['value']=None
    r=score_episode(e,t,v,**kw)
    assert r['step_results'][0]['success'] is True
    assert r['evidence_status']=='incomplete'
    assert r['summary']['official_step_success']==0.


def test_unavailable_timing_is_null_with_reason_and_protocol_is_unknown():
    e,t,v,kw=inputs(); kw['metadata']={}
    r=score_episode(e,t,v,**kw)
    for key in ('wall_elapsed_s','deadline_misses','physics_overruns'):
        assert r['timing'][key] is None
        assert r['timing']['unavailable_reasons'][key]
    assert r['protocol']['condition'] is None
    assert r['protocol']['observation_track'] is None
    assert r['protocol']['mode'] is None
    assert r['clock_status'] is None
    assert r['summary']['official_step_success']==0.


@pytest.mark.parametrize('mask',['available','task_mask'])
def test_production_requires_actual_masks(mask):
    e,t,v,kw=inputs(); del kw[mask]
    r=score_episode(e,t,v,**kw)
    assert r['summary']['official_step_success']==0.
    assert r['evidence_status']=='incomplete'


def test_manifold_coverage_name_cannot_certify_penetration_and_fault_prevails():
    e,t,v,kw=inputs(); kw['profile']=load_profile()
    control=score_episode(e,t,v,**kw)
    assert control['numerical_validity']['status']=='unknown'
    assert control['step_results'][0]['success'] is True
    assert control['summary']['official_step_success']==0.
    kw['telemetry']['clamps']=[dict(time_s=1.5,joint='rt',velocity=100.,engine_cap=100.)]
    assert score_episode(e,t,v,**kw)['numerical_validity']['status']=='invalid'
    kw['telemetry'].pop('clamps'); kw['telemetry']['fields']={'witness':[[float('inf')]]}
    kw['telemetry']['times']=[0.]
    assert score_episode(e,t,v,**kw)['numerical_validity']['status']=='invalid'


def evidence_files(path):
    n=6; raw=np.zeros((n,33)); raw[:,0]=np.arange(n)*.001
    for key,a in dict(signals=raw,qpos=np.zeros((n,1)),qvel=np.zeros((n,1)),
        reference=np.zeros((n,1)),body_pose=np.zeros((n,1,7)),force=np.zeros((n,5)),
        numerical=np.zeros((n,3)),contact_min_separation=np.zeros(n),engine_caps=np.array([100.]),
        physics_clock=np.c_[np.arange(n),np.arange(n),np.arange(n)*.001],
        contacts=np.array([[1,0,-.001,*([0.]*9)],[4,0,.001,*([0.]*9)]])).items(): np.save(path/(key+'.npy'),a)
    for name,value in {'execution.json':dict(captured_samples=n,recorded_grid_complete=True,evidence_complete=True,aborted=False),
        'physical-layout.json':dict(physics_dt=.001),
        'contact-pairs.json':[dict(id=0,shapes=['a','b'])]}.items(): (path/name).write_text(json.dumps(value))


def test_unreported_depth_is_masked_not_zero(tmp_path):
    evidence_files(tmp_path)
    _,_,_,_,_,tele=load_evidence(tmp_path); pair=tele['penetrations'][0]
    assert 'penetration' not in tele['coverage']
    assert np.array_equal(pair['observed'],[False,True,False,False,True,False])
    assert np.isnan(pair['depth_m'][~pair['observed']]).all()
    assert pair['depth_m'][1]==.001 and pair['depth_m'][4]==0.


def test_loader_propagates_native_clock_even_with_complete_caller_rows(tmp_path):
    evidence_files(tmp_path)
    clock=np.load(tmp_path/'physics_clock.npy'); clock[3,1]=2; np.save(tmp_path/'physics_clock.npy',clock)
    run,_,_,_,_,tele=load_evidence(tmp_path)
    assert not run['evidence_complete']
    assert tele['native_clock_complete'] is False
    assert 'native_clock_nonunit_step' in tele['evidence_reasons']


def test_tier_semantic_revisions_have_distinct_identity():
    post=load_profile('owner-same-group-tiers-v1')
    assert post['version']==2
    pre=load_profile('owner-same-group-tiers-pre-ruling2-v1')
    assert pre['id']!=post['id'] and digest(pre)!=digest(post)
    assert 'hold' not in pre['O1']['value']
    assert post['O1']['value']['hold']['window_s']==.25


def test_profile_declared_additional_field_is_required():
    e,t,v,kw=inputs()
    kw['profile']['O9']['value']['required_physical_fields']=['custom_measurement']
    r=score_episode(e,t,v,**kw)
    assert r['evidence_status']=='incomplete'
    assert any(x['field']=='physical_diagnostics.custom_measurement' for x in r['evidence_reasons'])


def test_null_required_metric_record_is_unknown():
    e,t,v,kw=inputs(); kw['telemetry']['diagnostics']['contact_force_peak']=None
    r=score_episode(e,t,v,**kw)
    assert r['evidence_status']=='incomplete'
    assert r['physical_diagnostics']['contact_force_peak']['value'] is None


@pytest.mark.parametrize('fault',['truncated','declared'])
def test_native_clock_cannot_recover_from_incomplete_records(tmp_path,fault):
    evidence_files(tmp_path)
    if fault=='truncated':
        np.save(tmp_path/'physics_clock.npy',np.load(tmp_path/'physics_clock.npy')[:-1])
    else:
        p=tmp_path/'execution.json'; run=json.loads(p.read_text())
        run['physics_clock_complete']=False; p.write_text(json.dumps(run))
    run,_,_,_,_,tele=load_evidence(tmp_path)
    assert not run['evidence_complete']
    assert not tele['native_clock_complete']


def test_aborted_group_receives_no_official_group_credit():
    e,t,v,kw=inputs();v[(t>=1)&(t<2),7]=1
    e.append(Event('s2','g','b','hold',1.,2.,None,None))
    control=score_episode(e,t,v,**kw)
    aborted=score_episode(e,t,v,aborted=True,**kw)
    assert control['summary']['group_success']==1.
    assert aborted['group_results']==control['group_results']
    assert aborted['summary']['group_success']==0.
