import copy
import json
import math
from pathlib import Path
import numpy as np
import pytest
from dexstation.contracts.versions import SDL3_LAYOUT_ID, SDL3_LAYOUT_V2_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark import scorer
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Event
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import INDICES
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import score_episode, EpisodeScorer
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.signals import translate, normalize_integer, sector
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.matching import match

ROOT=Path(__file__).resolve().parents[1]
CASES=json.loads((ROOT/'src/dexstation/task_plugins/xbox_gamepad_v3_4/data/benchmark/fixture_traces.json').read_text())
COVERAGE={'coverage':['engine_clamp','non_finite','penetration']}


def fixture(case):
    profile=load_profile(case.get('profile','owner-same-group-draft-v1'))
    if 'epsilon' in case: profile['O1']['value']['event_tolerance_s']=case['epsilon']
    end=case.get('end_tick',181)/60
    multiplier=4 if case.get('raw_pulse') else 1
    times=np.arange(case.get('tail_tick',case.get('end_tick',181))*multiplier+1)/(60*multiplier)
    values=np.zeros((len(times),32))
    for control,on,off,value in case['actual']:
        selected=(times>=on/60)&(times<off/60)
        values[np.ix_(selected,INDICES[control])]=value
    if case.get('raw_pulse'): values[(times>=80.25/60)&(times<80.5/60),6]=0
    events=[Event(f's{i}',f'g{on}',c,'tilt' if c in ('ls','rs') else 'pull' if c in ('lt','rt') else 'hold',on/60,off/60,direction,amount) for i,(c,on,off,amount,direction) in enumerate(case['requests'])]
    kwargs=dict(contract_id=SDL3_LAYOUT_ID,fixture=True,end_s=end,y_down=False,physics_rate_hz=60*multiplier,profile=profile,telemetry=COVERAGE,aborted=case.get('aborted',False))
    return events,times,values,kwargs


@pytest.mark.parametrize('contract_id', [SDL3_LAYOUT_V2_ID, 'unknown-layout', None])
def test_rhythm_rejects_unsupported_contract_before_validity_and_translation(monkeypatch, contract_id):
    def unexpected(*args, **kwargs):
        pytest.fail('unsupported contract reached signal processing')

    for name in ('numerical_validity', 'game_stream', 'translate'):
        monkeypatch.setattr(scorer, name, unexpected)
    events, times, values, kwargs = fixture(CASES[0])
    values.fill(0)
    kwargs['contract_id'] = contract_id
    message = f'Legacy rhythm scoring requires contract_id {SDL3_LAYOUT_ID!r}; got {contract_id!r}'
    with pytest.raises(ValueError) as exc:
        score_episode(events, times, values, **kwargs)
    assert str(exc.value) == message
    with pytest.raises(ValueError) as exc:
        EpisodeScorer(events, **kwargs)
    assert str(exc.value) == message


@pytest.mark.parametrize('case',CASES,ids=lambda x:x['id'])
def test_hand_labeled_fixture(case):
    events,t,v,kwargs=fixture(case)
    r=score_episode(events,t,v,**kwargs)
    assert r['versions']['signal_adapter']['id'] == kwargs['contract_id']
    assert [r['event_counts'][k] for k in ('tp','fp','fn')]==case['counts']
    assert [(a['control'],a['kind'],a['sector'],a['time_s']) for a in r['actual_events']]==[(a['control'],a['kind'],a['sector'],a['tick']/60) for a in case['ledger']]
    expected_success=case['success'] if isinstance(case['success'],list) else [case['success']]*len(events)
    assert [s['success'] for s in r['step_results']]==expected_success
    for s in r['step_results']:
        assert set(case['flags'])<=set(s['flags'])
    if 'occupancy' in case: assert r['step_results'][0]['occupancy']==pytest.approx(case['occupancy'])
    if 'max_bad' in case: assert r['step_results'][0]['max_bad_s']==pytest.approx(case['max_bad'])
    if 'extra_cycles' in case: assert r['step_results'][0]['extra_cycles']==case['extra_cycles']
    if 'false_phase' in case:
        false=[a for a in r['actual_events'] if a['false_activation']]
        assert len(false)==1 and false[0]['phase']==case['false_phase']
        if case['id'] in ('F14','F21'): assert false[0]['owner_step_id'] is None
    if 'simultaneous' in case:
        assert r['group_results'][0]['simultaneous']==case['simultaneous']
        assert r['group_results'][0]['common_overlap_s']==pytest.approx(case['overlap'])
    if case['id']=='F02': assert r['step_results'][0]['max_internal_interruption_s']==pytest.approx(1/60)
    if case['id']=='F03': assert r['step_results'][0]['continuous']['angle_signed_mean']['value']==pytest.approx(math.pi/2)
    if case['id']=='F06': assert r['event_counts']['precision'] is None and r['event_counts']['f1']==0
    if case['id']=='F18':
        assert r['physical_diagnostics']['raw_target_extra_edges']['value']==2
        assert r['step_results'][0]['continuous']['raw_max_internal_interruption']['value']==pytest.approx(.25/60)
        assert r['step_results'][0]['continuous']['raw_observed_active_window']['value']==pytest.approx(1)
    if case['id']=='F22': assert r['step_results'][0]['release_evidence']=='unverified'
    if case['id']=='F23': assert r['expected_events'][-1]['evidence']=='unobserved'
    # Replay every case across arbitrary cuts, including pressed intervals.
    acc=EpisodeScorer(events,**kwargs)
    for idx in np.array_split(np.arange(len(t)),7): acc.append(t[idx],v[idx])
    assert acc.finalize()==r


def test_o6_default_and_alternative():
    case=next(c for c in CASES if c['id']=='F24')
    e,t,v,k=fixture(case); k['profile']=load_profile()
    r=score_episode(e,t,v,**k)
    assert r['step_results'][0]['success'] is True
    assert 'other_group_false' in r['step_results'][0]['flags']
    assert r['event_counts']['fp']==2


def test_f02_complete_cycle_variant_and_f20_collapsed_pulses():
    c=copy.deepcopy(CASES[1]); c['actual']=[['a',60,80,1],['a',81,90,1],['a',91,120,1]]
    e,t,v,k=fixture(c); r=score_episode(e,t,v,**k)
    assert (r['event_counts']['fp'],r['step_results'][0]['extra_cycles'])==(4,1)
    c=copy.deepcopy(next(c for c in CASES if c['id']=='F20')); c['actual']=[['a',60,78,1]]
    e,t,v,k=fixture(c); r=score_episode(e,t,v,**k)
    assert [r['event_counts'][x] for x in ('tp','fp','fn')]==[2,0,2]
    assert all(s['success'] is False for s in r['step_results'])


def test_f08_diagonal_variant():
    c=copy.deepcopy(next(c for c in CASES if c['id']=='F08'))
    c['requests'][1][0]='y'; c['actual'][1][0]='y'
    e,t,v,k=fixture(c); assert score_episode(e,t,v,**k)['group_results'][0]['success']


def test_translator_t01_t02_t03_t04():
    p=load_profile(); v=np.zeros((3,32)); t=np.arange(3)/60
    for control,param in [('ls','left_deadzone'),('rs','right_deadzone'),('lt','trigger_threshold')]:
        a=v.copy(); a[:,INDICES[control][0]]=[p['O2']['value'][param],p['O2']['value'][param]+1e-5,p['O2']['value'][param]]
        events=translate(t,a,p)
        assert [(e['kind'],e['time_s']) for e in events]==[('enter' if control in ('ls','rs') else 'down',1/60),('exit' if control in ('ls','rs') else 'up',2/60)]
    theta=np.array([math.pi/8,math.pi/8-1e-6,-math.pi/8]); v[:,0]=.75*np.cos(theta); v[:,1]=.75*np.sin(theta)
    assert [e['sector'] for e in translate(t,v,p)]==[1,1,0]
    assert int(sector(-math.pi/8))==0
    ints=np.zeros((3,32)); ints[:,0]=[-32768,0,32767]; ints[:,1]=32767; ints[:,4]=32767
    normalized=normalize_integer(ints,transport='sdl',y_down=True,profile=p)
    assert normalized[:,0].tolist()==[-1,0,1]
    assert normalized[:,1].tolist()==[-1,-1,-1]
    assert normalized[:,4].tolist()==[1,1,1]


def test_t05_t06_t07():
    c=copy.deepcopy(CASES[0]); c['actual']=[['a',58,120,1]]
    e,t,v,k=fixture(c); r=score_episode(e,t,v,**k)
    assert r['step_results'][0]['success'] and r['timing']['signed_errors_s'][0]==pytest.approx(-2/60)
    for activity in (True,False):
        v=np.zeros_like(v)
        if activity: v[30:31,8]=1
        r=score_episode([],t,v,**k)
        assert r['event_counts']['tp']==r['event_counts']['fn']==0
        assert r['event_counts']['fp']==(2 if activity else 0)
        assert r['event_counts']['f1']==(0 if activity else None)
        assert r['event_counts']['recall'] is None


@pytest.mark.parametrize('id',['V01','V02','V03','V04-instant','V04-sustained','V04-below','V05','V06','V07','V08'])
def test_numerical_validity_fixtures(id):
    e,t,v,k=fixture(CASES[0]); tele=copy.deepcopy(COVERAGE); expected='valid'
    if id=='V02': tele['clamps']=[dict(time_s=80/60,joint='j1',velocity=100,engine_cap=100)]; expected='invalid'
    if id=='V03': tele['fields']={'joint_q':np.array([[0],[float('nan')]])}; tele['times']=[0,.001]; expected='invalid'
    if id.startswith('V04'):
        tele['penetrations']=[dict(pair='hand/gamepad',times=[0,.02,.04],depth_m=[.005,.0,0] if id.endswith('instant') else [.002,.002,0] if id.endswith('sustained') else [.0019]*3)]
        expected='valid' if id.endswith('below') else 'invalid'
    if id=='V06': tele={}; expected='unknown'
    if id=='V07': k['metadata']={'clock_status':'realtime_unverified','mode':'realtime','physics_overruns':1}
    if id=='V08': t=t[:91]; v=v[:91]; k['aborted']=True
    k['telemetry']=tele
    r=score_episode(e,t,v,**k)
    assert r['numerical_validity']['status']==expected
    assert r['coverage']['scheduled_steps']==1
    if expected!='valid': assert r['summary']['official_step_success']==0
    if id in ('V01','V05'): assert r['step_results'][0]['success']
    if id=='V07': assert r['clock_status']=='realtime_unverified'
    if id=='V08': assert r['evidence_status']=='incomplete' and r['coverage']['aborted']


def test_matching_optimizes_cardinality_before_distance_and_ties():
    def ev(id,t): return dict(id=id,control='a',kind='down',sector=None,time_s=t)
    r=[ev('r0',1),ev('r1',1.06)]; a=[ev('a0',.96),ev('a1',1.02)]
    assert match(r,a,.05)==[('r0','a0'),('r1','a1')]
    assert match([ev('r0',1)],[ev('a0',.98),ev('a1',1.02)],.05)==[('r0','a0')]


def test_early_matched_neighbor_is_not_a_false_state():
    # B is permitted to start early when its onset matches. A is still held.
    case=dict(requests=[['a',60,120,1,None],['b',90,120,1,None]],actual=[['a',60,120,1],['b',88,120,1]])
    e,t,v,k=fixture(case); r=score_episode(e,t,v,**k)
    assert all(s['success'] for s in r['step_results'])
    assert r['summary']['false_activations']==0


def test_missing_middle_sample_unsupported_asset_and_mask_does_not_hide_extras():
    e,t,v,k=fixture(CASES[0]); t=np.delete(t,90); v=np.delete(v,90,axis=0)
    r=score_episode(e,t,v,**k)
    assert r['step_results'][0]['outcome']=='unverified'
    e,t,v,k=fixture(CASES[0]); available=np.ones(32,bool); available[6]=False
    r=score_episode(e,t,v,available=available,**k)
    assert r['step_results'][0]['outcome']=='unsupported_asset'
    e,t,v,k=fixture(next(c for c in CASES if c['id']=='F07'))
    mask=np.zeros(32,bool); mask[6:8]=True
    r=score_episode(e,t,v,task_mask=mask,**k)
    assert r['summary']['false_activations']==1 and r['event_counts']['fp']==2


def test_numerical_substep_nonfinite_and_explicit_clamp_precedence():
    e,t,v,k=fixture(CASES[0]); telemetry=dict(COVERAGE,times=[0,.001],qdot=[[0],[100]],engine_caps=[100],explicit_clamp_flags_available=True)
    k['telemetry']=telemetry
    assert score_episode(e,t,v,**k)['numerical_validity']['status']=='valid'
    telemetry['explicit_clamp_flags_available']=False
    assert score_episode(e,t,v,**k)['numerical_validity']['status']=='invalid'
    telemetry=dict(COVERAGE,fields={'optional':None,'contacts':[[0],[float('inf')]]},times=[0,.001]);k['telemetry']=telemetry
    r=score_episode(e,t,v,**k)
    assert r['numerical_validity']['status']=='invalid'
    assert r['numerical_validity']['reasons'][0]['time_s']==.001
    json.dumps(r,allow_nan=False)


def test_v01_v05_physical_diagnostics_do_not_invalidate():
    from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.metrics import metric
    e,t,v,k=fixture(CASES[0]); k['telemetry']=dict(COVERAGE,diagnostics={
        'hardware_speed_peak':metric(20,'rad/s','fixture: hardware cap 10 rad/s, engine cap 100 rad/s'),
        'hardware_speed_exceedance_duration':metric(.1,'s','fixture'),
        'contact_force_peak':metric(1000,'N','fixture: hardware force cap unknown')})
    r=score_episode(e,t,v,**k)
    assert r['numerical_validity']['status']=='valid' and r['summary']['official_step_success']==1
    assert r['physical_diagnostics']['contact_force_peak']['value']==1000


def test_task_owned_gaps_and_initial_idle_and_nearest_rank_median():
    c=dict(requests=[['a',60,120,1,None],['b',180,240,1,None]],actual=[['a',60,120,1],['b',180,240,1],['x',155,156,1]],end_tick=301)
    e,t,v,k=fixture(c)
    k['tasks']=[dict(id='first',start_s=1,end_s=2,step_ids=['s0']),dict(id='second',start_s=3,end_s=4,step_ids=['s1'])]
    r=score_episode(e,t,v,**k)
    assert r['step_results'][0]['success']
    assert r['task_results'][0]['success'] is False
    assert r['task_results'][0]['false_activations']==1
    assert r['task_results'][1]['success']
    c=copy.deepcopy(CASES[0]);c['actual']=[['a',59,120,1]]
    e,t,v,k=fixture(c);r=score_episode(e,t,v,**k)
    assert r['timing']['signed_median_s']==pytest.approx(-1/60)
    assert r['timing']['absolute_median_s']==0


def test_reconstructed_run_cannot_receive_official_credit():
    e,t,v,k=fixture(CASES[0]); k['metadata']=dict(official_validity='not official')
    r=score_episode(e,t,v,**k)
    assert r['step_results'][0]['success'] is True
    assert r['numerical_validity']['status']=='valid'
    assert r['official_validity']=='not official'
    assert r['summary']['official_step_success']==0
    assert not r['summary']['clean_episode_success']
