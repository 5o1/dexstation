"""Opt-in small archived-array replay; never contacts a station or runs physics.

Set BENCHMARK_ARCHIVE_INPUTS to an scp-populated directory. Legacy labels are
used only by the unchanged legacy scorer. New scoring requires a separate
external benchmark-task.json or the owner-authorized N1 reconstruction.
The reconstructed 4.466 s origin is labeled not official; labels only check it.
"""
import hashlib
import json
import os
from pathlib import Path
import time
import numpy as np
import pytest
from dexstation.contracts.versions import SDL3_LAYOUT_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.signals import game_stream,translate
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import score_episode
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.legacy import started_task_prefix,check_archived_step_times
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import INDICES
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.metrics import metric
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import digest
from dataclasses import asdict


@pytest.mark.parametrize('name,expected_legacy',[('baseline-final130',41),('dpad-final130',56)])
def test_archived_small_array_replay(name,expected_legacy):
    if 'BENCHMARK_ARCHIVE_INPUTS' not in os.environ: pytest.skip('opt-in archived station arrays not configured')
    root=Path(os.environ['BENCHMARK_ARCHIVE_INPUTS']); directory=root/name
    started=time.perf_counter()
    data=np.load(directory/'signals.npy',allow_pickle=False)
    original=json.loads((directory/'results.json').read_text())
    doc=json.loads((directory/'schedule.json').read_text())
    geometry=json.loads((directory/'geometry.json').read_text())
    # These two archived fixtures were captured with the v1 asset release.
    assert geometry['source']['package'] == 'xbox_gamepad_physics==0.4.3'
    # This is intentionally the existing scorer, with its own label-based
    # inclusion set. Labels never flow into the benchmark task/event compiler.
    from dexstation.task_plugins.xbox_gamepad_v3_4 import autopilot_eval
    from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_tasks import task_steps
    hashes=json.loads((directory/'source_sha256.json').read_text())
    scorer_path=Path(autopilot_eval.__file__)
    assert hashlib.sha256(scorer_path.read_bytes()).hexdigest()==hashes['src/dexstation/task_plugins/xbox_gamepad_v3_4/autopilot_eval.py']
    public_path=root/'legacy_public_autopilot_eval.py'
    if public_path.exists():
        import runpy
        public_scorer=runpy.run_path(str(public_path))['score_step']
    else: public_scorer=None
    legacy=[]; public=[]
    for r in original:
        ti,si=map(int,r['step'].split('.'))
        origin=r['start']-doc['tasks'][ti]['steps'][si]['t']
        steps=task_steps(doc,ti,origin)
        if public_scorer is not None: public.append(public_scorer(steps[si],steps,data[:,0],data[:,1:],geometry['controls'],geometry['signal_axes']))
        legacy.append(autopilot_eval.score_step(steps[si],steps,data[:,0],data[:,1:],geometry['controls'],geometry['signal_axes']))
    assert len(legacy)==87 and sum(r['success'] for r in legacy)==expected_legacy
    if public_scorer is not None:
        assert hashlib.sha256(public_path.read_bytes()).hexdigest()=='b3ea11c37b4c31aaeb9b5671dc59cf2234bfd2347e7c2591b63c5507f2035a40'
        assert len(public)==87 and sum(r['success'] for r in public)==(57 if name=='baseline-final130' else 66)
    assert data.shape==(7800,33)
    raw=data[:,1:].copy();raw[:,[1,3]]*=-1  # geometry's explicit signal_axes signs
    profile=load_profile(); gt,gv,_=game_stream(data[:,0],raw,130.,profile)
    ledger=translate(gt,gv,profile,end_s=130.)
    replay=load_profile('legacy-n1-replay-r1')
    events,tasks,end_s=started_task_prefix(doc,origin_s=replay['origin']['value_s'],
                                          capture_end_s=float(data[-1,0]),tail_s=profile['O5']['value']['tail_s'])
    consistency=check_archived_step_times(original,events,tolerance_s=replay['consistency']['tolerance_s'])
    assert consistency['checked_steps']==87 and consistency['passed']
    assert len(events)==90 and len(tasks)==16
    assert sum(e.start_s>=data[-1,0] for e in events)==1
    consistency_path=directory/'benchmark-clock-consistency.json'
    consistency_path.write_text(json.dumps(consistency,indent=2)+'\n')
    schedule=dict(origin=replay['origin'],prefix=replay['prefix'],capture_end_s=float(data[-1,0]),
                  reference_end_s=end_s,events=[asdict(e) for e in events],tasks=tasks)
    schedule_path=directory/'benchmark-reconstructed-schedule.json'
    schedule_path.write_text(json.dumps(schedule,indent=2)+'\n')
    available=np.zeros(32,bool)
    for control in geometry['controls']: available[list(INDICES[control])]=True
    metadata=dict(official_validity='not official',physics_rate_hz=replay['physics_rate_hz'],
                  source_stream_label='archived 60 Hz observations; physics-rate signals unavailable',
                  mode='lockstep',observation_track='privileged_simulation',sim_to_real='simulation_only',
                  versions=dict(cue_clock=dict(id='legacy-controller-started-reconstructed',sha256=digest(replay),source=replay['origin']['label'])),
                  artifacts=[dict(role=role,path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest())
                             for role,path in [('signals',directory/'signals.npy'),('legacy_catalog',directory/'schedule.json'),
                                               ('reconstructed_schedule',schedule_path),('clock_consistency',consistency_path)]])
    diagnostics=dict(legacy_timeline_origin=metric(replay['origin']['value_s'],'s',replay['origin']['label']),
                     archived_clock_checked_steps=metric(consistency['checked_steps'],'steps','Ruling 1 consistency check'),
                     archived_clock_max_start_error=metric(consistency['max_start_error_s'],'s','Ruling 1 consistency check'),
                     archived_clock_max_end_error=metric(consistency['max_end_error_s'],'s','Ruling 1 consistency check'),
                     recorded_source_rate=metric(replay['capture_rate_hz'],'Hz','archived observations, not raw physics telemetry'))
    new_scores={}
    for option in ('owner-same-group-draft-v1','all-false-draft-v1'):
        p=load_profile(option)
        report=score_episode(events,data[:,0],data[:,1:],contract_id=SDL3_LAYOUT_ID,end_s=end_s,y_down=True,
                             physics_rate_hz=replay['capture_rate_hz'],profile=p,tasks=tasks,
                             available=available,task_mask=available,telemetry=dict(diagnostics=diagnostics),
                             metadata=metadata,run_id=name)
        assert report['official_validity']=='not official'
        assert report['numerical_validity']['status']=='unknown'
        assert report['coverage']['scheduled_steps']==90
        assert report['summary']['official_step_success']==0
        assert report['versions']['cue_clock']['source']==replay['origin']['label']
        path=directory/(option+'.score.json');path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        new_scores[option]=dict(report=str(path),counts=report['event_counts'],summary=report['summary'],
                               official_validity=report['official_validity'],
                               same_group_false_steps=sum('same_group_false' in s['flags'] for s in report['step_results']),
                               other_group_false_steps=sum('other_group_false' in s['flags'] for s in report['step_results']),
                               unverified_steps=report['coverage']['unverified_steps'])
    result=dict(archive=name,legacy_variant='failure_categories',legacy_scorer_sha256=hashlib.sha256(scorer_path.read_bytes()).hexdigest(),legacy_success=sum(r['success'] for r in legacy),legacy_scheduled=len(legacy),legacy_inclusion='Archived controller result list only; benchmark does not reuse this inclusion set.',source_shape=list(data.shape),first_sample_s=float(data[0,0]),last_sample_s=float(data[-1,0]),source_interval_min_s=float(np.diff(data[:,0]).min()),source_interval_max_s=float(np.diff(data[:,0]).max()),game_events_without_task_alignment=len(ledger),game_activations_without_task_alignment=sum(e['kind'] in ('down','enter') for e in ledger),new_scores=new_scores,wall_s=time.perf_counter()-started)
    result['reconstruction']=dict(origin=replay['origin'],official_validity='not official',prefix=replay['prefix'],scheduled_steps=len(events),reference_end_s=end_s,consistency={k:v for k,v in consistency.items() if k!='rows'})
    result['public_legacy']=dict(revision='bed423c8450ad4181c538c5e281e4bef0108293d',scorer_sha256=hashlib.sha256(public_path.read_bytes()).hexdigest() if public_scorer is not None else None,success=sum(r['success'] for r in public) if public_scorer is not None else None,scheduled=len(public) if public_scorer is not None else None,unavailable_reason=None if public_scorer is not None else 'unchanged public scorer source not supplied')
    (directory/'benchmark-replay-summary.json').write_text(json.dumps(result,indent=2)+'\n')
    assert result['wall_s']<10, 'Move arithmetic exceeding a few seconds to the locked station workflow'
