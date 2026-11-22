"""Opt-in small archived-array replay; never contacts a station or runs physics.

Set BENCHMARK_ARCHIVE_INPUTS to an scp-populated directory. Legacy labels are
used only by the unchanged legacy scorer. New scoring requires a separate
external benchmark-task.json; it never infers an epoch from legacy results.
"""
import hashlib
import json
import os
from pathlib import Path
import time
import numpy as np
import pytest
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.signals import game_stream,translate
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import score_episode
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.tasks import events_from_task,validate_task


@pytest.mark.parametrize('name,expected_legacy',[('baseline-final130',41),('dpad-final130',56)])
def test_archived_small_array_replay(name,expected_legacy):
    if 'BENCHMARK_ARCHIVE_INPUTS' not in os.environ: pytest.skip('opt-in archived station arrays not configured')
    root=Path(os.environ['BENCHMARK_ARCHIVE_INPUTS']); directory=root/name
    started=time.perf_counter()
    data=np.load(directory/'signals.npy',allow_pickle=False)
    original=json.loads((directory/'results.json').read_text())
    doc=json.loads((directory/'schedule.json').read_text())
    geometry=json.loads((directory/'geometry.json').read_text())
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
    new_scores={}
    for option in ('owner-same-group-draft-v1','all-false-draft-v1'):
        task_path=directory/'benchmark-task.json'
        if not task_path.exists():
            new_scores[option]=dict(report=None,unavailable_reason='No evaluator-owned absolute task clock or finite external schedule; controller labels excluded as required.')
            continue
        external=json.loads(task_path.read_text()); p=load_profile(option)
        validate_task(external,p); events,angles,tasks=events_from_task(external)
        report=score_episode(events,data[:,0],data[:,1:],end_s=external['end_s'],y_down=True,physics_rate_hz=60,profile=p,angles=angles,tasks=tasks,run_id=name)
        path=directory/(option+'.score.json');path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        new_scores[option]=dict(report=str(path),counts=report['event_counts'],summary=report['summary'])
    result=dict(archive=name,legacy_variant='failure_categories',legacy_scorer_sha256=hashlib.sha256(scorer_path.read_bytes()).hexdigest(),legacy_success=sum(r['success'] for r in legacy),legacy_scheduled=len(legacy),legacy_inclusion='Archived controller result list only; benchmark does not reuse this inclusion set.',source_shape=list(data.shape),first_sample_s=float(data[0,0]),last_sample_s=float(data[-1,0]),source_interval_min_s=float(np.diff(data[:,0]).min()),source_interval_max_s=float(np.diff(data[:,0]).max()),game_events_without_task_alignment=len(ledger),game_activations_without_task_alignment=sum(e['kind'] in ('down','enter') for e in ledger),new_scores=new_scores,wall_s=time.perf_counter()-started)
    result['public_legacy']=dict(revision='bed423c8450ad4181c538c5e281e4bef0108293d',scorer_sha256=hashlib.sha256(public_path.read_bytes()).hexdigest() if public_scorer is not None else None,success=sum(r['success'] for r in public) if public_scorer is not None else None,scheduled=len(public) if public_scorer is not None else None,unavailable_reason=None if public_scorer is not None else 'unchanged public scorer source not supplied')
    (directory/'benchmark-replay-summary.json').write_text(json.dumps(result,indent=2)+'\n')
    assert result['wall_s']<10, 'Move arithmetic exceeding a few seconds to the locked station workflow'
