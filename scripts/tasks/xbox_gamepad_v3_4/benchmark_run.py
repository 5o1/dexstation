#!/usr/bin/env python3
"""One finite lockstep legacy-controller episode, or saved-evidence scoring."""
import argparse
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import runpy
import subprocess
import time
from types import SimpleNamespace

import numpy as np

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Condition, Event
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.runner import Episode, Schedule, run_episode
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.runner.legacy_controller import ExternalTimeline, LegacyController
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.physical.evidence import PhysicalEvidence, load_evidence
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import (
    declared_contract_id, digest, require_v1_contract, score_episode,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.legacy import events_from_legacy
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.tasks import validate_task, events_from_task


ROOT = Path(__file__).resolve().parents[3]
PLUGIN = ROOT/'src/dexstation/task_plugins/xbox_gamepad_v3_4'


def save(path, value):
    Path(path).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')


def file_digest(path):
    value=hashlib.sha256()
    with Path(path).open('rb') as source:
        for block in iter(lambda:source.read(1024*1024),b''):value.update(block)
    return value.hexdigest()


def profile_records(profiles):
    return [dict(id=p['id'],sha256=digest(p)) for p in profiles]


def compile_task(path, legacy_origin, end=None, *, profiles):
    doc = json.loads(path.read_text())
    angles = None
    if isinstance(doc,list):
        events = [Event(**e) for e in doc]
        if end is None:
            raise ValueError('Event lists require --end-s')
        tasks = [dict(id='episode',start_s=0,end_s=end,step_ids=[e.id for e in events])]
    elif doc.get('schema_version') == 'gamepad-task-draft-b0':
        for profile in profiles:
            validate_task(doc,profile)
        events,angles,tasks = events_from_task(doc)
        end = doc['end_s']
    else:
        if legacy_origin is None:
            raise ValueError('legacy catalogs require --legacy-origin-s')
        doc = dict(doc,benchmark_clock=dict(origin_s=legacy_origin,cycles=1))
        events = events_from_legacy(doc)
        tasks, start = [],legacy_origin
        for ti,task in enumerate(doc['tasks']):
            tasks.append(dict(id='c0:t'+str(ti),start_s=start,end_s=start+task['duration'],
                              step_ids=[f'c0:t{ti}:s{si}' for si in range(len(task['steps']))]))
            start += task['duration']+doc.get('gap_s',1.)
        minimum_end = max(max(e.end_s for e in events),tasks[-1]['end_s'])+max(p['O5']['value']['tail_s'] for p in profiles)
        end = math.ceil(minimum_end*1000-1e-9)/1000 if end is None else end
    return doc, events, angles, tasks, end


def simulate(args):
    from dexstation.backends.sapien_physics import CollectionSapienBackend
    from dexstation.control.joint_motion import load_profile as motion_profile
    from dexstation.contracts.takeover import FakeTakeover
    from dexstation.profiles.compose import compose,load_workbench,load_task
    from dexstation.runtime.controller import ControlGate, flatten_observation
    from dexstation.control.workspace_limits import load_limits
    from dexstation.model.mechanics import mechanics_snapshot
    from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import IkAutopilotSource
    import importlib.metadata

    doc,events,angles,tasks,end = compile_task(args.task,args.legacy_origin_s,args.end_s,profiles=args.profiles)
    if args.condition == 'no_preview' and args.lead_s is None:
        raise ValueError('no_preview requires --lead-s')
    condition = Condition('preview',window_s=args.window_s) if args.condition=='preview' else Condition('no_preview',lead_s=args.lead_s)
    schedule = Schedule(tuple(events),end,args.pre_roll_s)
    args.output.mkdir(parents=True,exist_ok=False)
    scene = compose(load_workbench(args.workbench),load_task(PLUGIN/'data/task.json'),'sapien',seed=0)
    setup_at = time.perf_counter()
    backend = CollectionSapienBackend(scene,work_dir=args.output/'physics',render=False,
        motion_profile=motion_profile('station'),environment_collisions=True,gamepad_collisions=True,
        resource_root=args.resources)
    decisions = None
    try:
        require_v1_contract(backend.gamepad_signals.get('gamepad', {}).get('layout_id'))
        decisions = (args.output/'admission.jsonl').open('w')
        limits = load_limits(scene.limits_path,scene).with_task_keep_out(scene.task['keep_out'])
        session = SimpleNamespace(control_log=decisions,writer=None,last_sim_time_s=0.)
        gate = ControlGate(scene,backend,session,limits,FakeTakeover())
        backend.motion.admission = gate.admit_targets
        timeline = ExternalTimeline(origin_s=args.pre_roll_s,end_s=end)
        source = IkAutopilotSource(scene.spec,None,scene=scene,external_clock=timeline)
        class Controller(LegacyController):
            def observe(self, observation):
                source.sense_contacts(source.contact_reader(backend))
                super().observe(observation)
        controller = Controller(source,timeline,flatten_observation)
        evidence = PhysicalEvidence(backend,args.output)
        save(args.output/'task.json',doc)
        save(args.output/'schedule.json',dict(events=[asdict(e) for e in events],angles=angles,
            tasks=tasks,end_s=end,pre_roll_s=args.pre_roll_s,origin_source='evaluator fixed before execution'))
        save(args.output/'geometry.json',source.geometry.data)
        mechanics = mechanics_snapshot(scene.spec)
        applied = {side:{j.name:dict(stiffness=float(j.stiffness),damping=float(j.damping),
            max_velocity=float(j.get_max_velocity()),limits=j.get_limits().tolist())
            for j in art.get_active_joints()} for side,art in evidence.articulations.items()}
        snapshot = dict(mechanics=mechanics,applied_drives=applied,solver=backend.solver_record,
            motion_profile=motion_profile('station'),physics_dt=.001,
            engine=importlib.metadata.version('sapien'),gamepad=importlib.metadata.version('xbox-gamepad-physics'),
            collision_scope='Ruling 1',controller_initial_pose='mode zero per side, before any cues')
        save(args.output/'physics-mechanics.json',snapshot)
        files = [*PLUGIN.glob('autopilot*.py'),*PLUGIN.glob('benchmark/*.py'),
                 *PLUGIN.glob('benchmark/runner/*.py'),*PLUGIN.glob('benchmark/physical/*.py'),
                 ROOT/'src/dexstation/backends/sapien_physics.py',args.task,
                 ROOT/'docs/benchmark/gamepad-benchmark.md',
                 *PLUGIN.glob('data/benchmark/profiles/*.json'),*PLUGIN.glob('assets/*.json')]
        hashes = {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
        save(args.output/'source-hashes.json',hashes)
        head = subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
        dirty = subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True)
        save(args.output/'provenance.json',dict(head=head,dirty=dirty,source_hashes=hashes,
            setup_wall_s=time.perf_counter()-setup_at,task_file=str(args.task),
            mechanics_sha256=digest(snapshot),controller_sha256=hashes[str(PLUGIN/'autopilot_source.py')],
            gamepad_signals=backend.gamepad_signals,
            profiles=profile_records(args.profiles)))
        result = run_episode(Episode(schedule,condition),backend,controller,evidence)
        print(json.dumps({k:result[k] for k in ('aborted','error','captured_samples','realtime_factor','wall_elapsed_s')}),flush=True)
    finally:
        if decisions is not None:
            decisions.close()
        backend.close()


def score(args):
    from dexstation.task_plugins.xbox_gamepad_v3_4 import autopilot_eval
    from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_tasks import task_steps
    provenance = json.loads((args.output/'provenance.json').read_text())
    adapter = json.loads((args.output/'adapter.json').read_text())
    contract_id = declared_contract_id(provenance, adapter)
    require_v1_contract(contract_id)
    run,layout,arrays,times,values,telemetry = load_evidence(args.output)
    saved = json.loads((args.output/'schedule.json').read_text())
    events = [Event(**e) for e in saved['events']]
    task_doc=json.loads((args.output/'task.json').read_text())
    if isinstance(task_doc,dict) and task_doc.get('schema_version')=='gamepad-task-draft-b0':
        for profile in args.profiles:
            validate_task(task_doc,profile)
    # Keep the execution's original selection; saved evidence may be rescored
    # under a separately declared set of profiles without rerunning the plant.
    provenance['scoring_profiles']=profile_records(args.profiles)
    save(args.output/'provenance.json',provenance)
    meta = dict(mode='lockstep',clock_status='lockstep',condition=dict(mode=run['condition']['kind'],
        lead_s=run['condition']['lead_s'],window_s=run['condition']['window_s'],cue_rate_hz=60.),
        wall_elapsed_s=run['wall_elapsed_s'],realtime_factor=run['realtime_factor'],
        cue_transcript_artifact=str(args.output/'execution.json'),
        attempts=dict(budget_id='B3-three-repeats',attempt_index=args.repeat,
                      seed_commitment=None,disclosed_seed=None,
                      all_run_ids=['attempt-1-logger-abort','preflight-repeat-1','preflight-repeat-2',
                                   'preflight-repeat-3','repeat-1','repeat-2','repeat-3',
                                   'cancelled-workaround-trial']),
        versions={key:dict(id=identifier,sha256=hashlib.sha256((args.output/file).read_bytes()).hexdigest(),source=str(args.output/file))
            for key,identifier,file in [('controller',provenance['head'],'provenance.json'),
                ('physics','installed-engine-and-settings','physics-mechanics.json'),
                ('mechanics','effective-mechanics','physics-mechanics.json'),
                ('assets','source-asset-hashes','source-hashes.json'),
                ('task_file','external-task-file','task.json'),
                ('cue_clock','evaluator-fixed-origin','schedule.json'),
                ('observation','privileged-simulation','physical-layout.json')]})
    if run['wall_elapsed_s'] is None:
        meta.pop('wall_elapsed_s')
        meta['cue_transcript_artifact']='unavailable: interrupted before execution finalization'
        telemetry['diagnostics']['wall_elapsed_time_available']=dict(value=None,unit='s',
            source='interrupted run recovery',unavailable_reason='execution finalization was interrupted; wall time remains unknown')
    if isinstance(task_doc,dict) and 'generator' in task_doc:
        generator=task_doc['generator']
        meta['versions']['generator_split']=dict(id=generator['version'],sha256=digest(generator),
            source=str(args.output/'task.json')+' generator record')
    else:
        meta['versions']['generator_split']=dict(
            id='legacy-fixed-catalog' if isinstance(task_doc,dict) and 'schema' in task_doc else 'external-fixed-task',
            sha256=file_digest(args.output/'task.json'),source='fixed external task; no task PRNG or hidden split is claimed')
    horizon=run['condition']['lead_s'] if run['condition']['kind']=='no_preview' else run['condition']['window_s']
    if saved['pre_roll_s']<horizon or min(e.start_s for e in events)<max(horizon,1.):
        meta['official_validity']='not official'
        telemetry['diagnostics']['information_protocol_conformance']=dict(value=None,unit='status',
            source='specification Section 4.2',unavailable_reason='preflight pre-roll/onset does not cover information horizon')
    clock=run.get('clock_integrity')
    if (args.output/'clock-audit.json').exists():
        clock=json.loads((args.output/'clock-audit.json').read_text())
    clock_anomalies=[] if clock is None else clock.get('anomalies',[])
    telemetry['diagnostics']['clock_integrity_anomalous_calls']=dict(value=len(clock_anomalies) if clock is not None else None,unit='calls',
        source='Ruling 2; execution.json or clock-audit.json; separate from numerical validity',
        unavailable_reason=None if clock is not None else 'per-call counter audit was not finalized for this aborted attempt')
    if clock_anomalies:
        telemetry['native_clock_complete']=False
        telemetry.setdefault('evidence_reasons',[]).append('native_clock_anomaly')
    for anomaly in clock_anomalies:
        for key,unit in [('episode_time_s','s'),('requested_cumulative_time_s','s'),
                         ('executed_tick_count','ticks'),('executed_substeps','substeps')]:
            telemetry['diagnostics'][f"clock_call_{anomaly['call_index']}_{key}"]=dict(
                value=anomaly[key],unit=unit,source=anomaly.get('counter_source','read-only observed backend counters')+
                '; clock-integrity anomaly; not an O3 invalidation',unavailable_reason=None)
    if (args.output/'trial-status.json').exists():
        meta['official_validity']='not official'
    files=[p for p in args.output.iterdir() if p.name in (
        'execution.json','schedule.json','task.json','adapter.json','physical-layout.json',
        'contact-pairs.json','physics-mechanics.json','provenance.json','source-hashes.json',
        'signals.npy','qpos.npy','qvel.npy','reference.npy','body_pose.npy','force.npy',
        'numerical.npy','contact_min_separation.npy','engine_caps.npy','contacts.npy','game-stream.npz',
        'physics_clock.npy','clock-audit.json','trial-status.json')]
    if args.asset_manifest is not None:
        files.append(args.asset_manifest)
        meta['versions']['assets']=dict(id='maintained-asset-clone',sha256=file_digest(args.asset_manifest),source=str(args.asset_manifest))
    meta['artifacts']=[dict(role=p.stem,path=str(p.resolve()),sha256=file_digest(p)) for p in sorted(files)]
    telemetry['diagnostics']['total_physics_simulated_s']=dict(value=run['simulated_s'],unit='s',source='execution.json',unavailable_reason=None)
    telemetry['diagnostics']['neutral_pre_roll_s']=dict(value=saved['pre_roll_s'],unit='s',source='schedule.json',unavailable_reason=None)
    for profile in args.profiles:
        name=profile['id']
        report = score_episode(events,times,values,contract_id=contract_id,end_s=saved['end_s'],y_down=True,
            physics_rate_hz=1000,profile=profile,available=adapter['available'],
            task_mask=adapter['task_mask'],telemetry=telemetry,aborted=run['aborted'],
            tasks=saved['tasks'],angles=saved['angles'],metadata=meta,run_id=args.output.name)
        save(args.output/(name+'.score.json'),report)
    doc = json.loads((args.output/'task.json').read_text())
    if isinstance(doc,dict) and 'schema' in doc:
        geometry = json.loads((args.output/'geometry.json').read_text())
        # Both historical scorers receive the same evaluator-owned full finite
        # task inclusion and the 60 Hz game samples, without controller labels.
        game = np.load(args.output/'game-stream.npz')
        legacy = {'failure_categories':[],'public':[]}
        public = runpy.run_path(str(args.public_legacy))['score_step']
        for ti,task in enumerate(saved['tasks']):
            steps = task_steps(doc,ti,task['start_s'])
            for step in steps:
                for name,fn in [('failure_categories',autopilot_eval.score_step),('public',public)]:
                    legacy[name].append(fn(step,steps,game['times'],game['values'],geometry['controls'],geometry['signal_axes']))
        save(args.output/'legacy-scores.json',dict(layout_id=contract_id,scores=legacy,
            public_sha256=hashlib.sha256(args.public_legacy.read_bytes()).hexdigest(),
            failure_categories_sha256=hashlib.sha256(Path(autopilot_eval.__file__).read_bytes()).hexdigest(),
            summary={key:dict(success=sum(r['success'] for r in rows),scheduled=len(rows)) for key,rows in legacy.items()}))
        for profile in args.profiles:
            name=profile['id']
            target=args.output/(name+'.score.json')
            report=json.loads(target.read_text())
            report['legacy']=[dict(variant=variant,revision='sha256:'+file_digest(source),
                included_tasks=[task['id'] for task in saved['tasks']],
                report_artifact=str(args.output/'legacy-scores.json'),unavailable_reason=None)
                for variant,source in [('public',args.public_legacy),('failure_categories',Path(autopilot_eval.__file__))]]
            report['artifacts'].append(dict(role='legacy_scores',path=str(args.output/'legacy-scores.json'),
                sha256=file_digest(args.output/'legacy-scores.json')))
            save(target,report)
    print('Scored '+str(args.output),flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=('simulate','score'))
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--task',type=Path)
    p.add_argument('--workbench',type=Path)
    p.add_argument('--resources',type=Path)
    p.add_argument('--pre-roll-s',type=float)
    p.add_argument('--legacy-origin-s',type=float)
    p.add_argument('--end-s',type=float)
    p.add_argument('--condition',choices=('preview','no_preview'),default='preview')
    p.add_argument('--window-s',type=float,default=1.)
    p.add_argument('--lead-s',type=float)
    p.add_argument('--public-legacy',type=Path)
    p.add_argument('--asset-manifest',type=Path)
    p.add_argument('--repeat',type=int,default=1)
    p.add_argument('--profile',action='append',help='Scoring/validation profile ID; repeat for multiple profiles. Default: owner-same-group-frozen-candidate-v1')
    args = p.parse_args()
    try:
        args.profiles=[load_profile(name) for name in dict.fromkeys(args.profile or ['owner-same-group-frozen-candidate-v1'])]
    except OSError as exc:
        p.error(str(exc))
    if args.action=='simulate':
        if any(getattr(args,x) is None for x in ('task','workbench','resources','pre_roll_s')):
            p.error('simulate requires task, workbench, resources, and declared pre-roll-s')
        simulate(args)
    else:
        if args.public_legacy is None: p.error('score requires unchanged public-legacy source')
        score(args)


if __name__=='__main__':
    main()
