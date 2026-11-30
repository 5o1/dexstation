#!/usr/bin/env python3
"""Score saved [time,32 SDL3 channels] arrays against an external schedule."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import (
    declared_contract_id, require_v1_contract, score_episode,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.tasks import validate_task,events_from_task
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.legacy import events_from_legacy


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--signals',type=Path,required=True); p.add_argument('--task',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True); p.add_argument('--profile',default='owner-same-group-draft-v1')
    p.add_argument('--y-sign',choices=('up','down'),required=True); p.add_argument('--source-rate-hz',type=float,required=True)
    p.add_argument('--telemetry',type=Path)
    p.add_argument('--adapter',type=Path,required=True,
                   help='JSON with immutable available[32], task_mask[32], and layout_id if absent from provenance')
    p.add_argument('--provenance',type=Path,help='Run provenance JSON (default: provenance.json beside signals)')
    p.add_argument('--metadata',type=Path); p.add_argument('--aborted',action='store_true')
    p.add_argument('--legacy-origin-s',type=float); p.add_argument('--legacy-cycles',type=int)
    p.add_argument('--end-s',type=float,help='Required for legacy schedules; all scheduled releases must precede it')
    args=p.parse_args()
    adapter=json.loads(args.adapter.read_text())
    provenance_path = args.provenance or args.signals.with_name('provenance.json')
    provenance = json.loads(provenance_path.read_text()) if args.provenance or provenance_path.exists() else {}
    try:
        contract_id = declared_contract_id(provenance, adapter)
        require_v1_contract(contract_id)
    except ValueError as exc:
        p.error(str(exc))
    profile=load_profile(args.profile)
    doc=json.loads(args.task.read_text()); data=np.load(args.signals,allow_pickle=False)
    if doc.get('schema_version')=='gamepad-task-draft-b0':
        validate_task(doc,profile); events,angles,tasks=events_from_task(doc); end=doc['end_s']
    else:
        if args.legacy_origin_s is None or args.legacy_cycles is None or args.end_s is None: p.error('legacy requires an evaluator-owned origin, finite cycle count, and end-s')
        doc['benchmark_clock']=dict(origin_s=args.legacy_origin_s,cycles=args.legacy_cycles)
        events=events_from_legacy(doc); angles=None; tasks=None; end=args.end_s
    meta=json.loads(args.metadata.read_text()) if args.metadata else {}
    if doc.get('schema_version')=='gamepad-task-draft-b0':
        from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.generator import realization_labels
        meta.setdefault('step_strata',realization_labels(doc,profile))
    meta.setdefault('versions',{})['task_file']=dict(id=doc.get('episode_id',doc.get('name','external-task')),sha256=hashlib.sha256(args.task.read_bytes()).hexdigest(),source=str(args.task.resolve()))
    if 'generator' in doc:
        from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import digest
        meta['versions']['generator_split']=dict(id=doc['generator']['version'],sha256=digest(doc['generator']),source=str(args.task.resolve())+' generator record')
    meta['artifacts']=[dict(role=role,path=str(path.resolve()),sha256=hashlib.sha256(path.read_bytes()).hexdigest()) for role,path in [('signals',args.signals),('task',args.task)]]
    r=score_episode(events,data[:,0],data[:,1:],contract_id=contract_id,end_s=end,y_down=args.y_sign=='down',physics_rate_hz=args.source_rate_hz,profile=profile,telemetry=json.loads(args.telemetry.read_text()) if args.telemetry else {},available=adapter['available'],task_mask=adapter['task_mask'],aborted=args.aborted,metadata=meta,angles=angles,tasks=tasks,run_id=args.signals.parent.name)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(r,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(event_counts=r['event_counts'],summary=r['summary'],numerical_validity=r['numerical_validity']['status'],evidence_status=r['evidence_status'])))


if __name__=='__main__': main()
