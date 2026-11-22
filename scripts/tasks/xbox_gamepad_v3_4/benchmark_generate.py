#!/usr/bin/env python3
"""Generate evaluator-owned task files; never write hidden seeds into this repo."""
import argparse
import hashlib
import json
from pathlib import Path
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.generator import generate,coverage,manifest,realization_labels
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed',type=int,required=True)
    parser.add_argument('--suite',choices=('atomic','transitions','combos','game_like','held_out'),default='game_like')
    parser.add_argument('--split',choices=('development','held_out','compositional_held_out'),default='development')
    parser.add_argument('--profile',default='owner-same-group-draft-v1')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    repo=Path(__file__).resolve().parents[3]
    if args.split!='development' and args.output.resolve().is_relative_to(repo): parser.error('held-out schedules must be written outside the repository')
    profile=load_profile(args.profile)
    doc=generate(args.seed,suite=args.suite,split=args.split,profile=profile)
    payload=json.dumps(doc,indent=2,allow_nan=False)+'\n'
    args.output.parent.mkdir(parents=True,exist_ok=True); args.output.write_text(payload)
    summary=dict(manifest=manifest(profile),coverage=coverage(doc,profile),step_strata=realization_labels(doc,profile),task_sha256=hashlib.sha256(payload.encode()).hexdigest())
    args.output.with_suffix('.manifest.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(dict(tasks=summary['coverage']['tasks'],steps=summary['coverage']['steps'],sha256=summary['task_sha256'])))


if __name__=='__main__': main()
