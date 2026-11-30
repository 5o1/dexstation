import copy
import json
import secrets
from pathlib import Path
import numpy as np
import pytest
from dexstation.contracts.versions import SDL3_LAYOUT_ID, SDL3_LAYOUT_V2_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.generator import generate,manifest,atomic_templates,iter_suite,combo_pairs,coverage
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.tasks import validate_task,events_from_task
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Revelation,Condition

ROOT=Path(__file__).resolve().parents[1]


def schemas():
    docs=[json.loads(p.read_text()) for p in (ROOT/'docs/benchmark/schemas').glob('*.json')]
    return docs,{d['$id']:d for d in docs}


def validate_schema(value,schema,registry,root=None):
    """Use the repository validator plus the three draft schemas' ref/logic vocabulary.

    This fallback is deliberately limited; independent Draft 2020-12 validation
    is also run with jsonschema in the job's temporary dependency directory.
    """
    from helpers import _minimal_validate,ContractValidationError
    root=schema if root is None else root
    if isinstance(schema,bool): return _minimal_validate(value,schema)
    schema=dict(schema)
    if '$ref' in schema:
        ref=schema.pop('$ref'); uri,fragment=ref.split('#',1) if '#' in ref else (ref,'')
        target=registry[uri] if uri else root; target_root=target
        if fragment:
            for key in fragment.lstrip('/').split('/'): target=target[key.replace('~1','/').replace('~0','~')]
        validate_schema(value,target,registry,target_root)
    for branch in schema.pop('allOf',[]): validate_schema(value,branch,registry,root)
    if 'if' in schema:
        predicate=schema.pop('if')
        try: validate_schema(value,predicate,registry,root); condition=True
        except ContractValidationError: condition=False
        chosen=schema.get('then' if condition else 'else',True)
        schema.pop('then',None); schema.pop('else',None)
        validate_schema(value,chosen,registry,root)
    if 'not' in schema:
        forbidden=schema.pop('not')
        try: validate_schema(value,forbidden,registry,root)
        except ContractValidationError: pass
        else: raise ContractValidationError('forbidden schema matched')
    for keyword in ('anyOf','oneOf'):
        if keyword in schema:
            matches=0
            for option in schema.pop(keyword):
                try: validate_schema(value,option,registry,root)
                except ContractValidationError: pass
                else: matches+=1
            if not matches or (keyword=='oneOf' and matches!=1): raise ContractValidationError('union failed')
    properties=schema.pop('properties',{}); additional=schema.pop('additionalProperties',True)
    items=schema.pop('items',True)
    # Scalar/container constraints remain delegated to the existing validator.
    _minimal_validate(value,schema)
    if isinstance(value,dict):
        for key,item in value.items(): validate_schema(item,properties.get(key,additional),registry,root)
    if isinstance(value,list):
        for item in value: validate_schema(item,items,registry,root)


@pytest.mark.parametrize('suite',['atomic','combos','game_like'])
def test_generation_schema_reproducibility_and_semantics(suite):
    a=generate(2026112000,suite=suite); b=generate(2026112000,suite=suite)
    assert a==b
    docs,registry=schemas(); schema=next(d for d in docs if d['$id'].endswith('task:draft-b0'))
    validate_schema(a,schema,registry)
    e,angles,_=events_from_task(a)
    assert len(e)==len({s.id for s in e})
    r=Revelation(e,Condition('preview'))
    assert r.visible(0)==tuple(s for s in sorted(e,key=lambda s:(s.start_s,s.id)) if s.start_s<1)
    if suite=='atomic': assert set(coverage(a)['controls'].values())=={4,6,48}


def test_exhaustive_transition_cells_and_required_combos():
    p=load_profile(); templates=list(atomic_templates(p)); gaps=p['O5']['value']['transition_gaps_s']
    count=0
    for first,second in iter_suite('transitions',2026112000):
        assert first[0]==0
        assert any(abs(second[0]-first[1]['duration_s']-gap)<1e-12 for gap in gaps)
        count+=1
    assert count==len(templates)**2*len(gaps)==manifest()['suite_counts']['transitions']
    pairs=[set(p) for p in combo_pairs()]
    for pair in ({'lb','lt'},{'rb','rt'},{'rt','rs'},{'ls','rs'},{'ls','l3'},{'rs','r3'}): assert pair in pairs
    assert sum(p<={'a','b','x','y'} for p in pairs)==6
    assert not any(len(p&{'dpad_up','dpad_down','dpad_left','dpad_right'})>1 for p in pairs)


def test_development_and_heldout_isolation():
    with pytest.raises(ValueError): generate(2026112000,suite='held_out',split='held_out')
    # A runtime-only seed is never serialized in the repository or test output.
    seed=secrets.randbits(63)
    a=generate(seed,suite='held_out',split='held_out')
    b=generate(seed,suite='held_out',split='compositional_held_out')
    assert a['generator']['split']=='held_out'
    assert b['generator']['split']=='compositional_held_out'
    assert all(len(g['step_ids'])==3 for t in b['tasks'] for g in t['simultaneous_groups'])
    assert not any(t['simultaneous_groups'] for t in generate(2026112000)['tasks'])


def test_semantic_rejection_and_exact_angles():
    p=load_profile(); a=generate(2026112000,suite='combos')
    b=copy.deepcopy(a); b['tasks'][0]['steps'][0]['id']=b['tasks'][0]['steps'][1]['id']
    with pytest.raises(ValueError): validate_task(b,p)
    b=copy.deepcopy(a); b['tasks'][0]['steps'][0]['on_s']+=.001
    with pytest.raises(ValueError): validate_task(b,p)
    a=generate(2026112000,suite='atomic')
    stick=next(s for t in a['tasks'] for s in t['steps'] if s['control']=='ls')
    stick['direction_rad']=.12
    validate_task(a,p)
    _,angles,_=events_from_task(a)
    assert angles[stick['id']]==.12


def test_score_report_schema():
    from test_benchmark_scorer import fixture,CASES
    from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import score_episode
    docs,registry=schemas(); schema=next(d for d in docs if d['$id'].endswith('score-report:draft-b0'))
    for case in CASES:
        e,t,v,k=fixture(case); report=score_episode(e,t,v,**k)
        validate_schema(report,schema,registry)
        json.dumps(report,allow_nan=False)


def test_cli_generate_and_score_saved_episode(tmp_path):
    import os,subprocess,sys
    scripts=ROOT/'scripts/tasks/xbox_gamepad_v3_4'
    env=dict(os.environ,PYTHONPATH=str(ROOT/'src'))
    task=tmp_path/'tasks.json'
    generated=subprocess.run([sys.executable,str(scripts/'benchmark_generate.py'),'--seed','2026112000','--suite','game_like','--output',str(task)],env=env,capture_output=True,text=True)
    assert generated.returncode==0,generated.stderr
    doc=json.loads(task.read_text()); end=doc['end_s']
    times=np.arange(int(np.ceil(end*60))+1)/60
    raw=np.zeros((len(times),33)); raw[:,0]=times
    np.save(tmp_path/'signals.npy',raw)
    adapter=tmp_path/'adapter.json'; adapter.write_text(json.dumps(dict(available=[True]*32,task_mask=[True]*32)))
    output=tmp_path/'score.json'
    command=[sys.executable,str(scripts/'benchmark_score.py'),'--signals',str(tmp_path/'signals.npy'),'--task',str(task),'--adapter',str(adapter),'--output',str(output),'--source-rate-hz','60','--y-sign','up']
    provenance=tmp_path/'provenance.json'
    provenance.write_text(json.dumps({'gamepad_signals': {'gamepad': {'layout_id': SDL3_LAYOUT_V2_ID}}}))
    rejected=subprocess.run(command,env=env,capture_output=True,text=True)
    assert rejected.returncode == 2 and SDL3_LAYOUT_V2_ID in rejected.stderr
    assert not output.exists()

    provenance.write_text(json.dumps({'gamepad_signals': {'gamepad': {'layout_id': SDL3_LAYOUT_ID}}}))
    scored=subprocess.run(command,env=env,capture_output=True,text=True)
    assert scored.returncode==0,scored.stderr
    report=json.loads(output.read_text())
    assert report['coverage']['scheduled_steps']==40
    assert report['numerical_validity']['status']=='unknown'
    assert report['event_counts']['fn']==80
    assert report['versions']['signal_adapter']['id'] == SDL3_LAYOUT_ID


def test_import_requires_only_standard_library_and_numpy():
    import os,subprocess,sys
    code="""
import sys
class Deny:
 def find_spec(self,fullname,path=None,target=None):
  if fullname.split('.')[0] in ('sapien','jsonschema','dexhand','xbox_gamepad_physics'):
   raise AssertionError('forbidden runtime dependency '+fullname)
sys.meta_path.insert(0,Deny())
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark import generator,scorer,revelation,legacy
assert generator.manifest()['prng']=='PCG64'
"""
    r=subprocess.run([sys.executable,'-c',code],env=dict(os.environ,PYTHONPATH=str(ROOT/'src')),capture_output=True,text=True)
    assert r.returncode==0,r.stderr


def test_registered_benchmark_serialization_constants():
    from dexstation.contracts import versions
    p=load_profile()
    assert versions.BENCHMARK_TASK_SCHEMA==p['O11']['value']['task_schema']
    assert versions.BENCHMARK_REVELATION_SCHEMA==p['O11']['value']['cue_schema']
    assert versions.BENCHMARK_SCORE_REPORT_SCHEMA==p['O11']['value']['score_schema']
    assert versions.BENCHMARK_SIGNAL_INTERPRETATION_PROFILE=='xinput-reference-8way-draft-v1'
