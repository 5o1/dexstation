"""Versioned exhaustive grammar plus PCG64 composition, without controller hints.

Atomic and transitions are exhaustive over the declared grids. Combos declare
all unordered distinct control pairs except D-pad pairs; both durations occur.
Analog amount/direction is drawn from the declared primitive grids per combo
instance, not an implicit full Cartesian analog-pair grid. See the manifest.
"""
import hashlib
import itertools
import json
import math
import numpy as np
from .inventory import CONTROLS, ZONES, combo_tags
from .profiles import load_profile
from .tasks import validate_task

VERSION='gamepad-grammar-draft-v1'


def atomic_templates(profile=None):
    p=(profile or load_profile())['O5']['value']
    for c in CONTROLS:
        if c in ('ls','rs'):
            for duration,amount,k in itertools.product(p['active_durations_s'],p['amounts'],range(p['direction_count'])):
                theta=(k*2*math.pi/p['direction_count']+math.pi)%(2*math.pi)-math.pi
                yield dict(control=c,action='tilt',duration_s=duration,amount=amount,direction_rad=theta)
        elif c in ('lt','rt'):
            for duration,amount in itertools.product(p['active_durations_s'],p['amounts']):
                yield dict(control=c,action='pull',duration_s=duration,amount=amount)
        else:
            for action,durations in [('tap',p['tap_durations_s']),('hold',p['active_durations_s'])]:
                for duration in durations: yield dict(control=c,action=action,duration_s=duration,amount=1.)


def combo_pairs():
    return [(a,b) for a,b in itertools.combinations(CONTROLS,2) if not (ZONES[a]==ZONES[b]=='dpad')]


def iter_suite(suite,seed,*,profile=None,split='development'):
    """Yield lists of (relative onset, primitive, simultaneity token).

    The transition iterator is intentionally lazy: the default grids contain
    177,504 cells. No cell is selected or deleted based on controller success.
    Held-out seeds are caller supplied and are never published by this API.
    """
    profile=profile or load_profile(); p=profile['O5']['value']
    if split not in ('development','held_out','compositional_held_out'): raise ValueError('unknown split')
    if split!='development' and seed in p['development_seeds']: raise ValueError('development seed cannot be held out')
    rng=np.random.Generator(np.random.PCG64(seed))
    templates=list(atomic_templates(profile)); by={c:[t for t in templates if t['control']==c] for c in CONTROLS}
    def primitive(c): return dict(by[c][int(rng.integers(len(by[c])))])
    if suite=='atomic':
        for i in rng.permutation(len(templates)): yield [(0.,templates[i],None)]
    elif suite=='transitions':
        # Deterministic exhaustive order: seed chooses analog sampling in other
        # suites; exhaustive cells require no random subsampling.
        for first,second,gap in itertools.product(templates,templates,p['transition_gaps_s']):
            yield [(0.,first,None),(first['duration_s']+gap,second,None)]
    elif suite=='combos':
        pairs=combo_pairs()
        for i in rng.permutation(len(pairs)):
            for duration in p['combo_durations_s']:
                a,b=pairs[i]
                yield [(0.,dict(primitive(a),duration_s=duration),'pair'),(0.,dict(primitive(b),duration_s=duration),'pair')]
    elif suite=='game_like':
        for _ in range(p['sequence_repeats']):
            for name in p['sequence_templates']:
                tempo=float(rng.choice(p['tempo_multipliers'])); ops=[]
                if name in ('movement_action','aim_trigger'):
                    base=primitive('ls' if name=='movement_action' else 'rs')
                    base['duration_s']=p['sequence_operations']*min(p['active_durations_s'])*tempo
                    base['_tempo']=tempo
                    ops.append((0.,base,None))
                    for i in range(p['sequence_operations']-1):
                        action=primitive('a' if name=='movement_action' else 'rt')
                        action['duration_s']=p['tap_durations_s'][0]*tempo
                        action['_tempo']=tempo
                        ops.append(((i+.5)*min(p['active_durations_s'])*tempo,action,None))
                else:
                    cursor=0.
                    for i in range(p['sequence_operations']):
                        c='a' if name=='mash' else ('dpad_down' if i%2==0 else 'a') if name=='menu_item' else str(rng.choice(CONTROLS))
                        a=primitive(c)
                        if name=='mash': a['action']='tap'; a['duration_s']=p['tap_durations_s'][0]
                        a['duration_s']*=tempo
                        a['_tempo']=tempo
                        ops.append((cursor,a,None)); cursor+=a['duration_s']+float(rng.choice(p['transition_gaps_s']))*tempo
                yield ops
    elif suite=='held_out':
        if split=='development': raise ValueError('held_out suite requires an escrowed held-out seed')
        for _ in range(p['held_out_count']):
            cursor=0.; ops=[]
            for i in range(p['held_out_operations']):
                a=primitive(str(rng.choice(CONTROLS)))
                a['_tempo']=float(rng.uniform(min(p['tempo_multipliers']),max(p['tempo_multipliers'])))
                a['duration_s']*=a['_tempo']
                if split=='compositional_held_out':
                    # Three simultaneous controls, absent from development
                    # simultaneous groups. At most one D-pad direction.
                    choices=[c for c in CONTROLS if c!=a['control'] and not (ZONES[c]==ZONES[a['control']]=='dpad')]
                    others=[]
                    while len(others)<2:
                        c=str(rng.choice(choices))
                        if c not in others and not (ZONES[c]=='dpad' and any(ZONES[x]=='dpad' for x in others)): others.append(c)
                    for c in [a['control']]+others:
                        b=primitive(c); b['duration_s']=a['duration_s']; ops.append((cursor,b,str(i)))
                else: ops.append((cursor,a,None))
                cursor+=a['duration_s']+float(rng.uniform(min(p['transition_gaps_s']),max(p['transition_gaps_s'])))
            yield ops
    else: raise ValueError('unknown suite')


def generate(seed,*,suite='game_like',split='development',profile=None,physics_id='unbound',observation_contract_id='unbound'):
    profile=profile or load_profile(); p=profile['O5']['value']
    tasks=[]; cursor=p['initial_idle_s']; sid=0; gid=0
    for ti,ops in enumerate(iter_suite(suite,seed,profile=profile,split=split)):
        steps=[]; groups={}
        for offset,template,token in ops:
            group=None
            if token is not None:
                if token not in groups: groups[token]=dict(id=f'g{gid:08d}',step_ids=[]); gid+=1
                group=groups[token]['id']; groups[token]['step_ids'].append(f's{sid:08d}')
            on=cursor+offset
            s=dict(id=f's{sid:08d}',control=template['control'],action=template['action'],on_s=on,off_s=on+template['duration_s'],amount=template['amount'],group_id=group)
            if 'direction_rad' in template: s['direction_rad']=template['direction_rad']
            steps.append(s); sid+=1
        end=max(s['off_s'] for s in steps)
        tasks.append(dict(id=f't{ti:08d}',suite=suite,start_s=cursor,end_s=end,steps=steps,simultaneous_groups=list(groups.values())))
        cursor=end+p['task_gap_s']
    end=max(t['end_s'] for t in tasks)+p['tail_s']
    doc=dict(schema_version=profile['O11']['value']['task_schema'],status='draft for owner review; not frozen',episode_id='evaluator-owned',inventory_version='sdl3-core-inventory-draft-v1',interpretation_id='xinput-reference-8way-draft-v1',scoring_profile_id=profile['id'],physics_id=physics_id,observation_contract_id=observation_contract_id,task_rate_hz=profile['O7']['value']['cue_rate_hz'],end_s=end,generator=dict(version=VERSION,prng='PCG64',implementation_version='numpy-'+np.__version__,split=split,seed=int(seed),seed_commitment=hashlib.sha256(str(seed).encode()).hexdigest()),tasks=tasks)
    return validate_task(doc,profile)


def coverage(doc,profile=None):
    profile=profile or load_profile(); controls={c:0 for c in CONTROLS}; zones={z:0 for z in set(ZONES.values())}; tags={}; primary={}; transitions={}
    for task in doc['tasks']:
        own={s['id']:s for s in task['steps']}
        for s in task['steps']: controls[s['control']]+=1; zones[ZONES[s['control']]]+=1
        for g in task['simultaneous_groups']:
            ts=combo_tags([own[i]['control'] for i in g['step_ids']])
            for tag in ts: tags[tag]=tags.get(tag,0)+1
            key=next(k for k in profile['O9']['value']['combo_precedence'] if k in ts); primary[key]=primary.get(key,0)+1
        if task['suite']=='transitions':
            a,b=task['steps']; key=f"{a['control']}:{a['action']}->{b['control']}:{b['action']}@{b['on_s']-a['off_s']:.9g}"
            transitions[key]=transitions.get(key,0)+1
    return dict(controls=controls,zones=zones,combo_tags=tags,combo_primary=primary,transition_control_action_gap=transitions,tasks=len(doc['tasks']),steps=sum(controls.values()))


def manifest(profile=None):
    profile=profile or load_profile(); p=profile['O5']['value']; n=len(list(atomic_templates(profile)))
    return dict(generator_version=VERSION,prng='PCG64',implementation_version='numpy-'+np.__version__,profile_id=profile['id'],development_seeds=p['development_seeds'],suite_counts=dict(atomic=n,transitions=n*n*len(p['transition_gaps_s']),combos=len(combo_pairs())*len(p['combo_durations_s']),game_like=len(p['sequence_templates'])*p['sequence_repeats'],held_out=p['held_out_count']),sequence_operations=p['sequence_operations'],held_out_operations=p['held_out_operations'],combo_policy='all 184 distinct inventory pairs except D-pad pairs, both durations; seeded analog levels/directions',compositional_reservation=p['compositional_reservation'],held_out_seeds='evaluator supplied; never checked into development assets')


def realization_labels(doc,profile=None):
    profile=profile or load_profile(); labels={}; generated=doc.get('generator',{})
    suite=doc['tasks'][0]['suite'] if doc['tasks'] else 'atomic'
    replay=iter_suite(suite,generated['seed'],profile=profile,split=generated['split']) if generated.get('version')==VERSION and generated.get('seed') is not None else None
    for task in doc['tasks']:
        ops=next(replay) if replay is not None else None
        transition='not_applicable'
        if task['suite']=='transitions':
            a,b=task['steps']
            def template(s):
                return dict(control=s['control'],action=s['action'],amount=s['amount'],direction_rad=s.get('direction_rad'),duration_s=s['off_s']-s['on_s'])
            transition=json.dumps(dict(source=template(a),destination=template(b),gap_s=b['on_s']-a['off_s']),sort_keys=True,separators=(',',':'))
        for i,s in enumerate(task['steps']):
            labels[s['id']]=dict(split=generated.get('split','unavailable'),transition_pair_gap=transition,tempo=str(ops[i][1].get('_tempo',1.)) if ops is not None else 'unavailable')
    return labels
