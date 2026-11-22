"""Task-file semantic validation and conversion to the shared cue interface."""
import math
from .inventory import CONTROLS, DIRECTIONS, ZONES
from .revelation import Event
from .signals import sector


def validate_task(doc,profile):
    if doc['schema_version']!=profile['O11']['value']['task_schema']: raise ValueError('task schema version mismatch')
    end=doc['end_s']
    if not math.isfinite(end) or end<=0: raise ValueError('invalid episode end')
    # Binary64 spacing in [2**e, 2**(e+1)) is 2**(e-52) s.
    # Below 2**13 s the largest spacing is 2**-40 < O11's 1e-12 s
    # absolute clock floor; at 8192 s it becomes 2**-39 > that floor.
    # Restrict the scored interval rather than enlarging the historical floor.
    if end>=2**13: raise ValueError('scored duration must be less than 8192 s for the O11 absolute clock floor')
    ids=set(); task_ids=set(); group_ids=set(); by_control={}; all_steps=[]
    for task in doc['tasks']:
        if task['id'] in task_ids: raise ValueError('duplicate task ID')
        task_ids.add(task['id'])
        if not 0<=task['start_s']<task['end_s']<=end: raise ValueError('invalid task window')
        own={}
        for s in task['steps']:
            if any(k in s for k in ('hand','finger','pose')): raise ValueError('actuator instructions forbidden')
            if s['id'] in ids: raise ValueError('duplicate step ID')
            ids.add(s['id']); own[s['id']]=s; all_steps.append(s)
            c=s['control']
            if c not in CONTROLS: raise ValueError('unknown control')
            if not all(math.isfinite(s[k]) for k in ('on_s','off_s','amount')): raise ValueError('non-finite task value')
            if not task['start_s']<=s['on_s']<s['off_s']<=task['end_s'] or s['off_s']>=end: raise ValueError('invalid step interval')
            if not 0<s['amount']<=1: raise ValueError('invalid amount')
            if c in ('ls','rs'):
                dz=profile['O2']['value']['left_deadzone' if c=='ls' else 'right_deadzone']
                if s['action']!='tilt' or not s['amount']>dz or not math.isfinite(s['direction_rad']) or not -math.pi<=s['direction_rad']<=math.pi: raise ValueError('invalid stick target')
            elif 'direction_rad' in s: raise ValueError('direction only applies to sticks')
            elif c in ('lt','rt'):
                if s['action']!='pull' or s['amount']<=profile['O2']['value']['trigger_threshold']: raise ValueError('invalid trigger target')
            elif s['action'] not in ('tap','hold') or s['amount']!=1: raise ValueError('invalid digital target')
            by_control.setdefault(c,[]).append(s)
        grouped=set()
        for group in task['simultaneous_groups']:
            if group['id'] in group_ids: raise ValueError('duplicate group ID')
            group_ids.add(group['id'])
            members=[own[i] for i in group['step_ids']]
            if len(members)<2 or len(set(group['step_ids']))!=len(members): raise ValueError('invalid group members')
            if len({s['on_s'] for s in members})!=1 or min(s['off_s'] for s in members)<=members[0]['on_s']: raise ValueError('group needs common onset and overlap')
            if any(s['group_id']!=group['id'] or s['id'] in grouped for s in members): raise ValueError('group membership mismatch')
            grouped.update(group['step_ids'])
            if sum(ZONES[s['control']]=='dpad' for s in members)>1: raise ValueError('D-pad simultaneous requests excluded')
        if any((s['group_id'] is not None)!=(s['id'] in grouped) for s in own.values()): raise ValueError('missing group definition')
    for sequence in by_control.values():
        sequence.sort(key=lambda s:s['on_s'])
        if any(b['on_s']<=a['off_s'] for a,b in zip(sequence,sequence[1:])): raise ValueError('same control requires positive neutral gap; coalesce zero-gap holds')
    if all_steps:
        if min(s['on_s'] for s in all_steps)<profile['O5']['value']['initial_idle_s']: raise ValueError('initial idle too short')
        if end+1e-12<max(s['off_s'] for s in all_steps)+profile['O5']['value']['tail_s']: raise ValueError('release tail too short')
    return doc


def events_from_task(doc):
    events=[]; angles={}; tasks=[]
    for task in doc['tasks']:
        ids=[]
        for s in task['steps']:
            direction=None
            if s['control'] in ('ls','rs'):
                angles[s['id']]=s['direction_rad']
                direction=DIRECTIONS[int(sector(s['direction_rad']))]
            events.append(Event(s['id'],s['group_id'] or 'singleton:'+s['id'],s['control'],'press' if s['action']=='tap' else s['action'],s['on_s'],s['off_s'],direction,s['amount']))
            ids.append(s['id'])
        tasks.append(dict(id=task['id'],start_s=task['start_s'],end_s=task['end_s'],step_ids=ids))
    return events,angles,tasks
