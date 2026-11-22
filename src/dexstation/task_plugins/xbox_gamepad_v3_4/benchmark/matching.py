"""Ordered maximum-cardinality, minimum-error, deterministic event matching."""
from .inventory import INDICES
from .signals import sector
import math


def timing_tier(error_s, profile):
    """Return the tightest inclusive profile window, without rounding time."""
    windows=profile['O1']['value'].get('event_tiers_s',{})
    atol=profile['O11']['value']['floating_comparison_atol']
    return next((label for label,width in sorted(windows.items(),key=lambda item:item[1])
                 if abs(error_s)<=width+atol),None)


def expected_events(events):
    result=[]
    for s in events:
        stick=s.control in ('ls','rs')
        from .inventory import DIRECTIONS
        k=int(sector(DIRECTIONS.index(s.direction)*math.pi/4)) if stick else None
        for t,kind in ((s.start_s,'enter' if stick else 'down'),(s.end_s,'exit' if stick else 'up')):
            result.append(dict(control=s.control,kind=kind,sector=k,time_s=t,step_id=s.id,evidence='observed'))
    result.sort(key=lambda e:(e['time_s'],INDICES[e['control']][0],e['kind'] in ('enter','down'),e['step_id']))
    for i,e in enumerate(result): e['id']=f'r{i:08d}'
    return result


def match(reference, actual, epsilon, *, wrong_sector=False, atol=1e-12):
    """DP per control preserves the complete edge order, including sector exits.

    Each path is ranked by (-count, sum absolute error, ordered ID pairs).
    Two rolling DP rows bound storage. Diagnostic substitutions are a second
    pass over unmatched events and never change official counts.
    """
    pairs=[]
    for control in INDICES:
        rr=[r for r in reference if r['control']==control]
        aa=[a for a in actual if a['control']==control]
        empty=(0,0.,())
        prev=[empty]*(len(aa)+1)
        def rank(x): return (-x[0],x[1],x[2])
        for r in rr:
            row=[empty]
            for j,a in enumerate(aa,1):
                best=min(prev[j],row[-1],key=rank)
                sector_ok=(r['sector']!=a['sector']) if wrong_sector else (r['sector']==a['sector'])
                if r['kind']==a['kind'] and sector_ok and abs(r['time_s']-a['time_s'])<=epsilon+atol:
                    p=prev[j-1]
                    candidate=(p[0]+1,p[1]+abs(r['time_s']-a['time_s']),p[2]+((r['id'],a['id']),))
                    best=min(best,candidate,key=rank)
                row.append(best)
            prev=row
        pairs.extend(prev[-1][2])
    return sorted(pairs)


def counts(reference,actual,pairs):
    tp=len(pairs); fp=len(actual)-tp; fn=len(reference)-tp
    return dict(reference=len(reference),actual=len(actual),tp=tp,fp=fp,fn=fn,
                precision=tp/(tp+fp) if tp+fp else None,
                recall=tp/(tp+fn) if tp+fn else None,
                f1=2*tp/(2*tp+fp+fn) if 2*tp+fp+fn else None)
