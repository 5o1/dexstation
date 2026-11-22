"""Evaluator signal translation; no smoothing or hidden edge suppression."""
import math
import numpy as np
from .inventory import INDICES


def normalize_integer(values, *, transport, y_down, profile):
    """Normalize an integer [...,32] adapter before explicit Y inversion."""
    p=profile['O2']['value']
    a=np.asarray(values,dtype=float).copy()
    a[...,:4]/=np.where(a[...,:4]>=0,p['signed_positive_divisor'],p['signed_negative_divisor'])
    if transport not in ('sdl','xinput'): raise ValueError('transport must be sdl or xinput')
    a[...,4:6]/=p['sdl_trigger_divisor'] if transport=='sdl' else p['xinput_trigger_divisor']
    if y_down: a[...,[1,3]]*=-1
    return a


def sector(angle):
    return np.floor(np.mod(np.asarray(angle)+math.pi/8,2*math.pi)/(math.pi/4)).astype(int)%8


def states(values, control, profile):
    """Return active mask, sector (-1 at neutral), and raw scalar/vector."""
    v=np.asarray(values)[:,INDICES[control]]
    p=profile['O2']['value']
    if control in ('ls','rs'):
        r=np.linalg.norm(v,axis=1)
        active=r>p['left_deadzone' if control=='ls' else 'right_deadzone']
        k=sector(np.arctan2(v[:,1],v[:,0]))
        return active,np.where(active,k,-1),v
    active=v[:,0] > p['trigger_threshold'] if control in ('lt','rt') else v[:,0]>=p['button_down']
    return active,np.full(len(v),-1),v


def translate(times, values, profile, available=None, end_s=math.inf):
    times=np.asarray(times,float); values=np.asarray(values,float)
    if values.shape!=(len(times),32): raise ValueError('signals must be [N,32]')
    available=np.ones(32,bool) if available is None else np.asarray(available,bool)
    events=[]
    for control,indices in INDICES.items():
        if not available[list(indices)].all(): continue
        active,k,_=states(values,control,profile)
        old=False; old_sector=-1
        for n,t in enumerate(times):
            if t<0: old=bool(active[n]); old_sector=int(k[n]); continue
            if t>=end_s: break
            new=bool(active[n]); new_sector=int(k[n])
            if old and (not new or new_sector!=old_sector):
                events.append(dict(control=control,kind='exit' if control in ('ls','rs') else 'up',sector=old_sector if control in ('ls','rs') else None,time_s=float(t)))
            if new and (not old or new_sector!=old_sector):
                events.append(dict(control=control,kind='enter' if control in ('ls','rs') else 'down',sector=new_sector if control in ('ls','rs') else None,time_s=float(t)))
            old,old_sector=new,new_sector
    events.sort(key=lambda e:(e['time_s'],INDICES[e['control']][0],e['kind'] in ('enter','down')))
    for i,e in enumerate(events): e['id']=f'a{i:08d}'
    return events


def game_stream(times, values, end_s, profile):
    """Causal ZOH without extrapolating beyond the final source observation.

    Returns source timestamps alongside game timestamps for provenance. Missing
    grid evidence is checked by the scorer, not replaced with synthetic zeros.
    """
    times=np.asarray(times,float); values=np.asarray(values,float)
    if not len(times) or not np.isfinite(times).all() or np.any(np.diff(times)<=0):
        raise ValueError('source timestamps must be finite and strictly increasing')
    hz=profile['O2']['value']['game_rate_hz']
    grid=np.arange(math.ceil(end_s*hz)+1)/hz
    index=np.searchsorted(times,grid,side='right')-1
    keep=(index>=0)&(grid<=min(end_s,times[-1]))
    return grid[keep], values[index[keep]], times[index[keep]]


def range_faults(values, available):
    """Per-channel normalized adapter domains; diagonal stick radius is legal."""
    values=np.asarray(values,float)
    lower=np.r_[np.full(4,-1.),np.zeros(28)]
    return ((values<lower)|(values>1.)) & np.asarray(available,bool)[None,:]
