"""Duration-weighted scheduled-window measurements on causal samples."""
import math
import numpy as np
from .inventory import DIRECTIONS
from .signals import states, sector


def metric(value,unit='fraction',source='evaluator game stream',reason=None):
    if value is not None:
        value=float(value)
        if not math.isfinite(value): value=None; reason=reason or 'non-finite physical evidence'
    return dict(value=value,unit=unit,source=source,unavailable_reason=reason if value is None else None)


def nearest_rank(values,p):
    return float(sorted(values)[max(0,math.ceil(p*len(values))-1)]) if len(values) else None


def segments(times,values,start,end):
    """Clip piecewise-constant samples; never fill beyond recording coverage."""
    times=np.asarray(times,float); values=np.asarray(values)
    if len(times)<2: return np.array([]),values[:0],np.array([])
    left=np.maximum(times[:-1],start); right=np.minimum(times[1:],end)
    keep=right>left
    return left[keep],values[:-1][keep],(right-left)[keep]


def angle_for(event,angles=None):
    return angles[event.id] if angles and event.id in angles else DIRECTIONS.index(event.direction)*math.pi/4


def required_state(event,values,profile,angles=None):
    """The unfiltered button/trigger/stick predicate shared by both clocks."""
    active,k,raw=states(values,event.control,profile)
    p=profile['O1']['value']; atol=profile['O11']['value']['floating_comparison_atol']
    amount=event.amount if event.amount is not None else 1.
    if event.control in ('ls','rs'):
        theta=angle_for(event,angles)
        err=np.arctan2(math.cos(theta)*raw[:,1]-math.sin(theta)*raw[:,0],math.cos(theta)*raw[:,0]+math.sin(theta)*raw[:,1])
        return active&(k==int(sector(theta)))&(np.abs(err)<=p['angular_tolerance_rad']+atol)&(np.abs(np.linalg.norm(raw,axis=1)-amount)<=p['amount_tolerance']+atol)
    if event.control in ('lt','rt'):
        return active&(np.abs(raw[:,0]-amount)<=p['amount_tolerance']+atol)
    return active


def physical_hold(event,times,values,profile,angles,*,start_s,physics_rate_hz,supported):
    """Check every recorded physics sample in [matched head, scheduled end).

    No duration allowance or resampling. Durations only describe bad runs;
    one bad sample fails. Missing 1 kHz evidence cannot establish a hold.
    """
    reason=None
    atol=profile['O11']['value']['floating_comparison_atol']
    hz=profile['O1']['value']['hold']['rate_hz']
    if not supported: reason='required control channels unavailable'
    elif physics_rate_hz!=hz: reason='per-physics-step 1 kHz signals unavailable'
    elif start_s is None:
        return dict(status='not_initiated',reason='unmatched head; hold not initiated'),{}
    else:
        # Include the bracketing samples to verify coverage through the tail.
        lo=max(0,np.searchsorted(times,start_s,side='right')-1)
        hi=np.searchsorted(times,event.end_s,side='left')
        if (times[0]>start_s+atol or hi>=len(times) or
                not np.allclose(np.diff(times[lo:hi+1]),1/hz,rtol=0,atol=atol)):
            reason='incomplete per-physics-step signal coverage'
    if reason: return dict(status='unknown',reason=reason),{}
    keep=(times>=start_s)&(times<event.end_s)
    t=times[keep]; v=values[keep]
    from .inventory import INDICES
    if not np.isfinite(v[:,INDICES[event.control]]).all():
        return dict(status='unknown',reason='non-finite physical signal'),{}
    good=required_state(event,v,profile,angles)
    active=states(v,event.control,profile)[0]
    diagnostics={}
    for name,bad in (('bad',~good),('release',~active)):
        edges=np.diff(np.r_[False,bad,False].astype(int))
        starts=np.flatnonzero(edges==1); ends=np.flatnonzero(edges==-1)
        # A bad sample at t describes the recorded interval until t+1 ms,
        # clipped at scheduled release; ties select the first occurrence.
        runs=[(float(t[a]),float(min(t[b-1]+1/hz,event.end_s))) for a,b in zip(starts,ends)]
        longest=max(runs,key=lambda r:r[1]-r[0],default=None)
        diagnostics['hold_'+name+'_max']=metric(longest[1]-longest[0] if longest else 0.,'s','evaluator physics stream')
        for suffix,index in (('start',0),('end',1)):
            diagnostics['hold_'+name+'_'+suffix]=metric(longest[index] if longest else None,'s','evaluator physics stream','no '+name+' samples' if longest is None else None)
    diagnostics['hold_sample_count']=metric(len(t),'samples','evaluator physics stream')
    return dict(status='held' if good.all() else 'not_held',reason=None),diagnostics


def hold_life(left,good,weights,window_s,atol):
    """Full life at the judged head; good state resets it, absence decays it.

    Inputs are clipped causal game-stream intervals, not physics samples.
    LetGo is terminal even if the required state is acquired again later.
    """
    life=minimum=1.; absent=maximum=0.; let_go=None
    for start,ok,dt in zip(left,good,weights):
        if ok:
            absent=0.
            if let_go is None: life=1.
        else:
            absent+=dt; maximum=max(maximum,absent)
            if let_go is None:
                remaining=life*window_s
                life=max(0.,life-dt/window_s)
                if life*window_s<=atol:
                    let_go=float(start+remaining); life=0.
        minimum=min(minimum,life)
    return dict(failed=let_go is not None,final_life=life,min_life=minimum,
                let_go_s=let_go,max_absent_s=maximum)


def measure(event,times,values,profile,angles=None,source='evaluator game stream',*,start_s=None,life_window_s=None):
    start_s=event.start_s if start_s is None else start_s
    left,v,w=segments(times,values,start_s,event.end_s)
    duration=event.end_s-start_s
    atol=profile['O11']['value']['floating_comparison_atol']
    if not len(w):
        result=dict(occupancy=None,max_bad_s=None,max_internal_interruption_s=None,continuous={},active=False,reached=False,wrong_direction=False,over_level=False)
        if life_window_s is not None: result['hold']=hold_life(left,[],w,life_window_s,atol)
        return result
    active,k,raw=states(v,event.control,profile)
    p=profile['O1']['value']; continuous={}
    stick=event.control in ('ls','rs'); analog=stick or event.control in ('lt','rt')
    amount=event.amount if event.amount is not None else 1.
    wrong=np.zeros(len(w),bool); reached=bool(active.any()); over=False
    if stick:
        theta=angle_for(event,angles); target=amount*np.array([math.cos(theta),math.sin(theta)])
        r=np.linalg.norm(raw,axis=1); radial=r-amount
        err=np.arctan2(math.cos(theta)*raw[:,1]-math.sin(theta)*raw[:,0],math.cos(theta)*raw[:,0]+math.sin(theta)*raw[:,1])
        correct=(k==int(sector(theta)))&(np.abs(err)<=p['angular_tolerance_rad']+atol)&active
        good=required_state(event,v,profile,angles)
        wrong=active&~correct
        reached=bool(np.any(correct&(r>=amount-p['amount_tolerance']-atol)))
        over=bool(np.any(active&(r>amount+p['amount_tolerance']+atol)))
        residual=raw-target
        aw=w[active]; ae=err[active]
        for name,val in [('angle_signed_mean',np.average(ae,weights=aw) if len(aw) else None),('angle_abs_mean',np.average(np.abs(ae),weights=aw) if len(aw) else None),('angle_abs_max',np.max(np.abs(ae)) if len(aw) else None),('angle_abs_p95',weighted_quantile(np.abs(ae),aw,.95))]:
            continuous[name]=metric(val,'rad',source,'neutral throughout' if val is None else None)
        for name,val in [('angle_observed_duration',sum(aw)),('missing_active_duration',sum(w[~active])),('wrong_sector_dwell',sum(w[active&(k!=int(sector(theta)))]))]: continuous[name]=metric(val,'s',source)
        for name,val in [('radial_signed_mean',np.average(radial,weights=w)),('radial_abs_mean',np.average(np.abs(radial),weights=w)),('radial_abs_max',max(np.abs(radial)))]: continuous[name]=metric(val,source=source)
    elif analog:
        residual=raw-amount
        level=residual[:,0]
        good=required_state(event,v,profile,angles)
        reached=bool(np.any(active&(raw[:,0]>=amount-p['amount_tolerance']-atol)))
        over=bool(np.any(active&(level>p['amount_tolerance']+atol)))
        for name,val in [('level_signed_mean',np.average(level,weights=w)),('level_abs_mean',np.average(np.abs(level),weights=w)),('level_abs_max',max(np.abs(level))),('level_abs_p95',weighted_quantile(np.abs(level),w,.95))]: continuous[name]=metric(val,source=source)
    else:
        good=active
        residual=raw-1.
    bad_runs=[]; run=0.; run_start=None
    for i,(ok,weight) in enumerate(zip(good,w)):
        if not ok:
            if run_start is None: run_start=i
            run+=weight
        elif run_start is not None:
            bad_runs.append((run_start,i,run)); run=0.; run_start=None
    if run_start is not None: bad_runs.append((run_start,len(w),run))
    occupancy=float(np.sum(w[good])/duration)
    mean=np.average(residual,axis=0,weights=w)
    rmse=math.sqrt(float(np.sum(w*np.sum(residual**2,axis=1))/duration))
    jitter=math.sqrt(float(np.sum(w*np.sum((residual-mean)**2,axis=1))/duration))
    tv=float(np.sum(np.linalg.norm(np.diff(residual,axis=0),axis=1))/duration)
    continuous.update(rmse=metric(rmse,source=source),jitter=metric(jitter,source=source),total_variation=metric(tv,'fraction/s',source),observed_active_window=metric(sum(w),'s',source))
    if analog:
        continuous['target_level_occupancy']=metric(occupancy,source=source)
        continuous['target_level_first_entry']=metric(float(left[np.flatnonzero(good)[0]]) if good.any() else None,'s',source,'never attained' if not good.any() else None)
        continuous['target_level_last_exit']=metric(float(left[np.flatnonzero(good)[-1]]+w[np.flatnonzero(good)[-1]]) if good.any() else None,'s',source,'never attained' if not good.any() else None)
    result=dict(occupancy=occupancy,max_bad_s=max((r[2] for r in bad_runs),default=0.),max_internal_interruption_s=max((r[2] for r in bad_runs if r[0]>0 and r[1]<len(w)),default=0.),continuous=continuous,active=bool(active.any()),reached=reached,wrong_direction=bool(wrong.any()),over_level=over)
    if life_window_s is not None: result['hold']=hold_life(left,good,w,life_window_s,atol)
    return result


def weighted_quantile(values,weights,p):
    if not len(values): return None
    order=np.argsort(values); v=np.asarray(values)[order]; w=np.asarray(weights)[order]
    return float(v[min(len(v)-1,np.searchsorted(np.cumsum(w),p*sum(w),side='left'))])
