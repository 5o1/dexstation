"""Numerical-only validity. Telemetry coverage is explicit, never presumed."""
import numpy as np
from .metrics import metric


def numerical_validity(times,values,available,telemetry,profile):
    p=profile['O3']['value']; reasons=[]
    def reason(kind,t,entity,value,threshold,unit,details):
        reasons.append(dict(kind=kind,time_s=float(t) if t is not None else None,entity=entity,measured=metric(value,unit,'physics telemetry'),threshold=metric(threshold,unit,'profile '+profile['O3']['id']),details=details))
    data={'gamepad':np.asarray(values)[:,np.asarray(available,bool)]}
    data.update(telemetry.get('fields',{}))
    for field in ('qdot','engine_caps'):
        if field in telemetry: data[field]=telemetry[field]
    for pair in telemetry.get('penetrations',[]):
        observed=np.asarray(pair.get('observed',np.ones(len(pair['depth_m']),bool)),bool)
        data['penetration:'+pair['pair']]=np.ma.array(pair['depth_m'],mask=~observed)
    tt=np.asarray(telemetry.get('times',times),float)
    for field,array in data.items():
        if array is None: continue
        a=np.ma.asarray(array,dtype=float)
        bad=np.argwhere(np.ma.filled(~np.isfinite(a),False))
        for index in bad:
            t=(times if field=='gamepad' else next((p['times'] for p in telemetry.get('penetrations',[]) if field=='penetration:'+p['pair']),tt))[index[0]] if field!='engine_caps' else None
            reason('non_finite',t,field+str(tuple(index[1:])),None,None,'unknown','NaN or infinity in available physical evidence')
    for record in telemetry.get('clamps',[]):
        reason('engine_velocity_clamp',record['time_s'],record['joint'],record.get('velocity'),record.get('engine_cap'),'rad/s','backend numerical velocity clamp flag')
    if 'qdot' in telemetry and 'engine_caps' in telemetry:
        q=np.asarray(telemetry['qdot']); caps=np.asarray(telemetry['engine_caps'])
        near=np.abs(q)>=caps-np.maximum(p['velocity_epsilon_absolute'],p['velocity_epsilon_relative']*caps)
        if not telemetry.get('explicit_clamp_flags_available',False):
            for i,j in np.argwhere(near): reason('engine_velocity_clamp',tt[i],str(j),abs(q[i,j]),caps[j],'rad/s','actual speed reaches backend-effective numerical cap')
    for pair in telemetry.get('penetrations',[]):
        ts=np.asarray(pair['times'],float); depth=np.asarray(pair['depth_m'],float)
        observed=np.asarray(pair.get('observed',np.ones(len(depth),bool)),bool)
        if pair.get('exempt',False): continue
        for i in np.flatnonzero(observed & (depth>=p['penetration_instant_m'])):
            reason('gross_penetration',ts[i],pair['pair'],depth[i],p['penetration_instant_m'],'m','instantaneous signed-distance depth')
            break
        run=0.
        for i in range(len(ts)-1):
            run=run+ts[i+1]-ts[i] if observed[i] and observed[i+1] and depth[i]>=p['penetration_sustained_m'] else 0.
            if run+profile['O11']['value']['floating_comparison_atol']>=p['penetration_duration_s']:
                reason('gross_penetration',ts[i+1],pair['pair'],depth[i],p['penetration_sustained_m'],'m',f'sustained depth for {run:.17g} s'); break
    coverage=set(telemetry.get('coverage',[]))
    # No production pair/interval certificate validator exists yet (issue 27).
    # Detector names and manifold files cannot certify negative coverage.
    if not telemetry.get('_synthetic_fixture',False): coverage.discard('penetration')
    missing=set(p['required_diagnostics'])-coverage
    for name in sorted(missing): reason('missing_diagnostic',None,name,None,None,'unknown','required detector coverage not supplied')
    invalid=any(r['kind']!='missing_diagnostic' for r in reasons)
    return dict(status='invalid' if invalid else 'unknown' if missing else 'valid',criteria_version=profile['O3']['id'],reasons=reasons)
