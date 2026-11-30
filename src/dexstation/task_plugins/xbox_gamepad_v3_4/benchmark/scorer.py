"""Independent full-episode benchmark scoring from external tasks and signals.

``score_episode`` never reads controller labels. Raw source logs and a declared
sampling grid are required; missing numerical telemetry remains unknown.
``EpisodeScorer`` accepts arbitrary contiguous chunks and reuses this same
translator at finalization, so cuts cannot reset a high state or remove idle.
"""
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from dexstation.contracts.versions import (
    BENCHMARK_SCORE_REPORT_SCHEMA, BENCHMARK_SIGNAL_INTERPRETATION_PROFILE, SDL3_LAYOUT_ID,
)
from .inventory import INDICES, FALSE_GROUP, ZONES, combo_tags
from .matching import expected_events, match, counts, timing_tier
from .metrics import metric, measure, nearest_rank, segments, angle_for, physical_hold
from .profiles import load_profile
from .signals import game_stream, translate, states, sector, range_faults
from .validity import numerical_validity

FLAGS=('same_group_false','wrong_direction','miss','under_actuated','not_held',
       'not_released','extra_on_target','other_group_false','timing_error','wrong_level','not_simultaneous')


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def _version(identifier, value, source):
    return dict(id=identifier,sha256=digest(value),source=source)


def _intervals(actual,end_s):
    intervals={}; current={}
    for a in actual:
        c=a['control']
        if a['kind'] in ('down','enter'): current[c]=a
        elif c in current:
            start=current.pop(c); intervals[start['id']]=(start['time_s'],a['time_s'])
    for a in current.values(): intervals[a['id']]=(a['time_s'],end_s)
    return intervals


def declared_contract_id(provenance, adapter=None):
    """Read the saved signal declaration and check any adapter declaration against it."""
    recorded = provenance.get('gamepad_signals', {}).get('gamepad', {}).get('layout_id')
    adapted = (adapter or {}).get('layout_id')
    if recorded is not None and adapted is not None and recorded != adapted:
        raise ValueError(f'Conflicting gamepad layout IDs in provenance and adapter: {recorded!r} and {adapted!r}')
    return recorded if recorded is not None else adapted


def require_v1_contract(contract_id):
    if contract_id != SDL3_LAYOUT_ID:
        raise ValueError(f'Legacy rhythm scoring requires contract_id {SDL3_LAYOUT_ID!r}; got {contract_id!r}')


def score_episode(events, times, values, *, contract_id, end_s, y_down, physics_rate_hz,
                  profile=None, available=None, task_mask=None, telemetry=None,
                  aborted=False, run_id='saved-episode', tasks=None, angles=None,
                  metadata=None, fixture=False):
    """Score one complete external schedule, retaining unobserved references.

    Inputs: Event sequence; raw timestamps; [N,32] normalized SDL3 v1 channels;
    explicit Y convention, source rate, immutable availability/task masks.
    Telemetry: coverage detector names, optional physical fields, clamps,
    penetrations, qdot/caps; see implementation notes for the exact contract.
    ``tasks`` partitions step IDs into external task windows. ``angles`` retains
    exact task-file radians while the shared cue API uses eight sector names.
    Missing provenance is explicitly unavailable, never borrowed from a run.
    """
    require_v1_contract(contract_id)
    profile=load_profile() if profile is None else profile
    events=tuple(events); times=np.asarray(times,float); raw=np.asarray(values,float).copy()
    if raw.shape!=(len(times),32): raise ValueError('signals must be [N,32]')
    if not math.isfinite(end_s) or end_s<=0: raise ValueError('end_s must be positive and finite')
    if physics_rate_hz<=0 or not math.isfinite(physics_rate_hz): raise ValueError('declare a positive source rate')
    if len({e.id for e in events})!=len(events): raise ValueError('duplicate step ID')
    for e in events:
        if e.control not in ZONES or not 0<=e.start_s<e.end_s<end_s: raise ValueError('invalid external step')
    masks_supplied=available is not None and task_mask is not None
    available=np.full(32,fixture,bool) if available is None else np.asarray(available,bool)
    task_mask=(available.copy() if fixture else np.zeros(32,bool)) if task_mask is None else np.asarray(task_mask,bool)
    if available.shape!=(32,) or task_mask.shape!=(32,): raise ValueError('masks must have 32 elements')
    if y_down: raw[:,[1,3]]*=-1
    telemetry=dict({} if telemetry is None else telemetry)
    telemetry['_synthetic_fixture']=fixture
    metadata=dict({} if metadata is None else metadata)
    if fixture:
        defaults=dict(mode='lockstep',clock_status='lockstep',observation_track=profile['report_defaults']['observation_track'],
            condition=dict(mode='preview',lead_s=None,window_s=profile['O7']['value']['preview_window_s'],cue_rate_hz=profile['O7']['value']['cue_rate_hz']))
        metadata=dict(defaults,**metadata)
    validity=numerical_validity(times,raw,available,telemetry,profile)
    # Preserve unknown samples as unknown evidence. Carry the last observation
    # solely to construct the observed ledger; no success uses affected spans.
    range_bad=range_faults(raw,available)
    finite=np.isfinite(raw[:,available]).all(axis=1)
    signal_good=finite & ~range_bad.any(axis=1)
    ledger_raw=raw.copy()
    for j in range(32):
        last=0.
        for i in range(len(times)):
            if np.isfinite(ledger_raw[i,j]): last=ledger_raw[i,j]
            else: ledger_raw[i,j]=last
    gt,gv,source_times=game_stream(times,ledger_raw,end_s,profile)
    eps=profile['O1']['value']['event_tolerance_s']; tol=profile['O11']['value']['floating_comparison_atol']
    # Ruling 1: eps is association/attribution (W5). Schedule on-time checks,
    # including the release deadline, use the profile's on-time tier (W3).
    windows=profile['O1']['value'].get('event_tiers_s')
    on_time_eps=windows[profile['O1']['value']['edge_on_time_tier']] if windows else eps
    hold_spec=profile['O1']['value'].get('hold')
    physical_hold_policy=bool(hold_spec and hold_spec['policy']=='physical-every-sample-v1')
    grid_complete=(times[0]<=0 and times[-1]>=end_s-tol and
                   np.allclose(np.diff(times),1/physics_rate_hz,rtol=0,atol=tol))
    # Step diagnostics describe observed signals independently of uncertified
    # penetration exclusion coverage. Official credit uses all components below.
    physics_complete=not ((set(profile['O3']['value']['required_diagnostics'])-{'penetration'})-set(telemetry.get('coverage',[])))
    native_clock_complete=telemetry.get('native_clock_complete',fixture)
    evidence_reasons=[dict(code=code,field='native_clock') for code in telemetry.get('evidence_reasons',[])]
    def add_evidence_reason(code,field):
        if not any(r['code']==code and r['field']==field for r in evidence_reasons):
            evidence_reasons.append(dict(code=code,field=field))
    if not native_clock_complete: add_evidence_reason('native_clock_coverage_unknown','native_clock')
    if not grid_complete or not telemetry.get('recorded_grid_complete',True): add_evidence_reason('recorded_grid_incomplete','signals')
    if aborted: add_evidence_reason('episode_aborted','execution')
    if not finite.all(): add_evidence_reason('non_finite_input','signals')
    if range_bad.any(): add_evidence_reason('input_out_of_range','signals')
    if validity['status']=='unknown' or any(r['kind']=='missing_diagnostic' for r in validity['reasons']):
        add_evidence_reason('numerical_coverage_unknown','numerical_validity')
    protocol_keys=('mode','condition','observation_track','clock_status')
    protocol_complete=all(metadata.get(k) is not None for k in protocol_keys)
    if not fixture and not masks_supplied: add_evidence_reason('adapter_masks_unavailable','signal_adapter')
    if not fixture and not protocol_complete: add_evidence_reason('protocol_metadata_unavailable','protocol')
    refs=expected_events(events)
    if angles:
        for r in refs:
            e=next(e for e in events if e.id==r['step_id'])
            if e.control in ('ls','rs'): r['sector']=int(sector(angle_for(e,angles)))
    actual=translate(gt,gv,profile,available,end_s)
    raw_actual=translate(times,ledger_raw,profile,available,end_s)
    for r in refs:
        observed=(times[0]-tol<=r['time_s']<=times[-1]+tol and available[list(INDICES[r['control']])].all())
        r['evidence']='observed' if observed else 'unobserved'
    pairs=match(refs,actual,eps,atol=tol)
    matched_r={r:a for r,a in pairs}; matched_a={a:r for r,a in pairs}
    rr={r['id']:r for r in refs}; aa={a['id']:a for a in actual}
    steps={e.id:e for e in events}
    wrong=match([r for r in refs if r['id'] not in matched_r],
                [a for a in actual if a['id'] not in matched_a],eps,wrong_sector=True,atol=tol)
    substitutions={a:r for r,a in wrong}
    post=profile['O6']['value']['post_release_s']
    bounds={}
    for s in events:
        nxt=min((e.start_s for e in events if FALSE_GROUP[e.control]==FALSE_GROUP[s.control] and e.group!=s.group and e.start_s>s.start_s),default=end_s)
        bounds[s.id]=(max(0,s.start_s-eps),min(end_s,s.end_s+post,nxt))
    def owner(a):
        t=a['time_s']
        candidates=[s for s in events if bounds[s.id][0]<=t<bounds[s.id][1]]
        own=[s for s in candidates if s.control==a['control']]
        same=[s for s in candidates if FALSE_GROUP[s.control]==FALSE_GROUP[a['control']]]
        eligible=own or same or candidates
        return min(eligible,key=lambda s:(not(s.start_s<=t<s.end_s),-s.start_s,s.id),default=None)
    timing_substitutions={}
    used_r=set(matched_r)|set(substitutions.values())
    used_a=set(matched_a)|set(substitutions)
    timing_candidates=[]
    for r in refs:
        if r['id'] in used_r: continue
        for a in actual:
            if a['id'] in used_a: continue
            if (a['control'],a['kind'],a['sector'])!=(r['control'],r['kind'],r['sector']): continue
            lo,hi=bounds[r['step_id']]
            if lo<=a['time_s']<hi:
                timing_candidates.append((abs(a['time_s']-r['time_s']),r['id'],a['id']))
    for _,rid,aid in sorted(timing_candidates):
        if rid not in used_r and aid not in used_a:
            timing_substitutions[aid]=rid; used_r.add(rid); used_a.add(aid)
    def phase(s,t):
        if s is None: return 'idle'
        context=[e for e in events if e.group==s.group]
        if any(e.start_s<=t<e.end_s for e in context): return 'during_press'
        if s.end_s<=t<bounds[s.id][1]: return 'post_release'
        return 'idle'
    intervals=_intervals(actual,min(end_s,float(times[-1])))
    extras={s.id:[] for s in events}; affected={s.id:set() for s in events}
    active_owner={}
    for a in actual:
        t=a['time_s']; onset=a['kind'] in ('down','enter')
        r_id=matched_a.get(a['id']); sub_id=substitutions.get(a['id']) or timing_substitutions.get(a['id'])
        s=steps[rr[r_id or sub_id]['step_id']] if r_id or sub_id else owner(a)
        inherited=active_owner.get(a['control']) if not onset else None
        ph=phase(s,t)
        if inherited and not r_id and not sub_id:
            s,ph=inherited
        a.update(matched_reference_id=r_id,substitution_reference_id=sub_id,
                 diagnostic='matched' if r_id else 'wrong' if a['id'] in substitutions else 'target_extra' if s and s.control==a['control'] else 'other_extra',
                 owner_step_id=s.id if s else None,affected_step_ids=[],false_activation=False,false_group=None,phase=ph)
        if windows:
            a['timing_tier']=timing_tier(t-rr[r_id]['time_s'],profile) if r_id else None
        allowed=bool(r_id or any(e.control==a['control'] and e.start_s<=t<e.end_s for e in events))
        # Wrong sector on an active target is wrong_direction, not false press.
        if onset and not allowed:
            a['false_activation']=True
            a['false_group']='same_group' if s and FALSE_GROUP[s.control]==FALSE_GROUP[a['control']] else 'other_group'
        if not r_id and a['id'] not in substitutions and s and s.control==a['control']: extras[s.id].append(a)
        if onset: active_owner[a['control']]=(s,ph)
        else: active_owner.pop(a['control'],None)
        if a['false_activation']:
            for e in events:
                if e.control==a['control']: continue
                if e.start_s<=t<e.end_s or e.end_s<=t<bounds[e.id][1]:
                    affected[e.id].add('same_group_false' if FALSE_GROUP[e.control]==FALSE_GROUP[a['control']] else 'other_group_false')
                    a['affected_step_ids'].append(e.id)
    # Persistent unrequested state: subtract all scheduled requests on its
    # control, then test its overlap against every active step.
    state_overlaps={s.id:{} for s in events}
    for a in actual:
        if a['kind'] not in ('down','enter'): continue
        lo,hi=intervals[a['id']]
        unrequested=[(lo,hi)]
        for requested in (e for e in events if e.control==a['control']):
            new=[]
            for l,h in unrequested:
                rid=next((r['id'] for r in refs if r['step_id']==requested.id and r['kind'] in ('down','enter')),None)
                permitted_start=min(requested.start_s,aa[matched_r[rid]]['time_s']) if rid in matched_r else requested.start_s
                if h<=permitted_start or l>=requested.end_s: new.append((l,h))
                else:
                    if l<permitted_start: new.append((l,permitted_start))
                    if h>requested.end_s: new.append((requested.end_s,h))
            unrequested=new
        for s in events:
            if s.control==a['control']: continue
            overlap=sum(max(0,min(h,s.end_s)-max(l,s.start_s)) for l,h in unrequested)
            if overlap>tol:
                state_overlaps[s.id][a['id']]=overlap
                affected[s.id].add('same_group_false' if FALSE_GROUP[s.control]==FALSE_GROUP[a['control']] else 'other_group_false')
                if s.id not in a['affected_step_ids']: a['affected_step_ids'].append(s.id)
    results=[]; result_by_id={}
    for s in events:
        own_refs=[r for r in refs if r['step_id']==s.id]
        head_ref=next(r for r in own_refs if r['kind'] in ('down','enter'))
        head=aa.get(matched_r.get(head_ref['id']))
        m=measure(s,gt,gv,profile,angles)
        raw_m=measure(s,times,ledger_raw,profile,angles,metadata.get('source_stream_label','evaluator physics stream'))
        continuous=dict(m['continuous'])
        continuous.update({'raw_'+k:v for k,v in raw_m['continuous'].items()})
        continuous['raw_occupancy']=metric(raw_m['occupancy'],'fraction','evaluator physics stream','no observed active interval' if raw_m['occupancy'] is None else None)
        continuous['raw_max_bad']=metric(raw_m['max_bad_s'],'s','evaluator physics stream','no observed active interval' if raw_m['max_bad_s'] is None else None)
        continuous['raw_max_internal_interruption']=metric(raw_m['max_internal_interruption_s'],'s','evaluator physics stream','no observed active interval' if raw_m['max_internal_interruption_s'] is None else None)
        hold_result=None
        if physical_hold_policy:
            hold_result,diagnostics=physical_hold(s,times,raw,profile,angles,
                start_s=head['time_s'] if head else None,physics_rate_hz=physics_rate_hz,
                supported=bool(available[list(INDICES[s.control])].all()))
            hold_good=hold_result['status']=='held'
            continuous.update(diagnostics)
            continuous['hold_start']=metric(head['time_s'] if head else None,'s','matched game-stream onset','unmatched head' if head is None else None)
            continuous['hold_end']=metric(s.end_s,'s','external schedule')
            continuous['hold_physics_rate']=metric(physics_rate_hz,'Hz','declared source rate')
        elif hold_spec:
            hold_good=False
            continuous['hold_start']=metric(head['time_s'] if head else None,'s',reason='unmatched head; hold not initiated' if head is None else None)
            continuous['hold_end']=metric(s.end_s,'s')
            continuous['hold_game_rate']=metric(profile['O2']['value']['game_rate_hz'],'Hz')
            body=measure(s,gt,gv,profile,angles,start_s=head['time_s'],life_window_s=hold_spec['window_s']) if head else None
            life=body['hold'] if body else None
            if life: hold_good=not life['failed']
            for name,key,unit in (('hold_final_life','final_life','fraction'),('hold_min_life','min_life','fraction'),('hold_absent_max','max_absent_s','s'),('hold_let_go_time','let_go_s','s')):
                continuous[name]=metric(life[key] if life else None,unit,reason='unmatched head; hold not initiated' if life is None else 'life never depleted' if key=='let_go_s' and life[key] is None else None)
        else:
            hold_good=bool(m['occupancy'] is not None and m['occupancy']+tol>=profile['O1']['value']['occupancy_min'] and m['max_bad_s']<=profile['O1']['value']['interruption_intervals']/profile['O2']['value']['game_rate_hz']+tol)
        for aid,rid in timing_substitutions.items():
            if rr[rid]['step_id']==s.id:
                continuous['timing_substitution_'+rid]=metric(aa[aid]['time_s']-rr[rid]['time_s'],'s','unmatched actual minus reference time')
        for aid,overlap in state_overlaps[s.id].items(): continuous['false_state_overlap_'+aid]=metric(overlap,'s','activation phase retained in actual event ledger')
        flags=set(affected[s.id]); target_extras=extras[s.id]
        if any(r['id'] in matched_r and abs(aa[matched_r[r['id']]]['time_s']-r['time_s'])>on_time_eps+tol for r in own_refs):
            flags.add('timing_error')
        activations=[a for a in actual if a['control']==s.control and a['kind'] in ('down','enter') and
                     (bounds[s.id][0]<=a['time_s']<bounds[s.id][1] or
                      (windows and a['matched_reference_id'] in {r['id'] for r in own_refs}))]
        analog=s.control in ('ls','rs','lt','rt')
        if (hold_spec and head is None) or not activations: flags.add('miss')
        if m['wrong_direction']: flags.add('wrong_direction')
        if analog and m['active'] and not m['reached']: flags.add('under_actuated')
        if m['over_level']: flags.add('wrong_level')
        if (hold_result['status']=='not_held' if physical_hold_policy else
                not hold_good and (not hold_spec or head is not None)): flags.add('not_held')
        if target_extras: flags.add('extra_on_target')
        if any(rr[rid]['step_id']==s.id for rid in timing_substitutions.values()): flags.add('timing_error')
        if any(r in substitutions.values() for r in [r['id'] for r in own_refs]): flags.add('wrong_direction')
        for r in own_refs:
            if r['id'] in matched_r: continue
            if any(a['control']==s.control and a['kind']==r['kind'] and a['sector']==r['sector'] and bounds[s.id][0]<=a['time_s']<bounds[s.id][1] for a in actual): flags.add('timing_error')
        # Local coverage includes the entire scheduled interval and release tail.
        required_end=max(s.end_s+on_time_eps,bounds[s.id][1])
        support=bool(available[list(INDICES[s.control])].all())
        local_grid=(times[0]<=s.start_s-eps+tol and times[-1]>=required_end-tol)
        missing=np.where(np.diff(times)>1/physics_rate_hz+tol)[0]
        local_grid=local_grid and not any(times[i]<required_end and times[i+1]>max(0,s.start_s-eps) for i in missing)
        local_finite=signal_good[(times>=max(0,s.start_s-eps))&(times<=required_end)].all()
        peers=[c for c in INDICES if FALSE_GROUP[c]==FALSE_GROUP[s.control]]
        peers_observed=all(available[list(INDICES[c])].all() for c in peers)
        verified=bool(local_grid and local_finite and physics_complete and native_clock_complete and peers_observed)
        if support and not peers_observed: add_evidence_reason('same_group_channel_unavailable',s.control)
        if physical_hold_policy and hold_result['status']=='unknown': verified=False
        # Use the same inclusive floating boundary as the release edge test.
        # Historical profiles retain their exact original persistence window.
        tail_start=s.end_s+on_time_eps+(tol if windows else 0.); tail_end=bounds[s.id][1]
        _,tail_values,tail_w=segments(gt,gv,tail_start,tail_end)
        tail_clean=not len(tail_w) or not states(tail_values,s.control,profile)[0].any()
        offsets=[a for a in actual if a['control']==s.control and a['kind'] in ('up','exit') and a['time_s']<=s.end_s+on_time_eps+tol and a['time_s']>=s.start_s-eps-tol]
        if verified and (activations or m['active']) and (not offsets or not tail_clean): flags.add('not_released')
        release='unverified' if not verified else 'not_released' if 'not_released' in flags else 'released'
        cycles=0; unmatched_down=False
        for a in target_extras:
            if a['kind'] in ('down','enter'): unmatched_down=True
            elif unmatched_down: cycles+=1; unmatched_down=False
        policy=profile['O6']['value']['policy']
        violations=flags-({'other_group_false'} if policy=='same-group-only-v1' else set())
        # Brief angular deviations remain flags; the profile's hold and edge
        # criteria decide success. Under-level detection remains independent.
        if hold_good:
            violations.discard('wrong_direction'); violations.discard('wrong_level')
        # A short active pulse can retain positive hold life while
        # overshooting the requested band on every observed game tick.
        if (profile['O1']['value'].get('require_analog_attainment') and analog
                and m['reached'] and m['occupancy'] == 0):
            flags.add('wrong_level')
            violations.add('wrong_level')
        success=verified and not violations and all(r['id'] in matched_r for r in own_refs)
        # Missing refs that have no late same-label edge still fail as miss or
        # missing release; wrong substitutions remain direction failures.
        if verified and not success and not violations:
            flags.add('timing_error'); violations.add('timing_error')
        ordered=[f for f in FLAGS if f in flags]
        result=dict(step_id=s.id,outcome='unsupported_asset' if not support else 'unverified' if not verified else 'success' if success else 'failure',success=bool(success) if support and verified else None,primary_failure=next((f for f in FLAGS if f in violations),None) if support and verified and not success else None,flags=ordered if support else [],occupancy=m['occupancy'] if support else None,max_bad_s=m['max_bad_s'] if support else None,max_internal_interruption_s=m['max_internal_interruption_s'] if support else None,release_evidence=release if support else 'unverified',extra_edges=len(target_extras),extra_cycles=cycles,continuous=continuous,annotations=dict(arm_not_ready=None,source=None,definition=None))
        results.append(result); result_by_id[s.id]=result
        if physical_hold_policy: result['hold_result']=hold_result
    groups=[]
    for gid in dict.fromkeys(e.group for e in events):
        members=[e for e in events if e.group==gid]
        if len(members)<2: continue
        chosen=[]
        for s in members:
            onset_ref=next(r for r in refs if r['step_id']==s.id and r['kind'] in ('down','enter'))
            a=aa.get(matched_r.get(onset_ref['id']))
            if a is None:
                a=next((a for a in actual if a['control']==s.control and a['kind']==onset_ref['kind'] and a['sector']==onset_ref['sector'] and bounds[s.id][0]<=a['time_s']<bounds[s.id][1]),None)
            chosen.append(a)
        full=all(a is not None for a in chosen)
        span=max(a['time_s'] for a in chosen)-min(a['time_s'] for a in chosen) if full else None
        overlap=max(0.,min(intervals[a['id']][1] for a in chosen)-max(intervals[a['id']][0] for a in chosen)) if full else None
        simultaneous=bool(full and span<=profile['decided']['simultaneity_span_s']+tol and overlap>0)
        for s in members:
            r=result_by_id[s.id]
            if not simultaneous:
                r['flags']=[f for f in FLAGS if f in set(r['flags'])|{'not_simultaneous'}]
                if r['success'] is True:
                    r.update(success=False,outcome='failure',primary_failure='not_simultaneous')
        groups.append(dict(group_id=gid,member_ids=[s.id for s in members],onset_span_s=span,common_overlap_s=overlap,simultaneous=simultaneous,success=bool(simultaneous and all(result_by_id[s.id]['success'] is True for s in members))))
    tasks=tasks or [dict(id='episode',start_s=0.,end_s=end_s,step_ids=[e.id for e in events])]
    task_results=[]
    tasks=sorted(tasks,key=lambda t:(t['start_s'],t['id']))
    for ti,t in enumerate(tasks):
        owned_start=0. if ti==0 else t['start_s']
        owned_end=tasks[ti+1]['start_s'] if ti+1<len(tasks) else end_s
        ids=t['step_ids']; false=sum(a['false_activation'] for a in actual if owned_start<=a['time_s']<owned_end)
        clean=not any(a['matched_reference_id'] is None and owned_start<=a['time_s']<owned_end for a in actual)
        complete=all(result_by_id[i]['outcome'] not in ('unverified','unsupported_asset') for i in ids) and physics_complete and times[0]<=owned_start+tol and times[-1]>=owned_end-tol and not any(times[i]<owned_end and times[i+1]>owned_start for i in np.where(np.diff(times)>1/physics_rate_hz+tol)[0])
        task_results.append(dict(task_id=t['id'],step_ids=ids,success=bool(all(result_by_id[i]['success'] is True for i in ids) and clean) if complete else None,evidence_status='complete' if complete else 'incomplete',false_activations=false))
    count=counts(refs,actual,pairs)
    def filtered_counts(onset):
        kinds=('down','enter') if onset else ('up','exit')
        r=[r for r in refs if r['kind'] in kinds]; a=[a for a in actual if a['kind'] in kinds]
        return counts(r,a,[(ri,ai) for ri,ai in pairs if rr[ri]['kind'] in kinds])
    success_n=sum(r['success'] is True for r in results)
    valid=validity['status']=='valid'
    def rate(n,d): return n/d if d else None
    strata=[]
    group_controls={e.group:[s.control for s in events if s.group==e.group] for e in events}
    primary={e.id:next(k for k in profile['O9']['value']['combo_precedence'] if k in combo_tags(group_controls[e.group])) for e in events}
    labels=metadata.get('step_strata',{})
    dimensions={'zone':{e.id:ZONES[e.control] for e in events},'control_action':{e.id:e.control+'/'+e.action for e in events},'combo_primary':primary}
    for dimension in ('transition_pair_gap','tempo','observation','information_condition','split','abxy_adjacency'):
        mapping={}
        for e in events:
            if dimension=='observation': key=metadata.get('observation_track') or 'unavailable'
            elif dimension=='information_condition': key=json.dumps(metadata.get('condition'),sort_keys=True)
            elif dimension=='abxy_adjacency':
                pair=set(group_controls[e.group])
                key='diagonal' if pair in ({'a','y'},{'b','x'}) else 'adjacent' if len(pair)==2 and pair<={'a','b','x','y'} else 'not_applicable'
            else: key=labels.get(e.id,{}).get(dimension,'unavailable')
            mapping[e.id]=key
        dimensions[dimension]=mapping
    for dimension,mapping in dimensions.items():
        for key in sorted(set(mapping.values())):
            ids={i for i,k in mapping.items() if k==key}
            r=[r for r in refs if r['step_id'] in ids]; a=[a for a in actual if a['owner_step_id'] in ids]
            ar={x['id'] for x in a}; rp={x['id'] for x in r}
            strata.append(dict(dimension=dimension,key=key,scheduled_steps=len(ids),successful_steps=sum(result_by_id[i]['success'] is True for i in ids),event_counts=counts(r,a,[(r,a) for r,a in pairs if r in rp and a in ar]),multi_tag=False,availability_reason='not supplied by external task manifest' if key=='unavailable' else None))
    for tag in sorted({tag for e in events for tag in combo_tags(group_controls[e.group])}):
        ids={e.id for e in events if tag in combo_tags(group_controls[e.group])}
        r=[r for r in refs if r['step_id'] in ids]; a=[a for a in actual if a['owner_step_id'] in ids]
        ar={x['id'] for x in a}; rp={x['id'] for x in r}
        strata.append(dict(dimension='combo_tag',key=tag,scheduled_steps=len(ids),successful_steps=sum(result_by_id[i]['success'] is True for i in ids),event_counts=counts(r,a,[(r,a) for r,a in pairs if r in rp and a in ar]),multi_tag=True,availability_reason=None))
    idle=[a for a in actual if a['owner_step_id'] is None]
    strata.append(dict(dimension='idle',key='episode_idle',scheduled_steps=0,successful_steps=0,event_counts=counts([],idle,[]),multi_tag=False,availability_reason=None))
    errors=[aa[a]['time_s']-rr[r]['time_s'] for r,a in pairs]; absolute=[abs(e) for e in errors]
    phys={'game_rate':metric(profile['O2']['value']['game_rate_hz'],'Hz'),'raw_rate':metric(physics_rate_hz,'Hz'),'raw_event_count':metric(len(raw_actual),'events','physics translator'),'raw_extra_edges':metric(len(raw_actual)-len(match(refs,raw_actual,eps,atol=tol)),'edges','physics translator'),'source_timestamp_max_age':metric(float(np.max(gt-source_times)) if len(gt) else None,'s'),'input_range_violations':metric(int(range_bad.sum()),'samples','raw normalized adapter')}
    raw_pairs=match(refs,raw_actual,eps,atol=tol); raw_matched={a for _,a in raw_pairs}
    raw_target_extra=0
    for a in raw_actual:
        if a['id'] not in raw_matched:
            s=owner(a)
            if s and s.control==a['control']: raw_target_extra+=1
    phys['raw_target_extra_edges']=metric(raw_target_extra,'edges','physics translator')
    phys['sector_switches']=metric(sum(a['kind']=='enter' and any(b['control']==a['control'] and b['time_s']==a['time_s'] and b['kind']=='exit' for b in actual) for a in actual),'switches')
    phys['threshold_recrossings']=metric(sum(a['kind']=='down' and a['diagnostic']=='target_extra' for a in actual),'onsets')
    phys['chatter_active_control_duration']=metric(sum(e.end_s-e.start_s for e in events),'control-s')
    phys['timing_substitution_count']=metric(len(timing_substitutions),'edges')
    duration=sum(e.end_s-e.start_s for e in events)
    phys['chatter_rate']=metric(sum(r['extra_edges'] for r in results)/duration if duration else None,'edges/control-s',reason='no scheduled active-control duration' if not duration else None)
    phys['chatter_affected_step_rate']=metric(rate(sum(r['extra_edges']>0 for r in results),len(events)),reason='no scheduled steps' if not events else None)
    for name,unit in [('hardware_speed_peak','rad/s'),('hardware_speed_exceedance_duration','s'),('joint_margin','rad'),('contact_force_peak','N'),('contact_impulse','N*s'),('forbidden_contact_duration','s'),('drive_tracking_error','rad'),('penetration_peak','m')]: phys[name]=metric(None,unit,'physics telemetry','not supplied')
    for key,value in telemetry.get('diagnostics',{}).items():
        phys[key]=value if value is not None else metric(None,'unknown','physics telemetry','not supplied')
    versions={}
    for name in ('specification','scorer','interpretation','scoring_profile','task_file','generator_split','physics','assets','mechanics','signal_adapter','observation','cue_clock','controller'):
        versions[name]=metadata.get('versions',{}).get(name,_version('unavailable',{'unavailable':name},'unavailable: not supplied in saved-log metadata'))
    versions['scoring_profile']=_version(profile['id'],profile,'profile argument; template '+str(Path(__file__).parent.parent/'data/benchmark/profiles'/(profile['id']+'.json')))
    versions['specification']=dict(id=profile['authority']['specification_id'],sha256=profile['authority']['sha256'],source=profile['authority']['path']+' at '+profile['authority']['commit'])
    versions['interpretation']=_version(BENCHMARK_SIGNAL_INTERPRETATION_PROFILE,profile['O2'],'profile O2 plus explicit adapter convention')
    versions['scorer']=_version('benchmark-scorer-draft-v1',{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in Path(__file__).parent.glob('*.py')},str(Path(__file__).parent))
    if 'task_file' not in metadata.get('versions',{}):
        versions['task_file']=_version('external-event-schedule',[asdict(e) for e in events],'evaluator supplied Event sequence')
    versions['signal_adapter']=_version(contract_id,dict(available=available.tolist(),task_mask=task_mask.tolist(),y_down=y_down),'explicit score_episode adapter arguments')
    if not fixture and not masks_supplied:
        versions['signal_adapter']=_version('unavailable',{'unavailable':'actual adapter masks'},'unavailable: actual masks not supplied')
    unavailable=lambda unit:metric(None,unit,'saved-log metadata','not supplied')
    # Honor only the publication fields explicitly required by this profile;
    # unavailable optional quantities do not create new owner requirements.
    required_fields=profile['O9']['value'].get('required_physical_fields',[])
    publication_complete=True
    if not fixture:
        for field in required_fields:
            if phys.get(field,{}).get('value') is None:
                publication_complete=False
                add_evidence_reason('required_field_unavailable','physical_diagnostics.'+field)
    if physical_hold_policy and any(r['hold_result']['status']=='unknown' and r['outcome']!='unsupported_asset' for r in results):
        add_evidence_reason('physical_hold_evidence_unknown','step_results')
    evidence_complete=not evidence_reasons
    eligible=bool(valid and evidence_complete and metadata.get('official_validity')!='not official')
    if 'official_validity' in metadata and metadata['official_validity']!='not official':
        raise ValueError('the optional retrospective declaration must be not official')
    timing_unknown={key:'not supplied in saved-log metadata' for key in
        ('wall_elapsed_s','deadline_misses','physics_overruns') if metadata.get(key) is None}
    report=dict(schema_version=BENCHMARK_SCORE_REPORT_SCHEMA,status='draft for owner review; not frozen',run_id=run_id,versions=versions,
      protocol=dict(mode=metadata.get('mode'),condition=metadata.get('condition'),task_rate_hz=profile['O7']['value']['cue_rate_hz'],game_rate_hz=profile['O2']['value']['game_rate_hz'],physics_rate_hz=physics_rate_hz,observation_track=metadata.get('observation_track'),controller_horizons=dict(prediction_actions=None,execution_prefix_actions=None,command_rate_hz=None,replan_rate_hz=None,observation_history_s=None,inference_delay_s=unavailable('s')),pi_reference='RTC arXiv:2506.07339v2 Section 4.2: 50 actions, 20 ms/action, nominal 1 s'),
      numerical_validity=validity,evidence_status='complete' if evidence_complete else 'incomplete',clock_status=metadata.get('clock_status'),
      coverage=dict(scheduled_steps=len(events),observed_steps=sum(r['outcome'] in ('success','failure') for r in results),unverified_steps=sum(r['outcome']=='unverified' for r in results),unsupported_asset_steps=sum(r['outcome']=='unsupported_asset' for r in results),unsupported_controller_steps=0,aborted=aborted,required_capabilities_complete=all(available[list(INDICES[c])].all() for c in profile['O4']['value']['mandatory_center'])),
      event_counts=count,onset_counts=filtered_counts(True),offset_counts=filtered_counts(False),expected_events=refs,actual_events=actual,matches=[dict(reference_id=r,actual_id=a,error_s=aa[a]['time_s']-rr[r]['time_s']) for r,a in pairs],step_results=results,group_results=groups,task_results=task_results,
      summary=dict(official_step_success=rate(success_n if eligible else 0,len(events)),valid_only_step_success=rate(success_n,len(events)) if eligible else None,macro_step_success=float(np.mean([s['successful_steps']/s['scheduled_steps'] for s in strata if s['dimension']=='combo_primary' and s['scheduled_steps']])) if events else None,group_success=rate(sum(g['success'] for g in groups) if eligible else 0,len(groups)),task_success=rate(sum(t['success'] is True for t in task_results) if eligible else 0,len(task_results)),clean_episode_success=bool(eligible and success_n==len(events) and count['fp']==0 and count['fn']==0),false_activations=sum(a['false_activation'] for a in actual),target_extra_edges=sum(r['extra_edges'] for r in results),target_extra_cycles=sum(r['extra_cycles'] for r in results),idle_extra_events=len(idle)),strata=strata,physical_diagnostics=phys,sim_to_real=dict(declaration=metadata.get('sim_to_real','unknown'),gaps=['Hardware speed, force, friction, compliance, sensing and installation calibration not established by signal scoring.']),
      timing=dict(signed_errors_s=errors,signed_median_s=nearest_rank(errors,.5),absolute_median_s=nearest_rank(absolute,.5),absolute_p90_s=nearest_rank(absolute,.9),absolute_p95_s=nearest_rank(absolute,.95),absolute_max_s=max(absolute) if absolute else None,unmatched_references=count['fn'],wall_elapsed_s=metadata.get('wall_elapsed_s'),simulated_s=end_s,realtime_factor=metadata.get('realtime_factor'),controller_compute=unavailable('s'),command_age=unavailable('s'),deadline_misses=metadata.get('deadline_misses'),physics_overruns=metadata.get('physics_overruns'),cue_transcript_artifact=metadata.get('cue_transcript_artifact','unavailable: not supplied')),
      legacy=metadata.get('legacy',[]),artifacts=metadata.get('artifacts',[]),attempts=metadata.get('attempts',dict(budget_id='offline-replay',attempt_index=0,all_run_ids=[run_id],seed_commitment=None,disclosed_seed=None)))
    if windows:
        tier_counts={kind:dict.fromkeys(windows,0) for kind in ('onsets','releases')}
        for pair in report['matches']:
            pair['timing_tier']=timing_tier(pair['error_s'],profile)
            kind='onsets' if rr[pair['reference_id']]['kind'] in ('down','enter') else 'releases'
            tier_counts[kind][pair['timing_tier']]+=1
        report['timing']['tier_counts']=tier_counts
    if 'official_validity' in metadata: report['official_validity']='not official'
    if 'physics_rate_hz' in metadata:
        report['protocol']['physics_rate_hz'] = metadata['physics_rate_hz']
    if physical_hold_policy:
        report['hold_judgment']='hold judged on the physical signal; switch hysteresis/debounce of the real device not modeled (to be supplied by the gamepad model, not by a scoring tolerance)'

    report['penetration_coverage']='synthetic' if fixture else 'unknown'
    report['evidence_reasons']=evidence_reasons
    report['evidence_components']=dict(step_scoring=bool(grid_complete and physics_complete and native_clock_complete and signal_good.all()),numerical=not any(r['kind']=='missing_diagnostic' for r in validity['reasons']),publication=publication_complete,adapter_protocol=bool(fixture or masks_supplied and protocol_complete))
    report['timing']['unavailable_reasons']=timing_unknown
    report['profile_identity']=dict(id=profile['id'],version=profile['version'],sha256=digest(profile))
    if fixture: report['fixture']=True
    return report


class EpisodeScorer:
    """Chunk accumulator: final scoring is identical to one saved-log replay."""
    def __init__(self,events,*,contract_id,**kwargs):
        require_v1_contract(contract_id)
        self.contract_id = contract_id
        self.events=tuple(events); self.kwargs=kwargs; self._times=[]; self._values=[]

    def append(self,times,values):
        times=np.asarray(times,float); values=np.asarray(values,float)
        if not len(times): return
        if values.shape!=(len(times),32): raise ValueError('signals must be [N,32]')
        if self._times and times[0]<=self._times[-1][-1]: raise ValueError('chunks overlap or time resets')
        self._times.append(times.copy()); self._values.append(values.copy())

    def finalize(self):
        return score_episode(self.events,np.concatenate(self._times),np.concatenate(self._values),
                             contract_id=self.contract_id,**self.kwargs)
