"""Analyze retained near-fix station evidence; run on the station under its measurement lock."""
import json
import sys
from pathlib import Path
from collections import Counter
import numpy as np

ROOT = Path('/home/ubuntu/dexhand/build/nearfix')
sys.path.insert(0, str(ROOT / 'tree/src'))
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_eval import channel, false_allowed, summarize
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_tasks import task_steps
from dexstation.model.spec import pose_to_matrix
from dexstation.model.kinematics import _rotation

out = ROOT / 'output' / sys.argv[1]
read = lambda name: json.loads((out / (name + '.json')).read_text())
samples = np.load(out / 'signals.npy'); times = samples[:, 0]; signals = samples[:, 1:]
diag = [json.loads(l) for l in (out / 'diagnostics.jsonl').open()]
contacts = [json.loads(l) for l in (out / 'contacts.jsonl').open()]
ct = np.array([r['t'] for r in contacts]); dt = np.array([r['t'] for r in diag])
geom = read('geometry'); controls = geom['controls']; schedule = read('schedule')
meta = read('meta'); pose = pose_to_matrix(json.loads((ROOT/'tree/src/dexstation/task_plugins/xbox_gamepad_v3_4/assets/play_poses.json').read_text())['gamepad_root_pose'])
R, origin = pose[:3,:3], pose[:3,3]
local = lambda p: R.T @ (np.asarray(p) - origin)
instances = {(d['task']['cycle'], d['task']['index'], d['task']['start']) for d in diag if d['task']}
steps = [s for cycle, index, start in sorted(instances) for s in task_steps(schedule, index, start)]
near = lambda t: diag[int(np.argmin(abs(dt-t)))]

def points_at(t, part, span=.025):
    return [(r['t'], p) for r in contacts[np.searchsorted(ct,t-span):np.searchsorted(ct,t+.002,side='right')]
            for p in r['points'] if p['part']==part]

def phase(t):
    own = [s for s in steps if s.control.startswith('dpad')]
    active = [s for s in own if s.start <= t <= s.end]
    if active:return 'during press', active[-1].control
    past = [s for s in own if s.end < t <= s.end+.5 and not any(n.start>s.end and n.start<=t for n in own)]
    if past:return 'release <=0.5 s', past[-1].control
    return 'idle', None

edges = []
for name in controls:
    if not name.startswith('dpad'):continue
    armed = True
    for i,t in enumerate(times):
        value=signals[i,channel(controls[name]['channel'])]
        if value <= .3:armed=True
        if value >= .5 and armed:
            armed=False
            if false_allowed(name,t,steps):continue
            d=near(t)['sides']['left']; finger=d['fingers'].get('thumb',{})
            pts=points_at(t,'dpad'); total=sum(p['normal_N'] for _,p in pts)
            centroid=sum((local(p['p'])*p['normal_N'] for _,p in pts),start=np.zeros(3))/total if total else None
            ph, intended=phase(t)
            edges.append(dict(t=float(t),control=name,value=float(value),phase=ph,intended=intended,mode=d['mode'],state=d['state'],target=finger.get('control'),target_phase=finger.get('phase'),reach_mm=finger.get('reach_mm'),tracking_mm=finger.get('tracking_mm'),palm_error_mm=d['palm_error_mm'],palm_error_deg=d['palm_error_deg'],arm_error_deg=float(np.degrees(np.max(np.abs(np.array(d['arm_target'])-d['arm_q'])))),links=sorted({p['link'] for _,p in pts}),peak_normal_N=max((p['normal_N'] for _,p in pts),default=0),contact_local_mm=None if centroid is None else (centroid*1000).tolist(),contact_samples=len(pts),peak_penetration_mm=max((-1000*p['separation_m'] for _,p in pts),default=0)))

triggers=[]
for result in read('results'):
    if result['category']!='trigger':continue
    start,end=result['start'],result['end']; side=result['hand']; control=result['control']; c=controls[control]
    req=next(s.amount for s in steps if s.key==result['step'] and abs(s.start-start)<1e-5)
    mask=(times>=start)&(times<=end); vals=signals[mask,channel(c['channel'])]
    fs=[d['sides'][side]['fingers']['index'] for d in diag if start<=d['t']<=end and 'index' in d['sides'][side]['fingers'] and d['sides'][side]['fingers']['index']['control']==control]
    pts=[(r['t'],p) for r in contacts[np.searchsorted(ct,start):np.searchsorted(ct,end,side='right')] for p in r['points'] if p['part']==c['link']]
    by_tick={}
    for t,p in pts:by_tick.setdefault(t,[]).append(p)
    ticks=[]
    for t,ps in by_tick.items():
        # Logged force uses backend.contact_force convention: force ON robot. Negate for pad torque.
        force=sum((-np.asarray(p['force']) for p in ps),start=np.zeros(3))
        torque=sum((float(np.cross(local(p['p'])-c['hinge'],R.T@(-np.asarray(p['force'])))@c['axis']) for p in ps))
        fn=sum(p['normal_N'] for p in ps)
        centroid=sum((local(p['p'])*p['normal_N'] for p in ps),start=np.zeros(3))/fn
        q=near(t)['gamepad_q'][c['joint']]
        material=np.asarray(c['hinge'])+_rotation(np.asarray(c['axis']),-q)@(centroid-c['hinge'])
        ticks.append(dict(t=t,force_N=float(np.linalg.norm(force)),normal_N=fn,torque_Nm=torque,lever_mm=1000*abs(torque)/max(np.linalg.norm(force),1e-12),material_mm=(1000*material).tolist()))
    peak=lambda key:max((x[key] for x in ticks),default=0)
    med=lambda key:float(np.median([x[key] for x in ticks])) if ticks else None
    material=np.array([x['material_mm'] for x in ticks])
    triggers.append(dict(step=result['step'],control=control,task=result['task'],start=start,end=end,requested=req,peak=float(vals.max()),mean=float(vals.mean()),min=float(vals.min()),mean_abs_error=float(abs(vals-req).mean()),success=result['success'],failure=result.get('failure'),arm_state=result.get('arm_state'),reach_mm_median=float(np.median([f['reach_mm'] for f in fs])) if fs else None,reach_mm_max=max((f['reach_mm'] for f in fs),default=None),tracking_mm_median=float(np.median([f['tracking_mm'] for f in fs])) if fs else None,contact_fraction=len(ticks)/max(1,round((end-start)*1000)),links=sorted({p['link'] for _,p in pts}),normal_N_peak=peak('normal_N'),normal_N_median=med('normal_N'),torque_Nm_peak=peak('torque_Nm'),torque_Nm_median=med('torque_Nm'),lever_mm_median=med('lever_mm'),material_range_mm=np.ptp(material,axis=0).tolist() if len(material) else None,material_start_mm=material[0].tolist() if len(material) else None,material_end_mm=material[-1].tolist() if len(material) else None,peak_penetration_mm=max((-1000*p['separation_m'] for _,p in pts),default=0)))
arm=np.load(out/'arm_ticks.npy')
reel_ids={'menu_navigation','long_press','dpad_with_face','ads_and_aim','aim_and_fire','fire_and_aim_southpaw','strafe_and_burst','weapon_switch','dual_shoulders'}
report=dict(summary=read('summary'),reel_summary=summarize([r for r in read('results') if r['task'] in reel_ids],[e for e in read('false_events') if e['task'] in reel_ids]),false_phases=dict(Counter(e['phase'] for e in edges)),false_edges=edges,triggers=triggers,physics=dict(peak_arm_speed_deg_s=float(np.max(abs(arm[:,23:30]))),peak_ref_minus_q_deg=float(np.max(abs(arm[:,16:23]))),peak_arm_range_excess_deg=float(np.max(arm[:,9:16]))),joint_drives=read('joint_drives'))
(out/'analysis.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if k not in ('false_edges','joint_drives')},indent=2))
print('FALSE EDGES',json.dumps(edges,indent=2))
