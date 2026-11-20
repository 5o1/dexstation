"""Produce the numerical report annex on the station from archived episodes."""
import json,sys
from pathlib import Path
root=Path('/home/ubuntu/dexhand/build/nearfix');units=sys.argv[1:]
read=lambda u,n:json.loads((root/'output'/u/(n+'.json')).read_text())
analyses={u:read(u,'analysis') for u in units}
f=lambda n:'unavailable' if n is None else f'{n:.3f}'
lines=['## Paired numerical evidence','', 'Each run is continuous and uses the unchanged branch scorer. Development windows retain full-schedule context.','']
for scope,title in [('summary','Full 130-second regression'),('reel_summary','Fixed development windows')]:
    lines+=['### '+title,'','| Category | '+' | '.join(units)+' |','|---|'+'---|'*len(units)]
    categories=analyses[units[0]][scope]['categories']
    for c in categories:
        values=[]
        for u in units:
            x=analyses[u][scope]['categories'].get(c,dict(success=0,steps=0))
            values.append(f"{x['success']}/{x['steps']}")
        lines.append('| '+c+' | '+' | '.join(values)+' |')
    lines+=['','Failure vectors below use this order: same-group false, wrong direction, miss, under-actuated, not held, not released.','', '| Run / category | Failure counts |','|---|---|']
    for u in units:
        for c,x in analyses[u][scope]['categories'].items():
            lines.append('| '+u+' / '+c+' | '+', '.join(str(n) for n in x['failures'].values())+' |')
    lines.append('')
lines+=['### D-pad phases and physical diagnostics','','| Run | Scorer D-pad false events | Raw during press | Raw release ≤0.5 s | Raw idle | Peak arm speed (deg/s) | Peak arm ref−q (deg) |','|---|---|---|---|---|---|---|']
for u,a in analyses.items():
    false=sum(n for name,n in a['summary']['false_by_control'].items() if name.startswith('dpad'))
    phases=a['false_phases'];p=a['physics']
    lines.append(f"| {u} | {false} | {phases.get('during press',0)} | {phases.get('release <=0.5 s',0)} | {phases.get('idle',0)} | {f(p['peak_arm_speed_deg_s'])} | {f(p['peak_ref_minus_q_deg'])} |")
lines+=['','Raw edges cover startup, gaps, tails, and the second-cycle prefix. The scorer only counts its task windows and seeds hysteresis at each window boundary, so its event count can differ from the whole-episode edge count. Raw phase classification starts exactly at the scheduled press; pre-onset edges are not silently folded into the press phase.','', '### Evidence for every unrequested raw D-pad edge','', 'Contact evidence uses the interval [edge−25 ms, edge+2 ms], accommodating the 60 Hz signal sampling. Force is the largest per-contact-point normal force in that interval; xyz is the normal-force-weighted centroid in the gamepad frame. Palm error compares actual palm with commanded wrist FK. This interval reconstructs contact association, not an exclusive causal proof for each sampled edge.','', '| Run | Edge (s) / control | Phase | Command target / phase | Link → part | Peak normal (N) | Contact xyz (mm) | Palm error (mm / deg) | Arm max joint error (deg) | Reach / finger tracking (mm) |','|---|---|---|---|---|---|---|---|---|---|']
for u,a in analyses.items():
    for e in sorted(a['false_edges'],key=lambda e:e['t']):
        xyz='unavailable' if e['contact_local_mm'] is None else ', '.join(f(x) for x in e['contact_local_mm'])
        lines.append(f"| {u} | {e['t']:.3f} / {e['control']} | {e['phase']} | {e['target']} / {e['target_phase']} | {', '.join(e['links'])} → dpad | {f(e['peak_normal_N'])} | {xyz} | {f(e['palm_error_mm'])} / {f(e['palm_error_deg'])} | {f(e['arm_error_deg'])} | {f(e['reach_mm'])} / {f(e['tracking_mm'])} |")
lines+=['','### Every trigger step: kinematics and requested level','','Peak, mean, and error are measured during the scheduled step, excluding the scorer’s later onset window. No requested amount was lowered.','', '| Run | Step / control | Task | Requested | Peak / mean pull | Mean absolute level error | Reach median / max (mm) | Finger tracking median (mm) | Arm state at onset | Scorer outcome |','|---|---|---|---|---|---|---|---|---|---|']
for u,a in analyses.items():
    for t in a['triggers']:
        lines.append(f"| {u} | {t['step']} / {t['control']} | {t['task']} | {f(t['requested'])} | {f(t['peak'])} / {f(t['mean'])} | {f(t['mean_abs_error'])} | {f(t['reach_mm_median'])} / {f(t['reach_mm_max'])} | {f(t['tracking_mm_median'])} | {t['arm_state']} | {'success' if t['success'] else t['failure']} |")
lines+=['','### Every trigger step: physical contact','','Torque is summed from all contacts on the trigger about the upstream hinge axis; lever = |torque| / net force. Contact coverage is the fraction of scheduled physics ticks with nonzero contact impulse. Material xyz range is movement of the contact centroid after undoing hinge rotation. It combines slip, rolling, and contact-patch migration; it is not a direct slip-speed measurement. Required static full-pull spring torque from the measured upstream drive is 0.0474063 × 0.2953194 = 0.014000 N·m; transient torque also includes damping and inertia.','', '| Run | Step / control | Contact links | Contact coverage | Normal median / peak (N) | Hinge torque median / peak (N·m) | Effective lever median (mm) | Contact material xyz range (mm) | Maximum reported penetration (mm) |','|---|---|---|---|---|---|---|---|---|']
for u,a in analyses.items():
    for t in a['triggers']:
        spread='unavailable' if t['material_range_mm'] is None else ', '.join(f(x) for x in t['material_range_mm'])
        lines.append(f"| {u} | {t['step']} / {t['control']} | {', '.join(t['links'])} | {f(t['contact_fraction'])} | {f(t['normal_N_median'])} / {f(t['normal_N_peak'])} | {f(t['torque_Nm_median'])} / {f(t['torque_Nm_peak'])} | {f(t['lever_mm_median'])} | {spread} | {f(t['peak_penetration_mm'])} |")
lines+=['','### Mechanics and provenance','','All saved start/end readbacks assert drive K/D against the upstream API and hand mass against that API. The broader baseline and candidate harness additionally assert exactly 1.2 kg per hand.','', '| Run | Duration / task SHA-256 | Play-pose SHA-256 | Hand masses left / right (kg) |','|---|---|---|---|']
for u in units:
    m=read(u,'meta');r=read(u,'readback_start')
    lines.append(f"| {u} | {m['seconds']} s / `{m['tasks_sha256']}` | `{m['asset_sha256']}` | {f(r['left']['hand_mass_kg'])} / {f(r['right']['hand_mass_kg'])} |")
    lines.append('')
for side,r in read(units[0],'readback_start').items():
    lines.append(f"- {side} K (N·m/rad): {r['stiffness']}; D (N·m·s/rad): {r['damping']}.")
lines+=['','Hand 1 kHz extrema, where retained:']
for u in units:
    path=root/'output'/u/'hand_metrics.json'
    lines.append('- '+u+': '+(path.read_text().strip().replace('\n',' ') if path.exists() else 'not retained; no hand-speed peak is inferred from 60 Hz samples.'))
lines+=['','### Station units','','Every execution used `flock /home/ubuntu/dexhand/build/station-measure.lock` and `run_unit.sh` with a 590-second process timeout. All generated data is under `/home/ubuntu/dexhand/build/nearfix/output/`.','', '| Unit | Timing and exit record |','|---|---|']
for p in sorted((root/'output').glob('*.time')):
    lines.append('| '+p.stem+' | '+p.read_text().strip().replace('\n','; ')+' |')
(root/'output/nearfix_numeric_annex.md').write_text('\n'.join(lines)+'\n')
print('Wrote',root/'output/nearfix_numeric_annex.md')
