"""Station-only compact evidence tables; no scoring changes."""
import json,sys
from pathlib import Path
import numpy as np
root=Path('/home/ubuntu/dexhand/build/nearfix');out=root/'output'/sys.argv[1]
a=json.loads((out/'analysis.json').read_text())
lines=[]
for scope in ('summary','reel_summary'):
    lines.append(scope)
    for key,c in a[scope]['categories'].items():lines.append(f"{key}: {c['success']}/{c['steps']}; failures {c['failures']}")
lines.append('D-pad edges: t/control/phase/target/normal N/contact xyz mm/arm mm,deg/reach mm')
for e in sorted(a['false_edges'],key=lambda e:e['t']):
    lines.append(f"{e['t']:.3f} {e['control']} | {e['phase']} | {e['target']}:{e['target_phase']} | {e['peak_normal_N']:.2f} | {e['contact_local_mm']} | {e['palm_error_mm']:.2f},{e['palm_error_deg']:.2f} | {e['reach_mm']:.2f}")
lines.append('Triggers: step/peak,mean/req/reach median/force median/lever median/torque median')
for t in a['triggers']:
    lines.append(f"{t['step']} {t['control']} {t['peak']:.3f},{t['mean']:.3f}/{t['requested']} | reach {t['reach_mm_median']} | Fn {t['normal_N_median']} | lever {t['lever_mm_median']} | torque {t['torque_Nm_median']}")
contacts=[json.loads(l) for l in (out/'contacts.jsonl').open()];ct=np.array([r['t'] for r in contacts])
diag=[json.loads(l) for l in (out/'diagnostics.jsonl').open()];dt=np.array([d['t'] for d in diag])
for t in (4.466,16.216,28.05,72.,88.,114.):
    d=diag[np.argmin(abs(dt-t))];summ={}
    for r in contacts[np.searchsorted(ct,t-.02):np.searchsorted(ct,t+.001)]:
        for p in r['points']:
            key=(p['side'],p['link'],p['part'])
            summ[key]=max(summ.get(key,0),p['normal_N'])
    lines.append(f"CONTACTS t={t}: {summ}")
    for side in ('left','right'):
        s=d['sides'][side];lines.append(f"PALM {side} {s['mode']} mm={s['palm_error_mm']:.2f} deg={s['palm_error_deg']:.2f}")
probe=out/'solver_probe_extended.json'
if probe.exists():
    for p in json.loads(probe.read_text()):
        for f in p['fingers']:lines.append(f"PROBE {p['t']} {f['side']} {f['control']}: "+str({k:v['error_mm'] for k,v in f['tests'].items()}))
(out/'tables.txt').write_text('\n'.join(lines)+'\n')
print('\n'.join(lines))
