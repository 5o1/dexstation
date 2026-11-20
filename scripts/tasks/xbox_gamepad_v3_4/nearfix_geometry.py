"""Station-only geometric counterfactuals for every retained D-pad false edge."""
import json,sys
from pathlib import Path
import numpy as np
root=Path('/home/ubuntu/dexhand/build/nearfix'); tree=root/'tree'
sys.path[:0]=[str(tree/'src'),str(tree/'scripts/tasks/xbox_gamepad_v3_4')]
from dexstation.profiles.compose import compose,load_workbench,load_task
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import HandModel
from dexstation.model.kinematics import Chain
from derive_autopilot_controls import load_obj
from autopilot_clearance import ExactPad,voxel
out=root/'output'/sys.argv[1]
analysis=json.loads((out/'analysis.json').read_text())
diag=[json.loads(l) for l in (out/'diagnostics.jsonl').open()];times=np.array([d['t'] for d in diag])
plugin=tree/'src/dexstation/task_plugins/xbox_gamepad_v3_4'
scene=compose(load_workbench(tree/'src/dexstation/examples/ar5_g20/data'),load_task(plugin/'data/task.json'),'sapien',seed=0)
hand=HandModel(scene.spec,'left')
resource=Path('/home/ubuntu/gamepad_vla/assets/xbox_gamepad_physics_v0.4.3/resources/robotwin/full_controls')
dpad=Chain(resource/'mobility.urdf','dpad')
tri=load_obj(resource/'collision/sdf/dpad_0.obj')
samples=voxel(np.concatenate([tri.reshape(-1,3),tri.mean(1)]),.0004)
surface=hand.surface['thumb']; finger=hand.fingers['thumb']
from dexstation.model.spec import pose_to_matrix
pad_pose=pose_to_matrix(scene.spec.gamepad.root_pose)
rows=[]
for e in analysis['false_edges']:
    d=diag[int(np.argmin(abs(times-e['t'])))]; side=d['sides']['left']; f=side['fingers'].get('thumb')
    if not f:continue
    transform,_=dpad.frames(np.array([d['gamepad_q'][n] for n in dpad.active]),pad_pose)
    inverse=np.linalg.inv(transform)
    tests={}
    for name,q,palm in [('actual',f['q'],side['palm']),('commanded',f['q_target'],side['palm']),('ideal_palm_same_command',f['q_target'],side['target_palm'])]:
        tip,_=finger.frames(np.array(q),np.array(palm))
        T=inverse@tip
        points=surface@T[:3,:3].T+T[:3,3]
        inside=ExactPad.winding(tri,points)>.5
        distance=np.linalg.norm(points[:,None,:]-samples[None,:,:],axis=2).min(1)
        signed=np.where(inside,-distance,distance)
        tests[name]=dict(min_clearance_mm=float(signed.min()*1000),inside_samples=int(inside.sum()))
    rows.append(dict(t=e['t'],control=e['control'],phase=e['phase'],tests=tests))
(out/'geometry_counterfactual.json').write_text(json.dumps(rows,indent=2)+'\n')
print(json.dumps(rows,indent=2))
