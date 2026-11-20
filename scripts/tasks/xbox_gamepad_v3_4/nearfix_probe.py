"""Station-only paired IK diagnosis, retaining geometry and targets."""
import json,sys
from pathlib import Path
import numpy as np
root=Path('/home/ubuntu/dexhand/build/nearfix');tree=root/'tree'
sys.path.insert(0,str(tree/'src'))
from dexstation.profiles.compose import compose,load_workbench,load_task
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import HandModel,load_asset
plugin=tree/'src/dexstation/task_plugins/xbox_gamepad_v3_4'
scene=compose(load_workbench(tree/'src/dexstation/examples/ar5_g20/data'),load_task(plugin/'data/task.json'),'sapien',seed=0)
hands={s:HandModel(scene.spec,s) for s in ('left','right')}
out=root/'output'/sys.argv[1];diag=[json.loads(l) for l in (out/'diagnostics.jsonl').open()];times=np.array([d['t'] for d in diag])
selected=[4.466,16.216,22.616,28.05,72,88,114]
rows=[]
for t in selected:
    d=diag[int(np.argmin(abs(times-t)))]; fingers=[]
    for side in ('left','right'):
        state=d['sides'][side];hand=hands[side]
        for finger,f in state['fingers'].items():
            control=f['control']; c=load_asset('xbox_one_s_controls.json')['controls'][control]
            from dexstation.model.spec import pose_to_matrix
            R=pose_to_matrix(scene.spec.gamepad.root_pose)[:3,:3];push=R@np.array(c['push'])
            # Rotate the trigger push with the target's amount (full correction may saturate at 1).
            if control in ('lt','rt'):
                from dexstation.model.kinematics import _rotation
                push=R@(_rotation(np.array(c['axis']),c['travel_rad']*min(1,f['amount']+.35))@c['push'])
            tests={}
            for palm_name in ('palm','target_palm'):
                for weight in (.01,0):
                    ik=hand.solve(finger,np.array(f['q_target']),np.array(state[palm_name]),np.array(f['target']),push,leading=finger=='thumb',iterations=500,tolerance_m=5e-5,normal_weight=weight)
                    tests[palm_name+':normal='+str(weight)]=dict(error_mm=ik.error_m*1000,normal_deg=ik.angle_deg,q=ik.q.tolist(),min_margin_deg=float(np.degrees(np.minimum(ik.q-hand.fingers[finger].lower,hand.fingers[finger].upper-ik.q).min())))
            from scipy.optimize import least_squares
            for leading in (False,True):
                if leading and finger!='index':continue
                chain=hand.fingers[finger];padlocal=hand.pads[finger][0];palm=np.array(state['palm']);target=np.array(f['target'])
                def residual(q):
                    local=padlocal
                    if leading:
                        tip,_=chain.frames(q,palm);surface=hand.surface[finger]
                        local=surface[int(np.argmax(surface@(tip[:3,:3].T@push)))]
                    return chain.point(q,palm,local)[0]-target
                fit=least_squares(residual,np.clip(f['q_target'],chain.lower+1e-9,chain.upper-1e-9),bounds=(chain.lower,chain.upper),ftol=1e-12,xtol=1e-12,gtol=1e-12,max_nfev=500)
                tests['trust_leading='+str(leading)]=dict(error_mm=float(np.linalg.norm(fit.fun)*1000),q=fit.x.tolist())
            if finger=='index':
                for leading in (False,True):
                    best=None
                    for seed in (np.array(f['q_target']),np.array([0.,.5,.5]),np.array([0.,1.,1.])):
                        ik=hand.solve(finger,seed,np.array(state['palm']),np.array(f['target']),push,leading=leading,iterations=499,tolerance_m=5e-5,normal_weight=0)
                        if best is None or ik.error_m<best.error_m:best=ik
                    tests['multiseed_leading='+str(leading)]=dict(error_mm=best.error_m*1000,normal_deg=best.angle_deg,q=best.q.tolist())
            fingers.append(dict(side=side,finger=finger,control=control,phase=f['phase'],baseline_reach_mm=f['reach_mm'],tests=tests))
    rows.append(dict(t=d['t'],fingers=fingers))
(out/'solver_probe_extended.json').write_text(json.dumps(rows,indent=2)+'\n')
print(json.dumps(rows,indent=2))
