"""Station-only local wrist search: trigger reach with collision-free index geometry.

Keeps mechanics, control surface points, tasks, gains, and assignments unchanged.
Ranks wrist translations by contact residual, shell clearance, and displacement.
The selected candidate must clear exact collision meshes, including away fingers
and the existing straight approach. Generated evidence is outside the source tree.
"""
import copy,itertools,json,sys
from pathlib import Path
import numpy as np
root=Path('/home/ubuntu/dexhand/build/nearfix');tree=root/'tree'
sys.path[:0]=[str(tree/'src'),str(tree/'scripts/tasks/xbox_gamepad_v3_4')]
from dexstation.profiles.compose import compose,load_workbench,load_task
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel,HandModel,GamepadGeometry,load_asset
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_plan import control_states
from dexstation.model.kinematics import _rotation
from autopilot_clearance import HandPoints,PadBody,ExactPad
plugin=tree/'src/dexstation/task_plugins/xbox_gamepad_v3_4'
scene=compose(load_workbench(tree/'src/dexstation/examples/ar5_g20/data'),load_task(plugin/'data/task.json'),'sapien',seed=0)
pad=GamepadGeometry(scene.spec);poses=load_asset('play_poses.json')
resources=Path('/home/ubuntu/gamepad_vla/assets/xbox_gamepad_physics_v0.4.3/resources/robotwin/full_controls')
body=PadBody(resources);exact=ExactPad(resources)
out=root/'output'/sys.argv[1];out.mkdir(exist_ok=False)

def clearance(points,exclude,precise=False):
    # Exclude only intentional fingertip contact with its requested control.
    if precise:
        best=.01
        for name,tri in exact.parts.items():
            if name==exclude:continue
            lo,hi=tri.min(axis=(0,1)),tri.max(axis=(0,1))
            box=np.maximum(np.maximum(lo-points,points-hi),0)
            lower=np.linalg.norm(box,axis=1);near=lower<best
            if not near.any():continue
            pts=points[near]
            distances=np.linalg.norm(pts[:,None,:]-exact.samples[name][None,:,:],axis=2).min(1)
            inside=ExactPad.winding(tri,pts)>.5
            best=min(best,float(np.where(inside,-distances,distances).min()))
        return best
    plane=points@body.normals.T-body.d
    per=np.maximum.reduceat(plane,body.starts,axis=1)
    keep=np.array([name!=exclude for name in body.names])
    return float(per[:,keep].min(axis=1).min())

new=copy.deepcopy(poses);report={}
for side in ('left','right'):
    mode=next(m for m in poses['sides'][side]['modes'] if m['name']=='shoulder')
    hand=HandModel(scene.spec,side);arm=ArmModel(scene.spec,side)
    hp=HandPoints(getattr(scene.spec,side+'_hand').urdf,size=.004)
    relative=np.array(mode['hand_in_gamepad']);old=pad.pose@relative
    away={f:np.array(v) for f,v in mode['approach']['away_fingers'].items()}
    states=[s for s in control_states(side).values() if s['control'] in mode['controls']]
    trigger='lt' if side=='left' else 'rt'
    states.append(dict(control=trigger,finger='index',depth=.001,amount=.6))
    sign=1 if side=='left' else -1
    candidates=[]
    anchor=pad.target(trigger,amount=1.)[0]
    accessibility={}
    for amount in (0.,.6,1.):
        point=pad.target(trigger,amount=amount)[0]
        accessibility[str(amount)]=clearance(((point-pad.pose[:3,3])@pad.rotation)[None,:],pad.controls[trigger]['link'],True)
    print('TARGET CLEARANCE',side,accessibility,flush=True)
    offsets=[(axis,angle,inward,front) for axis in range(3) for angle in (-20.,-10.,0.,10.,20.) for inward,front in ((0.,0.),(.01,.01))]
    for k,(axis,angle,inward,front) in enumerate(offsets):
        rotation=pad.rotation@_rotation(np.eye(3)[axis],np.radians(angle))@pad.rotation.T
        target=old.copy();delta=np.array([sign*inward,front,0.])
        target[:3,:3]=rotation@old[:3,:3]
        target[:3,3]=anchor+rotation@(old[:3,3]-anchor)+pad.rotation@delta
        ik=arm.solve(target,mode['arm_q'],iterations=160)
        if ik.error_m>.0005 or ik.angle_deg>.5:continue
        palm=arm.hand_pose(ik.q)
        qs={f:q.copy() for f,q in away.items()}
        errors=[];coll=.05;solutions=[]
        for st in states:
            p,push=pad.target(st['control'],depth=st['depth'],amount=st.get('amount',0))
            fit=hand.solve('index',qs['index'],palm,p,push,iterations=120,tolerance_m=.0001)
            qs['index']=fit.q;errors.append(fit.error_m)
            for link,T in hand.fingers['index'].link_frames(fit.q,palm).items():
                if link not in hp.links:continue
                points=hp.links[link]@T[:3,:3].T+T[:3,3]
                local=(points-pad.pose[:3,3])@pad.rotation
                exclude=pad.controls[st['control']]['link'] if link=='index_distal' else None
                coll=min(coll,clearance(local,exclude))
            solutions.append(dict(state=st,q=fit.q.tolist(),error_m=fit.error_m))
        # Conservative hulls may overfill an exact mesh by ~2.4 mm; check
        # finalists against exact meshes before accepting any collision result.
        score=max(errors)+sum(errors)+max(0,.002-coll)*2+.03*np.linalg.norm(delta)
        candidates.append(dict(k=k,rotation_axis=axis,rotation_deg=angle,delta=delta.tolist(),q=ik.q.tolist(),palm=palm.tolist(),worst_error_m=max(errors),hull_clearance_m=coll,score=score,solutions=solutions))
        if k%5==0:print(side,k,'best error mm',min(c['worst_error_m'] for c in candidates)*1000,flush=True)
    candidates.sort(key=lambda c:c['score'])
    accepted=[]
    for c in candidates[:12]:
        palm=np.array(c['palm']);worst=.05
        qs={f:q.copy() for f,q in away.items()}
        # Away fingers and palm must remain clear too.
        allpoints=hp.world(hand,qs,palm)
        for link,points in allpoints.items():
            if link.startswith('index_'):continue
            worst=min(worst,clearance((points-pad.pose[:3,3])@pad.rotation,None,True))
        for solution in c['solutions']:
            st=solution['state'];q=np.array(solution['q'])
            for link,T in hand.fingers['index'].link_frames(q,palm).items():
                if link not in hp.links:continue
                points=hp.links[link]@T[:3,:3].T+T[:3,3]
                exclude=pad.controls[st['control']]['link'] if link=='index_distal' else None
                worst=min(worst,clearance((points-pad.pose[:3,3])@pad.rotation,exclude,True))
        c['exact_clearance_m']=worst
        if worst<0 or c['worst_error_m']>.001:continue
        # Verify the unchanged retreat direction and length against new wrist.
        path=[];q=np.array(c['q']);direction=pad.rotation@np.array(mode['approach']['direction'],float);direction/=np.linalg.norm(direction)
        valid=True;approach_clear=.05
        for j in range(1,13):
            target=palm.copy();target[:3,3]+=direction*mode['approach']['lift_m']*j/12
            fit=arm.solve(target,q,iterations=300);q=fit.q
            if fit.error_m>.001 or fit.angle_deg>.5:valid=False;break
            path.append(q.tolist())
            for points in hp.world(hand,away,arm.hand_pose(q)).values():
                approach_clear=min(approach_clear,clearance((points-pad.pose[:3,3])@pad.rotation,None,True))
        c['approach_clearance_m']=approach_clear
        if valid and approach_clear>=0:accepted.append(c)
    report[side]=dict(target_clearance_m=accessibility,candidates=candidates,accepted=accepted)
    if accepted:
        best=accepted[0];m=next(m for m in new['sides'][side]['modes'] if m['name']=='shoulder')
        m['arm_q']=best['q'];m['hand_in_gamepad']=(np.linalg.inv(pad.pose)@np.array(best['palm'])).tolist()
        m['source']='nearfix_pose_search: shell-clear wrist translation; evidence '+str(out)
        print('SELECTED',side,best['delta'],best['worst_error_m'],best['exact_clearance_m'],flush=True)
    else:print('NO ACCEPTABLE POSE',side,flush=True)
(out/'search.json').write_text(json.dumps(report,indent=2)+'\n')
if all(report[s]['accepted'] for s in report):
    (out/'play_poses.json').write_text(json.dumps(new,indent=1)+'\n')
