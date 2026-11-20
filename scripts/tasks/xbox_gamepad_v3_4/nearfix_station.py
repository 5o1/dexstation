"""Station-only 130 s baseline; reference physics cadence, current goal admission, no tuning."""
import json, sys, time, hashlib
from collections import Counter
from dataclasses import asdict
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET
import numpy as np
root=Path('/home/ubuntu/dexhand/build/nearfix'); tree=root/'tree'; out=root/'output'/sys.argv[1]
sys.path.insert(0,str(tree/'src'))
from dexstation.backends.sapien_physics import CollectionSapienBackend, PHYSICS_DT
from dexstation.control.joint_motion import load_profile
from dexstation.contracts.takeover import FakeTakeover
from dexstation.profiles.compose import compose,load_workbench,load_task
from dexstation.runtime.controller import ControlGate
from dexstation.control.workspace_limits import load_limits
from dexstation.model.mechanics import command_limits,arm_drive,hand_mass
from dexstation.model.spec import pose_to_matrix
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_plan import finger_target
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_eval import summarize
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import IkAutopilotSource
plugin=tree/'src/dexstation/task_plugins/xbox_gamepad_v3_4'
scene=compose(load_workbench(tree/'src/dexstation/examples/ar5_g20/data'),load_task(plugin/'data/task.json'),'sapien',seed=0)
out.mkdir(parents=True,exist_ok=False)
backend=CollectionSapienBackend(scene,work_dir=out/'physics',render=False,motion_profile=load_profile('station'),environment_collisions=True,gamepad_collisions=True,resource_root=Path('/home/ubuntu/gamepad_vla/assets/xbox_gamepad_physics_v0.4.3/resources'))
def readback():
    data={}
    for s in ('left','right'):
        api=arm_drive(scene.spec,s)
        names=list(getattr(scene.spec,s+'_arm').joint_names)
        js=[backend.joints[s][n] for n in names]
        K=[float(j.stiffness) for j in js]; D=[float(j.damping) for j in js]
        prefix='right_' if s=='right' else ''
        hand_names=[prefix+e.get('name') for e in ET.parse(getattr(scene.spec,s+'_hand').urdf).getroot().findall('link')]
        masses={n:float(backend.links[s][n].mass) for n in hand_names}
        data[s]=dict(joint_names=names,stiffness=K,damping=D,hand_mass_kg=sum(masses.values()),hand_link_masses=masses,engine_max_joint_velocity_rad_s={n:float(backend.joints[s][n].get_max_velocity()) for n in backend.joint_order[s]},api_drive=api,command_limits=command_limits(scene.spec,s))
        np.testing.assert_allclose(K,[220]*4+[30]*3,rtol=1e-6,atol=1e-6)
        np.testing.assert_allclose(K,api['stiffness']['values'],rtol=1e-6,atol=1e-6)
        np.testing.assert_allclose(D,api['damping']['values'],rtol=1e-6,atol=1e-6)
        np.testing.assert_allclose(sum(masses.values()),hand_mass(scene.spec,s)['mass_kg'],rtol=1e-6,atol=1e-6)
        np.testing.assert_allclose(sum(masses.values()),1.2,rtol=1e-6,atol=1e-6)
    return data
backend.reset()
try:
    startup=readback()
    (out/'readback_start.json').write_text(json.dumps(startup,indent=2)+'\n')
    (out/'source_sha256.json').write_text(json.dumps({str(p.relative_to(tree)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [*plugin.glob('autopilot*.py'),plugin/'assets/play_poses.json',plugin/'data/autopilot/game_combos_v1.json',tree/'src/dexstation/examples/ar5_g20/data/workbench.json']},indent=2)+'\n')
    print('MECH readback gate passed',flush=True)
    source=IkAutopilotSource(scene.spec,plugin/'data/autopilot/game_combos_v1.json',scene=scene)
    limits=load_limits(scene.limits_path,scene).with_task_keep_out(scene.task['keep_out'])
    session=SimpleNamespace(control_log=open(out/'decisions.jsonl','w'),writer=None,last_sim_time_s=0.)
    gate=ControlGate(scene,backend,session,limits,FakeTakeover())
    # Current main admits goals before JointMotion generates references, as the MECH adapter does.
    backend.motion.admission=gate.admit_targets
    flat=lambda o:SimpleNamespace(**asdict(o.robot),**o.task)
    obs=backend.observe();source.observe(flat(obs))
    names={s:backend.joint_order[s][:7] for s in ('left','right')}
    lim={s:np.array([backend.joints[s][n].get_limit()[0] for n in names[s]]) for s in names}
    rows=[]; samples=[]; states=[]; switch=[]; active={}; hold_samples=Counter(); frame=0
    previous_v={s:None for s in names}; start=time.monotonic()
    hand_metrics={s:dict(peak_speed_rad_s=0.,peak_ref_minus_q_rad=0.) for s in names}
    contact_file=open(out/'contacts.jsonl','w')
    diagnostic_file=open(out/'diagnostics.jsonl','w')
    gamepad_links={l.entity:l.name for l in backend.gamepad.articulation.get_links()}
    robot_links={l.entity:(side,name) for side,links in backend.links.items() for name,l in links.items()}
    def contacts():
        points=[]
        for contact in backend.scene.get_contacts():
            entities=[b.entity for b in contact.bodies]
            if not any(e in gamepad_links for e in entities) or not any(e in robot_links for e in entities):continue
            ri=next(i for i,e in enumerate(entities) if e in robot_links)
            side,name=robot_links[entities[ri]]
            part=gamepad_links[entities[1-ri]]
            for p in contact.points:
                impulse=np.asarray(p.impulse,float)
                if np.linalg.norm(impulse)<1e-12:continue
                # Same sign convention as CollectionSapienBackend.contact_force.
                force=impulse/PHYSICS_DT*(1 if ri==0 else -1)
                points.append(dict(side=side,link=name,part=part,p=np.asarray(p.position).tolist(),normal=np.asarray(p.normal).tolist(),force=force.tolist(),normal_N=abs(float(impulse@np.asarray(p.normal)))/PHYSICS_DT,separation_m=float(p.separation)))
        if points:contact_file.write(json.dumps(dict(t=backend._ticks*PHYSICS_DT,points=points))+'\n')
    def diagnostic(t):
        data=dict(t=t,task=source.timeline.current(),sides={},gamepad_q=backend.gamepad.joint_positions())
        steps=source.timeline.steps() if source.timeline.origin is not None else []
        for side in names:
            mode=source.modes[side][source.mode[side]];hand=source.hands[side]
            actual=source.palm[side];target=source.arms[side].hand_pose(source.arm_target[side])
            angle=np.arccos(np.clip((np.trace(actual[:3,:3].T@target[:3,:3])-1)/2,-1,1))
            entry=dict(mode=mode['name'],state=source.arm_state[side],palm=actual.tolist(),target_palm=target.tolist(),palm_error_mm=float(np.linalg.norm(actual[:3,3]-target[:3,3])*1000),palm_error_deg=float(np.degrees(angle)),arm_q=source.arm_q[side].tolist(),arm_target=source.arm_target[side].tolist(),fingers={})
            for finger in mode['fingers']:
                own=sorted((s for s in steps if s.hand==side and s.finger==finger and s.control in mode['controls']),key=lambda s:s.start)
                ft=finger_target(finger,own,t,mode['idle'][finger],source.controls)
                if not (ft['control'].startswith('dpad') or ft['control'] in ('lt','rt')):continue
                key=(side,finger)
                if key not in source.commanded:continue
                point=source.geometry.world(source.commanded[key][1]);push=source.geometry.target(ft['control'])[1]
                commanded=source.finger_q[side][finger]
                prefix='right_' if side=='right' else ''
                measured=np.array([float(backend.robots[side].get_qpos()[backend.joint_order[side].index(prefix+n)]) for n in hand.fingers[finger].active])
                local=hand.pads[finger][0]
                if finger in ('thumb',):
                    tip,_=hand.fingers[finger].frames(commanded,actual)
                    surface=hand.surface[finger];local=surface[int(np.argmax(surface@(tip[:3,:3].T@push)))]
                cp=hand.fingers[finger].point(commanded,actual,local)[0]
                mp=hand.fingers[finger].point(measured,actual,local)[0]
                entry['fingers'][finger]=dict(control=ft['control'],phase=ft['phase'],depth=ft['depth'],amount=ft['amount'],step=None if ft['step'] is None else ft['step'].key,target=point.tolist(),commanded_point=cp.tolist(),measured_point=mp.tolist(),reach_mm=float(np.linalg.norm(cp-point)*1000),tracking_mm=float(np.linalg.norm(mp-cp)*1000),q=measured.tolist(),q_target=commanded.tolist())
            data['sides'][side]=entry
        diagnostic_file.write(json.dumps(data)+'\n')
    def track(t):
        for s in names:
            path=source.path[s]; state=source.arm_state[s]; mode=source.modes[s][source.mode[s]]['name']
            old=active.get(s)
            if old is None or old[0] is not path:
                row=dict(side=s,mode=mode,start_s=t,settle_start_s=None,ready_s=None,duration_s=None)
                switch.append(row); active[s]=(path,row);old=active[s]
            row=old[1]
            if state=='settle' and row['settle_start_s'] is None:row['settle_start_s']=t
            if state=='ready' and row['ready_s'] is None:
                row['ready_s']=t;row['duration_s']=t-row['start_s']
            states.append(dict(t=t,side=s,mode=mode,state=state,path_s=float(source.path_s[s])))
    with open(out/'commands.jsonl','w') as commands:
        while backend._ticks < round(130/PHYSICS_DT):
            t=float(obs.robot.sim_time_s);cmds=source.poll(t);events=source.drain_events();track(t)
            commands.write(json.dumps(dict(t=t,commands=[dict(kind=type(c).__name__,**asdict(c)) for c in cmds],events=events))+'\n')
            backend.apply(cmds)
            for s,d in gate.decisions.items():
                if d['state']=='hold':hold_samples[(s,d['reason'])]+=1
            frame+=1;target=min(round(130/PHYSICS_DT),int((frame/60)/PHYSICS_DT+1e-9))
            while backend._ticks < target:
                backend.step(PHYSICS_DT)
                contacts()
                for i,s in enumerate(names):
                    q=np.array(backend.robots[s].get_qpos()[:7]);v=np.array(backend.robots[s].get_qvel()[:7])
                    a=np.full(7,np.nan) if previous_v[s] is None else (v-previous_v[s])/PHYSICS_DT
                    previous_v[s]=v
                    hand_q=np.array(backend.robots[s].get_qpos()[7:]);hand_v=np.array(backend.robots[s].get_qvel()[7:])
                    hand_metrics[s]['peak_speed_rad_s']=max(hand_metrics[s]['peak_speed_rad_s'],float(np.max(abs(hand_v))))
                    hand_metrics[s]['peak_ref_minus_q_rad']=max(hand_metrics[s]['peak_ref_minus_q_rad'],float(np.max(abs(backend.motion.reference[s+'_hand']-hand_q))))
                    ref=backend.motion.reference[s+'_arm'];over=np.maximum(lim[s][:,0]-q,q-lim[s][:,1])
                    rows.append([backend._ticks*PHYSICS_DT,i,*np.degrees(q),*np.degrees(over),*np.degrees(ref-q),*np.degrees(v),*np.degrees(a)])
            obs=backend.observe();source.sense_contacts(source.contact_reader(backend));source.observe(flat(obs));track(float(obs.robot.sim_time_s))
            samples.append([float(obs.robot.sim_time_s),*source.signals])
            diagnostic(float(obs.robot.sim_time_s))
            if frame%600==0:print('simulation seconds',obs.robot.sim_time_s,flush=True)
    contact_file.close();diagnostic_file.close()
    (out/'hand_metrics.json').write_text(json.dumps(hand_metrics,indent=2)+'\n')
    final=readback()
    (out/'readback_end.json').write_text(json.dumps(final,indent=2)+'\n')
    status=source.autopilot_status()
    (out/'summary.json').write_text(json.dumps(summarize(source.results,source.false_events,task_count=source.task_runs),indent=2)+'\n')
    (out/'geometry.json').write_text(json.dumps(source.geometry.data,indent=2)+'\n')
    (out/'schedule.json').write_text(json.dumps(source.tasks,indent=2)+'\n')
    (out/'joint_drives.json').write_text(json.dumps({j.name:dict(stiffness=float(j.stiffness),damping=float(j.damping),limits=j.get_limits().tolist()) for j in backend.gamepad.articulation.get_active_joints()},indent=2)+'\n')
    for name,obj in [('results',source.results),('false_events',source.false_events),('switches',switch),('arm_states',states)]:
        (out/(name+'.json')).write_text(json.dumps(obj,indent=2)+'\n')
    np.save(out/'arm_ticks.npy',np.array(rows));np.save(out/'signals.npy',np.array(samples))
    meta=dict(seconds=130,wall_seconds=time.monotonic()-start,scene=scene.spec.name,status=status,ik_failure_kinds=source.ik_failure_kinds,profile=load_profile('station'),solver=backend.solver_record,hold_admission_samples=[dict(side=s,reason=r,count=n) for (s,r),n in hold_samples.items()],asset_sha256=hashlib.sha256((plugin/'assets/play_poses.json').read_bytes()).hexdigest(),tasks_sha256=hashlib.sha256((plugin/'data/autopilot/game_combos_v1.json').read_bytes()).hexdigest())
    (out/'meta.json').write_text(json.dumps(meta,indent=2)+'\n')
    print(json.dumps(dict(success=status['success'],steps=status['steps'],categories=status['categories'],false_by_control=status['false_by_control'],hold_admission_samples=meta['hold_admission_samples'])),flush=True)
    session.control_log.close()
finally:
    backend.close()
