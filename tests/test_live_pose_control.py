"""Scripted master, current-joint feedback, real WP12 FK, and fake physics."""
from dataclasses import asdict
import io
import json
from types import SimpleNamespace as N

import numpy as np
import pytest

from dexstation.contracts.backend import FakeBackend
from dexstation.contracts.limits import LimitReport, AngularViolation
from dexstation.control.commands import ArmCommand, HandCommand
from dexstation.control.takeover import ArmTakeover
from dexstation.inputs.arm_mapping import MasterIntentMapper
from dexstation.inputs.master_mapping import MasterPoseMapper, MappingParams, capture_step, pose_gaps
from dexstation.runtime.controller import LiveControlGate
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES, G20_MIMIC_JOINTS

PARAMS=dict(match_position_m=.05,match_orientation_rad=np.radians(20),match_dwell_s=.5,
            deviation_budget_m=.1,provisional=True)


@pytest.fixture
def scene(tmp_path):
    # Deliberately synthetic serial chain: no external robot assets or meshes.
    joints=[]
    axes=['0 0 1','0 1 0','1 0 0','0 1 0','1 0 0','0 1 0','1 0 0']
    for i,axis in enumerate(axes):
        joints.append(f'<joint name="j{i}" type="revolute"><parent link="l{i}"/><child link="l{i+1}"/>'
                      f'<origin xyz="{.15 if i else 0} 0 0"/><axis xyz="{axis}"/>'
                      '<limit lower="-3" upper="3" effort="100" velocity="1"/></joint>')
    path=tmp_path/'arm.urdf'
    path.write_text('<robot name="synthetic">'+''.join(f'<link name="l{i}"/>' for i in range(8))+''.join(joints)+'</robot>')
    return N(spec=N(**{s+'_'+kind:N(home_q=[0.]*count,urdf=path,tip_link='l7',base_link='l0')
                     for s in ('left','right') for kind,count in [('arm',7),('hand',21)]}),
             calibration={'teleop':{s:[0.]*7 for s in ('left','right')}})


class Limits:
    def __init__(self):
        self.reject_arm=False;self.reject_hand=False
        self.robots={s:N(arm_points={'arm'},hand_points={'hand'}) for s in ('left','right')}
    def check(self, arms, hands):
        from dexstation.contracts.limits import SpatialViolation
        angular=[AngularViolation('left','J1',1.,0.,'azimuth')] if self.reject_arm else []
        spatial=[SpatialViolation('left','hand','block',0.)] if self.reject_hand and hands['left'][0]>.1 else []
        return LimitReport(not (angular or spatial),spatial,angular,{}, {})


@pytest.fixture
def rig(scene):
    backend=FakeBackend();backend.applied_reference={}
    session=N(control_log=io.StringIO(),writer=None)
    clock=[0]
    mappers={s:MasterPoseMapper(scene,s) for s in ('left','right')}
    gate=LiveControlGate(scene,backend,session,Limits(),ArmTakeover(PARAMS),
                         mappers=mappers,clock=lambda:clock[0])
    return N(scene=scene,backend=backend,session=session,clock=clock,gate=gate,mappers=mappers,
             intent=MasterIntentMapper(scene))


def feed(rig, q, *, side='left', t=0.):
    rig.backend._observation.robot.sim_time_s=t
    rig.clock[0]=round(t*1e9)
    raw=np.degrees(q)-rig.mappers[side].offset_deg
    command=rig.intent.command(side,raw,t)
    rig.gate.receive([dict(channel=side+'_arm',sequence=round(t*1000),error=None,
        converted_command=asdict(command),received_monotonic_ns=rig.clock[0])])
    return command


def test_scripted_matching_capture_following_and_immediate_hands(rig):
    hand=HandCommand('left',dict.fromkeys(G20_JOINT_NAMES,.2),0.)
    rig.gate.receive([dict(channel='left_hand',error=None,converted_command=asdict(hand),received_monotonic_ns=0)])
    feed(rig,[0.]*7)
    commands=rig.gate.filter()
    assert commands==[hand] and rig.gate.decisions['left']['state']=='matching'
    assert rig.gate.decisions['right']['state']=='waiting'
    feed(rig,[0.]*7,t=.51)
    commands=rig.gate.filter()
    assert rig.gate.decisions['left']['state']=='capture'
    assert any(isinstance(c,ArmCommand) for c in commands)
    feed(rig,[0.]*7,t=.52)
    commands=rig.gate.filter()
    assert rig.gate.decisions['left']['state']=='following'
    rig.backend.apply(rig.gate.filter_targets(commands))
    assert rig.backend.commands[0].positions==pytest.approx([0.]*7)
    rig.gate.flush_events()
    assert 'capture_step' in rig.session.control_log.getvalue()
    # API decision is strict JSON, with measured units and provisional thresholds.
    assert json.loads(json.dumps(rig.gate.decisions,allow_nan=False))['left']['master_input']['available']


def test_current_feedback_not_applied_reference_is_q_now(rig,monkeypatch):
    q=np.array([.04,0,0,0,0,0,0]);rig.backend._observation.robot.arm_q[0]=q
    rig.backend.applied_reference['left_arm']=[1.]*7
    feed(rig,q)
    original=rig.mappers['left'].command;seen=[]
    def command(raw,previous,current):
        seen.append(current.copy());return original(raw,previous,current)
    monkeypatch.setattr(rig.mappers['left'],'command',command)
    assert rig.gate.filter()==[]
    assert seen[0]==pytest.approx(np.degrees(q))
    assert max(rig.gate.decisions['left']['gaps_m'].values())<1e-12


def test_far_start_exposes_matching_gaps_even_when_full_sweep_rejected(rig):
    # Real synthetic FK/solver reproduction: about 20 cm swept deviation.
    feed(rig,np.array([1.,.6,-.8,.5,.2,-.4,.3])*1.5)
    assert rig.gate.filter()==[]
    decision=rig.gate.decisions['left']
    assert decision['state']=='matching' and not decision['release']
    assert .17 <= decision['mapper']['candidate_sweep_m'] <= .22
    assert decision['mapper']['hold_reason']=='sweep'
    assert max(decision['gaps_m'].values())>.05
    assert rig.gate.filter_targets([ArmCommand('left',(1.,)*7,0.)])==[]


def test_limits_reject_arm_and_hold_without_clipping(rig):
    for t in (0.,.51,.52):
        feed(rig,[0.]*7,t=t);rig.gate.filter()
    rig.gate.limits.reject_arm=True
    feed(rig,[.001,0,0,0,0,0,0],t=.53)
    assert rig.gate.filter()==[]
    assert rig.gate.decisions['left']['state']=='hold'
    assert 'limit' in rig.gate.decisions['left']['reason']
    assert rig.gate.last['left']==[0.]*7
    rig.gate.limits.reject_arm=False
    feed(rig,[0.]*7,t=.54);rig.gate.filter()
    assert rig.gate.decisions['left']['state']=='matching'


def test_hands_hold_on_finger_limit_without_blocking_other_hand(rig):
    rig.gate.limits.reject_hand=True
    for side in ('left','right'):
        hand=HandCommand(side,dict.fromkeys(G20_JOINT_NAMES,.2),0.)
        rig.gate.receive([dict(channel=side+'_hand',error=None,converted_command=asdict(hand),received_monotonic_ns=0)])
    commands=rig.gate.filter()
    assert [c.side for c in commands]==['right']
    assert rig.gate.hands['left']==[0.]*21


def test_stale_during_solver_or_native_step_returns_waiting(rig,monkeypatch):
    feed(rig,[0.]*7);rig.gate.filter()
    feed(rig,[0.]*7,t=.51)
    original=rig.mappers['left'].command
    def slow(*args):
        result=original(*args);rig.clock[0]+=110_000_000;return result
    monkeypatch.setattr(rig.mappers['left'],'command',slow)
    assert rig.gate.filter()==[]
    assert rig.gate.decisions['left']['state']=='waiting'
    assert rig.gate.decisions['left']['reason']=='stale_input'
    rig.gate.filter_targets([ArmCommand('left',(1.,)*7,0.)])
    assert rig.gate.decisions['left']['state']=='waiting'


def test_missing_current_state_and_invalid_master_wait(rig):
    feed(rig,[0.]*7)
    rig.backend._observation.robot.arm_q[0,0]=np.nan
    assert rig.gate.filter()==[]
    assert rig.gate.decisions['left']['reason']=='no_current_arm_state'
    rig.backend._observation.robot.arm_q[0,0]=0.
    rig.gate.receive([dict(channel='left_arm',error='invalid',converted_command=None)])
    assert rig.gate.filter()==[]
    assert rig.gate.decisions['left']['state']=='waiting'


def test_capture_step_bound_and_failed_certificate(rig,monkeypatch):
    mapper=rig.mappers['left'];current=np.zeros(7);target=np.ones(7)
    step,certificate=capture_step(mapper,current,target)
    assert step is not None
    assert max(pose_gaps(mapper,step,current)[0].values())<=mapper.params.sweep_limit_m
    assert certificate['sweep_m']<=mapper.params.sweep_limit_m
    monkeypatch.setattr(mapper,'sweeps',lambda *args:[dict(sweep_m=.021)])
    step,_=capture_step(mapper,current,target)
    assert step is None, 'No capture command may bypass the WP12 2 cm certificate'


def test_capture_limits_endpoint_travel_even_for_straight_path(rig,monkeypatch):
    mapper=rig.mappers['left']
    monkeypatch.setattr(mapper,'executed_path',lambda current,target,times:np.array([target]))
    monkeypatch.setattr(mapper,'sweeps',lambda *args:[dict(sweep_m=0.)])
    step,_=capture_step(mapper,np.zeros(7),np.array([1.,0,0,0,0,0,0]))
    assert max(pose_gaps(mapper,step,np.zeros(7))[0].values())<=.02


@pytest.mark.parametrize('source_kind',['ros2','udp'])
def test_controller_run_with_scripted_master_and_native_motion(scene,tmp_path,monkeypatch,source_kind):
    from dataclasses import replace
    from helpers import bench_scene
    from dexstation.control.joint_motion import JointMotion
    from dexstation.runtime.health import InputHealth
    from dexstation.runtime import controller as module
    import dexstation.inputs.factories as factories
    import dexstation.recording.session as recording

    base=bench_scene('empty')
    arms={s+'_arm':replace(getattr(base.spec,s+'_arm'),urdf=str(scene.spec.left_arm.urdf),
        tip_link='l7',base_link='l0',home_q=(0.,)*7,joint_names=tuple(f'j{i}' for i in range(7))) for s in ('left','right')}
    composed=replace(base,spec=replace(base.spec,**arms),calibration=scene.calibration)
    clock=[0.]
    monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(module.time,'monotonic_ns',lambda:round(clock[0]*1e9))
    monkeypatch.setattr(module,'configure_runtime',lambda:None)
    monkeypatch.setattr(recording,'fingertip_offsets',lambda spec:{})
    limits=Limits();limits.with_task_keep_out=lambda keep_out:limits
    monkeypatch.setattr(module,'load_control_limits',lambda scene:(limits,dict(enabled=True,reason=None)))
    intent=MasterIntentMapper(scene)
    trace=[]
    class Backend(FakeBackend):
        name='sapien';motion_drives={}
        def __init__(self):
            super().__init__();self.motion=JointMotion(composed.spec,cache=tmp_path/'native')
            self.applied_reference={}
        def apply(self,commands):self.motion.accept(commands)
        def _apply_targets(self,commands):
            for c in commands:
                key=c.side+('_arm' if isinstance(c,ArmCommand) else '_hand')
                if isinstance(c,ArmCommand):
                    state=controller.gate.decisions[c.side]['state']
                    trace.append((self._observation.robot.sim_time_s,state,c.positions))
                    self._observation.robot.arm_q[0 if c.side=='left' else 1]=c.positions
                    self.applied_reference[key]=list(c.positions)
        def step(self,dt):
            for _ in range(round(dt/.001)):
                t=self._observation.robot.sim_time_s
                self.before_step(t)
                self._apply_targets(self.motion.advance_to(t))
                self.after_input();super().step(.001);clock[0]+=.001
    backend=Backend()
    class Source:
        decode_errors=0;received_packets=0
        health=InputHealth(lambda:clock[0])
        def poll(self,now):return []
        def drain_events(self):
            # Far start becomes aligned after 0.2 s; no arm may be sent early.
            q=[.8,.6,-.8,.5,.2,-.4,.3] if clock[0]<.2 else [.02,0,0,0,0,0,0]
            raw=np.degrees(q)-np.array([90.,90.,-90.,0,0,0,0])
            c=intent.command('left',raw,clock[0]);self.received_packets+=1
            return [dict(channel='left_arm',sequence=self.received_packets,converted_command=asdict(c),
                received_monotonic_ns=round(clock[0]*1e9),received_wall_time_ns=0,raw={},header={},error=None)]
        def boundary(self):return self.drain_events(),self.received_packets
        def close(self):pass
    source=Source()
    monkeypatch.setattr(factories,'Ros2Source',lambda *args,**kwargs:source)
    monkeypatch.setattr(factories,'CollectionUdpSource',lambda *args,**kwargs:source)
    monkeypatch.setattr(module,'create_backend',lambda *args,**kwargs:backend)
    statuses=[]
    controller=module.CollectionController(module.CollectionOptions('sapien',source_kind,tmp_path/'out',1.,
        runtime_scene=composed,hardware_lease={'held':True}),publish=statuses.append)
    result=controller.run()
    assert result['ticks']==30 and trace
    changed=[row for row in trace if max(abs(q) for q in row[2])>0]
    assert changed and all(state in ('capture','following') for _,state,_ in changed)
    assert min(t for t,_,_ in trace)>=.7
    assert controller.gate.decisions['left']['state']=='following'
    assert controller.gate.decisions['right']['state']=='waiting'
    assert controller.status()['takeover']['left']['gaps_m']['palm']<=.05
    logged=[json.loads(line) for line in (tmp_path/'out/events.jsonl').read_text().splitlines()]
    assert any(row.get('decision',{}).get('state')=='matching' and max(row['decision']['gaps_m'].values())>.05 for row in logged)


def test_pose_match_accepts_equivalent_pose_despite_full_turn_joint_difference(rig):
    # A full turn is an FK identity; master joint equality must not gate matching.
    target=np.array([0.,0,0,0,0,0,2*np.pi])
    feed(rig,target)
    rig.gate.filter()
    decision=rig.gate.decisions['left']
    assert max(decision['gaps_m'].values())<1e-12
    assert decision['orientation_rad']<1e-12
    feed(rig,target,t=.51)
    rig.gate.filter()
    assert rig.gate.decisions['left']['state']=='capture'


def test_live_hand_limits_reject_before_legacy_normalizer_clips(rig):
    from dexstation.control.commands import hand_command_from_packet
    from dexstation.control.protocol import HandCommandPacket
    names=[n for n in G20_JOINT_NAMES if n not in G20_MIMIC_JOINTS['left']]
    packet=HandCommandPacket('left','joint-radians',names,[100.]*len(names),[],[],0.)
    with pytest.raises(ValueError,match='rejected, never clipped'):
        hand_command_from_packet(packet,reject_limits=True)
    # Legacy recordings retain their original normalization path.
    assert max(hand_command_from_packet(packet).joint_positions.values())<100.
    hand=HandCommand('left',dict.fromkeys(G20_JOINT_NAMES,100.),0.)
    rig.gate.receive([dict(channel='left_hand',error=None,converted_command=asdict(hand),received_monotonic_ns=0)])
    assert rig.gate.filter()==[]
    assert rig.gate.decisions['left']['hand_release'] is False
    assert rig.gate.decisions['left']['hand_reasons']==['hand_model_limit']


def test_arms_independent_with_one_far_master(rig):
    for t in (0.,.51,.52):
        feed(rig,[1.,.6,-.8,.5,.2,-.4,.3],t=t)
        feed(rig,[0.]*7,side='right',t=t)
        output=rig.gate.filter()
    assert rig.gate.decisions['left']['state']=='matching'
    assert rig.gate.decisions['right']['state']=='following'
    assert [c.side for c in output]==['right']


def test_new_pose_recording_replays_slave_rows_without_master_intents(monkeypatch,tmp_path):
    from dexstation.inputs import factories
    source=N()
    monkeypatch.setattr(factories,'CollectionReplay',lambda *args,**kwargs:source)
    context=N(options=N(replay=tmp_path,loop_replay=False),profile={},initial={'input_clock_origin_ns':0},
        replay_episode=object(),replay_meta={'arm_mapping':{'pose_mapping':{'algorithm':'MasterPoseMapper'}}})
    result=factories.replay(context)
    assert result.emit_all and result.start==0.
    assert not hasattr(result,'motion_journal'), 'Never replay the raw master pose journal as robot joint targets'


def test_live_missing_limits_never_releases_arms_or_hands(rig):
    rig.gate.limits=None
    for t in (0.,.51,.52):
        feed(rig,[0.]*7,t=t)
        assert rig.gate.filter()==[]
    assert rig.gate.decisions['left']['state']=='matching'
    assert rig.gate.decisions['left']['hand_release'] is False
    assert rig.gate.last['left']==[0.]*7
    rig.gate.filter_targets([])
    assert rig.gate.decisions['right']['state']=='waiting'


def test_native_hold_freezes_reference_and_expired_input_waits(rig):
    for t in (0.,.51,.52):
        feed(rig,[0.]*7,t=t);commands=rig.gate.filter()
    rig.gate.filter_targets(commands)
    before=rig.gate.last['left'].copy()
    rig.gate.limits.reject_arm=True
    output=rig.gate.filter_targets([ArmCommand('left',(.01,0,0,0,0,0,0),.52)])
    assert output[0].positions==tuple(before)
    assert rig.gate.decisions['left']['state']=='hold'
    rig.clock[0]+=110_000_000
    rig.gate.filter_targets(output)
    assert rig.gate.decisions['left']['state']=='waiting'


def test_native_freshness_is_rechecked_after_slow_limits(rig,monkeypatch):
    for t in (0.,.51,.52):
        feed(rig,[0.]*7,t=t);rig.gate.filter()
    original=rig.gate.limits.check
    calls=[]
    def slow(arms,hands):
        if not calls:rig.clock[0]+=110_000_000
        calls.append(1)
        return original(arms,hands)
    monkeypatch.setattr(rig.gate.limits,'check',slow)
    output=rig.gate.filter_targets([ArmCommand('left',(.001,0,0,0,0,0,0),.52)])
    assert output[0].positions==(0.,)*7
    assert rig.gate.decisions['left']['state']=='waiting'
    assert rig.gate.decisions['left']['reason']=='stale_input'
    assert len(calls)>=2  # changed dual geometry was checked again


def test_live_gate_defers_disk_io_until_outside_native_apply(rig):
    class Journal:
        def write(self,value):raise AssertionError('disk write at native boundary')
    rig.session.control_log=Journal()
    feed(rig,[0.]*7)
    rig.gate.filter();rig.gate.filter_targets([])
    assert rig.gate.pending_events


def test_pose_target_rows_use_restored_simulation_clock():
    from dexstation.inputs.replay import CollectionReplay
    from dexstation.runtime.health import InputHealth
    source=CollectionReplay.__new__(CollectionReplay)
    source.motion_journal=None;source.start=0.;source.loop=False;source.cycles=0
    source.cycle_s=.04;source.times=np.array([0.,.02]);source.uniform_grid=True
    source.events=[[ArmCommand('left',(q,0,0,0,0,0,0),0.)] for q in (.1,.2)]
    source.emit_all=True;source._emitted_index=-1;source.received_packets=0
    source._input_events=[];source.latest_events={};source.health=InputHealth()
    source.row_time_origin_s=12.
    source.poll(.03)
    assert [e['scheduled_sim_time_s'] for e in source.drain_events()]==[12.,12.02]


def test_hold_freezes_motion_model_so_capture_cannot_resume_from_hidden_target(rig):
    from dexstation.control.joint_motion import JointMotion
    motion=JointMotion(rig.scene.spec,cache=rig.scene.spec.left_arm.urdf.parent/'native')
    rig.backend.motion=motion
    for t in (0.,.51,.52):
        feed(rig,[0.]*7,t=t);rig.gate.filter()
    motion.accept([ArmCommand('left',(.5,0,0,0,0,0,0),.52)])
    motion.advance_to(.5)
    assert motion.reference['left_arm'][0]>0
    # Waiting must freeze both the actual output and the hidden ramp/filter.
    rig.clock[0]+=110_000_000
    rig.gate.filter_targets(motion.commands())
    for name in ('requested','reference','filtered','velocity'):
        assert getattr(motion,name)['left_arm']==pytest.approx([0.]*7)
    assert motion.input_commands['left_arm'].positions==(0.,)*7
    assert rig.gate.decisions['left']['state']=='waiting'
