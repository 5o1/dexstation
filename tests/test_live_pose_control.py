"""Scripted master, commanded references, real WP12 FK, and fake physics."""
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
from dexstation.inputs.master_mapping import LIVE_MAPPING_PARAMS, MasterPoseMapper
from dexstation.runtime.controller import LiveControlGate
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES, G20_MIMIC_JOINTS

PARAMS=dict(schema='dexhand-takeover-v3',parts=['left_arm','right_arm'])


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
    mappers={s:MasterPoseMapper(scene,s,LIVE_MAPPING_PARAMS) for s in ('left','right')}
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


def test_scripted_first_frame_following_and_immediate_hands(rig):
    hand=HandCommand('left',dict.fromkeys(G20_JOINT_NAMES,.2),0.)
    rig.gate.receive([dict(channel='left_hand',error=None,converted_command=asdict(hand),received_monotonic_ns=0)])
    feed(rig,[0.]*7)
    commands=rig.gate.filter()
    assert hand in commands and any(isinstance(c,ArmCommand) for c in commands)
    assert rig.gate.decisions['left']['state']=='following'
    assert rig.gate.decisions['right']['state']=='waiting'
    rig.backend.apply(rig.gate.filter_targets(commands))
    assert rig.backend.commands[0].positions==pytest.approx([0.]*7)
    rig.gate.flush_events()
    assert 'capture_step' not in rig.session.control_log.getvalue()
    assert json.loads(json.dumps(rig.gate.decisions,allow_nan=False))['left']['master_input']['available']


def test_held_reference_initializes_q_now_and_measured_joints_are_information(rig,monkeypatch):
    q=np.array([.04,0,0,0,0,0,0]);rig.backend._observation.robot.arm_q[0]=q
    feed(rig,[0.]*7)
    original=rig.mappers['left'].command;seen=[]
    def command(raw,previous,current):
        seen.append(current.copy());return original(raw,previous,current)
    monkeypatch.setattr(rig.mappers['left'],'command',command)
    assert rig.gate.filter()
    assert seen[0]==pytest.approx([0.]*7)
    decision=rig.gate.decisions['left']
    assert decision['measured_gaps_m']['palm']>.03
    assert decision['measured_rad']==pytest.approx(q)


def test_linkerta_placeholder_and_old_receipt_never_become_master_input(rig, monkeypatch):
    from dexstation.inputs.linkerta_reader import MEASUREMENT_FRAME, READER_NODE
    from dexstation.inputs.replay import Ros2Source

    callbacks = {}
    def subscribe(_type, topic, callback, _qos):
        callbacks[topic] = callback
    node = N(create_subscription=subscribe,
             get_publishers_info_by_topic=lambda _topic: [N(node_name=READER_NODE, endpoint_gid=b'own')])
    epoch = 10**18
    rig.clock[0] = 10**9
    monkeypatch.setattr('time.time_ns', lambda: epoch + rig.clock[0])
    monkeypatch.setattr('time.monotonic_ns', lambda: rig.clock[0])
    source = Ros2Source(rig.intent, node=node, joint_state_type=object,
                        clock=lambda: rig.clock[0] / 10**9)
    rig.gate.source = source
    rig.gate.last['left'] = [-.10297442586781486, np.pi/2, 0., 0., 0., 0., 0.]
    callback = callbacks['/left_arm_joint_control']

    def receive(frame, acquired_ns, values=None):
        sec, nanosec = divmod(epoch + acquired_ns, 10**9)
        callback(N(name=[], position=[0.]*7 if values is None else values,
                   header=N(frame_id=frame, stamp=N(sec=sec, nanosec=nanosec))))
        rig.gate.receive(source.drain_events())
        return rig.gate._input('left')

    command, status = receive('', rig.clock[0])
    assert command is None and status['reason'] == 'no LinkerTA encoder acquisition stamp'
    assert rig.gate.filter() == []
    assert not rig.gate.decisions['left']['master_input']['available']
    assert rig.gate.decisions['left']['reference_rad'] == rig.gate.last['left']

    acquired = rig.clock[0] - 80_000_000
    command, status = receive(MEASUREMENT_FRAME, acquired)
    assert command.raw_master_deg == (0.,)*7 and status['available']
    assert status['age_s'] == pytest.approx(.08)
    rig.clock[0] += 30_000_000
    _, status = receive(MEASUREMENT_FRAME, acquired)
    assert not status['available'] and status['reason'] == 'stale_input'
    assert rig.gate.filter() == []

    _, status = receive(MEASUREMENT_FRAME, rig.clock[0])
    assert status['available']
    command, status = receive(MEASUREMENT_FRAME, rig.clock[0], [0.]*6)
    assert command is None and status['reason'] == 'expected 7 finite arm positions'
    assert source.poll(source.clock()) == []
    command, status = receive(MEASUREMENT_FRAME, rig.clock[0] - 251_000_000)
    assert command is None and status['reason'] == 'LinkerTA encoder acquisition stamp is stale or in the future'


def test_far_start_follows_on_the_first_healthy_frame(rig):
    feed(rig,np.array([1.,.6,-.8,.5,.2,-.4,.3])*1.5)
    commands=rig.gate.filter()
    decision=rig.gate.decisions['left']
    assert decision['state']=='following' and decision['release']
    assert decision['reason'] is None and decision['mapper']['sweep_enabled'] is False
    assert rig.gate.filter_targets(commands)[0].positions==commands[0].positions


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
    assert rig.gate.decisions['left']['state']=='following'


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


def test_missing_measurement_does_not_block_but_missing_reference_and_input_wait(rig):
    feed(rig,[0.]*7)
    rig.backend._observation.robot.arm_q[0,0]=np.nan
    assert rig.gate.filter()
    assert rig.gate.decisions['left']['measured_rad'] is None
    rig.gate.last['left']=None
    assert rig.gate.filter()==[]
    assert rig.gate.decisions['left']['reason']=='no_commanded_reference'
    rig.gate.last['left']=[0.]*7
    rig.gate.receive([dict(channel='left_arm',error='invalid',converted_command=None)])
    assert rig.gate.filter()==[]
    assert rig.gate.decisions['left']['state']=='waiting'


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

    def sleep(delay):
        clock[0] += delay

    monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(module.time,'monotonic_ns',lambda:round(clock[0]*1e9))
    monkeypatch.setattr(module.time,'sleep',sleep)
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
            # Both the far start and the later nearby target are valid immediately.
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
    assert changed and all(state=='following' for _,state,_ in changed)
    assert min(t for t,_,_ in trace)==0.
    assert controller.gate.decisions['left']['state']=='following'
    assert controller.gate.decisions['right']['state']=='waiting'
    assert controller.status()['takeover']['left']['mapper']['sweep_enabled'] is False
    logged=[json.loads(line) for line in (tmp_path/'out/events.jsonl').read_text().splitlines()]
    assert any(row.get('decision',{}).get('state')=='following' for row in logged)
    assert not any(row.get('decision',{}).get('reason')=='sweep' for row in logged)


def test_equivalent_pose_follows_despite_full_turn_joint_difference(rig):
    # A full turn is an FK identity; master joint equality must not gate matching.
    target=np.array([0.,0,0,0,0,0,2*np.pi])
    feed(rig,target)
    rig.gate.filter()
    decision=rig.gate.decisions['left']
    feed(rig,target,t=.51)
    rig.gate.filter()
    assert rig.gate.decisions['left']['state']=='following'


def test_live_hand_clips_only_overshooting_joints(rig, tmp_path):
    from dexstation.control.commands import hand_command_from_packet
    from dexstation.control.protocol import HandCommandPacket
    from dexstation.examples.ar5_g20.mapping import joint_positions_to_motor_positions
    from dexstation.recording.session import Session

    lower, upper = rig.gate._motion_bounds('left', 'hand')
    joints = (lower+upper)/2
    joints[0], joints[1] = upper[0]+.01, lower[1]-.02
    hand = HandCommand('left', dict(zip(G20_JOINT_NAMES, joints)), 0., (127.,)*20)
    session = rig.gate.session
    session.writer = N(path=tmp_path/'episode', meta={})
    session.hand_joint_clips = 0
    session.record_hand_clips = lambda *a, **kw: Session.record_hand_clips(session, *a, **kw)
    rig.gate.receive([dict(channel='left_hand',error=None,converted_command=asdict(hand),received_monotonic_ns=0)])
    result, = rig.gate.filter()
    assert rig.gate.filter() == [result]
    assert list(result.joint_positions.values()) == pytest.approx(np.clip(joints, lower, upper))
    assert rig.gate.decisions['left']['hand_release'] is True
    assert session.hand_joint_clips == 2
    metrics = session.writer.meta['hand_joint_clips']['left']
    assert set(metrics) == set(G20_JOINT_NAMES[:2])
    for name, amount in zip(G20_JOINT_NAMES, (.01, .02)):
        assert metrics[name] == dict(max_rad=pytest.approx(amount), count=1)
    assert list(result.motor_positions) == joint_positions_to_motor_positions(
        'left', result.joint_positions, hand_model=getattr(rig.gate.scene.spec, 'hand_model', None))
    assert all(0 <= value <= 255 for value in result.motor_positions)

    names = [name for name in G20_JOINT_NAMES if name not in G20_MIMIC_JOINTS['left']]
    packet = HandCommandPacket('left','joint-radians',names,[100.]*len(names),[],[],0.)
    assert hand_command_from_packet(packet, preserve_joint_overshoot=True).joint_positions[names[0]] == 100.
    assert hand_command_from_packet(packet).joint_positions[names[0]] < 100.


def test_both_arms_follow_with_one_far_master(rig):
    for t in (0.,.51,.52):
        feed(rig,[1.,.6,-.8,.5,.2,-.4,.3],t=t)
        feed(rig,[0.]*7,side='right',t=t)
        output=rig.gate.filter()
    assert rig.gate.decisions['left']['state']=='following'
    assert rig.gate.decisions['right']['state']=='following'
    assert [c.side for c in output]==['left','right']


def test_new_pose_recording_replays_slave_rows_without_master_intents(monkeypatch,tmp_path):
    from dexstation.inputs import factories
    source=N()
    monkeypatch.setattr(factories,'CollectionReplay',lambda *args,**kwargs:source)
    context=N(options=N(replay=tmp_path,loop_replay=False),profile={},initial={'input_clock_origin_ns':0},
        replay_episode=object(),replay_meta={'arm_mapping':{'pose_mapping':{'algorithm':'MasterPoseMapper'}}})
    result=factories.replay(context)
    assert result.emit_all and result.start==0.
    assert not hasattr(result,'motion_journal'), 'Never replay the raw master pose journal as robot joint targets'


def test_live_without_workspace_limits_releases_arms_and_hands(rig):
    rig.gate.limits = None
    feed(rig, [.01, 0, 0, 0, 0, 0, 0])
    hand = HandCommand('left', dict.fromkeys(G20_JOINT_NAMES, .2), 0.)
    rig.gate.receive([dict(channel='left_hand', error=None, converted_command=asdict(hand),
                           received_monotonic_ns=rig.clock[0])])
    commands = rig.gate.filter_targets(rig.gate.filter())
    assert any(isinstance(command, ArmCommand) for command in commands)
    assert hand in commands
    assert rig.gate.decisions['left']['hand_release']
    assert rig.gate.decisions['left']['state'] == 'following'
    assert rig.gate.decisions['right']['state'] == 'waiting'


def test_arm_violation_does_not_hold_hand_in_arm_only_scope(rig):
    feed(rig, [0.]*7)
    rig.gate.filter_targets(rig.gate.filter())
    rig.gate.limits.reject_arm = True
    rig.gate.limits.robots['left'].hand_points = set()
    feed(rig, [.01, 0, 0, 0, 0, 0, 0], t=.01)
    hand = HandCommand('left', dict.fromkeys(G20_JOINT_NAMES, .2), .01)
    rig.gate.receive([dict(channel='left_hand', error=None, converted_command=asdict(hand),
                           received_monotonic_ns=rig.clock[0])])
    commands = rig.gate.filter_targets(rig.gate.filter())
    assert rig.gate.decisions['left']['state'] == 'hold'
    assert rig.gate.decisions['left']['hand_release']
    assert 'left_arm' in rig.gate.held and 'left_hand' not in rig.gate.held
    assert hand in commands


def test_linkerta_wrap_preserves_continuity_of_fk_target(rig):
    import struct
    from dexstation.inputs.linkerta_reader import LinkertaReader

    reader = LinkertaReader(channel='fake', negation=[1]*14, offset_deg=[0]*14,
                           inspect=lambda _: dict(up=True))
    reader.accept_frame(0x65, struct.pack('!4h', 0, 0, 0, 0))
    mapper = rig.mappers['left']
    targets = []
    for encoded in (1799, -1799):
        reader.accept_frame(0x66, struct.pack('!3h', 0, 0, encoded))
        angles = reader.snapshot()[0]['left']
        assert angles[-1] == encoded / 10
        target, elbow = mapper.frames(np.deg2rad([np.asarray(angles) + mapper.offset_deg]))
        targets.append((target[0], elbow[0]))
    before, after = targets
    np.testing.assert_allclose(before[0][:3, 3], after[0][:3, 3], atol=1e-3)
    np.testing.assert_allclose(before[1], after[1], atol=1e-3)
    assert 0 < np.linalg.norm(before[0][:3, :3] - after[0][:3, :3]) < .006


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
    rig.gate.filter_targets(rig.gate.filter())
    rig.gate.pending['left'] = [.001] + [0.]*6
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


def test_hold_freezes_motion_model_without_resuming_from_hidden_target(rig):
    from dexstation.control.joint_motion import JointMotion
    motion=JointMotion(rig.scene.spec,cache=rig.scene.spec.left_arm.urdf.parent/'native')
    rig.backend.motion=motion
    motion.admission=rig.gate.admit_targets
    motion.admission_transition=rig.gate.admission_transition
    feed(rig,[.5,0,0,0,0,0,0],t=0.)
    motion.accept(rig.gate.filter())
    motion.advance_to(.05)
    assert motion.reference['left_arm'][0]>0
    before={name:getattr(motion,name)['left_arm'].copy()
            for name in ('requested','accepted_goal','reference','filtered')}
    # Waiting freezes command and filter without replacing the accepted goal.
    rig.clock[0]+=110_000_000
    motion.advance_to(.06)
    for name,expected in before.items():
        np.testing.assert_array_equal(getattr(motion,name)['left_arm'],expected)
    assert motion.velocity['left_arm']==pytest.approx([0.]*7)
    assert rig.gate.decisions['left']['state']=='waiting'


@pytest.mark.parametrize('failure', [None, 'spatial', 'facing', 'joint', 'freshness'])
def test_udp_joint_packet_uses_exact_target_and_replay_checks(rig, monkeypatch, failure):
    from dexstation.contracts.limits import SpatialViolation
    from dexstation.control.protocol import ArmCommandPacket, encode
    from dexstation.inputs.replay import CollectionUdpSource
    import socket

    gate = rig.gate
    gate.udp_targets = True
    monkeypatch.setattr(rig.mappers['left'], 'command', lambda *_: pytest.fail('Joint target called the master mapper'))
    rig.backend._observation.robot.arm_q[0] = [1.]*7
    q = [.2] + [0.]*6
    if failure == 'joint':
        q[0] = 9.
    observed = []
    old_check = gate.limits.check

    def check(arms, hands):
        observed.append(arms['left'][0])
        report = old_check(arms, hands)
        if failure == 'spatial':
            report.spatial.append(SpatialViolation('left', 'arm', 'table', -.01))
            report.ok = False
        return report

    gate.limits.check = check
    gate.limits.reject_arm = failure == 'facing'
    gate.source = CollectionUdpSource('127.0.0.1', 0, stale_after_s=.25)
    try:
        packet = ArmCommandPacket('left', q, 0., 'slave-target-rad')
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            sender.sendto(encode(packet), gate.source.source.bound_address)
        gate.source.poll(0.)
        events = gate.source.drain_events()
        assert len(events) == 1
        rig.clock[0] = events[0]['received_monotonic_ns']
        gate.receive(events)
        commands = gate.filter()
        if failure == 'freshness':
            rig.clock[0] += 100_000_001
        issued = gate.filter_targets(commands)
        if failure is None:
            assert [c.positions for c in issued] == [tuple(q)]
            assert gate.decisions['left']['release']
        else:
            assert issued == [] and not gate.decisions['left']['release']
        if failure != 'joint':
            assert observed[0] == q[0]
    finally:
        gate.source.close()


def test_simulation_parts_wait_before_and_after_udp_input(rig):
    import socket
    from dexstation.control.protocol import ArmCommandPacket, HandCommandPacket, encode
    from dexstation.inputs.replay import CollectionUdpSource
    from dexstation.runtime.health import STALE_S
    from dexstation.server.modes import PARTS, SimulationMode

    gate = rig.gate
    gate.udp_targets = True
    gate.source = CollectionUdpSource('127.0.0.1', 0, stale_after_s=STALE_S)
    health_time = [0.]
    gate.source.health.clock = lambda: health_time[0]
    mode = SimulationMode(N(active_options={}, refresh=lambda: dict(
        session_state='running', source='udp', takeover=gate.decisions,
        input_health=gate.source.health.snapshot())))

    def assert_parts(state):
        gate.filter()
        assert mode.status()['parts'] == {part: dict(state=state, reason=state) for part in PARTS}

    try:
        assert_parts('waiting')
        assert all(row['reason'] == 'no_valid_master_input' for row in gate.decisions.values())
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            for side in ('left', 'right'):
                packets = (ArmCommandPacket(side, [0.]*7, 0., 'slave-target-rad'),
                           HandCommandPacket(side, 'joint-radians', list(G20_JOINT_NAMES), [0.]*21, [], [], 0.))
                for packet in packets:
                    sender.sendto(encode(packet), gate.source.source.bound_address)
        gate.source.poll(0.)
        events = gate.source.drain_events()
        assert {event['channel'] for event in events} == set(PARTS)
        rig.clock[0] = max(event['received_monotonic_ns'] for event in events)
        gate.receive(events)
        assert_parts('following')
        health_time[0] = STALE_S + .01
        rig.clock[0] += round(health_time[0] * 1e9)
        assert_parts('waiting')
        assert all(row['reason'] == 'stale_input' for row in gate.decisions.values())
    finally:
        gate.source.close()
