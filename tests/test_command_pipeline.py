"""Exercise controller-installed admission and native writes with synthetic physics."""
from dataclasses import asdict, replace
import io
import math
from types import SimpleNamespace as N

import numpy as np
import pytest

from helpers import bench_scene, spec
from dexstation.contracts.backend import FakeBackend
from dexstation.contracts.limits import AngularViolation, LimitReport, SpatialViolation
from dexstation.contracts.takeover import FakeTakeover
from dexstation.control.commands import ArmCommand
from dexstation.control.joint_motion import JointMotion, load_profile
from dexstation.control.takeover import ArmTakeover
from dexstation.inputs.registry import SourceCapabilities, SourceEntry
from dexstation.runtime import controller as module


class Limits:
    def __init__(self):
        self.bad = set()
        self.kind = 'angular'
        self.robots = {s:N(arm_points={'arm'}, hand_points={'hand'}) for s in ('left','right')}

    def with_task_keep_out(self, _):
        return self

    def check(self, arms, hands):
        angular = [AngularViolation(s, 'J3', 1., 0., 'azimuth') for s in self.bad] if self.kind == 'angular' else []
        spatial = [SpatialViolation(s, 'arm', 'block', 0.) for s in self.bad] if self.kind == 'spatial' else []
        joint = {s:[s not in self.bad if i == 2 and self.kind == 'joint' else True for i in range(7)] for s in arms}
        return LimitReport(not self.bad, spatial, angular, joint, {})


@pytest.fixture
def pipeline(tmp_path, monkeypatch):
    """Use _setup_run itself so a stale downstream wrapper is observable."""
    sessions = []
    def build(live, cutoff=100., timestep=.001):
        base = bench_scene('empty')
        scene = replace(base, spec=replace(base.spec, **{
            s+'_'+k:replace(getattr(base.spec,s+'_'+k), home_q=(0.,)*n)
            for s in ('left','right') for k,n in (('arm',7),('hand',21))}))
        profile = load_profile('station'); profile['arm']['filter_hz'] = cutoff
        class Backend(FakeBackend):
            motion_drives = {}
            def __init__(self):
                super().__init__()
                self.motion = JointMotion(scene.spec, profile, cache=tmp_path/'native')
                self.applied_reference = {}
                self._ticks = 0
                self.timestep_s = timestep
            def apply(self, commands):
                self.motion.accept(commands)
            def _apply_targets(self, commands):
                for c in commands:
                    if isinstance(c,ArmCommand):
                        self.applied_reference[c.side+'_arm'] = list(c.positions)
        backend = Backend(); limits = Limits(); clock = [0]
        monkeypatch.setattr(module, 'configure_runtime', lambda:None)
        monkeypatch.setattr(module, 'create_backend', lambda *a,**k:backend)
        monkeypatch.setattr(module.time, 'monotonic_ns', lambda:clock[0])
        import dexstation.recording.session as recording
        monkeypatch.setattr(recording, 'fingertip_offsets', lambda _: {})
        caps = SourceCapabilities(teleop_calibration=live, motion_profile='station', clock='simulation')
        entry = SourceEntry('cmdfix-test', lambda _:N(), caps, modes=('simulation',))
        options = module.CollectionOptions('sapien','udp' if live else 'replay',
            tmp_path/('live' if live else 'replay'), 1., runtime_scene=scene,
            replay=tmp_path/'synthetic.npz', motion_profile=profile)
        takeover = ArmTakeover(dict(schema='dexhand-takeover-v3',parts=['left_arm','right_arm'])) if live else FakeTakeover()
        controller = module.CollectionController(options, limits=limits, takeover=takeover)
        controller._setup_run(entry, caps, N(begin=0.))
        sessions.append(controller.session)
        return N(controller=controller, backend=backend, gate=controller.gate,
                 motion=backend.motion, limits=limits, clock=clock)
    yield build
    for session in sessions:
        session.on_status = lambda:None
        session.close()


def submit(rig, targets, now, *, live):
    rig.clock[0] = round(now*1e9)
    rig.backend._observation.robot.sim_time_s = now
    rig.backend._ticks = round(now/rig.backend.timestep_s)
    rig.controller.session.last_sim_time_s = now
    commands = [ArmCommand(s,tuple(q),now) for s,q in targets.items()]
    if live:
        # Inject already accepted WP12 outputs, isolating native command generation.
        for c in commands:
            s = c.side
            rig.gate.latest[s+'_arm'] = replace(c,raw_master_deg=(0.,)*7)
            rig.gate.received[s+'_arm'] = rig.clock[0]
            rig.gate.pending[s] = list(c.positions)
            rig.gate.decisions[s] = dict(state='following',release=True,reason=None)
    rig.backend.apply(commands)
    rig.backend._apply_targets(rig.motion.advance_to(now))
    return np.asarray(rig.backend.applied_reference.get('left_arm', [0.]*7))


# Labels retain DRIVE's event provenance; short holds reproduce the ordering defect.
@pytest.mark.parametrize('event,joint,degrees', [
    ('autopilot-4.727',2,51.56), ('autopilot-124.398',2,78.24), ('august-1.806',3,6.96)])
@pytest.mark.parametrize('live', [False,True], ids=['replay-autopilot','live'])
@pytest.mark.parametrize('cutoff', [None,100.], ids=['unfiltered','client-rc'])
def test_long_hold_then_distant_goal_has_no_unsent_release(pipeline, event, joint, degrees, live, cutoff):
    rig = pipeline(live, cutoff)
    target = np.zeros(7); target[joint] = math.radians(degrees)
    old = np.zeros(7)
    trace = []
    for tick in range(850):
        now = tick*.001
        rig.limits.bad = {'left'} if tick < 600 else set()
        emitted = submit(rig, {'left':target}, now, live=live)
        if tick < 600:
            np.testing.assert_array_equal(emitted, old, err_msg=event+' advanced during hold')
        elapsed = math.floor((now+1e-10)/.02)*.02
        bound = math.radians(rig.motion.math.ramp_step_deg(40.,1.,elapsed))
        assert np.max(np.abs(emitted-old)) <= bound+1e-12, event+' native jump'
        trace.append(emitted.copy()); old = emitted.copy()
    assert old[joint] > 0
    state = rig.motion.status()
    np.testing.assert_array_equal(state['accepted_goal']['left_arm'], target)
    np.testing.assert_array_equal(state['submitted_command']['left_arm'], rig.motion.reference['left_arm'])
    np.testing.assert_array_equal(state['filtered_drive_reference']['left_arm'], trace[-1])
    if live:
        np.testing.assert_array_equal(rig.gate.last['left'],target)
        np.testing.assert_array_equal(rig.gate.accepted['left'],np.degrees(target))


@pytest.mark.parametrize('side', ['left','right'])
@pytest.mark.parametrize('kind', ['angular','spatial','joint'])
def test_one_side_violation_does_not_hold_healthy_side(side, kind):
    limits = Limits(); limits.bad = {side}; limits.kind = kind
    backend = N(applied_reference={})
    gate = module.ControlGate(N(spec=spec()), backend, N(control_log=io.StringIO(),writer=None), limits, FakeTakeover())
    commands = [ArmCommand(s,(.1,)*7,0.) for s in ('left','right')]
    output = {c.side:c.positions for c in gate.filter(commands)}
    healthy = 'right' if side == 'left' else 'left'
    assert output[side] == (0.,)*7
    assert output[healthy] == (.1,)*7
    assert not gate.decisions[side]['release'] and gate.decisions[healthy]['release']


def test_scheduled_admission_checks_once_and_keeps_the_last_accepted_goal(pipeline, monkeypatch):
    rig = pipeline(False)
    original = rig.limits.check
    checked = []

    def trace(arms, hands):
        checked.append(tuple(arms['left']))
        return original(arms, hands)

    monkeypatch.setattr(rig.limits, 'check', trace)
    accepted, rejected = (.1,)+(0.,)*6, (.3,)+(0.,)*6
    rig.motion.schedule(ArmCommand('left', accepted, 0.), 0.)
    rig.motion.advance_to(.05)
    assert checked == [accepted]
    rig.limits.bad = {'left'}
    rig.motion.schedule(ArmCommand('left', rejected, .055), .055)
    rig.motion.advance_to(.06)
    assert checked == [accepted, rejected]
    before = rig.motion.filtered['left_arm'].copy()
    rig.motion.advance_to(.09)
    assert checked == [accepted, rejected]
    np.testing.assert_array_equal(rig.motion.filtered['left_arm'], before)
    np.testing.assert_array_equal(rig.motion.accepted_goal['left_arm'], accepted)
    assert rig.motion.admission_events == {'command': 2}


@pytest.mark.parametrize('live', [False,True], ids=['replay-autopilot','live'])
@pytest.mark.parametrize('timestep', [.001,.0005], ids=['sapien-rate','mujoco-rate'])
def test_hold_during_motion_freezes_goal_command_and_filter(pipeline, live, timestep):
    rig = pipeline(live, timestep=timestep)
    first = np.radians([10.,0,0,0,0,0,0])
    distant = np.radians([78.24,0,0,0,0,0,0])
    before = None; old = np.zeros(7)
    for tick in range(round(.85/timestep)):
        now = tick*timestep
        held = .08 <= now < .6
        rig.limits.bad = {'left'} if held else set()
        emitted = submit(rig, {'left': first if now < .08 else distant}, now, live=live)
        bound = math.radians(rig.motion.math.ramp_step_deg(40.,1.,math.floor((now+1e-10)/.02)*.02))
        assert np.max(np.abs(emitted-old)) <= bound+1e-12
        if held:
            if before is None:
                before = {name:getattr(rig.motion,name)['left_arm'].copy()
                          for name in ('accepted_goal','reference','filtered')}
            for name,value in before.items():
                np.testing.assert_array_equal(getattr(rig.motion,name)['left_arm'],value)
            np.testing.assert_array_equal(emitted,old)
            np.testing.assert_array_equal(rig.motion.accepted_goal['left_arm'], first)
        old = emitted.copy()
    assert old[0] > before['filtered'][0]
    np.testing.assert_array_equal(rig.motion.accepted_goal['left_arm'],distant)
