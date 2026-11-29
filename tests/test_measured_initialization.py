"""Exercise the SAPIEN initialization transaction with a synthetic measurement."""

from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.backends.sapien_physics import CollectionSapienBackend
from dexstation.control.commands import ArmCommand
from dexstation.control.joint_motion import JointMotion
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from helpers import bench_spec

PARTS = ('left_arm', 'left_hand', 'right_arm', 'right_hand')


def joint_names(backend, part):
    if part.endswith('_arm'):
        return getattr(backend.spec, part).joint_names
    prefix = 'right_' if part == 'right_hand' else ''
    return tuple(prefix+name for name in G20_JOINT_NAMES)


class Articulation:
    def __init__(self, size):
        self.q = np.full(size, .5, dtype=np.float32)
        self.v = np.full(size, .25, dtype=np.float32)

    def get_qpos(self):
        return self.q

    def get_qvel(self):
        return self.v

    def set_qpos(self, values):
        self.q = values.copy()

    def set_qvel(self, values):
        self.v = values.copy()


class Drive:
    def __init__(self):
        self.target = .75
        self.reject_next = False

    def get_drive_target(self):
        return self.target

    def set_drive_target(self, value):
        if self.reject_next:
            self.reject_next = False
        else:
            self.target = value


@pytest.fixture
def backend():
    result = CollectionSapienBackend.__new__(CollectionSapienBackend)
    result.spec = bench_spec()
    result.joints, result.joint_order, result.robots = {}, {}, {}
    for side in ('left', 'right'):
        names = getattr(result.spec, side+'_arm').joint_names + tuple(
            ('right_' if side == 'right' else '')+name for name in G20_JOINT_NAMES)
        result.joint_order[side] = names[::-1]
        result.joints[side] = {name: Drive() for name in names}
        result.robots[side] = Articulation(len(names))
    result.motion = JointMotion(result.spec, 'station')
    command = ArmCommand('left', (.1,)*7, 1.)
    result.motion.accept([command])
    result.motion.advance_to(.001)
    result.motion.schedule(command, 1.)
    result.applied_reference = {'left_arm': [.75]*7}
    return result


@pytest.fixture
def measurement(backend):
    from dexstation.contracts.measured_state import MeasuredPose, PartMeasurement
    parts = []
    for offset, part in enumerate(PARTS):
        arm = part.endswith('_arm')
        names = joint_names(backend, part)
        parts.append(PartMeasurement(part, tuple(reversed(names)),
            tuple((offset+1)*.02+i*.001 for i in range(len(names))),
            ('measured',)*len(names) if arm else ('derived',)+('measured',)*(len(names)-1),
            100, 200, 'synthetic stationary evidence', {'reserved': None}, 'test'))
    return MeasuredPose(tuple(reversed(parts)), 'test-pose')


def physical_state(backend):
    return [(robot.get_qpos().tolist(), robot.get_qvel().tolist(),
             {name: drive.get_drive_target() for name, drive in backend.joints[side].items()})
            for side, robot in backend.robots.items()]


def test_initialize_matches_joints_and_reseeds_the_motion_adapter(backend, measurement):
    assert backend.required_parts() == PARTS
    backend.initialize(measurement)
    expected = {}
    for part in measurement.parts:
        side = part.part.split('_')[0]
        names = joint_names(backend, part.part)
        values = dict(zip(part.joints, np.asarray(part.q, dtype=np.float32)))
        expected[part.part] = [float(values[name]) for name in names]
        state = dict(zip(backend.joint_order[side], backend.robots[side].get_qpos()))
        for name, value in values.items():
            assert state[name] == backend.joints[side][name].get_drive_target() == value
        assert not backend.robots[side].get_qvel().any()
    assert backend.applied_reference == expected
    motion = backend.motion.snapshot()
    for field in ('requested', 'accepted_goal', 'reference', 'filtered'):
        assert motion[field] == expected
    assert all(not any(velocity) for velocity in motion['velocity'].values())
    assert motion['ramp_start'] is None and motion['ticks'] == 0
    assert not motion['pending'] and not motion['active'] and not motion['input_commands']
    assert backend.motion.advance_to(0.) == []


@pytest.mark.parametrize('damage, part, field', [
    ('absent', 'right_hand', 'part'),
    ('duplicate', 'right_hand', 'part'),
    ('missing joint', 'right_hand', 'q.'),
    ('bad joint', 'right_hand', 'joints.unknown'),
    ('duplicate joint', 'right_hand', 'joints'),
    ('missing value', 'right_hand', 'q.'),
    ('nonfinite', 'right_hand', 'q.'),
    ('overflow', 'right_hand', 'q.'),
    ('provenance', 'right_hand', 'provenance.'),
    ('stationary', 'right_hand', 'stationary'),
])
def test_bad_final_part_never_changes_any_joint(backend, measurement, damage, part, field):
    from dexstation.contracts.measured_state import MeasurementError
    first, *others = measurement.parts
    altered = {
        'absent': (),
        'duplicate': (first, first),
        'missing joint': (replace(first, joints=first.joints[1:], q=first.q[1:], provenance=first.provenance[1:]),),
        'bad joint': (replace(first, joints=('unknown', *first.joints[1:])),),
        'duplicate joint': (replace(first, joints=(first.joints[1], *first.joints[1:])),),
        'missing value': (replace(first, q=(None, *first.q[1:])),),
        'nonfinite': (replace(first, q=(float('nan'), *first.q[1:])),),
        'overflow': (replace(first, q=(1e100, *first.q[1:])),),
        'provenance': (replace(first, provenance=('commanded', *first.provenance[1:])),),
        'stationary': (replace(first, stationary=''),),
    }[damage]
    before = physical_state(backend), backend.motion.snapshot(), backend.applied_reference
    with pytest.raises(MeasurementError) as error:
        backend.initialize(replace(measurement, parts=(*others, *altered)))
    assert error.value.part == part and error.value.reason.startswith(field)
    assert (physical_state(backend), backend.motion.snapshot(), backend.applied_reference) == before


def test_readback_mismatch_rolls_back_both_articulations(backend, measurement):
    from dexstation.contracts.measured_state import MeasurementError
    before = physical_state(backend), backend.motion.snapshot(), backend.applied_reference
    backend.joints['right']['right_'+G20_JOINT_NAMES[-1]].reject_next = True
    with pytest.raises(MeasurementError, match='right_hand: drive_target.*readback differs'):
        backend.initialize(measurement)
    assert (physical_state(backend), backend.motion.snapshot(), backend.applied_reference) == before
