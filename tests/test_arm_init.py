import math
from pathlib import Path

import numpy as np
import pytest

from dexstation.control.arm_init import arm_init_plan
from dexstation.control.rollout_preflight import ARMS, moving_arms
from dexstation.model.kinematics import SerialChain
from dexstation.model.spec import pose_to_matrix
from dexstation.profiles.compose import compose, load_task, load_workbench
from helpers import bench_directory


@pytest.fixture(scope='module')
def planned_init():
    scene = compose(load_workbench(bench_directory()), load_task('empty'),
                    'sapien', mode='real_robot', seed=0)
    if any(not Path(getattr(scene.spec, part).urdf).is_file() for part in ARMS):
        pytest.skip('Calibrated AR5 workbench assets are required')
    start = {part: list(getattr(scene.spec, part).home_q) for part in ARMS}
    return scene, start, arm_init_plan(scene, start)


@pytest.mark.parametrize('part', ARMS)
def test_solved_axes_on_calibrated_scene(planned_init, part):
    scene, _, plan = planned_init
    q = plan['segments'][0][part]
    assert q[3] == q[5] == 0
    arm = getattr(scene.spec, part)
    chain = SerialChain(arm.urdf, arm.tip_link)
    poses = chain.link_poses([q[arm.joint_names.index(name)] for name in chain.active])
    shoulder, = (link for link in poses if link.endswith('_link2'))
    base = pose_to_matrix(arm.base_pose)
    reach = base[:3, :3] @ (poses[arm.tip_link][0, :3, 3] - poses[shoulder][0, :3, 3])
    tcp_x = (base @ poses[arm.tip_link][0])[:3, 0]
    np.testing.assert_allclose(reach / np.linalg.norm(reach), [1, 0, 0], rtol=0, atol=1e-9)
    np.testing.assert_allclose(tcp_x, [0, 0, 1], rtol=0, atol=1e-9)


def test_one_segment_uses_the_limiting_joint_across_both_arms(planned_init):
    scene, start, plan = planned_init
    segment, = plan['segments']
    assert set(segment) == {'start_ms', 'label', *ARMS}
    assert segment['start_ms'] == 0
    assert plan['interpolation'] == 'arm_init'
    speed = np.deg2rad([175, 175, 270, 300, 240, 240, 240]) * .10
    duration = max(np.max(np.abs(np.subtract(segment[part], start[part])) / speed) for part in ARMS)
    assert plan['duration_ms'] == math.ceil(duration * 1000)
    one_arm_start = dict(start, right_arm=segment['right_arm'])
    assert moving_arms(plan, one_arm_start, .5) == ('left_arm',)


@pytest.mark.parametrize('moving,held', [ARMS, tuple(reversed(ARMS))])
def test_single_arm_init_holds_the_other_measured_pose(planned_init, moving, held):
    scene, start, both = planned_init
    start = dict(start, **{held: [.11] * 7})
    plan = arm_init_plan(scene, start, (moving,))
    assert plan['segments'][0][moving] == both['segments'][0][moving]
    assert plan['segments'][0][held] == start[held]
