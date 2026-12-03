import math
from pathlib import Path

import numpy as np
import pytest

from dexstation.control.arm_init import arm_init_duration_ms, arm_init_part_duration_ms, solve_arm_init
from dexstation.control.rollout_preflight import ARMS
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
    return scene, start, {part: solve_arm_init(getattr(scene.spec, part), part.removesuffix('_arm'))
                          for part in ARMS}


@pytest.mark.parametrize('part', ARMS)
def test_solved_axes_on_calibrated_scene(planned_init, part):
    scene, _, goals = planned_init
    q = goals[part]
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


def test_duration_uses_rated_speed_of_each_arm(planned_init):
    scene, start, goals = planned_init
    speed = np.deg2rad([175, 175, 270, 300, 240, 240, 240]) * .10
    durations = {}
    for part in ARMS:
        expected = math.ceil(1000 * np.max(np.abs(np.subtract(goals[part], start[part])) / speed))
        durations[part] = arm_init_part_duration_ms(getattr(scene.spec, part), start[part], goals[part])
        assert durations[part] == expected
    assert arm_init_duration_ms(scene.spec, start, goals) == max(durations.values())
