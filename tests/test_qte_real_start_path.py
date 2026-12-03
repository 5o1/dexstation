from types import SimpleNamespace as NS

import numpy as np
import pytest

from dexstation.contracts.limits import FakeLimits, LimitReport, SpatialViolation
from dexstation.control.workspace_limits import Obstacle
from dexstation.task_plugins.xbox_gamepad_v3_4.start_path import StartPathPlanner, gamepad_obstacles

ORIGIN = (0., 0., 0., 1., 0., 0., 0.)


@pytest.fixture
def line():
    home = np.zeros(7)
    planner = StartPathPlanner(NS(spec=NS(right_arm=NS(home_q=home))), ('right',))
    planner.limits = FakeLimits()
    planner.mechanical_bounds = {'right': dict(lower_rad=np.full(7, -1.), upper_rad=np.full(7, 1.))}
    planner.geometry = {'right': NS(world=lambda *_: ({'wrist': ('arm', np.array([[0., 0., 2.]]))}, {}))}
    planner.obstacles = [Obstacle.box('table', ORIGIN, (1., 1., .1))]
    arms = dict(left=np.radians(np.arange(7)), right=np.radians([2.4, -1.2, 0., 0., 0., 0., 0.]))
    hands = dict(left=None, right=np.zeros(21))
    return planner, arms, hands


def test_zero_length_has_no_arm_targets_or_geometry_dependency():
    home = np.zeros(7)
    planner = StartPathPlanner(NS(spec=NS(right_arm=NS(home_q=home))), ('right',))
    plan = planner.plan(dict(left=None, right=home), dict(left=None, right=np.zeros(21)))
    assert (plan.kind, plan.length_deg, plan.targets, plan.block) == ('zero_length', 0., (), None)
    assert plan.to_record()['check'] == 'no_targets'


def test_clear_line_snaps_back_from_home_and_checks_the_measured_opposite_arm(line):
    planner, arms, hands = line
    checks = []

    def check(goals, hand_q):
        assert goals['left'] is arms['left']
        assert hand_q is hands
        checks.append(goals['right'])
        return FakeLimits().check(goals, hand_q)

    planner.limits = NS(check=check)
    plan = planner.plan(arms, hands)
    assert plan.kind == 'joint_line' and plan.block is None
    assert plan.arcs_deg == pytest.approx((0., .4, 1.4, 2.4))
    assert np.degrees([row['right'][:2] for row in plan.targets]).tolist() == pytest.approx(
        np.array([[2.4, -1.2], [2., -1.], [1., -.5], [0., 0.]]))
    assert all(list(target) == ['right'] for target in plan.targets)
    np.testing.assert_array_equal(checks, [target['right'] for target in plan.targets])


def test_platform_table_violation_stops_at_the_first_blocked_target(line):
    planner, arms, hands = line
    table, = planner.obstacles

    def check(goals, hand_q):
        z = np.degrees(goals['right'][0]) - 1.
        distance = table.distance(np.array([[0., 0., z]]))
        spatial = [SpatialViolation('right', 'wrist', 'table', distance)] if distance < 0 else []
        return LimitReport(not spatial, spatial, [], {}, {})

    planner.limits = NS(check=check)
    plan = planner.plan(arms, hands)
    assert plan.block.target_index == 2
    assert (plan.block.side, plan.block.link, plan.block.obstacle, plan.block.check) == (
        'right', 'wrist', 'table', 'platform')
    assert plan.block.distance_m == pytest.approx(-.1)


def test_exact_contact_with_box_is_clear(line):
    planner, arms, hands = line
    planner.geometry['right'].world = lambda *_: ({'palm': ('hand', np.array([[0., 0., .1]]))}, {})
    assert planner.plan(arms, hands).block is None


def test_planner_detects_hand_inside_asset_convex_piece(line):
    pytest.importorskip('trimesh', reason='Station suite supplies trimesh and the gamepad collision meshes')
    planner, arms, hands = line
    gamepad = NS(profile='full_controls', root_pose=ORIGIN)
    obstacles = gamepad_obstacles(gamepad)
    assert len(obstacles) > 20
    shell = next(obstacle for obstacle in obstacles if obstacle.name.startswith('gamepad:shell#'))
    interior = shell.mesh.vertices.mean(axis=0)
    assert shell.distance(interior[None, :]) < 0.
    planner.obstacles = [shell]
    planner.geometry['right'].world = lambda q, hand: (
        {'palm': ('hand', interior[None, :] + (0. if np.degrees(q[0]) < 1.5 else 3.))}, {},
    )
    plan = planner.plan(arms, hands)
    assert plan.block.target_index == 2
    assert (plan.block.side, plan.block.link, plan.block.obstacle, plan.block.check) == (
        'right', 'palm', shell.name, 'planner')
    assert plan.block.distance_m < 0.
