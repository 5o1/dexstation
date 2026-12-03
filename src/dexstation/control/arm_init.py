"""Calibrated forward raise for the station's AR5 arms."""
import math
from xml.etree import ElementTree

import numpy as np

from dexstation.contracts.versions import ROLLOUT_SCHEMA
from dexstation.control.rollout_preflight import ARMS, RolloutError
from dexstation.model.kinematics import Chain
from dexstation.model.spec import pose_to_matrix


FORWARD = np.array([1., 0., 0.])
UP = np.array([0., 0., 1.])
FREE = [0, 1, 2, 4, 6]
ARM_INIT_INTERPOLATION = 'arm_init'


def original_target(side):
    return np.deg2rad([0, 90, 90 if side == 'right' else -90, 0, 0, 0, 0])


def arm_axes(chain, base, shoulder, tcp, q):
    frames = chain.link_frames(q, base)
    tip = frames[tcp]
    reach = tip[:3, 3] - frames[shoulder][:3, 3]
    return reach / np.linalg.norm(reach), tip[:3, 0]


def solve_arm_init(arm, side):
    """Minimize the squared joint change with J4 and J6 fixed at zero."""
    from scipy.optimize import least_squares, minimize

    seed = original_target(side)
    chain = Chain(arm.urdf, arm.tip_link)
    base = pose_to_matrix(arm.base_pose)
    shoulder, = (link for link, (_, _, source, _) in zip(chain.links, chain.joints, strict=True)
                 if source is not None and chain.active[source[0]] == arm.joint_names[1])
    order = [arm.joint_names.index(name) for name in chain.active]

    def joints(change):
        q = seed.copy()
        q[FREE] += change
        return q

    def axes(change):
        return arm_axes(chain, base, shoulder, arm.tip_link, joints(change)[order])

    def equalities(change):
        reach, tcp_x = axes(change)
        # Use two independent components of each unit vector near the seed.
        return np.r_[reach[1:], tcp_x[:2]]

    # The equality Jacobian loses rank at the straight seed. A damped
    # least-squares warm start keeps the solver near that original pose.
    warm = least_squares(lambda change: np.r_[equalities(change), .001 * change], np.zeros(len(FREE)))
    result = minimize(lambda change: change @ change, warm.x,
                      jac=lambda change: 2 * change, method='SLSQP',
                      constraints={'type': 'eq', 'fun': equalities}, options={'ftol': 1e-13})
    reach, tcp_x = axes(result.x)
    # Check the actual directions (including their signs) at numerical precision.
    residual = max(np.linalg.norm(reach - FORWARD), np.linalg.norm(tcp_x - UP))
    if not result.success or not residual <= 1e-9:
        raise RolloutError('arm_init_no_solution',
                           f'{side.capitalize()} arm init has no exact solution (residual {residual:.3g}).')
    return joints(result.x).tolist()


def rated_joint_speeds(arm):
    """Vendor AR5 0.8 URDF joint velocity limits, in rad/s and command order."""
    joints = {joint.get('name'): joint for joint in ElementTree.parse(arm.urdf).getroot().findall('joint')}
    return [float(joints[name].find('limit').get('velocity')) for name in arm.joint_names]


def arm_init_duration_ms(spec, start, goal):
    duration = max(abs(target - initial) / (.10 * speed)
                   for part in ARMS for target, initial, speed in zip(
                       goal[part], start[part], rated_joint_speeds(getattr(spec, part)), strict=True))
    return max(1, math.ceil(1000 * duration))


def arm_init_plan(scene, start, parts=ARMS):
    goals = {part: (solve_arm_init(getattr(scene.spec, part), part.removesuffix('_arm'))
                    if part in parts else list(start[part])) for part in ARMS}
    return dict(schema=ROLLOUT_SCHEMA, time_base='relative_ms', arm_units='rad',
                interpolation=ARM_INIT_INTERPOLATION, duration_ms=arm_init_duration_ms(scene.spec, start, goals),
                segments=[dict(start_ms=0, label='Arm init', **goals)])
