"""Bounded contact IK with the legacy DLS iterate as its starting point."""

import math

import numpy as np
from scipy.optimize import least_squares

from dexstation.model.kinematics import Chain
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import IkResult, solve_point as dls


# Contact-cone length scale from the C0-M1 contact IK convention.
PAD_LENGTH_M = 0.010


def solve_point(chain, initial, base, local, normal_local, target, push, *, iterations=30,
                tolerance_m=1e-4, normal_cone_deg):
    """Fit a fixed distal chart point and normal within the independent joint box."""
    warm = dls(chain, initial, base, local, normal_local, target, push, iterations=iterations,
               tolerance_m=tolerance_m, normal_cone_deg=normal_cone_deg)
    cone_cosine = math.cos(math.radians(normal_cone_deg))

    def contact(q):
        point, frame, motion = chain.point(q, base, local)
        normal = None if normal_local is None else frame[:3, :3] @ normal_local
        return point, normal, motion

    def residual(q):
        point, normal, _ = contact(q)
        error = point - target
        if normal is None:
            return error
        return np.r_[error, PAD_LENGTH_M * max(0.0, cone_cosine - float(normal @ push))]

    def jacobian(q):
        point, normal, motion = contact(q)
        position, direction = Chain.jacobian(motion, point, normal, len(q))
        if normal is None:
            return position
        cone = -PAD_LENGTH_M * (push @ direction) if normal @ push < cone_cosine else np.zeros(len(q))
        return np.vstack((position, cone))

    solved = least_squares(residual, warm.q, jac=jacobian, bounds=(chain.lower, chain.upper),
                           method="trf", max_nfev=iterations + 1)
    point, normal, _ = contact(solved.x)
    angle = 0.0 if normal is None else math.degrees(
        math.atan2(np.linalg.norm(np.cross(normal, push)), float(normal @ push))
    )
    return IkResult(solved.x, float(np.linalg.norm(point - target)), angle, warm.iterations + solved.nfev)
