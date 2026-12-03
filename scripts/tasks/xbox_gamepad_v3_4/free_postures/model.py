"""Pure mechanics and interval arithmetic for the free posture solver."""

from dataclasses import dataclass
import math

import numpy as np


MOTION = {"arm_speed_deg_s": 30, "settle_s": 0.4}
ARM_TRANSIT_CLEARANCE_M = 0.0004  # Ruling 24, two native contact offsets.
FAMILIES = {
    "left": {
        "dpad": ("dpad_up", "dpad_down", "dpad_left", "dpad_right"),
        "lb": ("lb",), "lt": ("lt",), "ls": ("ls",),
    },
    "right": {
        "abxy": ("a", "b", "x", "y"),
        "rb": ("rb",), "rt": ("rt",), "rs": ("rs",),
    },
}


@dataclass(frozen=True, order=True)
class State:
    control: str
    label: str


def control_states(control, profile):
    """Use the QTE control tokens and the demo profile's angular and radial grid."""
    if control in ("ls", "rs"):
        count = profile["stick_bands"]["value"]["demo"][0]
        return [
            State(control, f"tilt:{angle}:{radius}")
            for angle in range(0, 360, 360 // count)
            for radius in profile["stick_radii"]["value"]
        ]
    if control not in profile["qte_controls"]["value"] + profile["misoperation_exclusions"]["value"]:
        raise ValueError(f"unknown QTE control {control!r}")
    return [State(control, "pull" if control in ("lt", "rt") else "press")]


def parse_state(control, label, profile):
    """Check a state token and return its tilt pair, if it is a stick state."""
    if State(control, label) not in control_states(control, profile):
        raise ValueError(f"invalid state {control!r}, {label!r}")
    if control in ("ls", "rs"):
        _, deg, radius = label.split(":")
        return int(deg), float(radius)
    return None


def stroke_stop(probe, switch, full, tolerance):
    """Bracket a geometric stop using only poses with valid contact IK."""
    end = probe(full)
    if end.reachable:
        return end, end
    threshold = probe(switch)
    if not threshold.ik_reachable:
        return None, threshold
    if threshold.reachable:
        good, bad = threshold, end
    else:
        good, bad = probe(0.0), threshold
        if not good.reachable:
            return None, good
    if not bad.ik_reachable:
        return None, bad
    while bad.coordinate - good.coordinate > tolerance:
        middle = probe((good.coordinate + bad.coordinate) / 2, good.finger_q)
        if not middle.ik_reachable:
            middle = probe(middle.coordinate, bad.finger_q)
            if not middle.ik_reachable:
                return None, middle
        if middle.reachable:
            good = middle
        else:
            bad = middle
    return good, bad


def path_duration(waypoints, motion=MOTION):
    """Apply the max-norm arc length used by legacy autopilot_source._arc_length."""
    points = np.asarray(waypoints, float)
    segments = np.linalg.norm(np.diff(points, axis=0), ord=np.inf, axis=1)
    return math.degrees(float(segments.sum())) / motion["arm_speed_deg_s"]


def settled_poll(stable_since, reference, measured, tick, *, dt, tolerance_deg, dwell_s):
    """Advance FREE-CTRL's measured-motion dwell by one control poll.

    Provenance: FREE-CTRL 054922c:free_autopilot/motion.py:187-202.
    This takes degrees directly and runs only after the arrival poll.
    """
    if reference is not None and np.max(abs(measured - reference)) > tolerance_deg:
        return None, measured, False
    if stable_since is None:
        stable_since, reference = tick, measured
    return stable_since, reference, tick * dt >= stable_since * dt + dwell_s


def switch_model_cost(evidence):
    """Elapsed arm time represented by an executed readiness certificate."""
    if evidence["terminal_state"] == "writer-held":
        return 0.0
    if evidence["terminal_state"] != "ready":
        raise ValueError("the arm did not receive a readiness certificate")
    return (evidence["ready_tick"] - evidence["start_tick"]) * evidence["physics_step_s"]


def relative_gap(value, lower):
    return (value - lower) / lower if lower else (0.0 if value == 0 else None)


def join_neutral_paths(to_neutral, from_neutral):
    first, second = to_neutral["waypoints"], from_neutral["waypoints"]
    if first[-1] != second[0]:
        raise ValueError("certified paths do not join at the same neutral")
    return dict(model="via-neutral", waypoints=first + second[1:],
                duration_s=to_neutral["duration_s"] + from_neutral["duration_s"])


def sweep_lower(first, second, displacement):
    """Lower bound from two clearance endpoints and a bound on the sweep length."""
    if abs(first - second) > displacement:
        return min(first, second)
    return (first + second - displacement) / 2


def bounded_polyline(samples, radii, tolerance_m):
    """Thin a joint trajectory with a rigorous workspace bound on the chords."""
    points, weights = np.asarray(samples, float), np.asarray(radii, float)
    if (points.ndim != 2 or len(points) < 2 or weights.shape != (points.shape[1],)
            or not np.isfinite(points).all() or not np.isfinite(weights).all()
            or np.any(weights < 0) or not math.isfinite(tolerance_m) or tolerance_m < 0):
        raise ValueError("invalid points, joint radii or tolerance for trajectory compression")
    pending = [(0, len(points) - 1)]
    retained = {0, len(points) - 1}
    bound = 0.0
    while pending:
        first, last = pending.pop()
        if last - first <= 1:
            continue
        fraction = np.arange(1, last - first, dtype=float) / (last - first)
        linear = points[first] + fraction[:, None] * (points[last] - points[first])
        error = abs(points[first + 1:last] - linear) @ weights
        worst = int(np.argmax(error))
        if error[worst] > tolerance_m:
            middle = first + worst + 1
            retained.add(middle)
            pending.extend(((first, middle), (middle, last)))
        else:
            bound = max(bound, float(error[worst]))
    # On each original interval the joint difference interpolates linearly,
    # so the weighted absolute bound peaks at an original sample.
    return sorted(retained), bound


def point_inside_interval(points, normals, offsets, direction):
    """Open intervals where each fixed point is inside a translating convex solid.

    The solid is defined by normals @ p <= offsets in its reference frame.
    All lengths, including the translations returned here, are in meters.
    """
    slack = np.asarray(offsets) - np.asarray(points) @ np.asarray(normals).T
    slope = np.asarray(normals) @ np.asarray(direction)
    lower = np.full(len(slack), -np.inf)
    upper = np.full(len(slack), np.inf)
    positive = slope > 0
    negative = slope < 0
    if positive.any():
        lower = (-slack[:, positive] / slope[positive]).max(axis=1)
    if negative.any():
        upper = (-slack[:, negative] / slope[negative]).min(axis=1)
    valid = (slack[:, slope == 0] > 0).all(axis=1) & (lower < upper)
    return list(zip(lower[valid], upper[valid]))


def first_clear_displacement(intervals):
    """Find the first nonnegative position outside all open overlap intervals."""
    displacement = 0.0
    for lower, upper in sorted(intervals):
        if lower < displacement < upper:
            displacement = upper
    return displacement


def command_depth(full, switch, full_force, peak_force, compliance):
    """Frozen Cartesian compliance is in meters per newton."""
    return max(full + compliance * full_force, switch + compliance * peak_force)


def switch_reserve(command, switch, peak_force, compliance):
    """Return reserve in N and meters at the peak-load threshold."""
    distance = command - switch - compliance * peak_force
    return distance / compliance, distance



def cartesian_compliance(jacobian, stiffness):
    """Frozen Cartesian compliance for the independent drive coordinates.

    Adapted from git show 517ba64:src/dexstation/task_plugins/xbox_gamepad_v3_4/
    contact_autopilot/compliance.py. The station drive readback is diagonal.
    """
    jacobian, stiffness = np.asarray(jacobian, float), np.asarray(stiffness, float)
    if jacobian.shape[1] != len(stiffness) or np.any(stiffness <= 0):
        raise ValueError("one positive station stiffness is required per Jacobian column")
    return (jacobian / stiffness) @ jacobian.T
