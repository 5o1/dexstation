"""Static false presses and Section 5.7 interval checks."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.optimize import linprog

from solve_autopilot_poses import MIDLINE_M
from verify_geometry import chain_sweep_radii, minimum_clearance
from model import ARM_TRANSIT_CLEARANCE_M, sweep_lower


def convex_halfspaces(mesh):
    """Use the support planes of the actual convex piece in its current frame."""
    faces = mesh.triangles
    normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    selected = lengths > 0
    normals = normals[selected] / lengths[selected, None]
    vertices = faces[selected, 0]
    inward = np.einsum("ij,ij->i", mesh.vertices.mean(0) - vertices, normals) > 0
    normals[inward] *= -1
    offsets = np.einsum("ij,ij->i", normals, vertices)
    return normals, offsets


def triangle_motion_interval(triangle, planes, direction, limit):
    """Exact linear constraints on a triangle point entering a convex piece."""
    # Unknowns are two barycentric coordinates and the prismatic translation.
    normals, offsets = planes
    origin = triangle[0]
    basis = np.column_stack((triangle[1] - origin, triangle[2] - origin, direction))
    lhs = np.vstack((normals @ basis, [1, 1, 0]))
    rhs = np.append(offsets - normals @ origin, 1)
    bounds = ((0, 1), (0, 1), (0, limit))
    enter = linprog([0, 0, 1], A_ub=lhs, b_ub=rhs, bounds=bounds, method="highs")
    if enter.status == 2:
        return None
    leave = linprog([0, 0, -1], A_ub=lhs, b_ub=rhs, bounds=bounds, method="highs")
    if not enter.success or not leave.success:
        raise RuntimeError(f"prismatic interval solve failed: {enter.message}; {leave.message}")
    lo, hi = enter.x[2], leave.x[2]
    if lo >= hi:
        return None
    # A face merely lying alongside the convex piece for a time interval
    # does not occupy its interior. Check the middle of the interval using
    # a common slack for all the half-spaces of the hand piece.
    t = (hi + lo) / 2
    slack_lhs = np.column_stack((lhs[:, :2], np.r_[np.ones(len(normals)), 0.0]))
    slack_rhs = rhs - lhs[:, 2] * t
    interior = linprog([0, 0, -1], A_ub=slack_lhs, b_ub=slack_rhs,
                       bounds=(*bounds[:2], (None, None)), method="highs")
    if not interior.success:
        raise RuntimeError(f"prismatic interior check failed: {interior.message}")
    return (float(lo), float(hi)) if interior.x[2] > 0 else None


def prismatic_clearance_intervals(hand, control, direction, limit):
    intervals = []
    for piece in hand:
        low = control.low + np.minimum(direction * limit, 0)
        high = control.high + np.maximum(direction * limit, 0)
        if np.any(high < piece.low) or np.any(low > piece.high):
            continue
        normals, offsets = convex_halfspaces(piece)
        triangles = control.triangles
        lows = triangles.min(axis=1) + np.minimum(direction * limit, 0)
        highs = triangles.max(axis=1) + np.maximum(direction * limit, 0)
        candidate = np.all(highs >= piece.low, axis=1) & np.all(lows <= piece.high, axis=1)
        for triangle in triangles[candidate]:
            interval = triangle_motion_interval(triangle, (normals, offsets), direction, limit)
            if interval is not None:
                intervals.append(interval)
    return intervals


class StaticFalsePress:
    def __init__(self, geometry, controls):
        self.geometry = geometry
        self.controls = controls

    def displacement(self, hand, button, fixed=None):
        fixed = {} if fixed is None else fixed
        shape = self.geometry.control(button.link, fixed)
        rest = minimum_clearance(hand, shape)
        if rest.distance >= 0:
            return 0.0, rest.distance
        if self.controls.rotary(button):
            return self._rotary(hand, button, fixed), rest.distance
        intervals = sorted(
            span for mesh in shape
            for span in prismatic_clearance_intervals(hand, mesh, button.push, button.full)
        )
        # Start in overlap. A shell wholly containing a piece has no
        # boundary intersection until it exits. Check the interval ends
        # with the original closed surface, including containment.
        candidates = sorted({end for _, end in intervals} | {button.full})
        for t in candidates:
            if any(lo < t < hi for lo, hi in intervals):
                continue
            moved = self.geometry.control(button.link, {**fixed, button.joint: t})
            if minimum_clearance(hand, moved).distance >= -np.spacing(max(t, 1.0)):
                return t, rest.distance
        return math.inf, rest.distance

    def _rotary(self, hand, button, fixed):
        def clearance(amount):
            moved = self.geometry.control(button.link, {**fixed, button.joint: button.sign * amount})
            return minimum_clearance(hand, moved).distance

        # Find the first exit in the press direction from the touching branch.
        # At the hard stop a continuing overlap has no clearing position.
        if clearance(button.full) < 0:
            return math.inf
        lo, hi = 0.0, button.full
        while hi - lo > 8 * np.spacing(max(1.0, hi)):
            mid = (hi + lo) / 2
            if clearance(mid) < 0:
                lo = mid
            else:
                hi = mid
        return hi

    def margin(self, hand, control, target=None, coordinates=None, finger=None):
        button = self.controls.buttons[control]
        coordinate = {} if coordinates is None else dict(coordinates)
        base = {}
        if target is not None and target.startswith("dpad_") and button.link == "dpad":
            intended = self.controls.buttons[target]
            at = coordinate.get(intended.joint, 0.0)
            if button.joint == intended.joint:
                # Desired tilt goes away from the opposite direction's
                # switch. Include the signed separation in joint arc units.
                return (button.switch - button.sign * at) * self.controls.lever(button)
            base[intended.joint] = at
            hand = tuple(mesh for mesh in hand if not mesh.name.startswith(f"{finger}_distal:"))
        pushed, rest_separation = self.displacement(hand, button, base)
        scale = self.controls.lever(button) if self.controls.rotary(button) else 1.0
        if not np.isfinite(pushed):
            # A non-clearing stroke is a failure at every legal position.
            return (button.switch - button.full) * scale
        if rest_separation >= 0:
            return button.switch * scale + rest_separation
        return (button.switch - pushed) * scale

    def margins(self, hand, target=None, coordinates=None, finger=None):
        return {control: self.margin(hand, control, target, coordinates, finger)
                for control in self.controls.buttons if control != target}


@dataclass
class Sample:
    q: np.ndarray
    fingers: dict
    controls: dict
    hand: tuple
    environment: float
    midline: float
    moving_target: float
    fixed_controls: float
    rest_controls: float
    held_clearance: float
    rocker_separation: float
    rocker_pairs: float


class PathVerifier:
    def __init__(self, geometry, controls, side):
        self.geometry = geometry
        self.controls = controls
        self.side = side
        self.static = StaticFalsePress(geometry, controls)
        self.obstacles = geometry.shell + geometry.environment
        self.rest_control_meshes = tuple(
            mesh for link, meshes in geometry.rest_controls.items()
            if link != "controller_body" for mesh in meshes
        )
        self.rest_body_meshes = self.obstacles + self.rest_control_meshes
        self.fixed_checks = {}
        hand_meshes = geometry.hand_solids[side]
        arm_meshes = geometry.arm_solids[side]
        hand_local_radii = self.mesh_radii(hand_meshes)
        self.finger_radii = {}
        hand_radius = hand_local_radii.get(getattr(geometry.spec, side + "_hand").root_link, 0.0)
        for finger, chain in geometry.hands[side].fingers.items():
            bound, radius = chain_sweep_radii(chain, hand_local_radii)
            self.finger_radii[finger] = bound
            hand_radius = max(hand_radius, radius)
        arm = geometry.arms[side]
        arm_local_radii = self.mesh_radii(arm_meshes)
        flange = arm.chain.links[-1]
        arm_local_radii[flange] = max(arm_local_radii.get(flange, 0.0),
                                      hand_radius + float(np.linalg.norm(arm.mount[:3, 3])))
        self.arm_radii, _ = chain_sweep_radii(arm.chain, arm_local_radii)

    @staticmethod
    def mesh_radii(meshes):
        return {link: max(float(np.linalg.norm(piece.vertices, axis=1).max()) for piece in pieces)
                for link, pieces in meshes.items()}

    def path(self, waypoints, target=None, finger=None, *, max_level=24, midline=True,
             diagnostics=True, opposite=(), arm_transit=False, arm_tube_m=0.0, segment_bounds=False):
        """Certify a piecewise joint-linear path with the Ruling 3 fixtures."""
        if arm_transit and target is not None:
            raise ValueError("arm transit holds the hand at rest without a target control")
        if not math.isfinite(arm_tube_m) or arm_tube_m < 0 or (arm_tube_m and not arm_transit):
            raise ValueError("the arm tube requires a finite nonnegative radius and an arm transit")
        physical_minimum = ARM_TRANSIT_CLEARANCE_M + arm_tube_m if arm_transit else 0.0
        side, world = self.side, self.geometry
        operating = None if finger is None else f"{finger}_distal"
        target_link = None if target is None else self.controls.geometry[target]["link"]
        if target not in self.fixed_checks:
            self.fixed_checks[target] = self.controls.fixed_control_geometries(world, target)
        fixed, pairs = self.fixed_checks[target]
        held_obstacles = self.obstacles + tuple(
            mesh for link, meshes in world.rest_controls.items()
            if link not in ("controller_body", target_link) for mesh in meshes
        )
        rock = world.rest_controls["dpad"]
        minimum = dict(environment=math.inf, midline=math.inf, target=math.inf,
                       false_press=math.inf, rest_controls=math.inf,
                       held=math.inf)
        path_minimum = minimum.copy()
        per_segment = []
        deepest = 0
        tested_pairs = False
        rocker_contact = False

        def sample(q, fingers, control_coordinates):
            palm = world.arms[side].hand_pose(q)
            hand = world.hand(side, fingers, palm)
            arm = world.arm(side, q)
            physical = minimum_clearance(hand + arm, self.obstacles).distance
            side_clearance = world.midline(side, hand) - MIDLINE_M if midline else math.inf
            if not arm_transit:
                physical = min(physical, side_clearance)
                side_clearance = math.inf
            for shapes in opposite:
                physical = min(physical, minimum_clearance(hand, shapes).distance)
            other_hand = tuple(m for m in hand if m.name.split(":")[0] != operating)
            target_geometry = () if target_link is None else world.control(target_link, control_coordinates)
            target_distance = minimum_clearance(other_hand + arm, target_geometry).distance
            held_distance = (minimum_clearance(other_hand, held_obstacles + target_geometry).distance
                             if target is not None else math.inf)
            fixed_other = tuple(m for key, group in fixed.items() if not key.startswith("dpad_") for m in group)
            fixed_rocker = tuple(m for key, group in fixed.items() if key.startswith("dpad_") for m in group)
            rocker_hand = other_hand if target_link == "dpad" else hand
            fixed_distance = min(minimum_clearance(hand, fixed_other).distance,
                                 minimum_clearance(rocker_hand, fixed_rocker).distance)
            at_rest = hand + arm if arm_transit else hand
            rest_distance = minimum_clearance(at_rest, self.rest_control_meshes).distance if target is None else math.inf
            rocker = target_geometry if target_link == "dpad" else rock
            rocker_separation = minimum_clearance(rocker_hand, rocker).distance
            return Sample(q, fingers, control_coordinates, hand, physical, side_clearance, target_distance, fixed_distance,
                          rest_distance, held_distance,
                          rocker_separation, minimum_clearance(rocker_hand, tuple(
                              m for group in pairs.values() for m in group
                          )).distance)

        def displacement(a, b):
            arm = float(abs(a.q - b.q) @ self.arm_radii)
            finger = max(float(abs(a.fingers[f] - b.fingers[f]) @ radii)
                         for f, radii in self.finger_radii.items())
            control = 0.0
            if target_link is not None:
                chain = world.pad_chains[target_link]
                radii = self.mesh_radii({target_link: world.pad_meshes[target_link]})
                descendant = radii[target_link]
                for joint in reversed(chain.joints):
                    name = joint["name"]
                    change = abs(a.controls.get(name, 0) - b.controls.get(name, 0))
                    control += change * (descendant if joint["type"] == "revolute" else 1.0)
                    descendant += np.linalg.norm(joint["origin"][:3, 3])
            return arm + finger, control

        def visit(start, end, level):
            nonlocal deepest, tested_pairs, rocker_contact
            deepest = max(deepest, level)
            dp, dt = displacement(start, end)
            rocker_contact |= bool(min(start.rocker_separation, end.rocker_separation) <= 0)
            check_pairs = bool(sweep_lower(start.rocker_separation, end.rocker_separation, dp + dt) <= 0)
            tested_pairs |= check_pairs
            false_press = sweep_lower(start.fixed_controls, end.fixed_controls, dp)
            pair_separation = sweep_lower(start.rocker_pairs, end.rocker_pairs, dp)
            if check_pairs:
                false_press = min(false_press, pair_separation)
            values = dict(environment=sweep_lower(start.environment, end.environment, dp),
                          target=sweep_lower(start.moving_target, end.moving_target, dp + dt),
                          false_press=false_press)
            if target is None:
                values["rest_controls"] = sweep_lower(start.rest_controls, end.rest_controls, dp)
            else:
                values["held"] = sweep_lower(start.held_clearance, end.held_clearance, dp + dt)
            if arm_transit:
                values["midline"] = sweep_lower(start.midline, end.midline, dp)
            physical_ok = min(values["environment"], values.get("rest_controls", math.inf)) >= physical_minimum
            plane_ok = values.get("midline", math.inf) >= arm_tube_m
            if (physical_ok and plane_ok and min(values.values()) >= 0 and false_press > arm_tube_m
                    and values.get("held", math.inf) > 0):
                for key, value in values.items():
                    minimum[key] = min(minimum[key], value)
                return True
            failed = (
                min(start.environment, end.environment, start.rest_controls, end.rest_controls) < physical_minimum
                or min(start.midline, end.midline) < arm_tube_m
                or min(start.moving_target, end.moving_target) < 0
                or min(start.held_clearance, end.held_clearance) <= 0
                or min(start.fixed_controls, end.fixed_controls) <= arm_tube_m
                or rocker_contact and check_pairs and min(start.rocker_pairs, end.rocker_pairs) <= 0
            )
            if failed or level >= max_level:
                for key, value in values.items():
                    minimum[key] = min(minimum[key], value)
                return False
            midway = sample((start.q + end.q) / 2,
                            {f: (start.fingers[f] + end.fingers[f]) / 2 for f in start.fingers},
                            {n: (start.controls.get(n, 0.0) + end.controls.get(n, 0.0)) / 2
                             for n in start.controls.keys() | end.controls.keys()})
            return visit(start, midway, level + 1) and visit(midway, end, level + 1)

        samples = [sample(np.asarray(q), {f: np.asarray(v) for f, v in fingers.items()}, coordinates)
                   for q, fingers, coordinates in waypoints]
        valid = True
        endpoint_margins = {}
        for index, (a, b) in enumerate(zip(samples, samples[1:])):
            minimum = dict.fromkeys(path_minimum, math.inf)
            record = {"certified": visit(a, b, 0)}
            for key, value in minimum.items():
                path_minimum[key] = min(path_minimum[key], value)
            if segment_bounds:
                record["minimum_mm"] = {k: 1000 * v for k, v in minimum.items() if np.isfinite(v)}
            if diagnostics:
                record["endpoint_clearance_mm"] = [1000 * x.environment for x in (a, b)]
                record["endpoint_fixed_control_separation_mm"] = [1000 * x.fixed_controls for x in (a, b)]
                if target_link is not None:
                    record["endpoint_target_clearance_mm"] = [1000 * x.moving_target for x in (a, b)]
                    record["endpoint_held_clearance_mm"] = [1000 * x.held_clearance for x in (a, b)]
                else:
                    record["endpoint_rest_control_separation_mm"] = [1000 * x.rest_controls for x in (a, b)]
                for sample_index, point in ((index, a), (index + 1, b)):
                    if sample_index not in endpoint_margins:
                        endpoint_margins[sample_index] = {
                            control: 1000 * margin for control, margin in
                            self.static.margins(point.hand, target, point.controls, finger).items()
                        }
                record["endpoint_static_margin_mm"] = [endpoint_margins[index], endpoint_margins[index + 1]]
            per_segment.append(record)
            valid &= record["certified"]
        result = dict(certified=valid, refinement_levels=deepest, rocker_pairs_checked=tested_pairs,
                      rocker_non_target_contact_seen=rocker_contact,
                      minimum_mm={k: 1000 * v for k, v in path_minimum.items() if np.isfinite(v)},
                      segments=per_segment)
        if arm_transit:
            result["required_arm_separation_mm"] = 1000 * ARM_TRANSIT_CLEARANCE_M
            if arm_tube_m:
                result["inflation_tube_mm"] = 1000 * arm_tube_m
        return result
