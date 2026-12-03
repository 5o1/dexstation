"""SLSQP neutral placement and verified arm transition paths."""

from dataclasses import dataclass
from itertools import combinations
import math

import numpy as np
from scipy.optimize import minimize

from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from model import MOTION, path_duration
from solve_autopilot_poses import MIDLINE_M
from verify_geometry import minimum_clearance


FALLBACK_LIFT_M = 0.12  # Ruling 1 retains the legacy approach_path lift.
NEUTRAL_CONTROL_MARGIN = 0.003


@dataclass
class Posture:
    id: str
    arm_q: np.ndarray
    rest: dict
    reach: list
    checks: dict


class TransitionModel:
    def __init__(self, reach_model):
        self.model = reach_model
        self.geometry = reach_model.geometry
        self.verifier = reach_model.verify
        self.side = reach_model.side
        self.arm = reach_model.arm
        self.fingers = tuple(reach_model.hand.fingers)
        self.sizes = [len(reach_model.hand.fingers[f].active) for f in self.fingers]
        self.lower_hand = np.concatenate([reach_model.hand.fingers[f].lower for f in self.fingers])
        self.upper_hand = np.concatenate([reach_model.hand.fingers[f].upper for f in self.fingers])
        full_names = dict(zip(G20_JOINT_NAMES, getattr(self.geometry.spec, self.side + "_hand").home_q, strict=True))
        self.home_hand = {f: np.array([full_names[n] for n in reach_model.hand.fingers[f].active])
                          for f in self.fingers}
        self.fixed = tuple(mesh for group in self.model.controls.fixed_control_geometries(self.geometry)[0].values()
                           for mesh in group)

    def rest(self, x):
        return dict(zip(self.fingers, np.split(x, np.cumsum(self.sizes)[:-1]), strict=True))

    def endpoint(self, q, rest, neutral=False):
        hand = self.geometry.hand(self.side, rest, self.arm.hand_pose(q))
        arm = self.geometry.arm(self.side, q)
        gap = minimum_clearance(hand + arm, self.verifier.obstacles).distance
        midline = self.geometry.midline(self.side, hand) - MIDLINE_M
        if neutral:
            all_controls = tuple(mesh for link, meshes in self.geometry.rest_controls.items()
                                 if link != "controller_body" for mesh in meshes)
            control_gap = minimum_clearance(hand, all_controls).distance - NEUTRAL_CONTROL_MARGIN
        else:
            control_gap = minimum_clearance(hand, self.fixed).distance
        return np.asarray([gap, midline, control_gap])

    def neutral_seed(self, group_postures, *, iterations=35):
        q = np.array([p.arm_q for p in group_postures])
        center = (q.min(0) + q.max(0)) / 2
        rest = np.mean([np.concatenate([p.rest[f] for f in self.fingers]) for p in group_postures], axis=0)
        speed = math.radians(MOTION["arm_speed_deg_s"])
        initial_radius = np.abs(q - center).max()
        start = np.r_[center, rest, initial_radius]

        def rows(x):
            endpoints = self.endpoint(x[:7], self.rest(x[7:-1]), neutral=True)
            delta = q - x[:7]
            return np.r_[x[-1] - delta.ravel(), x[-1] + delta.ravel(), 1000 * endpoints]

        duration = np.zeros(len(start))
        duration[-1] = 1 / speed
        bounds = zip(np.r_[self.arm.lower, self.lower_hand, 0.0], np.r_[self.arm.upper, self.upper_hand, np.inf])
        solved = minimize(lambda x: float(duration @ x), start, jac=lambda x: duration,
                          bounds=list(bounds), constraints=[{"type": "ineq", "fun": rows}],
                          method="SLSQP", options={"maxiter": iterations, "ftol": 1e-6})
        arm, fingers = solved.x[:7], self.rest(solved.x[7:-1])
        measured = self.endpoint(arm, fingers, neutral=True)
        if measured.min() < 0:
            return None, dict(reason="neutral endpoint", constraint_mm=(measured * 1000).tolist(),
                              optimizer=solved.message)
        id_ = self.side[0].upper() + "0"
        return Posture(id_, arm, fingers, [], dict(
            neutral_constraint_mm=(measured * 1000).tolist(),
            optimizer=solved.message, max_direct_s=float(solved.fun + MOTION["settle_s"]),
        )), None

    def certify(self, waypoints, finger_sets):
        reports = [self.verifier.path([(q, f, {}) for q in waypoints], diagnostics=True) for f in finger_sets]
        return all(r["certified"] for r in reports), reports

    def via(self, start, end, finger_sets, initial, *, iterations=30):
        """Solve one via-point with the max-norm arc lengths as epigraph variables."""
        start, end = np.asarray(start), np.asarray(end)

        def rows(x):
            via = x[:7]
            # The endpoints are invariant. Concentrate the NLP rows on the
            # via-point and the middle of each new segment, then certify the
            # full path using the interval verifier.
            samples = (via, (start + via) / 2, (end + via) / 2)
            geometry = [self.endpoint(q, fingers) for fingers in finger_sets for q in samples]
            d0, d1 = via - start, end - via
            return np.r_[x[-2] + d0, x[-2] - d0, x[-1] + d1, x[-1] - d1, 1000 * np.ravel(geometry)]

        seed = np.r_[initial, np.linalg.norm(initial - start, ord=np.inf), np.linalg.norm(end - initial, ord=np.inf)]
        solved = minimize(lambda x: x[-2] + x[-1], seed, method="SLSQP",
                          bounds=list(zip(np.r_[self.arm.lower, 0, 0], np.r_[self.arm.upper, np.inf, np.inf])),
                          constraints=[{"type": "ineq", "fun": rows}],
                          options={"maxiter": iterations, "ftol": 1e-6})
        chain = [start, solved.x[:7], end]
        valid, report = self.certify(chain, finger_sets)
        return (chain, report) if valid else None

    def approach(self, posture, *, iterations=25):
        """Legacy retreat line construction, solved on the current obstacles."""
        pose = self.arm.hand_pose(posture.arm_q)
        rotation = self.geometry.pad[:3, :3]

        def target(direction, amount):
            goal = pose.copy()
            goal[:3, 3] += rotation @ direction * FALLBACK_LIFT_M * amount
            return goal

        def objective(direction):
            stage = self.arm.solve(target(direction, 1), posture.arm_q)
            elbow = -1000 * min(self.endpoint(stage.q, posture.rest))
            return elbow + 1000 * stage.error_m + stage.angle_deg

        solved = minimize(objective, [0.0, 0.0, 1.0], method="SLSQP",
                          bounds=[(-1, 1), (-1, 1), (0, 1)],
                          constraints=[{"type": "eq", "fun": lambda d: float(d @ d - 1)}],
                          options={"maxiter": iterations, "ftol": 1e-5})
        direction = solved.x / np.linalg.norm(solved.x)
        waypoints = [posture.arm_q]
        # Subdivision keeps the approach a Cartesian line while the
        # runtime streams the interposed joint commands at 1 degree.
        end = self.arm.solve(target(direction, 1), posture.arm_q)
        steps = max(1, math.ceil(math.degrees(np.linalg.norm(end.q - posture.arm_q, ord=np.inf))))
        for value in np.linspace(0, 1, steps + 1)[1:]:
            ik = self.arm.solve(target(direction, value), waypoints[-1])
            if ik.error_m > 0.001 or ik.angle_deg > 0.5:
                return None
            waypoints.append(ik.q)
        valid, path = self.certify(waypoints, (posture.rest,))
        home_valid, home = self.certify([self.arm.home, waypoints[-1]], (posture.rest,))
        if not valid or not home_valid:
            return None
        p_clear = path[0]["minimum_mm"]["environment"]
        h_clear = home[0]["minimum_mm"]["environment"]
        record = dict(direction=direction.tolist(), lift_m=FALLBACK_LIFT_M, path_clearance_mm=p_clear,
                      home_clearance_mm=h_clear,
                      away_fingers={f: v.tolist() for f, v in posture.rest.items()})
        return record, waypoints

    def path(self, start, end, initial, retreats):
        fingers = (start.rest, end.rest)
        q = [start.arm_q, end.arm_q]
        valid, checks = self.certify(q, fingers)
        model = "direct-joint"
        if not valid:
            solved = self.via(q[0], q[1], fingers, initial)
            if solved is not None:
                q, checks = solved
                model = "via-joint"
            else:
                retreat = retreats.get(start.id)
                descent = retreats.get(end.id)
                if retreat is None or descent is None:
                    return None, checks
                q = retreat + descent[::-1]
                valid, checks = self.certify(q, fingers)
                if not valid:
                    return None, checks
                model = "legacy-retreat-descend"
        return dict(model=model, waypoints=[x.tolist() for x in q], duration_s=path_duration(q)), checks

    def matrix(self, postures):
        neutral = postures[0]
        retreats, approaches = {}, {}
        for p in postures:
            result = self.approach(p)
            if result is None:
                return None, dict(reason="approach", posture=p.id)
            approaches[p.id], retreats[p.id] = result
        paths = {p.id: {} for p in postures}
        reports = {p.id: {} for p in postures}
        for first, second in combinations(postures, 2):
            result, checks = self.path(first, second, neutral.arm_q, retreats)
            if result is None:
                return None, dict(reason="switch path", endpoints=[first.id, second.id], segments=checks)
            paths[first.id][second.id] = result
            paths[second.id][first.id] = dict(result, waypoints=result["waypoints"][::-1])
            reports[first.id][second.id] = checks
            reports[second.id][first.id] = checks
        for p in postures:
            result, checks = self.path(p, p, p.arm_q, retreats)
            if result is None:
                return None, dict(reason="same-posture checks", posture=p.id, segments=checks)
            paths[p.id][p.id] = result
            reports[p.id][p.id] = checks
        park = Posture("home", self.arm.home, self.home_hand, [], {})
        result, checks = self.path(park, neutral, (park.arm_q + neutral.arm_q) / 2,
                                   {**retreats, "home": [park.arm_q]})
        if result is None:
            return None, dict(reason="home to neutral path", segments=checks)
        paths["home"] = {neutral.id: result}
        reports["home"] = {neutral.id: checks}
        switches = {i: {j: path["duration_s"] + MOTION["settle_s"] for j, path in row.items()}
                    for i, row in paths.items()}
        return dict(paths=paths, switch_s=switches, reports=reports, approaches=approaches), None
