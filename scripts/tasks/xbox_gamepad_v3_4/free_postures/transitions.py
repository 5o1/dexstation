"""SLSQP neutral placement and verified arm transition paths."""

from dataclasses import dataclass
from fractions import Fraction
from functools import lru_cache
from itertools import combinations
import math

import numpy as np
from scipy.optimize import linprog, minimize

from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from model import ARM_TRANSIT_CLEARANCE_M, MOTION, join_neutral_paths, path_duration, sweep_lower
from reach_solver import REST_BODY_MARGIN_M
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
    def __init__(self, reach_model, *, opposite=()):
        self.model = reach_model
        self.geometry = reach_model.geometry
        self.verifier = reach_model.verify
        self.side = reach_model.side
        self.arm = reach_model.arm
        self.opposite = tuple(opposite)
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

    def endpoint(self, q, rest, neutral=False, transit=False):
        hand = self.geometry.hand(self.side, rest, self.arm.hand_pose(q))
        arm = self.geometry.arm(self.side, q)
        gap = minimum_clearance(hand + arm, self.verifier.obstacles).distance
        for peer in self.opposite:
            gap = min(gap, minimum_clearance(hand, peer).distance)
        midline = self.geometry.midline(self.side, hand) - MIDLINE_M
        moving = hand + arm if transit else hand
        rest_gap = minimum_clearance(moving, self.verifier.rest_control_meshes).distance
        transit_margin = ARM_TRANSIT_CLEARANCE_M if transit else 0.0
        if neutral:
            gap = min(gap, minimum_clearance(hand, self.verifier.rest_body_meshes).distance - REST_BODY_MARGIN_M)
        control_gap = (rest_gap - NEUTRAL_CONTROL_MARGIN if neutral else
                       min(rest_gap - transit_margin, minimum_clearance(hand, self.fixed).distance))
        return np.asarray([gap - transit_margin, midline, control_gap])

    def handoff_margin(self, arm_q, first, second):
        """Search bound for the stationary arm and a joint-linear finger change."""
        count = 8
        bound = max(float(abs(np.asarray(first[f]) - second[f]) @ self.verifier.finger_radii[f])
                    for f in self.fingers) / count
        if bound == 0:
            return float(self.endpoint(arm_q, first).min())
        margins = [float(self.endpoint(arm_q, {
            f: np.asarray(first[f]) + s * (np.asarray(second[f]) - first[f]) for f in self.fingers
        }).min()) for s in np.linspace(0, 1, count + 1)]
        return min(sweep_lower(a, b, bound) for a, b in zip(margins, margins[1:]))

    def finger_handoff(self, from_rest, to_rest, arm_commands, *, at="to-posture arm_q"):
        """Exact reversible handoff proof at each endpoint arm command."""
        proved = []
        for i, arm_q in enumerate(arm_commands):
            if i and np.array_equal(arm_q, arm_commands[0]):
                continue
            proved.append(self.verifier.path([(arm_q, from_rest, {}), (arm_q, to_rest, {})],
                                              diagnostics=False, opposite=self.opposite))
        return dict(model="joint-linear", at=at, certified=all(p["certified"] for p in proved),
                    minimum_mm={key: min(p["minimum_mm"][key] for p in proved)
                                for key in proved[0]["minimum_mm"]})

    def neutral_lower_bound(self, targets, *, deadband_deg=None):
        """Infinity-norm geometric median LP and a dual lower bound."""
        target_q = np.asarray([p.arm_q for p in targets])
        n = len(target_q)
        objective = np.r_[np.zeros(7), np.ones(n)]
        matrix = np.zeros((14 * n, 7 + n))
        right = np.empty(14 * n)
        stack = np.concatenate((np.eye(7), -np.eye(7)))
        # With readiness costs, a deadband-level excursion may cost zero.
        # The last accepted goal is within the deadband of the final
        # target, even if trailing stream commands were suppressed. The
        # lower envelope charges only enough streaming to reach that band.
        inset = 0.0 if deadband_deg is None else math.nextafter(math.radians(deadband_deg), math.inf)
        for i, q in enumerate(target_q):
            block = slice(14 * i, 14 * i + 14)
            matrix[block, :7] = stack
            matrix[block, 7 + i] = -1
            right[block] = np.r_[q, -q] + inset
        bounds = [*zip(self.arm.lower, self.arm.upper, strict=True), *[(0, None)] * n]
        result = linprog(objective, A_ub=matrix, b_ub=right, bounds=bounds, method="highs")
        if not result.success:
            raise ValueError(f"neutral median LP failed: {result.message}")
        # An arbitrary nonnegative Lagrange multiplier gives a lower
        # bound after minimizing over the variable box. Rational arithmetic
        # keeps the certificate valid at the LP's floating-point tolerance.
        dual = [
            [Fraction(float(max(0.0, -v))) for v in row]
            for row in result.ineqlin.marginals.reshape(n, 14)
        ]
        for i, row in enumerate(dual):
            scale = max(Fraction(1), sum(row))
            dual[i] = [v / scale for v in row]
        normal = [sum(row[j] - row[7 + j] for row in dual) for j in range(7)]
        shift = sum((row[7 + j] - row[j]) * Fraction(q[j])
                    for row, q in zip(dual, target_q, strict=True) for j in range(7))
        shift -= Fraction(inset) * sum(sum(row) for row in dual)
        radial = shift + sum(c * Fraction(lo if c >= 0 else hi)
                             for c, lo, hi in zip(normal, self.arm.lower, self.arm.upper, strict=True))
        radial = max(Fraction(0), radial)
        speed = math.radians(MOTION["arm_speed_deg_s"])
        pi_upper = Fraction("3.1415926535897932384626433832795028841972")
        speed_upper = pi_upper * MOTION["arm_speed_deg_s"] / 180
        dwell = MOTION["settle_s"] if deadband_deg is None else 0.0
        time = radial / speed_upper + n * Fraction(str(dwell))
        lower = float(time)
        if Fraction(lower) > time:
            lower = math.nextafter(lower, -math.inf)
        return result.x[:7], dict(
            lower_bound_s=lower, lp_direct_sum_s=float(result.fun / speed + n * dwell),
            lp_arm_q_rad=result.x[:7].tolist(), lp_dual_gap_rad=float(result.fun - float(radial)),
            **({} if deadband_deg is None else {"lower_bound_model": "deadband-relaxed max-norm",
                                                "deadband_deg": deadband_deg}),
        )

    def optimize_neutral_pose(self, targets, q0, r0, *, target_paths=None, iterations=35):
        """Restore clearance and minimize the sum of the selected path arcs."""
        routes = []
        for target in targets:
            internal = [] if target_paths is None else target_paths[target.id]["waypoints"][1:-1]
            routes.append([np.asarray(q) for q in internal] + [target.arm_q])
        count = sum(len(route) for route in routes)
        n_rest = len(r0)
        initial_arcs = [np.max(np.abs(b - a)) for route in routes
                        for a, b in zip([q0, *route[:-1]], route, strict=True)]
        start = np.r_[q0, r0, initial_arcs]
        speed = math.radians(MOTION["arm_speed_deg_s"])
        objective = np.r_[np.zeros(7 + n_rest), np.full(count, 1 / speed)]

        @lru_cache(maxsize=256)
        def endpoint(q_bytes, r_bytes, neutral=False, transit=False):
            return self.endpoint(np.frombuffer(q_bytes, dtype=float),
                                 self.rest(np.frombuffer(r_bytes, dtype=float)), neutral=neutral, transit=transit)

        def rows(x):
            q = x[:7]
            rest = x[7:7+n_rest].tobytes()
            arcs = iter(x[7+n_rest:])
            result = list(1000 * endpoint(q.tobytes(), rest, True))
            for route, target in zip(routes, targets, strict=True):
                for a, b in zip([q, *route[:-1]], route, strict=True):
                    t = next(arcs)
                    result.extend(t + a - b)
                    result.extend(t + b - a)
                # Both rest configurations are checked at interval samples;
                # certify() is the continuous acceptance test.
                target_rest = np.concatenate([target.rest[f] for f in self.fingers]).tobytes()
                for fingers in (rest, target_rest):
                    result.extend(1000 * endpoint(q.tobytes(), fingers, transit=True))
                    result.extend(1000 * endpoint(((q + route[0]) / 2).tobytes(), fingers, transit=True))
                result.extend(1000 * endpoint(target.arm_q.tobytes(), rest, transit=True))
                candidate = self.rest(x[7:7+n_rest])
                result.extend(1000 * self.handoff_margin(at, candidate, target.rest) for at in (q, target.arm_q))
            return np.asarray(result)

        target_arms = np.asarray([p.arm_q for p in targets])
        lower = np.r_[target_arms.min(0), self.lower_hand, np.zeros(count)]
        upper = np.r_[target_arms.max(0), self.upper_hand, np.full(count, np.inf)]
        bounds = list(zip(lower, upper, strict=True))
        solved = minimize(lambda x: float(objective @ x), start, jac=lambda x: objective,
                          bounds=bounds, constraints=[{"type": "ineq", "fun": rows}],
                          method="SLSQP", options={"maxiter": iterations, "ftol": 1e-6})
        q = solved.x[:7]
        rest = self.rest(solved.x[7:7+n_rest])
        separation = self.endpoint(q, rest, neutral=True)
        note = dict(optimizer=solved.message, status=int(solved.status), iterations=int(solved.nit),
                    min_search_constraint=float(rows(solved.x).min()),
                    neutral_constraint_mm=(separation * 1000).tolist(),
                    selected_route_sum_s=float(solved.fun + len(targets) * MOTION["settle_s"]))
        if separation.min() < 0:
            return None, note
        from cover_solver import first_order
        names = ["neutral geometry", "neutral midline", "neutral control clearance"]
        for t, route in zip(targets, routes, strict=True):
            names.extend(f"{t.id} segment {i} J{j} {sign}" for i in range(len(route))
                         for sign in ("lower", "upper") for j in range(1, 8))
            names.extend(f"{t.id} compatible endpoint and midpoint {i}" for i in range(15))
            names.extend((f"{t.id} finger handoff at neutral", f"{t.id} finger handoff at target"))
        note.update(first_order(solved.x, rows, names, objective, lower, upper))
        note["converged"] = bool(solved.success and note["min_search_constraint"] >= -1e-6
                                 and note["kkt_residual_inf"] <= 1e-3)
        return Posture(self.side[0].upper() + "0", q, rest, [], dict(note)), note

    def solve_neutral(self, targets, target_matrix, *, iterations=35, rest_seed=None):
        lp, proof = self.neutral_lower_bound(targets)
        arms = np.asarray([p.arm_q for p in targets])
        lower, upper = arms.min(0), arms.max(0)
        lp = np.clip(lp, lower, upper)
        median = np.median(arms, axis=0)
        rest = np.mean([np.concatenate([p.rest[f] for f in self.fingers]) for p in targets], axis=0)
        attempts = []
        best = None
        initial_rest = rest if rest_seed is None else np.concatenate([rest_seed[f] for f in self.fingers])
        starts = [("LP", lp, initial_rest)]
        if not np.array_equal(lp, median) or not np.array_equal(initial_rest, rest):
            starts.append(("per-joint median", median, rest))
        for target in targets:
            for q in target_matrix["retreats"][target.id][1:]:
                if np.all((q >= lower) & (q <= upper)) and self.endpoint(q, target.rest, neutral=True).min() >= 0:
                    starts.append((f"{target.id} verified retreat", q, np.concatenate(list(target.rest.values()))))
                    break
        for label, start, start_rest in starts:
            fingers = self.rest(start_rest)
            separation = self.endpoint(start, fingers, neutral=True)
            if separation.min() < 0:
                # The fingers do not affect the arm-time lower bound.
                # Maximize separation at the LP wrist before checking its
                # routes. A nearest-feasible projection can land just
                # outside the 3 mm requirement at numerical precision.
                def rest_margins(values):
                    candidate = self.rest(values)
                    return 1000 * np.concatenate((
                        self.endpoint(start, candidate, neutral=True),
                        *(self.endpoint(p.arm_q, candidate, transit=True) for p in targets),
                        [self.handoff_margin(at, candidate, p.rest)
                         for p in targets for at in (start, p.arm_q)],
                    ))

                x0 = np.r_[start_rest, rest_margins(start_rest).min()]
                restored = minimize(
                    lambda x: -x[-1], x0, jac=lambda x: np.r_[np.zeros(len(x) - 1), -1.0],
                    method="SLSQP", bounds=[*zip(self.lower_hand, self.upper_hand, strict=True), (None, None)],
                    constraints=[{"type": "ineq", "fun": lambda x: rest_margins(x[:-1]) - x[-1]}],
                    options={"maxiter": iterations, "ftol": 1e-6},
                )
                start_rest = restored.x[:-1]
                fingers = self.rest(start_rest)
                separation = self.endpoint(start, fingers, neutral=True)
            if separation.min() >= 0:
                neutral_id = self.side[0].upper() + "0"
                candidate = Posture(neutral_id, start, fingers, [], dict(neutral_constraint_mm=(1000 * separation).tolist()))
                exact, _ = self.matrix([candidate, *targets], target_matrix)
                if exact is not None:
                    costs = [exact["switch_s"][neutral_id][p.id] for p in targets]
                    total = sum(costs)
                    if best is None or total < best[0]:
                        best = total, max(costs), candidate, exact
                    if total - proof["lower_bound_s"] <= 1e-12:
                        candidate.checks.update(converged=True, kkt_residual_inf=0.0,
                                                active_constraints=["box LP lower-bound equality"])
                        attempts.append(dict(initializer=label, neutral_sum_s=total, achieved_lp_lower_bound=True))
                        break
            posture, result = self.optimize_neutral_pose(targets, start, start_rest, iterations=iterations)
            attempts.append(dict(initializer=label, direct_epigraph=result))
            if posture is None:
                continue
            matrix, failure = self.matrix([posture, *targets], target_matrix)
            if matrix is None:
                attempts[-1]["certificate_failure"] = failure
                continue
            row = matrix["paths"][posture.id]
            if any(row[k.id]["model"] != "direct-joint" for k in targets):
                pose, refine = self.optimize_neutral_pose(
                    targets, posture.arm_q, np.concatenate(list(posture.rest.values())),
                    target_paths=row, iterations=iterations,
                )
                attempts[-1]["verified_route_refinement"] = refine
                if pose is not None:
                    candidate, certificate_failure = self.matrix([pose, *targets], target_matrix)
                    attempts[-1]["refined_certificate_failure"] = certificate_failure
                    if candidate is not None and sum(candidate["switch_s"][pose.id].values()) <= sum(
                            matrix["switch_s"][posture.id].values()):
                        posture, matrix = pose, candidate
            neutral_switches = matrix["switch_s"][posture.id]
            costs = [neutral_switches[p.id] for p in targets]
            value = sum(costs)
            attempts[-1]["neutral_sum_s"] = value
            if best is None or value < best[0]:
                best = value, max(costs), posture, matrix
        if best is None:
            return None, dict(**proof, attempts=attempts)
        value, maximum, posture, matrix = best
        result = dict(**proof, attempts=attempts, neutral_sum_s=value,
                      gap_s=value - proof["lower_bound_s"],
                      relative_gap=(value - proof["lower_bound_s"]) / proof["lower_bound_s"],
                      max_neutral_to_target_s=maximum,
                      converged=bool(posture.checks.get("converged", False)
                                     and abs(posture.checks.get("selected_route_sum_s", value)-value) <= 1e-6),
                      kkt_residual_inf=posture.checks.get("kkt_residual_inf"),
                      active_constraints=posture.checks.get("active_constraints", []))
        posture.checks["neutral_optimization"] = result
        return ([posture, *targets], matrix), result

    def retreat_neutral(self, target, target_matrix):
        """Solve the one-target interim neutral on its certified retreat line."""
        _, proof = self.neutral_lower_bound((target,))
        retreat = target_matrix["retreats"][target.id]
        neutral_id = self.side[0].upper() + "0"
        arm_q = None
        remaining = decline = None
        # Along the retreat, find the first bracket with 3 mm of control
        # clearance. The away fingers are the same at both path endpoints.
        if self.endpoint(retreat[0], target.rest, neutral=True).min() >= 0:
            arm_q = retreat[0]
            remaining = retreat
            decline = [arm_q, target.arm_q]
        else:
            for j in range(1, len(retreat)):
                if self.endpoint(retreat[j], target.rest, neutral=True).min() < 0:
                    continue
                lower, upper = retreat[j - 1].copy(), retreat[j].copy()
                while np.max(np.abs(upper - lower)) > 1e-5:
                    probe = (lower + upper) / 2
                    if self.endpoint(probe, target.rest, neutral=True).min() >= 0:
                        upper = probe
                    else:
                        lower = probe
                arm_q = upper
                remaining = [arm_q, *retreat[j:]]
                decline = [arm_q, *retreat[:j][::-1]]
                break
        if arm_q is None or len(remaining) < 2:
            return None, dict(**proof, reason="no interior neutral on the certified retreat")
        posture = Posture(neutral_id, arm_q, target.rest, [], dict(
            neutral_constraint_mm=(1000 * self.endpoint(arm_q, target.rest, neutral=True)).tolist()
        ))
        approach_checks = self.certify(remaining, (target.rest,))
        if not approach_checks[0]:
            return None, dict(**proof, reason="neutral retreat suffix", segments=approach_checks[1])
        lifted = self.arm.hand_pose(remaining[-1])[:3, 3] - self.arm.hand_pose(arm_q)[:3, 3]
        lift = float(np.linalg.norm(lifted))
        direction = self.geometry.pad[:3, :3].T @ lifted / lift
        approaches = dict(target_matrix["approaches"])
        retreats = dict(target_matrix["retreats"], **{neutral_id: remaining})
        park = Posture("home", self.arm.home, target.rest, [], {})
        home_path, home_checks = self.path(park, posture, remaining[-1], {**retreats, "home": [park.arm_q]},
                                           via_iterations=5)
        if home_path is None:
            return None, dict(**proof, reason="home arm phase on retreat", segments=home_checks)
        finger_phase = self.verifier.path([
            (self.arm.home, self.home_hand, {}), (self.arm.home, target.rest, {}),
        ])
        if not finger_phase["certified"]:
            return None, dict(**proof, reason="home finger phase", segments=finger_phase)
        paths = {key: dict(value) for key, value in target_matrix["paths"].items()}
        reports = {key: dict(value) for key, value in target_matrix["reports"].items()}
        paths[neutral_id], reports[neutral_id] = {}, {}
        transition, checks = self.path(posture, target, remaining[-1], retreats, via_iterations=5)
        if transition is None:
            valid, checks = self.certify(decline, (target.rest,))
            if not valid:
                return None, dict(**proof, reason="neutral to target path", segments=checks)
            transition = dict(model="legacy-retreat-descend", waypoints=[q.tolist() for q in decline],
                              duration_s=path_duration(decline))
        paths[neutral_id][target.id] = transition
        paths[target.id][neutral_id] = dict(transition, waypoints=transition["waypoints"][::-1])
        reports[neutral_id][target.id] = reports[target.id][neutral_id] = checks
        handoff = self.finger_handoff(target.rest, target.rest, (arm_q, target.arm_q))
        if not handoff["certified"]:
            return None, dict(**proof, reason="neutral to target finger handoff", segments=handoff)
        transition["finger_handoff"] = handoff
        paths[target.id][neutral_id]["finger_handoff"] = handoff
        paths[neutral_id][neutral_id] = dict(model="direct-joint", waypoints=[arm_q.tolist()] * 2,
                                             duration_s=0.0,
                                             finger_handoff=self.finger_handoff(target.rest, target.rest, (arm_q,)))
        _, reports[neutral_id][neutral_id] = self.certify([arm_q, arm_q], (target.rest,))
        paths["home"] = {neutral_id: dict(home_path, fingers_first=True, held_rest=neutral_id,
                                          finger_handoff=self.finger_handoff(self.home_hand, target.rest,
                                                                            (self.arm.home,), at="home arm_q"))}
        reports["home"] = {neutral_id: dict(finger_phase=finger_phase, arm_phase=home_checks)}
        home_to_stage = self.certify([self.arm.home, remaining[-1]], (target.rest,))
        if not home_to_stage[0]:
            return None, dict(**proof, reason="neutral retreat staging path", segments=home_to_stage[1])
        approaches[neutral_id] = dict(direction=direction.tolist(), lift_m=lift,
                                      path_clearance_mm=approach_checks[1][0]["minimum_mm"]["environment"],
                                      home_clearance_mm=home_to_stage[1][0]["minimum_mm"]["environment"],
                                      away_fingers={f: v.tolist() for f, v in target.rest.items()})
        matrix = self._path_matrix(paths, reports, approaches, retreats)
        value = matrix["switch_s"][neutral_id][target.id]
        result = dict(**proof, neutral_sum_s=value, gap_s=value - proof["lower_bound_s"],
                      relative_gap=(value - proof["lower_bound_s"]) / proof["lower_bound_s"],
                      max_neutral_to_target_s=value, search="constrained to verified retreat line")
        posture.checks["neutral_optimization"] = result
        return ([posture, target], matrix), result

    def certify(self, waypoints, finger_sets, *, diagnostics=True):
        distinct = []
        for fingers in finger_sets:
            if not any(all(np.array_equal(fingers[k], existing[k]) for k in fingers) for existing in distinct):
                distinct.append(fingers)
        reports = [self.verifier.path([(q, f, {}) for q in waypoints], diagnostics=diagnostics,
                                      opposite=self.opposite, arm_transit=True) for f in distinct]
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
            geometry = [self.endpoint(q, fingers, transit=True) for fingers in finger_sets for q in samples]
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
        if np.array_equal(posture.arm_q, self.arm.home):
            waypoints = [posture.arm_q, posture.arm_q]
            valid, reports = self.certify(waypoints, (posture.rest,), diagnostics=False)
            if not valid:
                return None
            clearance = reports[0]["minimum_mm"]["environment"]
            return dict(direction=[0.0, 0.0, 1.0], lift_m=0.0,
                        path_clearance_mm=clearance, home_clearance_mm=clearance,
                        away_fingers={f: q.tolist() for f, q in posture.rest.items()}), waypoints
        pose = self.arm.hand_pose(posture.arm_q)
        rotation = self.geometry.pad[:3, :3]

        def target(direction, amount):
            goal = pose.copy()
            goal[:3, 3] += rotation @ direction * FALLBACK_LIFT_M * amount
            return goal

        def objective(direction):
            stage = self.arm.solve(target(direction, 1), posture.arm_q)
            elbow = -1000 * min(self.endpoint(stage.q, posture.rest, transit=True))
            return elbow + 1000 * stage.error_m + stage.angle_deg

        solved = minimize(objective, [0.0, 0.0, 1.0], method="SLSQP",
                          bounds=[(-1, 1), (-1, 1), (0, 1)],
                          constraints=[{"type": "eq", "fun": lambda d: float(d @ d - 1)}],
                          options={"maxiter": iterations, "ftol": 1e-5})
        direction = solved.x / np.linalg.norm(solved.x)

        def certified_retreat(axis):
            waypoints = [posture.arm_q]
            # Subdivision keeps the approach on its Cartesian line while
            # the runtime streams the joint commands at 1 degree.
            end = self.arm.solve(target(axis, 1), posture.arm_q)
            steps = max(1, math.ceil(math.degrees(np.linalg.norm(end.q - posture.arm_q, ord=np.inf))))
            for value in np.linspace(0, 1, steps + 1)[1:]:
                ik = self.arm.solve(target(axis, value), waypoints[-1])
                if ik.error_m > 0.001 or ik.angle_deg > 0.5:
                    return None
                waypoints.append(ik.q)
            valid, path = self.certify(waypoints, (posture.rest,), diagnostics=False)
            if not valid:
                return None
            home_valid, home = self.certify([self.arm.home, waypoints[-1]], (posture.rest,), diagnostics=False)
            if not home_valid:
                return None
            p_clear = path[0]["minimum_mm"]["environment"]
            h_clear = home[0]["minimum_mm"]["environment"]
            record = dict(direction=axis.tolist(), lift_m=FALLBACK_LIFT_M, path_clearance_mm=p_clear,
                          home_clearance_mm=h_clear,
                          away_fingers={f: q.tolist() for f, q in posture.rest.items()})
            return record, waypoints

        verified = certified_retreat(direction)
        if verified is not None:
            return verified

        def sample_rows(x):
            axis, margin = x[:3], x[3]
            q = posture.arm_q
            clearance, kinematics = [], []
            for fraction in (0.125, 0.25, 0.5, 0.75, 1.0):
                ik = self.arm.solve(target(axis, fraction), q)
                q = ik.q
                clearance.extend(self.endpoint(q, posture.rest, transit=True))
                kinematics.extend((1 - 1000 * ik.error_m, 0.5 - ik.angle_deg))
            home = self.arm.home
            for fraction in (0.25, 0.5, 0.75):
                clearance.extend(self.endpoint(home + fraction * (q - home), posture.rest, transit=True))
            return np.r_[1000 * np.asarray(clearance) - margin, kinematics]

        # A clear staging pose does not establish clearance along the lift.
        seed = np.r_[direction, 0.]
        seed[-1] = min(0.0, sample_rows(seed).min())
        restored = minimize(lambda x: -x[-1], seed, method="SLSQP",
                            bounds=[(-1, 1), (-1, 1), (0, 1), (None, None)],
                            constraints=[{"type": "eq", "fun": lambda x: float(x[:3] @ x[:3] - 1)},
                                         {"type": "ineq", "fun": sample_rows}],
                            options={"maxiter": iterations, "ftol": 1e-5, "eps": 1e-4})
        axis = restored.x[:3]
        norm = np.linalg.norm(axis)
        return certified_retreat(axis / norm) if norm > 0 else None

    def path(self, start, end, initial, retreats, *, via_iterations=30, allow_retreat=True):
        handoff = self.finger_handoff(start.rest, end.rest, (start.arm_q, end.arm_q))
        if not handoff["certified"]:
            return None, dict(reason="finger handoff", handoff=handoff)
        fingers = (start.rest, end.rest)
        q = [start.arm_q, end.arm_q]
        valid, checks = self.certify(q, fingers)
        model = "direct-joint"
        if not valid:
            limits = (self.endpoint(at, held, transit=True) for at in q for held in fingers)
            if any(clearance < 0 or midline < 0 or control < 0 for clearance, midline, control in limits):
                return None, checks
            solved = self.via(q[0], q[1], fingers, initial, iterations=via_iterations)
            if solved is not None:
                q, checks = solved
                model = "via-joint"
            else:
                if not allow_retreat:
                    return None, checks
                retreat = retreats.get(start.id)
                descent = retreats.get(end.id)
                if retreat is None or descent is None:
                    return None, checks
                q = retreat + descent[::-1]
                valid, checks = self.certify(q, fingers)
                if not valid:
                    return None, checks
                model = "legacy-retreat-descend"
        return dict(model=model, waypoints=[x.tolist() for x in q], duration_s=path_duration(q),
                    finger_handoff=handoff), checks

    def target_matrix(self, postures):
        """Verify target paths and leave failed pairs for neutral routing."""
        retreats, approaches = {}, {}
        for posture in postures:
            result = self.approach(posture)
            if result is None:
                return None, dict(reason="approach", posture=posture.id)
            approaches[posture.id], retreats[posture.id] = result
        paths = {p.id: {} for p in postures}
        reports = {p.id: {} for p in postures}
        for i, first in enumerate(postures):
            for second in postures[i:]:
                result, checks = self.path(first, second, self.arm.home, retreats, allow_retreat=False)
                if result is None:
                    if first.id == second.id:
                        return None, dict(reason="target rest", posture=first.id, segments=checks)
                    reports[first.id][second.id] = checks
                    reports[second.id][first.id] = checks
                    continue
                paths[first.id][second.id] = result
                paths[second.id][first.id] = dict(result, waypoints=result["waypoints"][::-1])
                reports[first.id][second.id] = checks
                reports[second.id][first.id] = checks
        return self._path_matrix(paths, reports, approaches, retreats), None

    def matrix(self, postures, target_matrix, *, via_iterations=30):
        neutral, *targets = postures
        approaches = dict(target_matrix["approaches"])
        retreats = dict(target_matrix["retreats"])
        same = next((p for p in targets if np.array_equal(neutral.arm_q, p.arm_q)
                     and all(np.array_equal(neutral.rest[f], p.rest[f]) for f in self.fingers)), None)
        result = self.approach(neutral) if same is None else (approaches[same.id], retreats[same.id])
        if result is None:
            return None, dict(reason="neutral approach")
        approaches[neutral.id], retreats[neutral.id] = result
        paths = {key: dict(value) for key, value in target_matrix["paths"].items()}
        reports = {key: dict(value) for key, value in target_matrix["reports"].items()}
        paths[neutral.id], reports[neutral.id] = {}, {}
        for target in postures:
            result, checks = self.path(neutral, target, self.arm.home, retreats, via_iterations=via_iterations)
            if result is None:
                return None, dict(reason="neutral switch path", endpoints=[neutral.id, target.id], segments=checks)
            paths[neutral.id][target.id] = result
            paths[target.id][neutral.id] = dict(result, waypoints=result["waypoints"][::-1])
            reports[neutral.id][target.id] = checks
            reports[target.id][neutral.id] = checks
        for i, first in enumerate(targets):
            for second in targets[i + 1:]:
                if second.id in paths[first.id]:
                    continue
                handoff = self.finger_handoff(first.rest, second.rest, (first.arm_q, second.arm_q))
                if not handoff["certified"]:
                    return None, dict(reason="target handoff via neutral", handoff=handoff)
                joined = join_neutral_paths(paths[first.id][neutral.id], paths[neutral.id][second.id])
                valid, held = self.certify(joined["waypoints"], (first.rest, second.rest))
                if not valid:
                    return None, dict(reason="target arm path via neutral", segments=held)
                for start, end in ((first.id, second.id), (second.id, first.id)):
                    paths[start][end] = join_neutral_paths(paths[start][neutral.id], paths[neutral.id][end])
                    paths[start][end]["finger_handoff"] = handoff
                    reports[start][end] = dict(via_neutral=neutral.id,
                                               leg_certificates=[[start, neutral.id], [neutral.id, end]],
                                               held_endpoint_certificates=held,
                                               direct_path_rejection=reports[start][end])
        # Ruling 8 stages the hand at the home arm command before streaming.
        fingers_first = self.finger_handoff(self.home_hand, neutral.rest, (self.arm.home,), at="home arm_q")
        if not fingers_first["certified"]:
            return None, dict(reason="home finger phase", segments=fingers_first)
        park = Posture("home", self.arm.home, neutral.rest, [], {})
        result, checks = self.path(park, neutral, retreats[neutral.id][-1],
                                   {**retreats, "home": [park.arm_q]}, via_iterations=via_iterations)
        if result is None:
            return None, dict(reason="home to neutral path", segments=checks)
        paths["home"] = {neutral.id: dict(result, fingers_first=True, held_rest=neutral.id,
                                         finger_handoff=fingers_first)}
        reports["home"] = {neutral.id: dict(finger_phase=fingers_first, arm_phase=checks)}
        return self._path_matrix(paths, reports, approaches, retreats), None

    @staticmethod
    def _path_matrix(paths, reports, approaches, retreats):
        switches = {i: {j: path["duration_s"] + MOTION["settle_s"] for j, path in row.items()}
                    for i, row in paths.items()}
        return dict(paths=paths, switch_s=switches, reports=reports, approaches=approaches, retreats=retreats)
