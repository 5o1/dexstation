"""Explicit family partitions and lexicographic switch-time refinement."""

from itertools import combinations, product

import numpy as np
from scipy.optimize import lsq_linear, minimize

from model import MOTION, path_duration
from posture_optimizer import PostureProblem, partitions, unpack_reach
from reach_solver import Reach
from transitions import Posture, TransitionModel


def partition_evidence(families, results):
    """Enumerate the finite integer alternatives and retain numerical evidence."""
    by_group = {}
    for result in results:
        by_group.setdefault(frozenset(result["group"]), []).append(result)
    best = {}
    for group, candidates in by_group.items():
        feasible = [row for row in candidates if row["certified"]]
        if feasible:
            best[group] = max(feasible, key=lambda row: row["minimum_verified_margin_mm"])

    evidence = {}
    for k in range(1, len(families) + 1):
        plans = list(partitions(tuple(families), k))
        feasible = [plan for plan in plans if all(frozenset(block) in best for block in plan)]
        best_feasible = max(feasible, default=None,
                            key=lambda plan: min(best[frozenset(b)]["minimum_verified_margin_mm"] for b in plan))
        failures = []
        for plan in plans:
            missing = [block for block in plan if frozenset(block) not in best]
            if missing:
                failures.append(dict(partition=plan, groups=[
                    dict(group=block, trials=len(by_group.get(frozenset(block), [])),
                         failures=[dict(initializer=r["initializer"], attempts=r["attempts"],
                                        failed=[row["checks"]["reason"] for row in r["certificates"]
                                                if row["entry"] is None])
                                   for r in by_group.get(frozenset(block), [])])
                    for block in missing
                ]))
        evidence[str(k)] = dict(
            count=len(plans), feasible_partitions=feasible, best_partition=best_feasible,
            minimum_margin_mm=None if best_feasible is None else min(
                best[frozenset(b)]["minimum_verified_margin_mm"] for b in best_feasible
            ),
            failures=failures,
        )
    return evidence, best


def measured_margin(postures):
    return min(min(entry["clearance_mm"], entry["false_press_margin_mm"]) for p in postures for entry in p.reach)


def switch_max(matrix):
    return max(x for start, row in matrix["switch_s"].items() if start != "home" for x in row.values())


class JointCover:
    """Keep the group reach variables in both epigraph optimizations."""

    def __init__(self, model, results, *, cross_states=(), opposite=()):
        self.model = model
        self.cross_states = frozenset(cross_states)
        self.opposite = tuple(opposite)
        self.transitions = TransitionModel(model)
        self.blocks = []
        self.initial = []
        prefix = model.side[0].upper()
        for i, row in enumerate(results, 1):
            reaches = [unpack_reach(r) for r in row["reaches"]]
            problem = PostureProblem(model, [r.state for r in reaches],
                                     cross_states=self.cross_states, opposite=self.opposite)
            rest = {f: np.array(v) for f, v in row["fingers"].items()}
            q = np.asarray(row["arm_q"])
            p = Posture(prefix + str(i), q, rest, [x["entry"] for x in row["certificates"]],
                        {"initial_group": row["group"], "initial_initializer": row["initializer"]})
            bounds = [model.bounds(r.option, r.state.control) for r in reaches]
            fields = [problem.surrogate(q, rest, r)[1] for r in reaches]
            self.initial.append(p)
            self.blocks.append((problem, reaches, bounds, fields))

    def certify(self, neutral, vector):
        postures = [neutral]
        for (q, rest, reaches), seed in zip(vector, self.initial, strict=True):
            records, evidence = [], []
            for reach in reaches:
                crossing = reach.state in self.cross_states
                entry, failure = self.model.certify(q, rest, reach, midline=not crossing,
                                                    opposite=self.opposite if crossing else ())
                if entry is None:
                    return None, dict(posture=seed.id, control=reach.state.control, state=reach.state.label, **failure)
                records.append(entry)
                evidence.append(failure)
            postures.append(Posture(seed.id, q, rest, records, dict(seed.checks, entries=evidence)))
        return postures, None

    def solve(self, *, iterations=30):
        neutral, blocked = self.transitions.neutral_seed(self.initial, iterations=iterations)
        if neutral is None:
            return None, blocked
        seed_postures = [neutral, *self.initial]
        paths, failure = self.transitions.matrix(seed_postures)
        if paths is None:
            return None, failure

        arm = self.model.arm
        upper_hand, lower_hand = self.transitions.upper_hand, self.transitions.lower_hand
        n_rest = len(lower_hand)
        initial = np.r_[neutral.arm_q, *neutral.rest.values()]
        lower = np.r_[arm.lower, lower_hand]
        upper = np.r_[arm.upper, upper_hand]
        indexes = [slice(0, len(initial))]
        for (_, reached, box, _), p in zip(self.blocks, self.initial, strict=True):
            start = len(initial)
            initial = np.r_[initial, p.arm_q, *p.rest.values(), *(r.variables for r in reached)]
            lower = np.r_[lower, arm.lower, lower_hand, *(lo for lo, _ in box)]
            upper = np.r_[upper, arm.upper, upper_hand, *(hi for _, hi in box)]
            indexes.append(slice(start, len(initial)))
        initial = np.r_[initial, switch_max(paths), measured_margin(seed_postures)]
        lower = np.r_[lower, MOTION["settle_s"], -np.inf]
        upper = np.r_[upper, np.inf, np.inf]
        ids = [p.id for p in seed_postures]
        path_rows = [(i, j, paths["paths"][ids[i]][ids[j]])
                     for i, j in combinations(range(len(ids)), 2)]

        def decode(x, constraints):
            q0 = x[:7]
            r0 = self.transitions.rest(x[7:indexes[0].stop])
            n = Posture(neutral.id, q0, r0, [], neutral.checks)
            rows = []
            names = []

            def add(value, name):
                rows.append(value)
                names.append(name)

            vector = []
            for index, ((problem, reaches, _, active), span) in enumerate(zip(self.blocks, indexes[1:], strict=True), 1):
                values = x[span]
                q, r = values[:7], problem.rest(values[7:7+n_rest])
                remaining = values[7+n_rest:]
                updated = []
                for reach, field in zip(reaches, active, strict=True):
                    v = remaining[:len(reach.variables)]
                    remaining = remaining[len(v):]
                    delta, cosine, inset, local, normal, j, ref = self.model.observe(q, reach.state, reach.option, v)
                    error = np.linalg.norm(delta)
                    row = Reach(reach.state, reach.option, v, local, normal, error, cosine, inset)
                    if constraints:
                        name = f"{ids[index]}:{reach.state.control}:{reach.state.label}"
                        margin, _ = problem.surrogate(q, r, row, field)
                        add(0.5 - 1000 * error, name + " IK")
                        add(-10 * cosine, name + " cone")
                        if reach.option.stick_style is None:
                            add(1000 * self.model.force.button_barrier(reach.state, j[0], ref)[0], name + " force")
                        add(1000 * margin - x[-1], name + " separation")
                        if np.isfinite(inset):
                            add(1000 * inset, name + " trigger inset")
                    updated.append(row)
                vector.append((q, r, updated))
            if constraints:
                for value, name in zip(self.transitions.endpoint(q0, r0, neutral=True) * 1000,
                                       ("neutral clearance", "neutral midline", "neutral control clearance")):
                    add(value, name)
                arms = [q0, *[i[0] for i in vector]]
                for i, j, path in path_rows:
                    q = [arms[i], *path["waypoints"][1:-1], arms[j]]
                    add(x[-2] - path_duration(q) - MOTION["settle_s"], f"{ids[i]} to {ids[j]} transit")
            return n, vector, np.array(rows), names

        def run(guess, time_stage, ceiling=None):
            # In stage two, solve only for transit with the feasibility
            # threshold at zero. Stage three uses the lead's 0.1 s allowance.
            upper_bounds = upper.copy()
            lower_bounds = lower.copy()
            if time_stage:
                guess = guess.copy()
                guess[-1] = 0
                upper_bounds[-1] = lower_bounds[-1] = 0
            else:
                upper_bounds[-2] = ceiling
            objective = np.zeros(len(guess))
            objective[-2 if time_stage else -1] = 1 if time_stage else -1

            def residual(x):
                return decode(x, True)[2]

            solved = minimize(lambda x: float(objective @ x), guess, method="SLSQP",
                              jac=lambda x: objective, bounds=list(zip(lower_bounds, upper_bounds)),
                              constraints=[{"type": "ineq", "fun": residual}],
                              options={"maxiter": iterations, "ftol": 1e-6, "eps": 1e-5})
            n, reaches, rows, names = decode(solved.x, True)
            record = dict(stage="switch time" if time_stage else "entry margin",
                          status=int(solved.status), message=str(solved.message),
                          minimum_search_row=float(rows.min()), iterations=int(solved.nit))
            record.update(first_order(solved.x, residual, names, objective, lower_bounds, upper_bounds))
            postures, why = self.certify(n, reaches)
            if postures is None or self.transitions.endpoint(n.arm_q, n.rest, neutral=True).min() < 0:
                return None, None, solved.x, dict(record, certification_failure=why or "neutral")
            matrix, why = self.transitions.matrix(postures)
            if matrix is None:
                return None, None, solved.x, dict(record, certification_failure=why)
            return postures, matrix, solved.x, record

        p, matrix, q, stage2 = run(initial, True)
        best_postures, best_matrix = seed_postures, paths
        if p is not None and switch_max(matrix) <= switch_max(paths):
            best_postures, best_matrix = p, matrix
        else:
            q = initial
        ceiling = switch_max(best_matrix) + 0.1
        p, matrix, _, stage3 = run(q, False, ceiling)
        if p is not None and switch_max(matrix) <= ceiling and measured_margin(p) >= measured_margin(best_postures):
            best_postures, best_matrix = p, matrix
        return (best_postures, best_matrix), dict(stages=[stage2, stage3], switch_ceiling_s=ceiling)


def first_order(x, residual, names, gradient, lower, upper):
    """Least-squares first-order stationarity residual for active search rows."""
    row = residual(x)
    active = np.flatnonzero(row <= 1e-4)
    derivative = np.empty((len(active), len(x)))
    for i in range(len(x)):
        step = np.zeros(len(x))
        step[i] = 1e-5
        plus, minus = np.minimum(x + step, upper), np.maximum(x - step, lower)
        divisor = plus[i] - minus[i]
        derivative[:, i] = 0 if divisor == 0 else (residual(plus)[active] - residual(minus)[active]) / divisor
    labels = [names[i] for i in active]
    boundary = []
    for i, (q, lo, hi) in enumerate(zip(x, lower, upper, strict=True)):
        for margin, sign in ((q - lo, 1), (hi - q, -1)):
            if margin <= 1e-7:
                vector = np.zeros(len(x))
                vector[i] = sign
                boundary.append(vector)
                labels.append(f"variable {i} bound {sign:+d}")
    if boundary:
        derivative = np.vstack((derivative, boundary))
    if len(derivative):
        multipliers = lsq_linear(derivative.T, gradient, bounds=(0, np.inf)).x
        error = gradient - derivative.T @ multipliers
    else:
        error = gradient
    return dict(kkt_residual_inf=float(np.max(np.abs(error))), active_constraints=labels)


def certify_additional(model, postures, states, *, opposite=(), cross=False):
    """Check alternate services and the separately gated cross-hand options."""
    result = []
    for posture, state in product(postures, states):
        if any(e["control"] == state.control and e["state"] == state.label for e in posture.reach):
            continue
        checked = []
        entry = None
        for option in model.options(state):
            try:
                reached = model.solve_option(posture.arm_q, posture.rest, state, option)
                if reached.ik_error > 0.0005 or reached.cone_loss > 0 or reached.trigger_inset < 0:
                    checked.append(dict(finger=option.finger, ik_error_mm=1000 * reached.ik_error,
                                        reason="kinematic constraints"))
                    continue
                entry, evidence = model.certify(posture.arm_q, posture.rest, reached,
                                                midline=not cross, opposite=opposite)
                checked.append(dict(finger=option.finger, **evidence))
                if entry is not None:
                    if not cross:
                        posture.reach.append(entry)
                        posture.checks.setdefault("alternative_entries", []).append(evidence)
                    break
            except ValueError as error:
                checked.append(dict(finger=option.finger, reason=str(error)))
        result.append(dict(posture=posture.id, state=state.label, control=state.control,
                           certified=entry is not None, entry=entry, checks=checked))
    return result


def export_posture(model, posture, matrix):
    palm = model.arm.hand_pose(posture.arm_q)
    relative = model.geometry.inverse @ palm
    checked = model.arm.solve(model.geometry.pad @ relative, posture.arm_q)
    if checked.error_m > 0.001 or checked.angle_deg > 0.5:
        raise ValueError(f"G2: {posture.id} failed runtime wrist recovery")
    checks = dict(posture.checks, paths=matrix["reports"][posture.id],
                  wrist_ik_error_mm=1000 * checked.error_m, wrist_ik_error_deg=checked.angle_deg,
                  verifier="freepose triangle + fixed-control sweep v1")
    if posture.id in matrix["reports"]["home"]:
        checks["from_home"] = matrix["reports"]["home"][posture.id]
    return dict(id=posture.id, arm_q=posture.arm_q.tolist(), hand_in_gamepad=relative.tolist(),
                approach=matrix["approaches"][posture.id], reach=posture.reach, checks=checks)
