"""Explicit family partitions and lexicographic switch-time refinement."""

from functools import lru_cache
from itertools import combinations, product
import math

import numpy as np
from scipy.optimize import lsq_linear, minimize

from model import MOTION
from posture_optimizer import PostureProblem, partitions, physical_rows, unpack_reach
from reach_solver import REST_BODY_MARGIN_M, Reach
from transitions import NEUTRAL_CONTROL_MARGIN, Posture, TransitionModel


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
                         search_status="not found" if any(r.get("converged", False)
                                                          for r in by_group.get(frozenset(block), []))
                         else "non-converged" if frozenset(block) in by_group else "pending",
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


def target_switch_sum(matrix):
    targets = set(matrix["switch_s"]) - {"home", "L0", "R0"}
    return sum(matrix["switch_s"][a][b] for a in sorted(targets) for b in sorted(targets) if a != b)


def optimization_summary(postures, matrix, evidence, uncovered=()):
    neutral = postures[0].id
    summary = dict(
        status="optimized" if evidence.get("converged", False) else "witness",
        target_count=len(postures) - 1,
        target_switch_sum_s=target_switch_sum(matrix),
        target_optimization=evidence,
        neutral=evidence["neutral"],
        home_finger_phase=matrix["reports"]["home"][neutral]["finger_phase"],
    )
    if uncovered:
        summary["coverage"] = "partial"
    return summary


class JointCover:
    """Keep the group reach variables in both epigraph optimizations."""

    def __init__(self, model, results, *, cross_states=(), opposite=()):
        self.model = model
        self.cross_states = frozenset(cross_states)
        self.opposite = tuple(opposite)
        self.transitions = TransitionModel(model, opposite=self.opposite)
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

    def certify(self, vector):
        postures = []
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

    def solve(self, *, iterations=30, log=None, retreat_neutral=False, neutral_witness=None,
              neutral_rest_seed=None, fixed_targets=False, direct_start=False):
        if log is None:
            log = lambda message: None
        seed, failure = self.certify([(posture.arm_q, posture.rest, block[1])
                                      for posture, block in zip(self.initial, self.blocks, strict=True)])
        if seed is None:
            return None, dict(initial_reach_failure=failure)
        self.initial = seed
        log("loaded reach certificates reproduced")
        check_initial = not direct_start or fixed_targets or neutral_witness is not None or len(seed) == 1
        target_paths, initial_failure = None, None
        if check_initial:
            target_paths, initial_failure = self.transitions.target_matrix(self.initial)
            log("initial target paths checked")
        else:
            log("starting the target epigraph from direct joint-distance bounds")
        if fixed_targets:
            if target_paths is None:
                return None, dict(initial_path_failure=initial_failure)
            result, neutral = self.transitions.solve_neutral(self.initial, target_paths, iterations=iterations,
                                                              rest_seed=neutral_rest_seed)
            if result is None:
                return None, dict(neutral=neutral)
            return result, dict(
                stages=[dict(stage="fixed certified targets", optimization="pending")],
                target_switch_sum_s=target_switch_sum(result[1]), neutral=neutral,
            )
        if neutral_witness is not None and target_paths is not None:
            q0 = np.asarray(neutral_witness["arm_q"], float)
            fingers = {f: np.asarray(v, float) for f, v in neutral_witness["rest"].items()}
            r0 = np.concatenate([fingers[f] for f in self.transitions.fingers])
            if (not np.isfinite(q0).all() or not np.isfinite(r0).all()
                    or np.any(q0 < self.model.arm.lower) or np.any(q0 > self.model.arm.upper)
                    or np.any(r0 < self.transitions.lower_hand) or np.any(r0 > self.transitions.upper_hand)):
                return None, dict(reason="neutral witness joint limits")
            limits = self.transitions.endpoint(q0, fingers, neutral=True)
            if limits.min() < 0:
                return None, dict(reason="neutral witness clearance", clearance_mm=(1000 * limits).tolist())
            neutral = Posture(self.model.side[0].upper() + "0", q0, fingers, [],
                              dict(neutral_constraint_mm=(1000 * limits).tolist()))
            postures = [neutral, *self.initial]
            matrix, failure = self.transitions.matrix(postures, target_paths, via_iterations=6)
            if matrix is None:
                return None, dict(neutral_witness_failure=failure)
            _, bound = self.transitions.neutral_lower_bound(self.initial)
            costs = [matrix["switch_s"][neutral.id][p.id] for p in self.initial]
            value = sum(costs)
            gap = value - bound["lower_bound_s"]
            proof = dict(**bound, neutral_sum_s=value, gap_s=gap, relative_gap=gap / bound["lower_bound_s"],
                         max_neutral_to_target_s=max(costs), search="certified neutral witness")
            neutral.checks["neutral_optimization"] = proof
            switch_sum = target_switch_sum(matrix)
            return (postures, matrix), dict(stages=[dict(stage="verified interim witness", optimization="pending")],
                                           target_switch_optimum_s=switch_sum, target_switch_sum_s=switch_sum,
                                           neutral=proof)
        if retreat_neutral and len(self.initial) == 1 and target_paths is not None:
            result, neutral = self.transitions.retreat_neutral(self.initial[0], target_paths)
            return result, dict(
                stages=[dict(stage="ordered target switch sum", iterations=0,
                             kkt_residual_inf=0.0, active_constraints=[], certified_target_switch_sum_s=0.0),
                        dict(stage="entry margin", retained_verified_margin_mm=measured_margin(self.initial))],
                target_switch_optimum_s=0.0, target_switch_sum_s=0.0, neutral=neutral,
            )
        def complete(postures, matrix):
            if any(len(row) != len(postures) for row in matrix["paths"].values()):
                joined, details = self.transitions.solve_neutral(postures, matrix, iterations=iterations,
                                                                 rest_seed=neutral_rest_seed)
                if joined is None:
                    return None, None, details
                return joined[1], joined, details
            return matrix, None, None

        ranked_paths, initial_joined, initial_neutral = None, None, None
        if target_paths is not None and all(len(row) == len(self.initial) for row in target_paths["paths"].values()):
            ranked_paths = target_paths
        elif target_paths is not None:
            log("using direct lower bounds for missing target paths before solving the neutral")
        arm = self.model.arm
        upper_hand, lower_hand = self.transitions.upper_hand, self.transitions.lower_hand
        n_rest = len(lower_hand)
        initial, lower, upper = np.array([]), np.array([]), np.array([])
        indexes = []
        for (_, reached, box, _), posture in zip(self.blocks, self.initial, strict=True):
            start = len(initial)
            initial = np.concatenate((initial, posture.arm_q, *posture.rest.values(), *(r.variables for r in reached)))
            lower = np.concatenate((lower, arm.lower, lower_hand, *(lo for lo, _ in box)))
            upper = np.concatenate((upper, arm.upper, upper_hand, *(hi for _, hi in box)))
            indexes.append(slice(start, len(initial)))
        epigraph_start = len(initial)
        ids = [p.id for p in self.initial]
        path_rows = []
        for i, j in combinations(range(len(ids)), 2):
            path = None if target_paths is None else target_paths["paths"][ids[i]].get(ids[j])
            internal = () if path is None else path["waypoints"][1:-1]
            path_rows.append((i, j, tuple(np.asarray(q) for q in internal)))
        count = sum(len(row[2]) + 1 for row in path_rows)
        epigraph = []
        for i, j, internal in path_rows:
            q = (self.initial[i].arm_q, *internal, self.initial[j].arm_q)
            epigraph.extend(float(np.max(np.abs(b - a))) for a, b in zip(q, q[1:]))
        initial = np.r_[initial, epigraph, measured_margin(self.initial)]
        lower = np.r_[lower, np.zeros(count), -np.inf]
        upper = np.r_[upper, np.full(count, np.inf), np.inf]
        speed = math.radians(MOTION["arm_speed_deg_s"])
        settle = len(ids) * (len(ids) - 1) * MOTION["settle_s"]

        facets = [[self.model.charts[r.option.finger][r.option.chart].active_facet(r.local, r.normal)
                   for r in reaches] for _, reaches, _, _ in self.blocks]

        def arc_seconds(x):
            return 2 * np.sum(x[epigraph_start:-1]) / speed + settle

        @lru_cache(maxsize=1024)
        def evaluate_entry(block_index, entry_index, shared, variables):
            problem, reaches, _, active = self.blocks[block_index]
            reach, field = reaches[entry_index], active[entry_index]
            commands = np.frombuffer(shared, dtype=float)
            q, rest = commands[:7], problem.rest(commands[7:])
            v = np.frombuffer(variables, dtype=float)
            delta, cosine, inset, local, normal, j, ref = self.model.observe(
                q, reach.state, reach.option, v, facet=facets[block_index][entry_index],
                control_point=reach.control_point, stop=reach.stop_coordinate,
            )
            error = np.linalg.norm(delta)
            row = Reach(reach.state, reach.option, v, local, normal, error, cosine, inset,
                        reach.control_point, reach.stop_coordinate)
            margin, _, _, stroke = problem.surrogate(q, rest, row, field)
            values = [(0.5 - 1000 * error, "IK"), (-10 * cosine, "cone")]
            if reach.option.stick_style is None:
                values.append((1000 * self.model.force.button_barrier(reach.state, j[0], ref)[0], "force"))
            values.append((1000 * margin, "separation"))
            if np.isfinite(inset):
                values.append((1000 * inset, "trigger inset"))
            if stroke:
                values.extend(zip(stroke, physical_rows(reach.state.control, reach.option.stick_style), strict=True))
            return row, values

        @lru_cache(maxsize=256)
        def transit_margin(held, vector):
            values = np.frombuffer(vector, dtype=float)
            rest = self.blocks[held][0].rest(values[7:])
            return 1000 * self.transitions.endpoint(values[:7], rest, transit=True).min()

        def decode(x, ceiling=None):
            rows, names = [], []

            def add(value, name):
                rows.append(value)
                names.append(name)

            vector = []
            for index, ((problem, reaches, _, _), span) in enumerate(zip(self.blocks, indexes, strict=True)):
                values = x[span]
                q, r = values[:7], problem.rest(values[7:7+n_rest])
                shared = values[:7+n_rest].tobytes()
                add(problem.rest_body_margin_mm(shared), f"{ids[index]} rest body separation")
                remaining, updated = values[7+n_rest:], []
                for i, reach in enumerate(reaches):
                    v = remaining[:len(reach.variables)]
                    remaining = remaining[len(v):]
                    row, contact_rows = evaluate_entry(index, i, shared, v.tobytes())
                    name = f"{ids[index]}:{reach.state.control}:{reach.state.label}"
                    for value, label in contact_rows:
                        add(value - x[-1] if label == "separation" else value, f"{name} {label}")
                    updated.append(row)
                vector.append((q, r, updated))
            arms = [row[0] for row in vector]
            epigraph_values = iter(x[epigraph_start:-1])
            for i, j, internal in path_rows:
                for at, endpoint in ((arms[i], ids[i]), (arms[j], ids[j])):
                    add(1000 * self.transitions.handoff_margin(at, vector[i][1], vector[j][1]),
                        f"{ids[i]} to {ids[j]} finger handoff at {endpoint}")
                q = (arms[i], *internal, arms[j])
                for leg, (start, end) in enumerate(zip(q, q[1:])):
                    t = next(epigraph_values)
                    for axis, delta in enumerate(start - end, 1):
                        add(t + delta, f"{ids[i]} to {ids[j]} segment {leg} J{axis} upper")
                        add(t - delta, f"{ids[i]} to {ids[j]} segment {leg} J{axis} lower")
                    for held in (i, j):
                        r = np.concatenate(list(vector[held][1].values()))
                        for sample, at in (("start", start), ("middle", (start + end) / 2), ("end", end)):
                            gap = transit_margin(held, np.r_[at, r].tobytes())
                            add(gap, f"{ids[i]} to {ids[j]} segment {leg} {sample} holding {ids[held]}")
            if ceiling is not None:
                add(ceiling - arc_seconds(x), "ordered target switch sum ceiling")
            return vector, np.array(rows), names

        def run(guess, time_stage, ceiling=None):
            lower_bounds, upper_bounds = lower.copy(), upper.copy()
            guess = guess.copy()
            objective = np.zeros(len(guess))
            if time_stage:
                guess[-1] = upper_bounds[-1] = lower_bounds[-1] = 0.0
                objective[epigraph_start:-1] = 2 / speed
            else:
                objective[-1] = -1

            def residual(x):
                return decode(x, ceiling)[1]

            solved = minimize(lambda x: float(objective @ x), guess, method="SLSQP",
                              jac=lambda x: objective, bounds=list(zip(lower_bounds, upper_bounds)),
                              constraints=[{"type": "ineq", "fun": residual}],
                              options={"maxiter": iterations, "ftol": 1e-6, "eps": 1e-5})
            reaches, rows, names = decode(solved.x, ceiling)
            record = dict(stage="ordered target switch sum" if time_stage else "entry margin",
                          epigraph_sum_s=float(arc_seconds(solved.x)), status=int(solved.status),
                          message=str(solved.message), minimum_search_row=float(rows.min()),
                          iterations=int(solved.nit), global_optimality="open")
            record.update(first_order(solved.x, residual, names, objective, lower_bounds, upper_bounds))
            postures, why = self.certify(reaches)
            if postures is None:
                return None, None, solved.x, dict(record, certification_failure=why), None, None, None
            matrix, why = self.transitions.target_matrix(postures)
            if matrix is None:
                return None, None, solved.x, dict(record, certification_failure=why), None, None, None
            ranked, joined, neutral = complete(postures, matrix)
            if ranked is None:
                return (None, None, solved.x, dict(record, certification_failure=neutral), None, None, None)
            record["certified_target_switch_sum_s"] = target_switch_sum(ranked)
            record["converged"] = bool(solved.success and rows.min() >= -1e-6
                                       and record["kkt_residual_inf"] <= 1e-3
                                       and abs(record["certified_target_switch_sum_s"] - record["epigraph_sum_s"]) <= 1e-6)
            return postures, matrix, solved.x, record, ranked, joined, neutral

        if len(self.initial) == 1 and target_paths is not None:
            p, matrix, q = self.initial, target_paths, initial
            ranked, joined, neutral = ranked_paths, initial_joined, initial_neutral
            time_stage = dict(stage="ordered target switch sum", certified_target_switch_sum_s=0.0,
                              message="One target gives an empty ordered-pair sum.", iterations=0,
                              kkt_residual_inf=0.0, active_constraints=[], global_optimality="open",
                              converged=True)
        else:
            p, matrix, q, time_stage, ranked, joined, neutral = run(initial, True)
        if ranked_paths is None:
            baseline_lb = settle + 2 / speed * sum(
                float(np.max(np.abs(a.arm_q - b.arm_q))) for a, b in combinations(self.initial, 2)
            )
            if p is None or target_switch_sum(ranked) > baseline_lb:
                if not check_initial:
                    target_paths, initial_failure = self.transitions.target_matrix(self.initial)
                if target_paths is not None:
                    ranked_paths, initial_joined, initial_neutral = complete(self.initial, target_paths)
                    if ranked_paths is None:
                        initial_failure = dict(reason="neutral routes for initial targets", neutral=initial_neutral)
        best_postures, best_matrix = self.initial, target_paths
        best_ranked, best_joined, best_neutral = ranked_paths, initial_joined, initial_neutral
        chosen_time_stage = p is not None and (best_ranked is None or target_switch_sum(ranked) <= target_switch_sum(best_ranked))
        if chosen_time_stage:
            best_postures, best_matrix = p, matrix
            best_ranked, best_joined, best_neutral = ranked, joined, neutral
        else:
            q = initial
        if best_ranked is None:
            return None, dict(initial_path_failure=initial_failure, stages=[time_stage])
        optimized_sum = target_switch_sum(best_ranked)
        log(f"verified target sum {optimized_sum:.9f} seconds before margin optimization")
        ceiling = optimized_sum + 0.1
        p, matrix, _, margin_stage, ranked, joined, neutral = run(q, False, ceiling)
        if (p is not None and target_switch_sum(ranked) <= ceiling
                and measured_margin(p) >= measured_margin(best_postures)):
            best_postures, best_matrix = p, matrix
            best_ranked, best_joined, best_neutral = ranked, joined, neutral
        log("target margin stage ended; checking neutral and home path")
        if best_joined is None:
            result, neutral = self.transitions.solve_neutral(best_postures, best_matrix, iterations=iterations,
                                                             rest_seed=neutral_rest_seed)
        else:
            result, neutral = best_joined, best_neutral
        report = dict(stages=[time_stage, margin_stage], target_switch_ceiling_s=ceiling,
                      target_switch_optimum_s=optimized_sum,
                      target_switch_sum_s=target_switch_sum(best_ranked), neutral=neutral,
                      converged=bool(chosen_time_stage and time_stage.get("converged", False)
                                     and neutral.get("converged", False)),
                      target_pair_distances=[
                          dict(start=a.id, end=b.id, initial_tau_rad=float(np.max(np.abs(x.arm_q-y.arm_q))),
                               final_tau_rad=float(np.max(np.abs(a.arm_q-b.arm_q))))
                          for (a,b), (x,y) in zip(combinations(best_postures, 2), combinations(self.initial, 2))
                      ])
        return result, report


def first_order(x, residual, names, gradient, lower, upper, jacobian=None):
    """Least-squares first-order stationarity residual for active search rows."""
    row = residual(x)
    active = np.flatnonzero(row <= 1e-4)
    if jacobian is None:
        derivative = np.empty((len(active), len(x)))
        for i in range(len(x)):
            step = np.zeros(len(x))
            step[i] = 1e-5
            plus, minus = np.minimum(x + step, upper), np.maximum(x - step, lower)
            divisor = plus[i] - minus[i]
            derivative[:, i] = 0 if divisor == 0 else (residual(plus)[active] - residual(minus)[active]) / divisor
    else:
        derivative = jacobian(x)[active]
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


def export_posture(model, posture, matrix, *, opposite=()):
    closed = model.rest_control_clearance(posture.arm_q, posture.rest)
    required = NEUTRAL_CONTROL_MARGIN if posture.id == model.side[0].upper() + "0" else 0.0
    if closed.distance < required:
        raise ValueError(f"Ruling 17: {posture.id} failed rest clearance at {closed.first} / {closed.second}")
    rest = model.rest_body_clearance(posture.arm_q, posture.rest, opposite)
    if rest.distance < REST_BODY_MARGIN_M:
        raise ValueError(f"Ruling 20: {posture.id} failed rest body separation at {rest.first} / {rest.second}")
    palm = model.arm.hand_pose(posture.arm_q)
    relative = model.geometry.inverse @ palm
    checked = model.arm.solve(model.geometry.pad @ relative, posture.arm_q)
    if checked.error_m > 0.001 or checked.angle_deg > 0.5:
        raise ValueError(f"G2: {posture.id} failed runtime wrist recovery")
    checks = dict(posture.checks, paths=matrix["reports"][posture.id],
                  wrist_ik_error_mm=1000 * checked.error_m, wrist_ik_error_deg=checked.angle_deg,
                  rest_control_separation_mm=1000 * closed.distance,
                  rest_body_separation_mm=1000 * rest.distance,
                  verifier_version=2)
    if posture.id in matrix["reports"]["home"]:
        checks["from_home"] = matrix["reports"]["home"][posture.id]
    return dict(id=posture.id, arm_q=posture.arm_q.tolist(), hand_in_gamepad=relative.tolist(),
                approach=matrix["approaches"][posture.id], reach=posture.reach, checks=checks)
