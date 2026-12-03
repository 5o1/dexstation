"""Block-alternating nonlinear posture solves."""

from dataclasses import asdict
from functools import lru_cache
from itertools import combinations
import math

import numpy as np
from scipy.optimize import minimize

from finger_ik import solve_point
from autopilot_clearance import voxel
from distance_grid import DistanceGrid, ProbeSet
from initializers import M4
from model import FAMILIES, State, control_states, parse_state
from reach_solver import LT_LOADED_FOREIGN_MARGIN_M, Option, REST_BODY_MARGIN_M, Reach, ReachModel


BUTTON_STROKE_ROWS = ("unloaded switch", "loaded stop", "loaded switch")
BUMPER_CONTROLS = {"lb", "rb"}
STROKE_PATH_CONTROLS = BUMPER_CONTROLS | {"lt", "rt"}
# Search points on each physical segment. Acceptance uses the interval verifier.
STROKE_PATH_SAMPLES = np.linspace(0.0, 1.0, 9)


def physical_rows(control, stick_style=None):
    if stick_style is not None:
        rows = ["untilted landing IK", "loaded stick radius"]
        if stick_style == "dish":
            rows.append("loaded stick friction")
        return rows
    rows = [f"{probe} {constraint}" for probe in BUTTON_STROKE_ROWS for constraint in ("IK", "cone")]
    if control in STROKE_PATH_CONTROLS:
        rows.append("subthreshold finger path")
    if control in BUMPER_CONTROLS:
        rows.append("finger path environment separation")
    if control == "lt":
        rows.append("loaded non-intended separation")
    return rows


def family_states(profile, side, refinements=()):
    families = {}
    for family, controls in FAMILIES[side].items():
        if family in refinements and len(controls) > 1:
            families.update({control: tuple(control_states(control, profile)) for control in controls})
            continue
        states = tuple(state for c in controls for state in control_states(c, profile))
        if family in refinements and family in ("ls", "rs"):
            for radius in profile["stick_radii"]["value"]:
                families[f"{family}:{radius}"] = tuple(s for s in states if s.label.split(":")[-1] == str(radius))
        else:
            families[family] = states
    return families


def groups(families):
    """Enumerate the explicit family subset space, independent of the NLP."""
    keys = tuple(families)
    for size in range(1, len(keys) + 1):
        yield from combinations(keys, size)


def partitions(families, count):
    if count == 1:
        if families:
            yield (tuple(families),)
        return
    if len(families) < count:
        return
    first, *others = families
    for size in range(len(families) - count + 1):
        for extra in combinations(others, size):
            rest = [n for n in others if n not in extra]
            for tail in partitions(rest, count - 1):
                yield ((first, *extra), *tail)


def initializers(legacy, arm, side, group, families, *, singleton_results=(), rng_seed=7, random_count=1):
    modes = legacy["sides"][side]["modes"]
    controls = {state.control for n in group for state in families[n]}
    for mode in sorted(modes, key=lambda row: -len(controls.intersection(row["controls"]))):
        yield f"legacy:{mode['name']}", np.asarray(mode["arm_q"]), mode["approach"]["away_fingers"]
    for tag, command in M4[side].items():
        q = np.asarray(command, float)
        closest = min(modes, key=lambda mode: np.linalg.norm(q - mode["arm_q"], ord=np.inf))
        yield f"M4:{tag}", q, closest["approach"]["away_fingers"]
    if len(group) > 1 and len(singleton_results) == len(group):
        q_values = np.asarray([row["arm_q"] for row in singleton_results])
        finger_sets = [row["fingers"] for row in singleton_results]
        q = np.mean(q_values, axis=0)
        fingers = {f: np.mean([row[f] for row in finger_sets], axis=0) for f in finger_sets[0]}
        yield "family midpoint", q, fingers
    rng = np.random.default_rng(rng_seed)
    for index in range(random_count):
        yield f"RNG {rng_seed} initializer {index}", rng.uniform(arm.lower, arm.upper), modes[0]["approach"]["away_fingers"]


def pack_reach(reach):
    return dict(state=asdict(reach.state), option=asdict(reach.option), variables=reach.variables.tolist(),
                local=reach.local.tolist(), normal=reach.normal.tolist(), ik_error=reach.ik_error,
                cone_loss=reach.cone_loss,
                trigger_inset=reach.trigger_inset if np.isfinite(reach.trigger_inset) else None,
                control_point=None if reach.control_point is None else reach.control_point.tolist(),
                stop_coordinate=reach.stop_coordinate)


def unpack_reach(data):
    return Reach(State(**data["state"]), Option(**data["option"]), np.asarray(data["variables"]),
                 np.asarray(data["local"]), np.asarray(data["normal"]), data["ik_error"],
                 data["cone_loss"], math.inf if data["trigger_inset"] is None else data["trigger_inset"],
                 None if data.get("control_point") is None else np.asarray(data["control_point"]),
                 data.get("stop_coordinate"))


class PostureProblem:
    """SLSQP epigraph with active geometry pairs refreshed between solves."""

    def __init__(self, reach_model: ReachModel, states, *, cross_states=(), opposite=(), warm=None):
        self.model = reach_model
        self.states = tuple(states)
        self.cross_states = frozenset(cross_states)
        self.opposite = tuple(opposite)
        self.warm = {} if warm is None else dict(warm)
        self.arm = reach_model.arm
        self.geometry = reach_model.geometry
        self.fingers = tuple(reach_model.hand.fingers)
        self.sizes = [len(reach_model.hand.fingers[f].active) for f in self.fingers]
        self.rest_lower = np.concatenate([reach_model.hand.fingers[f].lower for f in self.fingers])
        self.rest_upper = np.concatenate([reach_model.hand.fingers[f].upper for f in self.fingers])
        self.offset = 7 + len(self.rest_lower)
        side = reach_model.side
        hand_clouds = {link: voxel(vertices, 0.003)
                       for link, vertices in self.geometry.hand_vertices[side].items()}
        exact_hand = self.geometry.hand_vertices[side]
        self.midline_probes = ProbeSet(tuple(exact_hand), tuple(exact_hand.values()), ())
        all_clouds = dict(hand_clouds)
        all_clouds.update({link: voxel(np.concatenate([m.vertices for m in pieces]), 0.003)
                           for link, pieces in self.geometry.arm_solids[side].items()})
        self.environment_probes = ProbeSet(
            tuple(all_clouds), tuple(all_clouds.values()),
            [DistanceGrid(mesh) for mesh in reach_model.verify.obstacles],
        )
        self.control_probes = {}
        self.control_groups = {}
        for control in {state.control for state in states}:
            fixed, _ = reach_model.controls.fixed_control_geometries(self.geometry, control)
            ends = np.cumsum([0, *(len(shapes) for shapes in fixed.values())])
            self.control_groups[control] = tuple(np.arange(a, b) for a, b in zip(ends, ends[1:]) if a < b)
            self.control_probes[control] = ProbeSet(
                tuple(hand_clouds), tuple(hand_clouds.values()),
                [DistanceGrid(mesh) for shapes in fixed.values() for mesh in shapes],
            )
        self.cross_probes = ProbeSet(
            tuple(hand_clouds), tuple(hand_clouds.values()),
            [DistanceGrid(mesh) for other in self.opposite for mesh in other],
        )

    def rest(self, values):
        return dict(zip(self.fingers, np.split(values, np.cumsum(self.sizes)[:-1]), strict=True))

    @lru_cache(maxsize=1024)
    def rest_body_margin_mm(self, shared):
        q = np.frombuffer(shared, dtype=np.float64)
        separation = self.model.rest_body_clearance(q[:7], self.rest(q[7:]), self.opposite).distance
        return 1000 * (separation - REST_BODY_MARGIN_M)

    def select(self, arm_q, rest, initial=None, *, evaluations=18, log=None, completed=(), checkpoint=None):
        choices = list(completed)
        for i, state in enumerate(self.states[len(choices):], len(choices)):
            preferred = self.warm.get(state) if initial is None else initial[i]
            best = None
            best_score = -math.inf
            for option in self.model.options(state):
                try:
                    start = preferred if preferred is not None and preferred.option == option else None
                    reach = self.model.solve_option(arm_q, rest, state, option,
                                                    initial=None if start is None else start.variables,
                                                    control_point=None if start is None else start.control_point,
                                                    stop=None if start is None else start.stop_coordinate,
                                                    evaluations=evaluations)
                    kinematic = min(0.0005 - reach.ik_error, -0.01 * reach.cone_loss, reach.trigger_inset)
                    if kinematic <= best_score:
                        continue
                    margin, _, _, stroke = self.surrogate(arm_q, rest, reach)
                    score = min(kinematic, margin, *(value / 1000 for value in stroke))
                except (ValueError, FloatingPointError) as error:
                    if log is not None:
                        log(dict(event="option_error", state=asdict(state), option=asdict(option), message=str(error)))
                    continue
                if score > best_score:
                    best, best_score = reach, score
            if best is None:
                raise ValueError(f"all contact option solves failed for {state}")
            if best.option.stick_style is None:
                _, ref, _ = self.model.reference(arm_q, state, best.option, best.variables, best.local,
                                                self.arm.hand_pose(arm_q), control_point=best.control_point)
                crossing = state in self.cross_states
                stopped, _ = self.model.unilateral_stop(
                    arm_q, rest, best, ref[2].rest_point, midline=not crossing,
                    opposite=self.opposite if crossing else (),
                )
                if stopped is not None and stopped.coordinate >= self.model.controls.buttons[state.control].switch:
                    tail = best.variables[len(stopped.command_q):]
                    best = self.model.solve_option(arm_q, rest, state, best.option,
                                                   initial=np.r_[stopped.command_q, tail], evaluations=evaluations,
                                                   control_point=best.control_point, stop=stopped.coordinate)
            if log is not None:
                log(dict(event="selected_option", state=asdict(state), option=asdict(best.option),
                         score_mm=best_score * 1000, ik_mm=best.ik_error * 1000,
                         cone_loss=best.cone_loss))
            choices.append(best)
            if checkpoint is not None:
                checkpoint(choices)
        return choices

    def surrogate(self, arm_q, rest, reach, active=None):
        """Active mesh pairs at the loaded endpoint and reference path samples."""
        finger = reach.option.finger
        n = len(self.model.hand.fingers[finger].active)
        side = self.model.side
        palm = self.arm.hand_pose(arm_q)
        q = reach.variables[:n]
        jacobians, reference, _ = self.model.reference(arm_q, reach.state, reach.option,
                                                       reach.variables, reach.local, palm,
                                                       control_point=reach.control_point, stop=reach.stop_coordinate)
        style = reach.option.stick_style
        if style is not None:
            equilibrium, note, _ = self.model.force.stick_equilibrium(
                reach.state, style, jacobians[0], jacobians[-2] + jacobians[-1]
            )
            load = equilibrium.force
            switch_point = reference[2].point
        else:
            button = self.model.controls.buttons[reach.state.control]
            pressure = reference[2]
            load = reference[1] * pressure.effort(pressure.stop_coordinate)
            switch_point = self.model.force.world_point(self.model.controls.position(
                button, button.switch, pressure.rest_point
            ))
        loaded_arm = arm_q - jacobians[2].T @ load / self.model.force.arm_k
        loaded_finger = q - jacobians[3].T @ load / self.model.force.hand_k
        chain = self.model.hand.fingers[finger]
        bumper = reach.state.control in BUMPER_CONTROLS
        button_contact = reach.option.stick_style is None
        push = self.model.force.cone_push(reach.state, reach.option.stick_style)
        switch = solve_point(chain, loaded_finger, palm, reach.local,
                             reach.normal if button_contact else None, switch_point, push,
                             iterations=12 if button_contact else 5, normal_cone_deg=self.model.force.cone_limit_deg)
        switch_finger = switch.q
        samples = [(loaded_arm, loaded_finger), (arm_q, rest[finger]),
                   (arm_q, (rest[finger] + switch_finger) / 2), (arm_q, switch_finger)]
        stroke = []

        def contact_rows(solution, base):
            _, frame, _ = chain.point(solution.q, base, reach.local)
            cosine = float((frame[:3, :3] @ reach.normal) @ push)
            return 0.5 - 1000 * solution.error_m, 10 * (cosine - self.model.force.cosine)

        if button_contact:
            stroke.extend(contact_rows(switch, palm))
            # A feasible command alone cannot establish a physical stroke.
            for index, at in enumerate((pressure.stop_coordinate, button.switch)):
                point = self.model.force.world_point(self.model.controls.position(button, at, pressure.rest_point))
                effort = pressure.effort(at) if index else float((reference[0] - point) @ reference[1]) / pressure.phi
                force = max(0.0, effort) * reference[1]
                shifted_arm = arm_q - jacobians[2].T @ force / self.model.force.arm_k
                shifted_palm = self.arm.hand_pose(shifted_arm)
                seed = q - jacobians[3].T @ force / self.model.force.hand_k
                loaded = solve_point(chain, seed, shifted_palm,
                                     reach.local, reach.normal, point, push, iterations=12,
                                     normal_cone_deg=self.model.force.cone_limit_deg)
                stroke.extend(contact_rows(loaded, shifted_palm))
                if index == 0:
                    samples[0] = (shifted_arm, loaded.q)
                else:
                    samples.append((shifted_arm, loaded.q))
        else:
            land = solve_point(chain, rest[finger], palm, reach.local, reach.normal, reference[3], reference[1],
                               iterations=40, tolerance_m=0.00005,
                               normal_cone_deg=self.model.force.cone_limit_deg)
            profile = self.model.force.profile
            tolerance = profile["stick_bands"]["value"]["demo"][2]
            _, requested = parse_state(reach.state.control, reach.state.label, profile)
            stroke.extend((0.5 - 1000 * land.error_m,
                           1000 * note["lever_m"] * (tolerance - abs(note["equilibrium_radius"] - requested))))
            if style == "dish":
                stroke.append(1000 * note["compliance_m_per_n"] * note["friction_reserve_n"])
            samples = [(loaded_arm, loaded_finger), (arm_q, rest[finger]),
                       (arm_q, (rest[finger] + land.q) / 2), (arm_q, land.q),
                       (arm_q, (land.q + switch_finger) / 2), (arm_q, switch_finger)]

        environment = self.environment_probes
        controls = self.control_probes[reach.state.control]
        fields, evaluations = [], []
        crossing = reach.state in self.cross_states
        for index, (arm, digit) in enumerate(samples):
            frames = self.geometry.hand_frames(side, dict(rest, **{finger: digit}), self.arm.hand_pose(arm))
            frames.update(self.arm.chain.link_frames(arm, self.geometry.inverse @ self.arm.base))
            if active is None:
                hand = controls.points(frames)
                probe = self.cross_probes.minimum(hand) if crossing else None
                selected = environment.minimum(environment.points(frames)), controls.minimum(hand), probe
            else:
                selected = active[index]
            fields.append(selected)
            evaluations.extend(probe.evaluate(frames) for probe in selected if probe is not None)
            if not crossing:
                points = self.midline_probes.points(frames)
                midline = self.midline_probes.midline(points, side)
                evaluations.append(midline.evaluate(frames))
        if reach.state.control in STROKE_PATH_CONTROLS:
            stop_arm, stop_finger = samples[0]
            segments = (((arm_q, rest[finger]), (arm_q, switch_finger)),
                        ((arm_q, switch_finger), (stop_arm, stop_finger)))
            path_values, environment_values = [], []
            groups = self.control_groups[reach.state.control]
            for leg, ((start_arm, start_finger), (end_arm, end_finger)) in enumerate(segments):
                for s in STROKE_PATH_SAMPLES[int(leg > 0):]:
                    arm = start_arm + s * (end_arm - start_arm)
                    digit = start_finger + s * (end_finger - start_finger)
                    frames = self.geometry.hand_frames(side, dict(rest, **{finger: digit}),
                                                       self.arm.hand_pose(arm))
                    if bumper:
                        frames.update(self.arm.chain.link_frames(arm, self.geometry.inverse @ self.arm.base))
                    if active is None:
                        cloud = controls.points(frames)
                        selected = tuple(controls.minimum(cloud, indices) for indices in groups)
                        if bumper:
                            selected += (environment.minimum(environment.points(frames)),)
                    else:
                        selected = active[len(fields)]
                    fields.append(selected)
                    path_values.extend(probe.evaluate(frames)[0] for probe in selected[:len(groups)])
                    if bumper:
                        environment_values.append(selected[-1].evaluate(frames)[0])
            stroke.append(1000 * min(path_values))
            if bumper:
                stroke.append(1000 * min(environment_values))
        if reach.state.control == "lt":
            a, f = samples[0]
            hand = self.geometry.hand(side, dict(rest, **{finger: f}), self.arm.hand_pose(a))
            separation = self.model.nonintended_clearance(
                hand, finger, button.link, {button.joint: button.sign * pressure.stop_coordinate}, self.opposite
            ).distance
            stroke.append(1000 * (separation - LT_LOADED_FOREIGN_MARGIN_M))
        return min(e[0] for e in evaluations), tuple(fields), tuple(evaluations), stroke

    def vector(self, arm_q, rest, reaches, t):
        return np.concatenate((arm_q, *rest.values(), *(r.variables for r in reaches), [t]))

    def solve_continuous(self, arm_q, rest, reaches, *, iterations=20, restart=None, checkpoint=None,
                         arm_reference=None):
        split = self.offset + np.cumsum([len(r.variables) for r in reaches[:-1]])
        limits = [self.model.bounds(r.option, r.state.control) for r in reaches]
        active = [self.surrogate(arm_q, rest, reach)[1] for reach in reaches]
        facets = [self.model.charts[r.option.finger][r.option.chart].active_facet(r.local, r.normal)
                  for r in reaches]
        lower = np.concatenate((self.arm.lower, self.rest_lower, *(lo for lo, _ in limits), [-np.inf]))
        upper = np.concatenate((self.arm.upper, self.rest_upper, *(hi for _, hi in limits), [np.inf]))
        cache_x = cache_result = None

        @lru_cache(maxsize=512)
        def entry_rows(i, shared_key, finger_key):
            shared = np.frombuffer(shared_key, dtype=np.float64)
            q = shared[:7]
            r = self.rest(shared[7:])
            palm = self.arm.hand_pose(q)
            v = np.frombuffer(finger_key, dtype=np.float64)
            entry = reaches[i]
            delta, cosine, inset, local, normal, j, ref = self.model.observe(
                q, entry.state, entry.option, v, palm, facet=facets[i],
                control_point=entry.control_point, stop=entry.stop_coordinate,
            )
            error = float(np.linalg.norm(delta))
            updated = Reach(entry.state, entry.option, v, local, normal, error, cosine, inset,
                            entry.control_point, entry.stop_coordinate)
            margin, _, grid_trace, stroke = self.surrogate(q, r, updated, active[i])
            hard = [0.5 - 1000 * error, -10 * cosine]
            if entry.option.stick_style is None:
                hard.append(1000 * self.model.force.button_barrier(entry.state, j[0], ref)[0])
            if np.isfinite(inset):
                hard.append(1000 * inset)
            hard.extend(stroke)
            return hard, 1000 * margin, updated, grid_trace

        def evaluate(x):
            nonlocal cache_x, cache_result
            if cache_x is not None and np.array_equal(x, cache_x):
                return cache_result
            shared = x[:self.offset].tobytes()
            entries = []
            hard = []
            geometry = []
            traces = []
            for i, v in enumerate(np.split(x[self.offset:-1], split - self.offset)):
                constraints, margin, updated, trace = entry_rows(i, shared, v.tobytes())
                hard.extend(constraints)
                geometry.append(margin)
                entries.append(updated)
                traces.append(trace)
            hard.append(self.rest_body_margin_mm(shared))
            cache_x, cache_result = x.copy(), (np.asarray(hard), np.asarray(geometry), entries, traces)
            return cache_result

        start = self.vector(arm_q, rest, reaches, 0.0)
        first_hard, first_geometry, _, _ = evaluate(start)
        restoring = first_hard.min() < 0 or (arm_reference is not None and first_geometry.min() < 0)
        distance = arm_reference is not None and not restoring
        start[-1] = min(first_geometry.min(), first_hard.min()) if restoring else first_geometry.min()
        if distance:
            lower[-1] = 0
            start[-1] = np.max(np.abs(start[:7] - arm_reference))
        elapsed = 0
        if restart is not None:
            start = np.asarray(restart["vector"])
            elapsed = int(restart["iterations"])

        def constraints(x):
            hard, clearance, _, _ = evaluate(x)
            if distance:
                delta = x[:7] - arm_reference
                return np.r_[hard, clearance, x[-1] + delta, x[-1] - delta]
            return np.r_[hard - x[-1] if restoring else hard, clearance - x[-1]]

        def constraints_jacobian(x):
            hard, clearance, _, traces = evaluate(x)
            active_probe = [int(np.argmin([item[0] for item in trace])) for trace in traces]
            matrix = np.zeros((len(hard) + len(clearance), len(x)))
            for column in range(len(x) - 1):
                direction = min(1e-5, upper[column] - x[column])
                if direction <= 0:
                    direction = -min(1e-5, x[column] - lower[column])
                if direction == 0:
                    continue
                bumped = x.copy()
                bumped[column] += direction
                h, _, _, changed = evaluate(bumped)
                matrix[:len(hard), column] = (h - hard) / direction
                for i, active_i in enumerate(active_probe):
                    _, point, gradient = traces[i][active_i]
                    next_point = changed[i][active_i][1]
                    matrix[len(hard) + i, column] = 1000 * (gradient @ (next_point - point)) / direction
            if distance:
                epigraph = np.zeros((14, len(x)))
                epigraph[:7, :7], epigraph[7:, :7] = np.eye(7), -np.eye(7)
                epigraph[:, -1] = 1
                return np.vstack((matrix, epigraph))
            matrix[:len(hard), -1] = -1 if restoring else 0
            matrix[len(hard):, -1] = -1
            return matrix

        best = start.copy()
        best_value = -float(start[-1]) if distance else float(start[-1])

        def retain(x):
            nonlocal best, best_value
            hard, clearance, _, _ = evaluate(x)
            if distance:
                if min(hard.min(), clearance.min()) >= -1e-7:
                    tau = float(np.max(np.abs(x[:7] - arm_reference)))
                    if -tau <= best_value:
                        return
                    best = x.copy()
                    best[-1], best_value = tau, -tau
                return
            if not restoring and hard.min() < -1e-5:
                return
            value = min(clearance.min(), hard.min()) if restoring else clearance.min()
            if value > best_value:
                best = x.copy()
                best[-1] = best_value = float(value)

        def on_iteration(x):
            nonlocal elapsed
            retain(x)
            elapsed += 1
            if checkpoint is not None:
                checkpoint(dict(vector=best.tolist(), iterations=elapsed))

        jac = np.zeros(len(start))
        jac[-1] = 1 if distance else -1
        solved = minimize(lambda x: jac[-1] * x[-1], start, method="SLSQP",
                          jac=lambda x: jac, bounds=list(zip(lower, upper, strict=True)),
                          constraints=[{"type": "ineq", "fun": constraints, "jac": constraints_jacobian}],
                          callback=on_iteration,
                          options={"maxiter": max(1, iterations - elapsed), "ftol": 1e-5, "eps": 1e-5})
        retain(solved.x)
        x = best
        hard, clearance, entries, _ = evaluate(x)
        from cover_solver import first_order
        names = []
        for reach in entries:
            tag = reach.state.control + " " + reach.state.label
            names.extend((tag + " IK", tag + " contact cone"))
            if reach.option.stick_style is None:
                names.append(tag + " switch force")
            if np.isfinite(reach.trigger_inset):
                names.append(tag + " trigger inset")
            names.extend(f"{tag} {name}" for name in physical_rows(reach.state.control, reach.option.stick_style))
        names.append("rest body separation")
        names.extend(r.state.control + " " + r.state.label + " sampled separation" for r in entries)
        if distance:
            names.extend(f"R1 J{j} distance {direction}" for direction in ("lower", "upper") for j in range(1, 8))
        optimality = first_order(x, constraints, names, jac, lower, upper, jacobian=constraints_jacobian)
        return x[:7], self.rest(x[7:self.offset]), entries, dict(
            solver="SLSQP", stage="distance" if distance else "restoration" if restoring else "clearance",
            objective_mm=None if distance else best_value,
            tau_rad=float(np.max(np.abs(x[:7] - arm_reference))) if arm_reference is not None else None,
            min_kinematic_margin_mm=float(hard.min()),
            min_search_clearance_mm=float(clearance.min()),
            status=int(solved.status), converged=bool(solved.success), message=str(solved.message),
            iterations=elapsed, **optimality,
        )

    def run(self, arm_q, rest, *, log, iterations=20, rounds=3, option_evaluations=18,
            restart=None, checkpoint=None, arm_reference=None):
        arm_q = np.clip(arm_q, self.arm.lower, self.arm.upper)
        rest = self.rest(np.clip(np.concatenate([rest[f] for f in self.fingers]), self.rest_lower, self.rest_upper))
        reaches = None
        attempts = []
        completed = []
        start_round = 0
        continuous_restart = None
        if restart is not None:
            arm_q = np.array(restart["arm_q"])
            rest = {finger: np.array(q) for finger, q in restart["rest"].items()}
            reaches = [unpack_reach(r) for r in restart["reaches"]] or None
            attempts = restart["attempts"]
            start_round = restart["round"]
            completed = [unpack_reach(r) for r in restart["selected"]]
            continuous_restart = restart.get("continuous")
        previous = None if reaches is None else tuple(r.option for r in reaches)
        selection_stable = False

        def save_progress(round_index, selected, continuous=None):
            if checkpoint is not None:
                checkpoint(dict(round=round_index, arm_q=arm_q.tolist(), rest={f: q.tolist() for f, q in rest.items()},
                                reaches=[pack_reach(r) for r in reaches or []], attempts=attempts,
                                selected=[pack_reach(r) for r in selected], continuous=continuous))

        for round_index in range(start_round, rounds):
            selected = self.select(arm_q, rest, reaches, evaluations=option_evaluations, log=log,
                                   completed=completed, checkpoint=lambda entries: save_progress(round_index, entries))
            current = tuple(r.option for r in selected)
            if (continuous_restart is None and current == previous and attempts and attempts[-1]["converged"]
                    and (arm_reference is None or attempts[-1]["stage"] == "distance")):
                # The last continuous solve owns the contact coordinates
                # at this wrist. Re-selection only tests discrete stability.
                selection_stable = True
                break
            reaches = selected
            arm_q, rest, reaches, record = self.solve_continuous(
                arm_q, rest, reaches, iterations=iterations, restart=continuous_restart,
                checkpoint=lambda iteration: save_progress(round_index, reaches, iteration),
                arm_reference=arm_reference,
            )
            log(dict(event="continuous_nlp", **record))
            attempts.append(record)
            previous = current
            completed = []
            continuous_restart = None
            save_progress(round_index + 1, [])
        certificates = []
        for reach in reaches:
            crossing = reach.state in self.cross_states
            entry, checks = self.model.certify(arm_q, rest, reach, midline=not crossing,
                                               opposite=self.opposite if crossing else ())
            result = dict(control=reach.state.control, state=reach.state.label, entry=entry, checks=checks)
            certificates.append(result)
            log(dict(event="certificate", **result))
        verified = [row["entry"] for row in certificates if row["entry"] is not None]
        value = min((min(r["clearance_mm"], r["false_press_margin_mm"]) for r in verified), default=None)
        return dict(
            arm_q=arm_q.tolist(), fingers={f: v.tolist() for f, v in rest.items()},
            attempts=attempts, certified=len(verified) == len(self.states),
            converged=selection_stable, last_continuous_converged=bool(attempts and attempts[-1]["converged"]),
            minimum_verified_margin_mm=value, certificates=certificates,
            reaches=[pack_reach(r) for r in reaches],
        )
