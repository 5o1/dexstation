"""Block-alternating nonlinear posture solves."""

from dataclasses import asdict
from functools import lru_cache
from itertools import combinations
import math

import numpy as np
from scipy.optimize import minimize

from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import solve_point
from initializers import M4
from model import FAMILIES, State, control_states
from reach_solver import Option, Reach, ReachModel
from solve_autopilot_poses import MIDLINE_M
from verify_geometry import minimum_clearance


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
                trigger_inset=reach.trigger_inset if np.isfinite(reach.trigger_inset) else None)


def unpack_reach(data):
    return Reach(State(**data["state"]), Option(**data["option"]), np.asarray(data["variables"]),
                 np.asarray(data["local"]), np.asarray(data["normal"]), data["ik_error"],
                 data["cone_loss"], math.inf if data["trigger_inset"] is None else data["trigger_inset"])


class PostureProblem:
    """SLSQP epigraph with active geometry pairs refreshed between solves."""

    def __init__(self, reach_model: ReachModel, states, *, cross_states=(), opposite=()):
        self.model = reach_model
        self.states = tuple(states)
        self.cross_states = frozenset(cross_states)
        self.opposite = tuple(opposite)
        self.arm = reach_model.arm
        self.geometry = reach_model.geometry
        self.fingers = tuple(reach_model.hand.fingers)
        self.sizes = [len(reach_model.hand.fingers[f].active) for f in self.fingers]
        self.rest_lower = np.concatenate([reach_model.hand.fingers[f].lower for f in self.fingers])
        self.rest_upper = np.concatenate([reach_model.hand.fingers[f].upper for f in self.fingers])
        self.offset = 7 + len(self.rest_lower)
        self.fixed = {s.control: reach_model.controls.fixed_control_geometries(self.geometry, s.control)[0]
                      for s in states}

    def rest(self, values):
        return dict(zip(self.fingers, np.split(values, np.cumsum(self.sizes)[:-1]), strict=True))

    def select(self, arm_q, rest, initial=None, *, evaluations=18, log=None, completed=(), checkpoint=None):
        choices = list(completed)
        for i, state in enumerate(self.states[len(choices):], len(choices)):
            existing = {} if initial is None else {initial[i].option: initial[i].variables}
            best = None
            best_score = -math.inf
            for option in self.model.options(state):
                try:
                    reach = self.model.solve_option(arm_q, rest, state, option,
                                                    initial=existing.get(option), evaluations=evaluations)
                    kinematic = min(0.0005 - reach.ik_error, -0.01 * reach.cone_loss, reach.trigger_inset)
                    if kinematic <= best_score:
                        continue
                    score = min(kinematic, self.surrogate(arm_q, rest, reach)[0])
                except (ValueError, FloatingPointError) as error:
                    if log is not None:
                        log(dict(event="option_error", state=asdict(state), option=asdict(option), message=str(error)))
                    continue
                if score > best_score:
                    best, best_score = reach, score
            if best is None:
                raise ValueError(f"all contact option solves failed for {state}")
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
                                                       reach.variables, reach.local, palm)
        if reach.option.stick_style:
            load = reference[2].force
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
        switch_finger = solve_point(self.model.hand.fingers[finger], loaded_finger, palm, reach.local,
                                    None, switch_point, reference[1], iterations=5).q
        samples = ((loaded_arm, loaded_finger), (arm_q, rest[finger]),
                   (arm_q, (rest[finger] + switch_finger) / 2), (arm_q, switch_finger))

        environment = self.model.verify.obstacles
        control_sets = self.fixed[reach.state.control]
        fixed = tuple(mesh for group in control_sets.values() for mesh in group)
        fields, margins = [], []
        crossing = reach.state in self.cross_states
        for index, (arm, digit) in enumerate(samples):
            field = None if active is None else active[index]
            names = None if field is None or crossing else set(field[::2])
            frames = self.geometry.hand_frames(side, dict(rest, **{finger: digit}), self.arm.hand_pose(arm))
            hand = self.geometry.transformed(self.geometry.hand_solids[side], frames, names)
            outer = self.geometry.arm(side, arm, names)
            shapes = hand + outer
            if field is None:
                near_env = minimum_clearance(shapes, environment)
                near_control = minimum_clearance(hand, fixed)
                field = (near_env.first, near_env.second, near_control.first, near_control.second)
            else:
                i, j, k, l = field
                near_env = minimum_clearance([mesh for mesh in shapes if mesh.name == i],
                                             [mesh for mesh in environment if mesh.name == j])
                near_control = minimum_clearance([mesh for mesh in hand if mesh.name == k],
                                                 [mesh for mesh in fixed if mesh.name == l])
            if crossing:
                midline = min(minimum_clearance(hand, other).distance for other in self.opposite)
            else:
                midline = self.geometry.midline_from_frames(side, frames) - MIDLINE_M
            fields.append(field)
            margins.append(min(near_env.distance, near_control.distance, midline))
        return min(margins), tuple(fields)

    def vector(self, arm_q, rest, reaches, t):
        return np.concatenate((arm_q, *rest.values(), *(r.variables for r in reaches), [t]))

    def solve_continuous(self, arm_q, rest, reaches, *, iterations=20, restart=None, checkpoint=None):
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
                q, entry.state, entry.option, v, palm, facet=facets[i]
            )
            error = float(np.linalg.norm(delta))
            updated = Reach(entry.state, entry.option, v, local, normal, error, cosine, inset)
            margin, _ = self.surrogate(q, r, updated, active[i])
            hard = [0.5 - 1000 * error, -10 * cosine]
            if entry.option.stick_style is None:
                hard.append(1000 * self.model.force.button_barrier(entry.state, j[0], ref)[0])
            if np.isfinite(inset):
                hard.append(1000 * inset)
            return hard, 1000 * margin, updated

        def evaluate(x):
            nonlocal cache_x, cache_result
            if cache_x is not None and np.array_equal(x, cache_x):
                return cache_result
            shared = x[:self.offset].tobytes()
            entries = []
            hard = []
            geometry = []
            for i, v in enumerate(np.split(x[self.offset:-1], split - self.offset)):
                constraints, margin, updated = entry_rows(i, shared, v.tobytes())
                hard.extend(constraints)
                geometry.append(margin)
                entries.append(updated)
            cache_x, cache_result = x.copy(), (np.asarray(hard), np.asarray(geometry), entries)
            return cache_result

        start = self.vector(arm_q, rest, reaches, 0.0)
        first_hard, first_geometry, _ = evaluate(start)
        restoring = first_hard.min() < 0
        start[-1] = min(first_geometry.min(), first_hard.min()) if restoring else first_geometry.min()
        elapsed = 0
        if restart is not None:
            start = np.asarray(restart["vector"])
            elapsed = int(restart["iterations"])

        def constraints(x):
            hard, clearance, _ = evaluate(x)
            return np.r_[hard - x[-1] if restoring else hard, clearance - x[-1]]

        best = start.copy()
        best_value = float(start[-1])

        def retain(x):
            nonlocal best, best_value
            hard, clearance, _ = evaluate(x)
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
        jac[-1] = -1
        solved = minimize(lambda x: -x[-1], start, method="SLSQP",
                          jac=lambda x: jac, bounds=list(zip(lower, upper, strict=True)),
                          constraints=[{"type": "ineq", "fun": constraints}], callback=on_iteration,
                          options={"maxiter": max(1, iterations - elapsed), "ftol": 1e-5, "eps": 1e-5})
        retain(solved.x)
        x = best
        hard, clearance, entries = evaluate(x)
        return x[:7], self.rest(x[7:self.offset]), entries, dict(
            solver="SLSQP", stage="restoration" if restoring else "clearance",
            objective_mm=best_value, min_kinematic_margin_mm=float(hard.min()),
            min_search_clearance_mm=float(clearance.min()),
            status=int(solved.status), message=str(solved.message), iterations=elapsed,
        )

    def run(self, arm_q, rest, *, log, iterations=20, rounds=3, option_evaluations=18,
            restart=None, checkpoint=None):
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

        def save_progress(round_index, selected, continuous=None):
            if checkpoint is not None:
                checkpoint(dict(round=round_index, arm_q=arm_q.tolist(), rest={f: q.tolist() for f, q in rest.items()},
                                reaches=[pack_reach(r) for r in reaches or []], attempts=attempts,
                                selected=[pack_reach(r) for r in selected], continuous=continuous))

        for round_index in range(start_round, rounds):
            reaches = self.select(arm_q, rest, reaches, evaluations=option_evaluations, log=log,
                                  completed=completed, checkpoint=lambda entries: save_progress(round_index, entries))
            current = tuple(r.option for r in reaches)
            if (continuous_restart is None and current == previous and attempts
                    and attempts[-1]["stage"] == "clearance"):
                break
            arm_q, rest, reaches, record = self.solve_continuous(
                arm_q, rest, reaches, iterations=iterations, restart=continuous_restart,
                checkpoint=lambda iteration: save_progress(round_index, reaches, iteration),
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
            minimum_verified_margin_mm=value, certificates=certificates,
            reaches=[pack_reach(r) for r in reaches],
        )
