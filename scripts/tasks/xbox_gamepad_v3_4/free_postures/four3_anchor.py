"""Ruling 6 fixed-arm sanity check using the recorded M4 witnesses."""

from dataclasses import asdict
import math

import numpy as np
from trimesh.triangles import closest_point

from initializers import M4, M4_FOUR_WITNESSES
from model import State
from reach_solver import Reach


def decompose_rest(hand, flat):
    fingers = tuple(hand.fingers)
    chains = [hand.fingers[f] for f in fingers]
    return {finger: np.clip(q, chain.lower, chain.upper)
            for finger, chain, q in zip(fingers, chains,
                                       np.split(flat, np.cumsum([len(c.active) for c in chains])[:-1]), strict=True)}


def cap_point(model, state, seed):
    button = model.controls.buttons[state.control]
    triangles = np.concatenate([mesh.triangles for mesh in model.geometry.rest_controls[button.link]])
    candidates = closest_point(triangles, np.broadcast_to(seed, (len(triangles), 3)))
    return candidates[np.argmin(np.linalg.norm(candidates - seed, axis=1))]


def point_fields(attempt):
    data = attempt["entry"]["force_note"] if attempt["entry"] is not None else attempt["checks"]
    data = data.get("force_note", data)
    return {key: data.get(key) for key in (
        "s_block", "s_switch", "command_depth_mm", "loaded_clearance_mm", "binding_geometry"
    )}


def witness_score(attempt):
    if attempt["entry"] is not None:
        return 5, attempt["entry"]["clearance_mm"]
    order = {
        "finger path": 4, "false press": 3, "clearance": 3, "unloaded switch IK": 2,
        "loaded contact cone": 2, "joint limit at loaded or commanded configuration": 2,
        "command reference IK": 2, "static force equilibrium": 1,
    }
    fields = point_fields(attempt)
    clearance = fields["loaded_clearance_mm"]
    return order.get(attempt["checks"]["reason"], 0), -math.inf if clearance is None else clearance


def run_four3(model, *, rest_mode, cap_mode, record, previous=()):
    arm_q = np.array(M4["right"]["four_3"])
    common = np.median(np.asarray([entry["rest"] for entry in M4_FOUR_WITNESSES.values()]), axis=0)
    outcomes = list(previous)
    completed = {r["control"] for r in previous}
    for control, witness in M4_FOUR_WITNESSES.items():
        if control in completed:
            continue
        state = State(control, "press")
        rest = decompose_rest(model.hand, common if rest_mode == "common" else witness["rest"])
        button = model.controls.buttons[control]
        target = button.point if cap_mode == "asset" else cap_point(model, state, witness["cap"])
        known = np.asarray(witness["held_thumb"])
        attempts = []
        options = tuple(model.options(state))

        def verify(reach, kind):
            entry, checks = model.certify(arm_q, rest, reach, control_point=target)
            attempts.append(dict(option=asdict(reach.option), initializer=kind, entry=entry, checks=checks))
            return entry is not None

        # First reproduce the previously solved M4 material neighborhood.
        accepted = False
        for option in options:
            if option.finger != "thumb":
                continue
            chart = model.charts["thumb"][option.chart]
            local, normal = chart.closest(np.asarray(witness["distal"]))
            if verify(Reach(state, option, known, local, normal, 0.0, 0.0, math.inf), "M4 material witness"):
                accepted = True
                break
        if not accepted:
            # Free finger/patch alternatives use the same physical verifier.
            # The M4 thumb reference is a starting point for that subproblem.
            for option in options:
                try:
                    initializer = known if option.finger == "thumb" else None
                    reach = model.solve_option(arm_q, rest, state, option, initial=initializer,
                                               control_point=target, evaluations=35)
                    if verify(reach, "finger subproblem"):
                        break
                except ValueError as error:
                    attempts.append(dict(option=asdict(option), initializer="finger subproblem", entry=None,
                                         checks=dict(reason=str(error))))
        best = max(attempts, key=witness_score)
        result = dict(control=control, arm_q=arm_q.tolist(), rest={f: q.tolist() for f, q in rest.items()},
                      control_contact_m=target.tolist(),
                      **point_fields(best), certified=best["entry"] is not None,
                      cause=best["checks"].get("reason"), witness=best, attempts=attempts)
        outcomes.append(result)
        record(outcomes)
    return outcomes
