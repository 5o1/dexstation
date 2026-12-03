"""Ruling 7 interim cover from the station's available exact certificates."""

from itertools import combinations
import json
import subprocess

from dexstation.contracts.versions import FREE_POSTURES_SCHEMA
from cover_solver import JointCover, export_posture, measured_margin, optimization_summary
from model import MOTION
from posture_optimizer import family_states, groups


def state_key(entry):
    return entry["control"], entry["state"]


def recorded_postures(paths, side="right"):
    """Keep the best exact witness for each verified set of services."""
    chosen = {}
    all_attempts = []
    for path in paths:
        result = json.loads(path.read_text())
        if result["side"] != side:
            continue
        result["record"] = str(path)
        all_attempts.append(result)
        reached = [row for row in result["certificates"] if row["entry"] is not None]
        if not reached:
            continue
        controls = frozenset(state_key(row) for row in reached)
        model_entries = {(r["state"]["control"], r["state"]["label"]): r for r in result["reaches"]}
        packed = []
        for row in reached:
            r = dict(model_entries[state_key(row)])
            entry = row["entry"]
            count = len(entry["finger_q"])
            r["variables"] = entry["finger_q"] + r["variables"][count:]
            r["local"] = entry["contact_point"]
            r["normal"] = entry["contact_normal"]
            if "s_block" in entry["force_note"]:
                r["stop_coordinate"] = entry["force_note"]["s_block"]
            packed.append(r)
        score = min(min(r["entry"]["clearance_mm"], r["entry"]["false_press_margin_mm"]) for r in reached)
        if controls not in chosen or score > chosen[controls]["minimum_verified_margin_mm"]:
            chosen[controls] = dict(result, certificates=reached, reaches=packed, minimum_verified_margin_mm=score)
    return chosen, all_attempts


def available_partitions(available):
    """Enumerate the integer part, prioritizing covered states and then K."""
    candidates = list(available)
    alternatives = {}
    group_count = len(candidates)
    for k in range(1, group_count + 1):
        for subsets in combinations(candidates, k):
            union = frozenset().union(*subsets)
            if any(frozenset().union(*(r for r in subsets if r != selected)) == union
                   for selected in subsets):
                continue
            alternatives.setdefault((-len(union), k), []).append(subsets)
    for bound, covers in sorted(alternatives.items()):
        yield bound, covers


def pending_evidence(profile, attempts, side):
    rows = []
    families = family_states(profile, side)
    for group in groups(families):
        observed = [r for r in attempts if set(r["group"]) == set(group)]
        certified = any(r.get("certified", False) for r in observed)
        converged = any(r.get("converged", False) for r in observed)
        if certified and converged:
            continue
        status = "pending" if not observed else "unconverged" if not converged else "trial evidence incomplete"
        rows.append(dict(group=group, status=status, certified_witness=certified,
                         records=[r["record"] for r in observed]))
    return rows


def uncovered_states(profile, postures, attempts, side):
    required = {(s.control, s.label) for group in family_states(profile, side).values() for s in group}
    served = {state_key(entry) for p in postures for entry in p.reach}
    rows = []
    for c, state in sorted(required - served):
        records = [row for result in attempts for row in result["certificates"]
                   if state_key(row) == (c, state)]
        failures = sorted({row["checks"]["reason"] for row in records
                           if row["entry"] is None and "reason" in row["checks"]})
        if any(row["entry"] is not None for row in records):
            reason = "A reach witness exists. A cover containing that witness and verified switch paths is pending."
        elif failures:
            reason = "Available trials did not certify the state. Recorded constraints: " + ", ".join(failures) + "."
        else:
            reason = "No completed station verification for this state was available at the interim cutoff."
        rows.append(dict(control=c, state=state, reason=reason))
    return rows


def build_interim(model, profile, legacy, paths, *, iterations, save, directory, allow_partial,
                  auxiliary=(), retreat_neutral=False, previous=None, neutral_witness=None, require_optimized=False,
                  neutral_rest_seed=None, fixed_targets=False):
    which = model.side
    peer = "left" if which == "right" else "right"
    other = dict(status="pending", neutral=None, postures=[], switch_s={}, paths={})
    if previous is not None:
        for key in ("scene", "gamepad_root_pose"):
            if previous[key] != legacy[key]:
                raise ValueError(f"the existing delivery uses a different {key}")
        if previous["motion"] != MOTION or previous["schema"] != FREE_POSTURES_SCHEMA:
            raise ValueError("the existing delivery uses a different motion or schema")
        other = previous["sides"][peer]
    opposite = [
        model.geometry.hand(peer, p["approach"]["away_fingers"],
                            model.geometry.arms[peer].hand_pose(p["arm_q"]))
        for p in other["postures"]
    ]
    available, attempts = recorded_postures(paths, which)
    if auxiliary:
        _, extra = recorded_postures(auxiliary, which)
        attempts.extend(extra)
    if not available:
        raise ValueError(f"no verified {which}-hand reach is available")
    tried = []
    for (_, k), partitions in available_partitions(available):
        choices = []
        for partition in partitions:
            source = [available[key] for key in partition]
            result, evidence = JointCover(model, source, opposite=opposite).solve(
                iterations=iterations, retreat_neutral=retreat_neutral, neutral_witness=neutral_witness,
                neutral_rest_seed=neutral_rest_seed, fixed_targets=fixed_targets,
                direct_start=require_optimized,
                log=lambda message: print(f"Interim K={k} {message}", flush=True),
            )
            tried.append(dict(target_count=k, input_results=[r["record"] for r in source], evidence=evidence))
            save(directory / "interim-partitions.json", tried)
            if result is not None and (not require_optimized or evidence.get("converged", False)):
                postures, matrix = result
                choices.append((postures, matrix, evidence))
        if not choices:
            if allow_partial:
                continue
            break
        postures, matrix, evidence = min(
            choices, key=lambda row: (row[2].get("target_switch_optimum_s", row[2]["target_switch_sum_s"]),
                                      -measured_margin(row[0]))
        )
        uncovered = uncovered_states(profile, postures, attempts, which)
        side = dict(
            neutral=postures[0].id, postures=[export_posture(model, p, matrix, opposite=opposite) for p in postures],
            switch_s=matrix["switch_s"], paths=matrix["paths"],
            uncovered=uncovered,
            solver=dict(**optimization_summary(postures, matrix, evidence, uncovered),
                        pending_groups=pending_evidence(profile, attempts, which),
                        partition_log=str(directory / "interim-partitions.json"), cross_hand="pending"),
        )
        revision = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
        return dict(
            schema=FREE_POSTURES_SCHEMA, scene=legacy["scene"], gamepad_root_pose=legacy["gamepad_root_pose"],
            motion=MOTION, sides={which: side, peer: other},
            source=dict(solver="scripts/tasks/xbox_gamepad_v3_4/free_postures/solve.py", commit=revision,
                        args=dict(interim_side=which, iterations=iterations, allow_partial=allow_partial,
                                  carried_side_source=None if previous is None else previous["source"]["commit"],
                                  neutral_witness=neutral_witness,
                                  neutral_rest_seed=neutral_rest_seed,
                                  require_optimized=require_optimized,
                                  fixed_targets=fixed_targets,
                                  retreat_neutral=retreat_neutral,
                                  group_results=[str(path) for path in paths],
                                  auxiliary_evidence=[str(path) for path in auxiliary])),
        )
    raise ValueError("the available reach witnesses lack a fully verified neutral and transition set")
