#!/usr/bin/env python3
"""Build the station model and solve the free-assignment posture library."""

import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from dexstation.backends.gamepad_signals import asset_declarations
from dexstation.backends.sapien_physics import CollectionSapienBackend
from dexstation.contracts.versions import FREE_POSTURES_SCHEMA
from dexstation.control.joint_motion import load_profile
from dexstation.model.spec import pose_to_matrix
from dexstation.profiles.compose import compose, load_task, load_workbench
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel, HandModel, load_asset

from controls import ControlAsset
from verify_geometry import SceneGeometry, TriangleQueries, minimum_clearance


SIDES = ("left", "right")
PROFILE = ROOT / "src/dexstation/task_plugins/xbox_gamepad_v3_4/data/benchmark/profiles/qte-v3.json"


def save(path, record):
    path = Path(path)
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps(record, indent=2, allow_nan=False) + "\n")
    temp.replace(path)


def setup(output, resources):
    scene = compose(load_workbench("ar5_08_g20_bench_bimanual"), load_task("xbox_gamepad_v3_4"), "sapien", seed=0)
    legacy = load_asset("play_poses.json")
    spec = scene.spec
    if spec.name != legacy["scene"] or list(spec.gamepad.root_pose) != legacy["gamepad_root_pose"]:
        raise ValueError("G0: legacy scene identity or gamepad root pose differs")
    output.mkdir(parents=True, exist_ok=True)
    profile = json.loads(PROFILE.read_text())
    native = CollectionSapienBackend(scene, work_dir=output / "native", render=False,
                                    resource_root=resources, motion_profile=load_profile("station"))
    signals = asset_declarations(native.gamepad)
    assets = Path(resources) / "robotwin/full_controls"
    controls = ControlAsset(assets, signals, profile)
    arm = {side: ArmModel(spec, side) for side in SIDES}
    hand = {side: HandModel(spec, side) for side in SIDES}
    moving = {button.link for button in controls.buttons.values()} | controls.sticks
    geometry = SceneGeometry(spec, assets, TriangleQueries(output), arm, hand, moving, native.links)
    return native, legacy, profile, controls, geometry


def legacy_rest(output, resources):
    native, legacy, _, controls, geometry = setup(output, resources)
    records = []
    for side in SIDES:
        arm = geometry.arms[side]
        for mode in legacy["sides"][side]["modes"]:
            q = np.asarray(mode["arm_q"])
            target = pose_to_matrix(geometry.spec.gamepad.root_pose) @ mode["hand_in_gamepad"]
            ik = arm.solve(target, q)
            if (ik.error_m > 0.001 or ik.angle_deg > 0.5
                    or np.degrees(np.max(np.abs(ik.q - q))) > 0.5):
                raise ValueError(f"G2: {side} {mode['name']} did not recover its legacy wrist pose")
            fingers = mode["approach"]["away_fingers"]
            hand = geometry.hand(side, fingers, arm.hand_pose(ik.q))
            outer = geometry.arm(side, ik.q)
            solids = hand + outer
            comparisons = {
                "section5": minimum_clearance(solids, geometry.shell + geometry.environment),
                "shell_only": minimum_clearance(hand, geometry.shell),
                "all_pad_links": minimum_clearance(hand, tuple(
                    mesh for meshes in geometry.rest_controls.values() for mesh in meshes
                )),
                "environment_only": minimum_clearance(solids, geometry.environment),
            }
            record = dict(
                side=side, mode=mode["name"], g2_error_mm=ik.error_m * 1000,
                g2_rotation_deg=ik.angle_deg, g2_joint_change_deg=float(np.degrees(abs(ik.q - q)).max()),
                exact={k: asdict(v) for k, v in comparisons.items()},
                dense_rest_clearance_mm=mode["checks"]["dense_rest_clearance_mm"],
            )
            print(json.dumps(record), flush=True)
            records.append(record)
    assert native._ticks == 0
    report = dict(scene=geometry.spec.name, root_pose=list(geometry.spec.gamepad.root_pose),
                  legacy=records, asset_geometry_changes=controls.changes(),
                  environment=[mesh.name for mesh in geometry.environment])
    save(output / "legacy-rest.json", report)


def reach_setup(args):
    from reach_solver import ReachModel

    native, legacy, profile, controls, geometry = setup(args.out, args.resources)
    hand = native.motion_drives[args.side]["hand"]["stiffness"]
    gains = set(k for k in hand if k > 0)
    if len(gains) != 1:
        raise ValueError("the station hand must supply uniform positive independent drive gains")
    friction = next(row["static_friction"]["value"] for row in native.material_record["pairs"]
                    if set(row["materials"]) == {"fingertip", "controller"})
    return legacy, profile, ReachModel(geometry, controls, profile, args.side, gains.pop(), friction)


def run_group(args):
    from model import State
    from posture_optimizer import PostureProblem, family_states, initializers, pack_reach, unpack_reach
    from reach_solver import Option, Reach

    legacy, profile, model = reach_setup(args)
    families = family_states(profile, args.side, args.split)
    group = tuple(args.group)
    states = tuple(s for family in group for s in families[family])
    singletons = ()
    if args.group_results:
        candidates = [r for r in read_results(args.group_results, args.side) if len(r["group"]) == 1]
        singletons = [max((r for r in candidates if r["group"] == [family]), default=None,
                          key=lambda row: (row["minimum_verified_margin_mm"] is not None,
                                           row["minimum_verified_margin_mm"] or 0)) for family in group]
        if any(row is None for row in singletons):
            singletons = ()
    seeds = list(initializers(legacy, model.arm, args.side, group, families,
                              singleton_results=singletons, rng_seed=args.seed,
                              random_count=args.random_initializers))
    reference = None
    saved_iterate = None
    if args.near_r1 is not None:
        if args.side != "right" or group != ("rt",):
            raise ValueError("the Ruling 11 distance stage takes the right RT group")
        library = json.loads(args.near_r1.read_text())
        posture = next(p for p in library["sides"]["right"]["postures"] if p["id"] == "R1")
        reference = np.asarray(posture["arm_q"], float)
        seeds = [(name, q, r) for name, q, r in seeds if name == "M4:rt_closure"]
        seeds.insert(0, ("R1", reference, posture["approach"]["away_fingers"]))
        if args.near_iterate is not None:
            saved_iterate = json.loads(args.near_iterate.read_text())
            seeds.append(("saved RT iterate", np.asarray(saved_iterate["arm_q"]), saved_iterate["fingers"]))
    elif args.near_iterate is not None:
        raise ValueError("a saved RT iterate requires the R1 reference library")
    possible = [name for name, _, _ in seeds]
    if args.initializer not in possible:
        raise ValueError(f"initializer {args.initializer!r} is not in {possible}")
    name, q, r = next(seed for seed in seeds if seed[0] == args.initializer)
    warm = {}
    if name == "saved RT iterate":
        warm = {entry.state: entry for entry in map(unpack_reach, saved_iterate["reaches"])}
    if name == "M4:four_3" and args.anchor_witness:
        known = json.loads(args.anchor_witness.read_text())
        if known["common_posture_certified"] and np.array_equal(q, known["states"][0]["arm_q"]):
            r = known["states"][0]["rest"]
            for row in known["states"]:
                entry = row["witness"]["entry"]
                state = State(entry["control"], entry["state"])
                if state in states:
                    warm[state] = Reach(state, Option(**row["witness"]["option"]), np.asarray(entry["finger_q"]),
                                        np.asarray(entry["contact_point"]), np.asarray(entry["contact_normal"]),
                                        entry["ik_error_mm"] / 1000, 0.0, float("inf"),
                                        np.asarray(row["control_contact_m"]), entry["force_note"]["s_block"])
    problem = PostureProblem(model, states, warm=warm)
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    source_dir = str(Path(__file__).resolve().parent.relative_to(ROOT))
    solver_tree = subprocess.check_output(["git", "rev-parse", f"{commit}:{source_dir}"],
                                          cwd=ROOT, text=True).strip()
    identity = dict(side=args.side, group=list(group), initializer=name, commit=commit, solver_tree=solver_tree,
                    split=list(args.split), seed=args.seed, random_initializers=args.random_initializers,
                    iterations=args.iterations, rounds=args.rounds, option_evaluations=args.option_evaluations,
                    anchor_witness=None if args.anchor_witness is None else str(args.anchor_witness),
                    near_iterate=None if args.near_iterate is None else str(args.near_iterate),
                    near_reference=None if reference is None else reference.tolist())
    checkpoint = args.out / "checkpoint.json"
    restart = None
    if checkpoint.exists():
        old = json.loads(checkpoint.read_text())
        old_identity = old["identity"]
        if {k: v for k, v in old_identity.items() if k != "commit"} != {
            k: v for k, v in identity.items() if k != "commit"
        }:
            raise ValueError("checkpoint arguments or solver source differ from this invocation")
        identity["commit"] = old_identity["commit"]
        restart = old["progress"]
    with (args.out / "solver.jsonl").open("a") as stream:
        def log(event):
            stream.write(json.dumps(event, allow_nan=False) + "\n")
            stream.flush()

        log(dict(event="initializer", name=name, group=group, side=args.side, arm_q=q.tolist()))
        result = problem.run(q, r, log=log, iterations=args.iterations, rounds=args.rounds,
                             option_evaluations=args.option_evaluations, restart=restart,
                             checkpoint=lambda progress: save(checkpoint, dict(identity=identity, progress=progress)),
                             arm_reference=reference)
        if reference is not None:
            result["distance_from_r1"] = dict(start_tau_rad=float(np.max(np.abs(q - reference))),
                                              final_tau_rad=float(np.max(np.abs(result["arm_q"] - reference))))
        if name == "M4:four_3" and set(warm) == set(states):
            certificates = []
            for state in states:
                entry, checks = model.certify(q, r, warm[state])
                certificates.append(dict(control=state.control, state=state.label, entry=entry, checks=checks))
            if all(row["entry"] is not None for row in certificates):
                margin = min(min(row["entry"]["clearance_mm"], row["entry"]["false_press_margin_mm"])
                             for row in certificates)
                if not result["certified"] or margin > result["minimum_verified_margin_mm"]:
                    result.update(arm_q=q.tolist(), fingers=r, certified=True, certificates=certificates,
                                  minimum_verified_margin_mm=margin,
                                  reaches=[pack_reach(warm[state]) for state in states], retained_anchor=True)
        log(dict(event="final", initializer=name, side=args.side, group=group,
                 certified=result["certified"], converged=result["converged"],
                 minimum_verified_margin_mm=result["minimum_verified_margin_mm"]))
    save(args.out / "group.json", dict(**identity, **result))


def read_results(directory, side):
    results = []
    for path in sorted(directory.rglob("group.json")):
        entry = json.loads(path.read_text())
        if entry["side"] == side:
            entry["log"] = str(path.parent / "solver.jsonl")
            results.append(entry)
    return results


def verify_checkpoint(args):
    from posture_optimizer import unpack_reach

    saved = json.loads(args.verify_checkpoint.read_text())
    opt = saved["identity"]
    progress = saved["progress"]
    args.side = opt["side"]
    _, _, model = reach_setup(args)
    q = np.asarray(progress["arm_q"])
    fingers = {f: np.asarray(v) for f, v in progress["rest"].items()}
    reaches = [unpack_reach(entry) for entry in progress["reaches"]]
    if not reaches:
        raise ValueError("checkpoint has no completed continuous iterate to verify")
    evidence = []
    for reach in reaches:
        entry, checks = model.certify(q, fingers, reach)
        row = dict(control=reach.state.control, state=reach.state.label, entry=entry, checks=checks)
        print(json.dumps(row, allow_nan=False), flush=True)
        evidence.append(row)
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    save(args.out / "checkpoint-verification.json", dict(
        optimization=opt, checkpoint=str(args.verify_checkpoint), certified=all(r["entry"] is not None for r in evidence),
        verified_by=commit, arm_q=q.tolist(), fingers=progress["rest"], certificates=evidence,
        completed_rounds=progress["round"], search_attempts=progress["attempts"],
    ))


def run_anchor(args):
    from four3_anchor import run_four3

    args.side = "right"
    _, _, model = reach_setup(args)
    file = args.out / "four3-anchor.json"
    previous = []
    if file.exists():
        saved = json.loads(file.read_text())
        if saved["rest_mode"] != args.anchor_rest or saved["cap_mode"] != args.anchor_cap:
            raise ValueError("the saved four_3 anchor used different witness settings")
        previous = saved["states"]
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()

    def save_anchor(rows):
        group = args.anchor_rest == "common" and len(rows) == 4 and all(row["certified"] for row in rows)
        save(file, dict(commit=commit, rest_mode=args.anchor_rest, cap_mode=args.anchor_cap,
                        common_posture_certified=group, states=rows))
        last = rows[-1]
        evidence = {k: last[k] for k in ("control", "s_block", "s_switch", "command_depth_mm",
                                        "loaded_clearance_mm", "certified", "cause")}
        print(json.dumps(evidence, allow_nan=False), flush=True)

    run_four3(model, rest_mode=args.anchor_rest, cap_mode=args.anchor_cap, record=save_anchor, previous=previous)


def run_partition(args):
    from cover_solver import JointCover, certify_additional, export_posture, optimization_summary, partition_evidence
    from posture_optimizer import family_states

    _, profile, model = reach_setup(args)
    families = family_states(profile, args.side, args.split)
    result = read_results(args.group_results, args.side)
    evidence, best = partition_evidence(families, result)
    save(args.out / "partition-evidence.json", evidence)
    if args.target_count is None:
        options = next((row["feasible_partitions"] for row in evidence.values() if row["feasible_partitions"]), [])
    else:
        options = evidence.get(str(args.target_count), {}).get("feasible_partitions", [])
    if not options:
        raise ValueError("no partition has complete exact certificates; see partition-evidence.json")
    plan = options[args.partition]
    solver = JointCover(model, [best[frozenset(group)] for group in plan])
    joint, report = solver.solve(iterations=args.iterations)
    save(args.out / "switch-optimization.json", dict(partition=plan, evidence=report))
    if joint is None:
        return
    postures, paths = joint
    states = [state for family in families.values() for state in family]
    alternatives = certify_additional(model, postures[1:], states)
    save(args.out / "alternate-services.json", alternatives)
    side = dict(neutral=postures[0].id, postures=[export_posture(model, p, paths) for p in postures],
                switch_s=paths["switch_s"], paths=paths["paths"], uncovered=[],
                solver=dict(**optimization_summary(postures, paths, report),
                            evidence_file=str(args.out / "partition-evidence.json"),
                            switch_file=str(args.out / "switch-optimization.json")))
    save(args.out / "side-candidate.json", side)


def select_partition(args):
    attempts = {}
    required = None
    for path in sorted(args.partition_results.rglob("switch-optimization.json")):
        evidence = json.loads(path.with_name("partition-evidence.json").read_text())
        if args.target_count is None:
            feasible = next(row["feasible_partitions"] for row in evidence.values() if row["feasible_partitions"])
        else:
            feasible = evidence[str(args.target_count)]["feasible_partitions"]
        plans = {tuple(tuple(group) for group in plan) for plan in feasible}
        if required is None:
            required = plans
        elif required != plans:
            raise ValueError("partition attempts were produced from different family evidence")
        result = json.loads(path.read_text())
        plan = tuple(tuple(group) for group in result["partition"])
        if plan not in plans:
            continue
        posture_file = path.with_name("side-candidate.json")
        baseline = result["evidence"].get("target_switch_optimum_s")
        candidate = dict(partition=plan, evidence=str(path), initial_target_switch_sum_s=baseline,
                         candidate=str(posture_file) if posture_file.exists() else None)
        if plan not in attempts or candidate["candidate"] and (
                not attempts[plan]["candidate"] or baseline < attempts[plan]["initial_target_switch_sum_s"]):
            attempts[plan] = candidate
    if not required or required - attempts.keys():
        raise ValueError("every feasible minimum-cardinality partition needs a switch-sum attempt")
    ready = [row for row in attempts.values() if row["candidate"]]
    if not ready:
        raise ValueError("no tested partition has both verified target switches and a verified neutral")
    selected = min(ready, key=lambda row: row["initial_target_switch_sum_s"])
    side = json.loads(Path(selected["candidate"]).read_text())
    if side["neutral"][0].lower() != args.side[0]:
        raise ValueError("partition selection side does not match its candidate")
    args.out.mkdir(parents=True, exist_ok=True)
    report = args.out / "partition-selection.json"
    save(report, dict(chosen=selected, attempts=list(attempts.values())))
    side["solver"]["partition_selection"] = str(report)
    save(args.out / "side-candidate.json", side)


def run_cross(args):
    from cover_solver import JointCover, certify_additional, export_posture, optimization_summary, target_switch_sum
    from model import State, control_states
    from posture_optimizer import PostureProblem, family_states, partitions

    _, profile, model = reach_setup(args)
    side = json.loads(args.candidate.read_text())
    other = json.loads(args.opposite.read_text())
    peer = "left" if args.side == "right" else "right"
    known = family_states(profile, peer)
    peer_controls = {state.control for family in known.values() for state in family}
    if args.cross_control not in peer_controls:
        raise ValueError("cross control must belong to the other half of the pad")
    crossing = control_states(args.cross_control, profile)
    opposite = [model.geometry.hand(peer, p["approach"]["away_fingers"],
                                   model.geometry.arms[peer].hand_pose(p["arm_q"])) for p in other["postures"]]
    baseline = {p["id"]: p for p in side["postures"] if p["id"] != side["neutral"]}
    baseline_count = len(baseline)
    baseline_sum = target_switch_sum(side)
    families = family_states(profile, args.side, args.split)
    trace = []
    best = None
    best_cost = baseline_count, baseline_sum
    with (args.out / "cross-hand.jsonl").open("a") as stream:
        def log(event):
            stream.write(json.dumps(event, allow_nan=False) + "\n")
            stream.flush()

        for count in range(1, baseline_count + 1):
            for plan in partitions(baseline, count):
                for selected in range(count):
                    blocks = []
                    for i, cluster in enumerate(plan):
                        members = [baseline[key] for key in cluster]
                        group = list(dict.fromkeys(g for p in members for g in p["checks"]["initial_group"]))
                        states = list(dict.fromkeys(State(e["control"], e["state"])
                                                    for p in members for e in p["reach"]))
                        if i == selected:
                            states = list(dict.fromkeys([*states, *crossing]))
                        crossed = [s for s in states if s.control in peer_controls]
                        problem = PostureProblem(model, states, cross_states=crossed, opposite=opposite)
                        q = np.mean([p["arm_q"] for p in members], axis=0)
                        rest = {f: np.mean([p["approach"]["away_fingers"][f] for p in members], axis=0)
                                for f in problem.fingers}
                        initializer = f"cross {args.cross_control} from {' and '.join(cluster)}"
                        log(dict(event="cross_initializer", plan=plan, selected=selected, cluster=cluster,
                                 initial_arm_q=q.tolist()))
                        solved = problem.run(q, rest, log=log, iterations=args.iterations, rounds=args.rounds,
                                             option_evaluations=args.option_evaluations)
                        blocks.append(dict(group=group, initializer=initializer, **solved))
                        if not solved["certified"]:
                            break
                    case = dict(plan=plan, selected=plan[selected])
                    if not all(block["certified"] for block in blocks):
                        trace.append(dict(case, feasible=False, blocks=blocks))
                        continue
                    crossed = {
                        State(row["state"]["control"], row["state"]["label"])
                        for block in blocks for row in block["reaches"]
                        if row["state"]["control"] in peer_controls
                    }
                    reassign, evidence = JointCover(model, blocks, cross_states=crossed, opposite=opposite).solve(
                        iterations=args.iterations
                    )
                    if reassign is None:
                        trace.append(dict(case, feasible=False, reason=evidence))
                        continue
                    postures, paths = reassign
                    duration = target_switch_sum(paths)
                    trace.append(dict(case, feasible=True, count=count, target_switch_sum_s=duration,
                                      report=evidence))
                    if (count, duration) < best_cost:
                        alternatives = certify_additional(model, postures[1:], [s for v in families.values() for s in v])
                        save(args.out / "cross-alternate-services.json", alternatives)
                        covered = {(e["control"], e["state"]) for p in postures for e in p.reach}
                        uncovered = [r for r in side["uncovered"] if (r["control"], r["state"]) not in covered]
                        evidence_summary = optimization_summary(postures, paths, evidence, uncovered)
                        solver = dict(side["solver"], **evidence_summary)
                        if not uncovered:
                            solver.pop("coverage", None)
                        best = dict(neutral=postures[0].id, postures=[export_posture(model, p, paths) for p in postures],
                                    switch_s=paths["switch_s"], paths=paths["paths"], uncovered=uncovered,
                                    solver=solver)
                        best_cost = count, duration
            if best is not None:
                break
    save(args.out / "cross-result.json", dict(control=args.cross_control, baseline_count=baseline_count,
                                             baseline_target_switch_sum_s=baseline_sum,
                                             trace=trace, improved_side=best))


def assemble(args):
    from cover_solver import target_switch_sum
    from model import FAMILIES, MOTION

    profile = json.loads(PROFILE.read_text())
    legacy = load_asset("play_poses.json")
    baseline = json.loads(args.candidate.read_text())
    if baseline["neutral"] is None or not baseline["postures"]:
        raise ValueError("assembly requires a complete certified side candidate")
    peer = "left" if args.side == "right" else "right"
    required = {c for group in FAMILIES[peer].values() for c in group}
    required &= set(profile["qte_controls"]["value"])
    audit = {}
    for path in sorted(args.cross_results.rglob("cross-result.json")):
        row = json.loads(path.read_text())
        if (row["baseline_count"] == len(baseline["postures"]) - 1
                and row["baseline_target_switch_sum_s"] == target_switch_sum(baseline)):
            audit[row["control"]] = (path, row)
    if required - audit.keys():
        raise ValueError(f"missing required cross-hand solves: {sorted(required - audit.keys())}")
    alternatives = [r["improved_side"] for _, r in audit.values() if r["improved_side"] is not None]
    selected = min([baseline, *alternatives], key=lambda side: (len(side["postures"]), target_switch_sum(side)))
    selected["solver"]["cross_hand"] = {c: str(audit[c][0]) for c in sorted(required)}
    pending = dict(status="pending", neutral=None, postures=[], switch_s={}, paths={})
    other = pending
    previous = None
    if args.prior_library is not None:
        previous = json.loads(args.prior_library.read_text())
        if (previous["schema"] != FREE_POSTURES_SCHEMA or previous["motion"] != MOTION
                or any(previous[k] != legacy[k] for k in ("scene", "gamepad_root_pose"))):
            raise ValueError("the prior library uses a different schema, scene, or motion")
        other = previous["sides"][peer]
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    args.out.mkdir(parents=True, exist_ok=True)
    save(args.out / "free_postures.json", dict(
        schema=FREE_POSTURES_SCHEMA, scene=legacy["scene"], gamepad_root_pose=legacy["gamepad_root_pose"],
        motion=MOTION, sides={args.side: selected, peer: other},
        source=dict(solver="scripts/tasks/xbox_gamepad_v3_4/free_postures/solve.py", commit=commit,
                    args=dict(side=args.side, candidate=str(args.candidate), cross_results=str(args.cross_results),
                              carried_side_source=None if previous is None else previous["source"]["commit"])),
    ))


def combine_covers(args):
    from model import FAMILIES

    sources = [json.loads(path.read_text()) for path in args.combine_covers]
    for key in ("schema", "scene", "gamepad_root_pose", "motion"):
        if sources[0][key] != sources[1][key]:
            raise ValueError(f"the two verified covers disagree on {key}")
    sides = {side: library["sides"][side] for side, library in zip(SIDES, sources, strict=True)}
    for side, record in sides.items():
        if record.get("status") == "pending":
            raise ValueError(f"{side} cover is pending")
        own = {c for family in FAMILIES[side].values() for c in family} | {side[0] + "3"}
        if any(entry["control"] not in own for p in record["postures"] for entry in p["reach"]):
            raise ValueError(f"{side} cross-hand contact depends on the opposite posture set")
    document = dict(sources[0], sides=sides)
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    document["source"] = dict(
        solver="scripts/tasks/xbox_gamepad_v3_4/free_postures/solve.py", commit=commit,
        args=dict(combined_sources={
            side: dict(file=str(path), commit=library["source"]["commit"])
            for side, path, library in zip(SIDES, args.combine_covers, sources, strict=True)
        }),
    )
    args.out.mkdir(parents=True, exist_ok=True)
    save(args.out / "free_postures.json", document)


def extend_single_target(args):
    """Certify extra services without moving an already optimized one-target cover."""
    from model import FAMILIES, MOTION
    from posture_optimizer import unpack_reach

    document = json.loads(args.prior_library.read_text())
    candidate = json.loads(args.extend_reach.read_text())
    args.side = candidate["side"]
    legacy, _, model = reach_setup(args)
    if (document["schema"] != FREE_POSTURES_SCHEMA or document["motion"] != MOTION
            or any(document[key] != legacy[key] for key in ("scene", "gamepad_root_pose"))):
        raise ValueError("the certified library has a different schema, scene, or motion")
    side = document["sides"][args.side]
    if side["solver"]["status"] != "optimized" or side["solver"]["target_count"] != 1:
        raise ValueError("extending services requires an optimized single-target cover")
    posture = next(p for p in side["postures"] if p["id"] != side["neutral"])
    fingers = posture["approach"]["away_fingers"]
    if posture["arm_q"] != candidate["arm_q"] or fingers != candidate["fingers"]:
        raise ValueError("the new services were solved at a different arm or away configuration")
    own = {control for family in FAMILIES[args.side].values() for control in family}
    uncovered = {(row["control"], row["state"]) for row in side["uncovered"]}
    angle = np.asarray(posture["arm_q"])
    rest = {name: np.asarray(q) for name, q in fingers.items()}
    added = set()
    for raw in candidate["reaches"]:
        reach = unpack_reach(raw)
        key = reach.state.control, reach.state.label
        if reach.state.control not in own or key not in uncovered or key in added:
            continue
        entry, evidence = model.certify(angle, rest, reach)
        if entry is not None:
            posture["reach"].append(entry)
            posture["checks"].setdefault("alternative_entries", []).append(evidence)
            added.add(key)
    if not added:
        raise ValueError("no new service passed exact verification")
    side["uncovered"] = [row for row in side["uncovered"] if (row["control"], row["state"]) not in added]
    if not side["uncovered"]:
        side["solver"].pop("coverage", None)
    old_source = document["source"]["commit"]
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    document["source"] = dict(
        solver="scripts/tasks/xbox_gamepad_v3_4/free_postures/solve.py", commit=commit,
        args=dict(previous_library=str(args.prior_library), previous_commit=old_source,
                  certified_group=str(args.extend_reach), added_states=sorted(added)),
    )
    save(args.out / "free_postures.json", document)


def recertify_rest(args):
    """Rebuild exact certificates at the existing single-target wrist commands."""
    from cover_solver import export_posture
    from model import MOTION
    from posture_optimizer import unpack_reach
    from transitions import Posture, TransitionModel

    document = json.loads(args.recertify_rest.read_text())
    groups = [json.loads(path.read_text()) for path in args.interim_result]
    for which in SIDES:
        args.side = which
        legacy, _, model = reach_setup(args)
        if (document["schema"] != FREE_POSTURES_SCHEMA or document["motion"] != MOTION
                or any(document[key] != legacy[key] for key in ("scene", "gamepad_root_pose"))):
            raise ValueError("rest recertification requires the recorded scene, schema, and motion")
        current = document["sides"][which]
        neutral, = [p for p in current["postures"] if p["id"] == current["neutral"]]
        target, = [p for p in current["postures"] if p["id"] != current["neutral"]]
        if neutral["arm_q"] != target["arm_q"]:
            raise ValueError(f"{which} neutral and target must retain their shared wrist")
        matching = [g for g in groups if g["side"] == which and g["arm_q"] == target["arm_q"]]
        if not matching or any(g["fingers"] != matching[0]["fingers"] for g in matching):
            raise ValueError(f"{which} requires reach records with one common away configuration")
        rest = {f: np.asarray(v) for f, v in matching[0]["fingers"].items()}
        q = np.asarray(target["arm_q"])
        available = {}
        for group in matching:
            for raw in group["reaches"]:
                reach = unpack_reach(raw)
                available[reach.state.control, reach.state.label] = reach
        entries, proofs = [], []
        for previous in target["reach"]:
            key = previous["control"], previous["state"]
            entry, proof = model.certify(q, rest, available[key])
            if entry is None:
                raise ValueError(f"{which} {key} failed repeat certification: {proof}")
            entries.append(entry)
            proofs.append(proof)
        moving_checks = dict(target["checks"], entries=proofs, alternative_entries=[])
        moving = Posture(target["id"], q, rest, entries, moving_checks)
        parked = Posture(neutral["id"], q, {f: np.asarray(v) for f, v in neutral["approach"]["away_fingers"].items()},
                         [], dict(neutral["checks"]))
        transition = TransitionModel(model)
        target_paths, failure = transition.target_matrix([moving])
        if target_paths is None:
            raise ValueError(f"{which} target approach failed repeat certification: {failure}")
        print(which, "target approach verified", flush=True)
        matrix, failure = transition.matrix([parked, moving], target_paths)
        if matrix is None:
            raise ValueError(f"{which} arm paths failed repeat certification: {failure}")
        if matrix["switch_s"][parked.id][moving.id] != MOTION["settle_s"]:
            raise ValueError(f"{which} no longer attains its neutral lower bound")
        current["postures"] = [export_posture(model, p, matrix) for p in (parked, moving)]
        current["paths"] = matrix["paths"]
        current["switch_s"] = matrix["switch_s"]
        current["solver"]["home_finger_phase"] = matrix["reports"]["home"][parked.id]["finger_phase"]
        print(which, "geometric rest and arm paths verified", flush=True)
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    document["source"] = dict(
        solver="scripts/tasks/xbox_gamepad_v3_4/free_postures/solve.py", commit=commit,
        args=dict(previous_library=str(args.recertify_rest),
                  reach_records=[str(path) for path in args.interim_result]),
    )
    save(args.out / "free_postures.json", document)


def recertify_finger_paths(args):
    """Reverify stored reach solutions without moving any posture or arm route."""
    from model import MOTION
    from posture_optimizer import unpack_reach
    from reach_solver import REST_BODY_MARGIN_M

    document = json.loads(args.recertify_finger_paths.read_text())
    groups = [json.loads(path.read_text()) for path in args.interim_result]
    for which, side in document["sides"].items():
        if side.get("status") == "pending":
            continue
        args.side = which
        legacy, _, model = reach_setup(args)
        if (document["schema"] != FREE_POSTURES_SCHEMA or document["motion"] != MOTION
                or any(document[key] != legacy[key] for key in ("scene", "gamepad_root_pose"))):
            raise ValueError("finger-path recertification requires the recorded scene, schema, and motion")
        peer = "left" if which == "right" else "right"
        opposite = [
            model.geometry.hand(peer, p["approach"]["away_fingers"],
                                model.geometry.arms[peer].hand_pose(p["arm_q"]))
            for p in document["sides"][peer]["postures"]
        ]
        for posture in side["postures"]:
            q = np.asarray(posture["arm_q"])
            fingers = posture["approach"]["away_fingers"]
            rest = {f: np.asarray(v) for f, v in fingers.items()}
            clearance = model.rest_body_clearance(q, rest, opposite)
            posture["checks"]["rest_body_separation_mm"] = 1000 * clearance.distance
            if clearance.distance < REST_BODY_MARGIN_M:
                print(which, posture["id"], "rest body separation failed", clearance.distance, flush=True)
            if not posture["reach"]:
                continue
            available = {}
            for group in groups:
                if group["side"] == which and group["arm_q"] == posture["arm_q"] and group["fingers"] == fingers:
                    for raw in group["reaches"]:
                        reach = unpack_reach(raw)
                        available[reach.state.control, reach.state.label] = reach
            entries, proofs = [], {}
            for previous in posture["reach"]:
                key = previous["control"], previous["state"]
                reach = available.get(key)
                entry, proof = (model.certify(q, rest, reach, opposite=opposite) if reach is not None else
                                (None, dict(reason="missing saved reach record")))
                if entry is None:
                    side["uncovered"].append(dict(control=key[0], state=key[1],
                                                  reason="Finger-path recertification failed for " +
                                                  posture["id"] + ": " + proof["reason"]))
                    print(which, posture["id"], *key, proof["reason"], flush=True)
                    continue
                entries.append(entry)
                proofs[key] = proof
                print(which, posture["id"], *key, "path certified", flush=True)
            posture["reach"] = entries
            checks = posture["checks"]
            for field in ("entries", "alternative_entries"):
                if field in checks:
                    keys = [(p["control"], p["state"]) for p in checks[field]]
                    checks[field] = [proofs[key] for key in keys if key in proofs]
        covered = {(e["control"], e["state"]) for p in side["postures"] for e in p["reach"]}
        side["uncovered"] = list({
            (row["control"], row["state"]): row for row in side["uncovered"]
            if (row["control"], row["state"]) not in covered
        }.values())
        if side["uncovered"]:
            side["solver"]["coverage"] = "partial"
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    document["source"] = dict(
        solver="scripts/tasks/xbox_gamepad_v3_4/free_postures/solve.py", commit=commit,
        args=dict(previous_library=str(args.recertify_finger_paths),
                  reach_records=[str(path) for path in args.interim_result]),
    )
    save(args.out / "free_postures.json", document)


def recertify_handoffs(args):
    """Rebuild arm paths and restore the neutral fingers at the shared wrist."""
    from cover_solver import export_posture
    from transitions import Posture, TransitionModel

    document = json.loads(args.recertify_handoffs.read_text())
    selected_side = args.side
    seed = None if args.neutral_rest_seed is None else json.loads(args.neutral_rest_seed.read_text())["rest"]
    for which, peer in (("right", "left"), ("left", "right")):
        if selected_side is not None and which != selected_side:
            continue
        args.side = which
        legacy, _, model = reach_setup(args)
        if any(document[key] != legacy[key] for key in ("scene", "gamepad_root_pose")):
            raise ValueError("handoff recertification requires the recorded scene")
        side = document["sides"][which]
        old = {p["id"]: p for p in side["postures"]}
        neutral = old[side["neutral"]]
        targets = [
            Posture(p["id"], np.asarray(p["arm_q"]),
                    {f: np.asarray(q) for f, q in p["approach"]["away_fingers"].items()},
                    p["reach"], dict(p["checks"]))
            for p in old.values() if p["id"] != neutral["id"]
        ]
        opposite = [
            model.geometry.hand(peer, p["approach"]["away_fingers"],
                                model.geometry.arms[peer].hand_pose(p["arm_q"]))
            for p in document["sides"][peer]["postures"]
        ]
        transition = TransitionModel(model, opposite=opposite)
        original = transition.finger_handoff(
            neutral["approach"]["away_fingers"], targets[0].rest,
            (np.asarray(neutral["arm_q"]), targets[0].arm_q),
        )
        print(which, "prior handoff", json.dumps(original), flush=True)
        target_matrix, failure = transition.target_matrix(targets)
        if target_matrix is None:
            raise ValueError(f"{which} target approach or handoff failed: {failure}")
        result, evidence = transition.solve_neutral(targets, target_matrix, iterations=args.iterations,
                                                     rest_seed=targets[0].rest if seed is None else seed)
        if result is None:
            raise ValueError(f"{which} has no verified neutral handoff: {evidence}")
        postures, matrix = result
        exported = [export_posture(model, p, matrix, opposite=opposite) for p in postures]
        parked = exported[0]
        if parked["arm_q"] == neutral["arm_q"] and parked["approach"]["away_fingers"] == neutral["approach"]["away_fingers"]:
            parked["checks"].update({k: v for k, v in neutral["checks"].items()
                                     if k.startswith("rest_signal_") or k == "native_rest"})
        side["postures"] = exported
        side["paths"] = matrix["paths"]
        side["switch_s"] = matrix["switch_s"]
        side["solver"]["neutral"] = evidence
        if not evidence["converged"]:
            side["solver"]["status"] = "witness"
        side["solver"]["home_finger_phase"] = matrix["reports"]["home"][parked["id"]]["finger_phase"]
        print(which, "handoffs certified", evidence["neutral_sum_s"], evidence["gap_s"], flush=True)
    if selected_side is not None:
        for which in SIDES:
            if which != selected_side:
                document["sides"][which] = dict(status="pending", neutral=None, postures=[], switch_s={}, paths={})
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    document["source"] = dict(
        solver="scripts/tasks/xbox_gamepad_v3_4/free_postures/solve.py", commit=commit,
        args=dict(previous_library=str(args.recertify_handoffs), iterations=args.iterations, side=selected_side,
                  neutral_rest_seed=None if args.neutral_rest_seed is None else str(args.neutral_rest_seed)),
    )
    save(args.out / "free_postures.json", document)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--resources", default=os.environ.get("XBOX_GAMEPAD_PHYSICS_RESOURCES"),
                        type=Path, required="XBOX_GAMEPAD_PHYSICS_RESOURCES" not in os.environ)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--legacy-rest", action="store_true")
    mode.add_argument("--group", nargs="+")
    mode.add_argument("--verify-checkpoint", type=Path)
    mode.add_argument("--anchor-four3", action="store_true")
    mode.add_argument("--partition", type=int)
    mode.add_argument("--select-partition", action="store_true")
    mode.add_argument("--cross-control")
    mode.add_argument("--assemble", action="store_true")
    mode.add_argument("--combine-covers", nargs=2, type=Path, metavar=("LEFT", "RIGHT"))
    mode.add_argument("--extend-reach", type=Path, help="verify extra services at an optimized single target")
    mode.add_argument("--recertify-rest", type=Path, help="reverify the shared wrists and replacement away fingers")
    mode.add_argument("--recertify-finger-paths", type=Path, help="export exact paths from saved reach records")
    mode.add_argument("--recertify-handoffs", type=Path, help="restore and certify handoffs at the delivered wrists")
    mode.add_argument("--interim-right", action="store_true")
    mode.add_argument("--interim-left", action="store_true")
    parser.add_argument("--group-results", type=Path)
    parser.add_argument("--partition-results", type=Path)
    parser.add_argument("--target-count", type=int)
    parser.add_argument("--candidate", type=Path)
    parser.add_argument("--anchor-rest", choices=("common", "per-control"), default="common")
    parser.add_argument("--anchor-cap", choices=("m4", "asset"), default="m4")
    parser.add_argument("--anchor-witness", type=Path)
    parser.add_argument("--opposite", type=Path)
    parser.add_argument("--cross-results", type=Path)
    parser.add_argument("--interim-result", type=Path, action="append", default=[])
    parser.add_argument("--interim-evidence", type=Path, action="append", default=[])
    parser.add_argument("--prior-library", type=Path)
    parser.add_argument("--neutral-witness", type=Path)
    parser.add_argument("--neutral-rest-seed", type=Path)
    parser.add_argument("--near-r1", type=Path, help="library holding the fixed R1 reference for the RT distance stage")
    parser.add_argument("--near-iterate", type=Path, help="previous RT solve used as an additional initializer")
    parser.add_argument("--require-optimized", action="store_true")
    parser.add_argument("--fixed-targets", action="store_true", help="optimize the neutral around certified witness targets")
    parser.add_argument("--allow-partial", action="store_true")
    parser.add_argument("--retreat-neutral", action="store_true")
    parser.add_argument("--side", choices=SIDES)
    parser.add_argument("--initializer")
    parser.add_argument("--split", nargs="*", default=())
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--random-initializers", type=int, choices=range(17), default=1)
    parser.add_argument("--iterations", type=int, default=120)
    parser.add_argument("--rounds", type=int, default=8)
    parser.add_argument("--option-evaluations", type=int, default=18)
    args = parser.parse_args()
    if args.legacy_rest:
        legacy_rest(args.out, args.resources)
    elif args.combine_covers:
        combine_covers(args)
    elif args.extend_reach:
        if args.prior_library is None:
            parser.error("--extend-reach requires --prior-library")
        extend_single_target(args)
    elif args.recertify_rest:
        if not args.interim_result:
            parser.error("--recertify-rest requires --interim-result reach records")
        recertify_rest(args)
    elif args.recertify_finger_paths:
        if not args.interim_result:
            parser.error("--recertify-finger-paths requires --interim-result reach records")
        recertify_finger_paths(args)
    elif args.recertify_handoffs:
        recertify_handoffs(args)
    elif args.interim_right or args.interim_left:
        from interim import build_interim

        if not args.interim_result:
            parser.error("interim assembly requires at least one --interim-result group file")
        args.side = "right" if args.interim_right else "left"
        legacy, profile, model = reach_setup(args)
        previous = None if args.prior_library is None else json.loads(args.prior_library.read_text())
        neutral_witness = None if args.neutral_witness is None else json.loads(args.neutral_witness.read_text())
        rest_seed = None if args.neutral_rest_seed is None else json.loads(args.neutral_rest_seed.read_text())["rest"]
        bound = build_interim(model, profile, legacy, args.interim_result, iterations=args.iterations,
                              save=save, directory=args.out, allow_partial=args.allow_partial,
                              auxiliary=args.interim_evidence, retreat_neutral=args.retreat_neutral,
                              previous=previous, neutral_witness=neutral_witness,
                              require_optimized=args.require_optimized, neutral_rest_seed=rest_seed,
                              fixed_targets=args.fixed_targets)
        save(args.out / "free_postures.json", bound)
    elif args.verify_checkpoint:
        verify_checkpoint(args)
    elif args.anchor_four3:
        run_anchor(args)
    elif args.partition is not None:
        if not args.side or not args.group_results:
            parser.error("--partition requires --side and --group-results")
        run_partition(args)
    elif args.select_partition:
        if not args.side or not args.partition_results:
            parser.error("--select-partition requires --side and --partition-results")
        select_partition(args)
    elif args.cross_control is not None:
        if not args.side or not args.candidate or not args.opposite:
            parser.error("--cross-control requires --side, --candidate and --opposite")
        run_cross(args)
    elif args.assemble:
        if not args.side or not args.candidate or not args.cross_results:
            parser.error("--assemble requires --side, --candidate and --cross-results")
        assemble(args)
    else:
        if not args.side or not args.initializer:
            parser.error("--group requires --side and --initializer")
        run_group(args)


if __name__ == "__main__":
    main()
