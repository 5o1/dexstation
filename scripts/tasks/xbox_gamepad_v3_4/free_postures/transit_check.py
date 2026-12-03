"""Prerecord and replay the library's arm transit in native A800 contact."""

import argparse
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from dexstation.control.commands import ArmCommand
from dexstation.control.joint_motion import load_profile
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from dexstation.model.spec import pose_to_matrix
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel, FINGER_JOINTS
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import _arc_length
from handoff_check import HANDOFF_S
from model import relative_gap, switch_model_cost
from native_check import contact_context, motor_command, record_contacts
from rest_signal import make_backend, manifest, pose_record
from solve import PROFILE, reach_setup, save
from station_check import DT, digest, initialize_pose, revision, stamp
from transitions import TransitionModel


ARM_STEP_DEG = 1.0   # Ruling 24 explicitly sets the runtime's arm step.


def freeze(args):
    from transit_model import arm_path_proof, predict, station_readiness

    calibration = json.loads(args.sigma.read_text())
    sigma = calibration["sigma_m"]
    if not math.isfinite(sigma) or sigma < 0:
        raise ValueError("sigma must be finite and nonnegative")
    sigma_sha256 = digest(args.sigma)
    library = json.loads(args.library.read_text())
    control_hz = json.loads(PROFILE.read_text())["population"]["control_hz"]["value"]
    frozen = dict(frozen_utc=stamp(), revision=revision(), library_sha256=digest(args.library),
                  scene=library["scene"], gamepad_root_pose=library["gamepad_root_pose"],
                  motion=library["motion"], command_hz=control_hz, step_deg=ARM_STEP_DEG,
                  fingers_first_s=HANDOFF_S, sigma_sha256=sigma_sha256,
                  readiness_rule=station_readiness(library["motion"]))
    trials = {}
    frozen["trials"] = trials
    frozen["neutral_lower_bounds"] = {}
    selected_side = args.side
    for side, record in library["sides"].items():
        if record.get("status") == "pending" or selected_side is not None and side != selected_side:
            continue
        postures = {p["id"]: pose_record(side, p) for p in record["postures"]}
        args.side = side
        _, _, model = reach_setup(args)
        peer = "left" if side == "right" else "right"
        opposite = [model.geometry.hand(peer, p["approach"]["away_fingers"],
                                        model.geometry.arms[peer].hand_pose(p["arm_q"]))
                    for p in library["sides"][peer]["postures"]]
        transitions = TransitionModel(model, opposite=opposite)
        deadband = load_profile("station")["arm"]["deadband_deg"]
        targets = [SimpleNamespace(arm_q=np.asarray(p["arm_q"])) for p in record["postures"]
                   if p["id"] != record["neutral"]]
        _, bound = transitions.neutral_lower_bound(targets, deadband_deg=deadband)
        frozen["neutral_lower_bounds"][side] = bound
        for origin, routes in record["paths"].items():
            if args.startup_only and origin != "home":
                continue
            for target, path in routes.items():
                held = path.get("held_rest", origin)
                if held != (target if origin == "home" else origin):
                    raise ValueError(f"{side}/{origin}->{target} has an incorrect held rest")
                if origin == "home" and not path.get("fingers_first"):
                    raise ValueError(f"{side}/{origin}->{target} lacks its fingers-first phase")
                name = f"{origin}-{target}"
                trials[name] = dict(
                    side=side, origin=postures.get(origin), target=postures[target],
                    held_rest=held, fingers=postures[held]["rest"], path=path,
                    predicted_foreign_contacts=[],
                )
                held_sets = (postures[held]["rest"], postures[target]["rest"])
                certified, reports = transitions.certify(path["waypoints"], held_sets, diagnostics=False)
                if not certified:
                    raise ValueError(f"{name} failed the transit separation gate: {reports}")
                trials[name]["geometry"] = reports
                model_out = args.out / "executed" / name
                model_out.mkdir(parents=True, exist_ok=False)
                trace = predict(frozen, name, model_out, args.resources, readiness=True)
                trials[name]["switch_model"] = trace["switch_model"]
                with np.load(model_out / "trajectory.npz") as data:
                    proof = arm_path_proof(model, data["joint_names"].tolist(),
                                           data["qpos"][trace["arm_start_tick"]:], sigma, opposite=opposite)
                proof.update(trial=name, sigma_sha256=sigma_sha256,
                             trajectory_sha256=digest(model_out / "trajectory.npz"))
                save(model_out / "proof.json", proof)
                if not proof["certified"]:
                    raise ValueError(f"{name} failed the executed clearance proof: {proof['minimum_after_tube_mm']}")
                trials[name]["executed_geometry"] = proof
    if not trials:
        raise ValueError("no arm paths matched the requested transit scope")
    path = args.out / "predictions.json"
    with path.open("x") as stream:
        stream.write(json.dumps(frozen, indent=2, allow_nan=False) + "\n")
    checksum = digest(path)
    (args.out / "predictions.sha256").write_text(checksum + "\n")
    print(frozen["frozen_utc"], checksum, len(trials), flush=True)


def reference_point(waypoints, arc, progress, step):
    """Use the quantized arc from free_autopilot/motion.py at a frozen poll."""
    length = arc[-1]
    remaining = (length - min(progress, length)) / step
    position = max(0.0, length - math.ceil(remaining - 1e-9) * step)
    index = min(int(np.searchsorted(arc, position, side="right")) - 1, len(arc) - 2)
    span = arc[index + 1] - arc[index]
    if span == 0:
        return waypoints[index + 1]
    fraction = (position - arc[index]) / span
    return waypoints[index] + fraction * (waypoints[index + 1] - waypoints[index])


def prepare_motion(backend, frozen, name, *, max_settle_s=None):
    """Initialize a transit and construct its complete runtime command stream."""
    trial = frozen["trials"][name]
    side = trial["side"]
    arm = ArmModel(backend.spec, side)

    def solve_endpoint(posture):
        pose = pose_to_matrix(backend.spec.gamepad.root_pose) @ np.asarray(posture["hand_in_gamepad"])
        result = arm.solve(pose, posture["arm_q"])
        if result.error_m > 0.001 or result.angle_deg > 0.5:
            raise ValueError("transit endpoint does not recover the certified wrist")
        return result.q

    before, after = trial["origin"], trial["fingers"]
    if before is None:
        hand_home = getattr(backend.spec, side + "_hand").home_q
        full = dict(zip(G20_JOINT_NAMES, hand_home, strict=True))
        initial = {f: [full[n] for n in names] for f, names in FINGER_JOINTS.items()}
        arm_start = arm.home
        pre_s = frozen["fingers_first_s"]
    else:
        initial = after
        arm_start = solve_endpoint(before)
        pre_s = frozen["motion"]["settle_s"]
    waypoints = np.asarray(trial["path"]["waypoints"])
    waypoints[0] = arm_start
    waypoints[-1] = solve_endpoint(trial["target"])
    arc = _arc_length(waypoints)
    speed = frozen["motion"]["arm_speed_deg_s"]
    move_s = arc[-1] / speed
    poll_hz = frozen["command_hz"]
    physics_hz = round(1 / DT)
    start_poll = math.ceil(pre_s * poll_hz)
    start_tick = -(-start_poll * physics_hz // poll_hz)
    arrival_poll = math.ceil((start_tick * DT + move_s) * poll_hz)
    arrival = -(-arrival_poll * physics_hz // poll_hz)
    tail_s = frozen["motion"]["settle_s"] if max_settle_s is None else max_settle_s
    stop = arrival + math.ceil(tail_s / DT)
    if max_settle_s is None and "switch_model" in trial:
        stop = max(stop, trial["switch_model"]["ready_tick"] + 1)
    initialize_pose(backend, side, arm_start, initial, name)
    initial = {f: np.asarray(q) for f, q in initial.items()}
    delta = {f: np.asarray(after[f]) - q for f, q in initial.items()}
    events = {}
    for poll in range(math.ceil(stop * poll_hz / physics_hz)):
        tick = -(-poll * physics_hz // poll_hz)
        if tick >= stop:
            break
        elapsed = tick * DT
        target = reference_point(waypoints, arc, max(0, tick - start_tick) * DT * speed, frozen["step_deg"])
        fraction = min(1., elapsed / pre_s) if before is None else 1.
        fingers = {f: q + fraction * delta[f] for f, q in initial.items()}
        events[tick] = (ArmCommand(side, tuple(target), elapsed), motor_command(side, fingers, elapsed))
    return start_tick, arrival, stop, events


def run(args):
    frozen, checksum = manifest(args.out)
    if frozen["revision"] != revision():
        raise ValueError("transit source differs from the preregistration")
    trial = frozen["trials"][args.trial]
    out = args.out / args.trial
    out.mkdir(exist_ok=False)
    backend = make_backend(frozen["scene"], frozen["gamepad_root_pose"], out / "scene", args.resources)
    start_tick, arrival, stop, events = prepare_motion(backend, frozen, args.trial)
    side = trial["side"]
    selected, pads = contact_context(backend, side)
    robot = backend.robots[side]
    arm_key = side + "_arm"
    indices = [backend.joint_order[side].index(name) for name in getattr(backend.spec, arm_key).joint_names]
    save(out / "started.json", dict(predictions_sha256=checksum, utc=stamp(), trial=args.trial))
    last = np.asarray(events[0][0].positions)
    phases = {name: {} for name in ("before_arm", "transit", "settle")}
    maximum_command_error = np.zeros(7)
    maximum_drive_error = np.zeros(7)
    for tick in range(stop):
        if tick in events:
            last = np.asarray(events[tick][0].positions)
            backend.apply(events[tick])
        backend.step(DT)
        actual = robot.get_qpos()[indices]
        maximum_command_error = np.maximum(maximum_command_error, np.degrees(abs(actual - last)))
        drive = np.asarray(backend.applied_reference[arm_key])
        maximum_drive_error = np.maximum(maximum_drive_error, np.degrees(abs(actual - drive)))
        phase = "before_arm" if tick < start_tick else "transit" if tick < arrival else "settle"
        record_contacts(backend, selected, pads, phases[phase], tick)
    if not np.isfinite(maximum_command_error).all() or not np.isfinite(maximum_drive_error).all():
        raise ValueError("transit produced nonfinite arm tracking errors")
    contacts = {phase: [dict(pair=list(pair), **row) for pair, row in sorted(pairs.items()) if row["rows"]]
                for phase, pairs in phases.items()}
    result = dict(predictions_sha256=checksum, held_rest=trial["held_rest"], contact_pairs=contacts,
                  command_tracking_max_deg=maximum_command_error.tolist(),
                  drive_tracking_max_deg=maximum_drive_error.tolist(),
                  arm_start_tick=start_tick, arrival_tick=arrival, window_ticks=stop,
                  passed=not any(contacts.values()))
    save(out / "result.json", result)
    print(args.trial, result["passed"], result, flush=True)


def attach(args):
    frozen, checksum = manifest(args.out)
    if digest(args.library) != frozen["library_sha256"]:
        raise ValueError("transit input differs from its preregistration")
    library = json.loads(args.library.read_text())
    recalculated = set()
    for name, trial in frozen["trials"].items():
        if "geometry" not in trial:
            raise ValueError("transit attachment requires the arm separation certificate")
        proof = trial.get("executed_geometry", {})
        if not proof.get("certified") or proof.get("sigma_sha256") != frozen.get("sigma_sha256"):
            raise ValueError("transit attachment requires the preregistered executed clearance proof")
        observed = json.loads((args.out / name / "result.json").read_text())
        if (not observed["passed"] or observed["predictions_sha256"] != checksum
                or observed["held_rest"] != trial["held_rest"]):
            raise ValueError(f"{name} did not pass its preregistered native transit: {observed}")
        side = library["sides"][trial["side"]]
        origin = "home" if trial["origin"] is None else trial["origin"]["posture"]
        target = trial["target"]["posture"]
        timing = trial["switch_model"]
        if timing["trajectory_sha256"] != proof["trajectory_sha256"]:
            raise ValueError("readiness and clearance must use the same executed trajectory")
        side["paths"][origin][target].update(held_rest=trial["held_rest"], switch_model=timing)
        side["switch_s"][origin][target] = switch_model_cost(timing)
        recalculated.add(trial["side"])
        posture = next(p for p in side["postures"] if p["id"] == target)
        posture["checks"].setdefault("arm_transits", {})[origin] = dict(
            geometry=trial["geometry"], executed_geometry=proof, native=observed)
    library["source"]["args"].update(native_transit_directory=str(args.out), native_transit_sha256=checksum)
    for name in sorted(recalculated):
        record = library["sides"][name]
        paths = record["paths"]
        if any("switch_model" not in p for row in paths.values() for p in row.values()):
            raise ValueError(f"{name}: readiness evidence is required on every path")
        switches = record["switch_s"]
        neutral = record["neutral"]
        targets = sorted(set(switches) - {"home", neutral})
        cost = [switches[neutral][p] for p in targets]
        total = sum(cost)
        bound = frozen["neutral_lower_bounds"][name]
        lower = bound["lower_bound_s"]
        result = dict(bound, neutral_sum_s=total, gap_s=total-lower, relative_gap=relative_gap(total, lower),
                      max_neutral_to_target_s=max(cost), converged=total == lower,
                      kkt_residual_inf=0.0 if total == lower else None,
                      active_constraints=["attained LP lower bound"] if total == lower else [])
        solver = record["solver"]
        solver.update(status="witness", neutral=result,
                      target_switch_sum_s=sum(switches[a][b] for a in targets for b in targets if a != b))
        solver.pop("target_switch_optimum_s", None)
        next(p for p in record["postures"] if p["id"] == neutral)["checks"]["neutral_optimization"] = result
    save(args.out / "free_postures.json", library)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("freeze", "run", "attach"))
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--library", type=Path)
    parser.add_argument("--trial")
    parser.add_argument("--side", choices=("left", "right"))
    parser.add_argument("--startup-only", action="store_true")
    parser.add_argument("--sigma", type=Path, help="frozen executed-path tube calibration for freeze")
    parser.add_argument("--resources", type=Path, default=os.environ.get("XBOX_GAMEPAD_PHYSICS_RESOURCES"))
    args = parser.parse_args()
    if args.mode != "run" and args.library is None or args.mode == "run" and args.trial is None:
        parser.error("freeze and attach require --library, and run requires --trial")
    if args.mode == "freeze" and args.sigma is None:
        parser.error("freeze requires --sigma")
    args.out.mkdir(parents=True, exist_ok=True)
    {"freeze": freeze, "run": run, "attach": attach}[args.mode](args)


if __name__ == "__main__":
    main()
