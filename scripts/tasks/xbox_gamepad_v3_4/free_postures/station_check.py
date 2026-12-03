"""Freeze predictions and run isolated renderer-free Phase C posture trials."""

import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess

import numpy as np

from solve import ROOT, setup, save
from dexstation.backends.sapien_physics import CollectionSapienBackend, _part_joints
from dexstation.contracts.measured_state import MeasuredPose, PartMeasurement
from dexstation.control.commands import HandCommand
from dexstation.control.joint_motion import load_profile
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES, apply_mimic_joint_positions
from dexstation.profiles.compose import compose, load_task, load_workbench
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel, FINGER_JOINTS
from mechanics import Mechanics
from model import State, parse_state


DT = 0.001
PRESS_TICKS = 50
HOLD_TICKS = 1000
RETURN_TICKS = 50
TAIL_TICKS = 300
TOTAL_TICKS = PRESS_TICKS + HOLD_TICKS + RETURN_TICKS + TAIL_TICKS


def stamp():
    return datetime.now(timezone.utc).isoformat()


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def revision():
    return subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip()


def selected_trials(library):
    winners = {}
    for side, record in library["sides"].items():
        if record.get("status") == "pending":
            raise ValueError("Phase C requires both sides")
        for p in record["postures"]:
            for entry in p["reach"]:
                state = (entry["control"], entry["state"])
                score = min(entry["clearance_mm"], entry["false_press_margin_mm"])
                if state not in winners or winners[state][0] < score:
                    winners[state] = score, side, p, entry
    return [value[1:] for _, value in sorted(winners.items())]


def commands(rest, final):
    ticks = np.arange(TOTAL_TICKS)
    fraction = np.minimum(ticks / PRESS_TICKS, 1)
    fraction = np.minimum(fraction, 1 - (ticks - PRESS_TICKS - HOLD_TICKS) / RETURN_TICKS)
    return rest + np.maximum(fraction, 0)[:, None] * (final - rest)


def full_hand(side, fingers):
    independent = {name: float(value) for f, joints in FINGER_JOINTS.items()
                   for name, value in zip(joints, fingers[f], strict=True)}
    return np.asarray(apply_mimic_joint_positions(side, [independent.get(joint, 0.0) for joint in G20_JOINT_NAMES]))


def initialize_pose(backend, side, arm_q, rest, name):
    """Initialize the tested wrist and away fingers, with the peer at workbench home."""
    arms = {s: getattr(backend.spec, s + "_arm").home_q for s in ("left", "right")}
    hands = {s: getattr(backend.spec, s + "_hand").home_q for s in ("left", "right")}
    arms[side] = arm_q
    hands[side] = full_hand(side, rest)
    parts = []
    for s in ("left", "right"):
        for part, names in _part_joints(backend.spec, s).items():
            seed = arms[s] if part.endswith("_arm") else hands[s]
            parts.append(PartMeasurement(part, tuple(names), tuple(seed), ("derived",) * len(names),
                                         0, 0, "stationary posture trial", {}, "frozen reference"))
    backend.initialize(MeasuredPose(tuple(parts), name))


def make_commands(trial):
    q = commands(np.asarray(trial["rest"][trial["finger"]]), np.asarray(trial["finger_q"]))
    return np.stack([full_hand(trial["side"], dict(trial["rest"], **{trial["finger"]: v})) for v in q])


def during_hold(values):
    return np.asarray(values)[PRESS_TICKS:PRESS_TICKS + HOLD_TICKS]


def statistics(values):
    return dict(median=float(np.median(values)), p10=float(np.percentile(values, 10)), minimum=float(np.min(values)))


def onset(mask, initially=False):
    hits = np.flatnonzero(np.asarray(mask, bool) & ~np.r_[initially, np.asarray(mask[:-1], bool)])
    return None if len(hits) == 0 else (int(hits[0]) + 1) * DT


def inside_stick(radius, angle, requested, degrees):
    theta = np.asarray(angle) - degrees
    distance = abs((theta + 180) % 360 - 180)
    return (abs(np.asarray(radius) - requested) <= 0.1) & (distance <= 22.5)


def predict(mechanics, trial, entry, evidence, damping):
    finger = trial["finger"]
    state = State(entry["control"], entry["state"])
    arm_q = np.asarray(trial["arm_q"])
    q_ref = np.asarray(trial["finger_q"])
    q = np.asarray(trial["rest"][finger])
    local = np.asarray(entry["contact_point"])
    hand = mechanics.hand.fingers[finger]
    palm = mechanics.arm.hand_pose(arm_q)
    _, _, _, _, ca, cf = mechanics.jacobians(arm_q, finger, q_ref, local, palm)
    compliance = ca + cf
    tau = damping / float(mechanics.hand_k)
    retain = math.exp(-DT / tau) if tau > 0 else 0.0
    values, angles = [], []
    style = entry["force_note"].get("style")
    if style is None:
        button = mechanics.controls.buttons[state.control]
        rest_point = entry["force_note"].get("control_contact_m") or evidence.get("control_contact_m")
        if rest_point is None:
            rest_point = button.point
        pressure = mechanics.button_reference(
            state, np.asarray(rest_point), compliance, entry["force_note"].get("s_block")
        )
    for reference in commands(q, q_ref):
        q = retain * q + (1 - retain) * reference
        point, _, _ = hand.point(q, palm, local)
        if style is None:
            _, note, _ = mechanics.button_equilibrium(state, (point, None, None, None, None, None), pressure)
            values.append(note["equilibrium_travel"])
        else:
            _, note, _ = mechanics.stick_equilibrium(state, style, point, compliance)
            values.append(note["equilibrium_radius"])
            angles.append(note["equilibrium_direction_deg"])
    if style is None:
        band = np.asarray(values) >= button.switch / button.full
    else:
        deg, radius = parse_state(state.control, state.label, mechanics.profile)
        band = inside_stick(values, angles, radius, deg)
    result = dict(closure_s=onset(band[:PRESS_TICKS + HOLD_TICKS]), hold=statistics(during_hold(values)), drive_lag_s=tau,
                  target_pass_expected=True, non_target_edges_expected=[])
    if angles:
        result["hold_angle_deg"] = float(np.median(during_hold(angles)))
    return result


def freeze(args):
    library = json.loads(args.library.read_text())
    native, _, profile, controls, geometry = setup(args.out, args.resources)
    pairs = native.material_record["pairs"]
    friction = next(row["static_friction"]["value"] for row in pairs
                    if set(row["materials"]) == {"fingertip", "controller"})
    motion = load_profile("station")
    path = args.out / "predictions.json"
    progress_path = args.out / "prediction-progress.json"
    identity = dict(revision=revision(), library_sha256=digest(args.library))
    if path.exists():
        raise ValueError("predictions have already been frozen")
    trials = []
    if progress_path.exists():
        progress = json.loads(progress_path.read_text())
        if progress["identity"] != identity:
            raise ValueError("prediction checkpoint uses a different source or library")
        trials = progress["trials"]
    for index, (side, posture, entry) in enumerate(selected_trials(library)):
        if index < len(trials):
            continue
        checked = geometry.arms[side].solve(geometry.pad @ posture["hand_in_gamepad"], posture["arm_q"])
        if checked.error_m > 0.001 or checked.angle_deg > 0.5:
            raise ValueError(f"G2 failed for {posture['id']}")
        evidence = posture["checks"].get("entries", []) + posture["checks"].get("alternative_entries", [])
        witness = next(e for e in evidence if (e["control"], e["state"]) == (entry["control"], entry["state"]))
        trial = dict(id=f"trial-{index:03d}", side=side, posture=posture["id"], arm_q=checked.q.tolist(),
                     rest=posture["approach"]["away_fingers"], finger=entry["finger"], finger_q=entry["finger_q"],
                     control=entry["control"], state=entry["state"],
                     channel=controls.geometry[entry["control"]].get("channel"),
                     stick_channels=controls.geometry[entry["control"]].get("channels"))
        model = Mechanics(geometry, controls, profile, side, motion["hand"]["stiffness_nm_rad"], friction)
        trial["prediction"] = predict(model, trial, entry, witness, motion["hand"]["damping_nm_s_rad"])
        trial["command_sha256"] = hashlib.sha256(make_commands(trial).tobytes()).hexdigest()
        trials.append(trial)
        save(progress_path, dict(identity=identity, trials=trials))
        print(trial["id"], "prediction prepared", flush=True)
    if native._ticks != 0:
        raise ValueError("prediction scene advanced before pre-registration")
    record = dict(frozen_utc=stamp(), **identity,
                  scene=library["scene"], pad_pose=library["gamepad_root_pose"],
                  uncovered={side: value.get("uncovered", []) for side, value in library["sides"].items()},
                  channels={c: b.channel for c, b in controls.buttons.items()},
                  trigger_switch=profile["trigger_press_point"]["value"],
                  prediction_model="joint reference with exact sampled first-order D/K lag and frozen contact compliance",
                  hold_ticks=[PRESS_TICKS + 1, PRESS_TICKS + HOLD_TICKS], trials=trials)
    with path.open("x") as stream:
        stream.write(json.dumps(record, indent=2, allow_nan=False) + "\n")
    checksum = digest(path)
    (args.out / "predictions.sha256").write_text(checksum + "\n")
    print(f"{record['frozen_utc']} {checksum} {len(trials)} trials", flush=True)


def execute(args):
    prereg = args.out / "predictions.json"
    expected = (args.out / "predictions.sha256").read_text().strip()
    if digest(prereg) != expected:
        raise ValueError("pre-registration checksum does not match")
    frozen = json.loads(prereg.read_text())
    if frozen["revision"] != revision() or frozen["library_sha256"] != digest(args.library):
        raise ValueError("frozen source commit or posture library changed")
    trial = next(row for row in frozen["trials"] if row["id"] == args.trial)
    references = make_commands(trial)
    if hashlib.sha256(references.tobytes()).hexdigest() != trial["command_sha256"]:
        raise ValueError("reference stream differs from the frozen trial")

    # Station initialization and reference delivery adapted from
    # m4posture_work/ruling3/station_trial.py. Use the Ruling sweep timing,
    # selected fingers, and a fresh fixed-reference arm for each trial.
    workbench, task = frozen["scene"].split("/")
    scene = compose(load_workbench(workbench), load_task(task), "sapien", seed=0)
    directory = args.out / trial["id"]
    directory.mkdir(exist_ok=False)
    backend = CollectionSapienBackend(scene, work_dir=directory / "scene", render=False,
                                     resource_root=args.resources, motion_profile=load_profile("station"))
    model = ArmModel(backend.spec, trial["side"])
    reference_arm = np.asarray(trial["arm_q"], float)
    if not np.isfinite(reference_arm).all() or np.any(reference_arm < model.lower) or np.any(reference_arm > model.upper):
        raise ValueError("arm reference outside command limits")
    side = trial["side"]
    initialize_pose(backend, side, trial["arm_q"], trial["rest"], trial["id"])
    pad = backend.gamepad
    state0 = pad.gamepad_state()
    indices = {channel.name: k for k, channel in enumerate(state0.layout)}
    values = []
    travel = []
    robot = []
    applied = []
    arm_reference = []
    save(directory / "started.json", dict(predictions_sha256=expected, start_utc=stamp(),
                                         slot=os.environ.get("STATION_SIM_SLOT"), trial=trial["id"]))
    for tick, hand in enumerate(references):
        backend.apply([HandCommand(side, dict(zip(G20_JOINT_NAMES, hand, strict=True)), tick * DT)])
        backend.step(DT)
        values.append(pad.gamepad_state().values)
        travel.append(pad.travel())
        robot.append(backend.robots[side].get_qpos().copy())
        applied.append(np.array(backend.applied_reference[side + "_hand"]))
        arm_reference.append([float(backend.joints[side][name].get_drive_target()[0])
                              for name in getattr(backend.spec, side + "_arm").joint_names])
    signals = np.asarray(values)
    force = frozen["trigger_switch"]
    control = trial["control"]
    if trial["stick_channels"]:
        x, y = (signals[:, indices[name]] for name in trial["stick_channels"])
        radius = np.hypot(x, y)
        angle = np.degrees(np.arctan2(y, x))
        _, deg, requested = trial["state"].split(":")
        band = inside_stick(radius, angle, float(requested), int(deg))
        hold = statistics(during_hold(radius))
        hold_angle = float(np.degrees(np.arctan2(np.mean(during_hold(y)), np.mean(during_hold(x)))))
        was_high = False
    else:
        channel = trial["channel"]
        threshold = force if control in {"lt", "rt"} else 0.5
        band = signals[:, indices[channel]] >= threshold
        hold = statistics(during_hold([row[channel] for row in travel]))
        hold_angle = None
        was_high = state0.values[indices[channel]] >= threshold
    unwanted = {}
    for other, name in frozen["channels"].items():
        if other == control:
            continue
        threshold = force if other in {"lt", "rt"} else 0.5
        binary = signals[:, indices[name]] >= threshold
        time = onset(binary, state0.values[indices[name]] >= threshold)
        if time is not None:
            unwanted[other] = time
    measured = onset(band[:PRESS_TICKS + HOLD_TICKS], was_high)
    predicted = trial["prediction"]["closure_s"]
    predicted_angle = trial["prediction"].get("hold_angle_deg")
    angle_residual = None if hold_angle is None else (hold_angle - predicted_angle + 180) % 360 - 180
    result = dict(trial=trial["id"], target_pass=measured is not None, non_target_first_edges_s=unwanted,
                  passed=measured is not None and not unwanted,
                  closure_s=measured, hold=hold, hold_angle_deg=hold_angle,
                  closure_residual_s=None if measured is None or predicted is None else measured - predicted,
                  hold_median_residual=hold["median"] - trial["prediction"]["hold"]["median"],
                  hold_angle_residual_deg=angle_residual,
                  arm_reference_span_rad=float(np.max(np.ptp(arm_reference, axis=0))),
                  timestamps_complete=len(signals) == TOTAL_TICKS)
    np.savez_compressed(directory / "trace.npz", signals=signals, robot_q=robot, applied_hand=applied,
                        arm_reference=arm_reference, time_s=DT*np.arange(1, TOTAL_TICKS+1),
                        travel=np.asarray([list(row.values()) for row in travel]),
                        travel_channels=list(travel[0]), signal_channels=list(indices))
    save(directory / "result.json", result)
    print(json.dumps(result), flush=True)


def summarize(out):
    prereg = out / "predictions.json"
    checksum = (out / "predictions.sha256").read_text().strip()
    if digest(prereg) != checksum:
        raise ValueError("pre-registration checksum does not match")
    frozen = json.loads(prereg.read_text())
    trials = []
    for trial in frozen["trials"]:
        directory = out / trial["id"]
        receipt = json.loads((directory / "started.json").read_text())
        if receipt["predictions_sha256"] != checksum:
            raise ValueError(f"{trial['id']} ran under a different pre-registration")
        observed = json.loads((directory / "result.json").read_text())
        trials.append(dict(control=trial["control"], state=trial["state"], side=trial["side"],
                           posture=trial["posture"], prediction=trial["prediction"], observed=observed))
    triggers = [dict(control=t["control"], side=t["side"], posture=t["posture"],
                     measured_hold=t["observed"]["hold"], predicted_hold=t["prediction"]["hold"],
                     switch=frozen["trigger_switch"], legacy_plateau_median=0.42)
                for t in trials if t["control"] in {"lt", "rt"}]
    save(out / "station-results.json", dict(predictions_sha256=checksum, frozen_utc=frozen["frozen_utc"],
                                           trial_count=len(trials), passed=sum(t["observed"]["passed"] for t in trials),
                                           uncovered=frozen["uncovered"], triggers=triggers, trials=trials))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("freeze", "run", "summary"))
    parser.add_argument("--library", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--trial")
    parser.add_argument("--resources", type=Path, default=os.environ.get("XBOX_GAMEPAD_PHYSICS_RESOURCES"))
    args = parser.parse_args()
    if args.mode == "summary":
        summarize(args.out)
        return
    if not args.library or not args.resources or args.mode == "run" and not args.trial:
        parser.error("a library, station resources, and a trial for run mode are required")
    (freeze if args.mode == "freeze" else execute)(args)


if __name__ == "__main__":
    main()
