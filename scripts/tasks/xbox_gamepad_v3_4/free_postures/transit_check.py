"""Prerecord and replay the library's arm transit in native A800 contact."""

import argparse
import json
import math
import os
from pathlib import Path

import numpy as np

from dexstation.control.commands import ArmCommand
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from dexstation.model.spec import pose_to_matrix
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel, FINGER_JOINTS
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import _arc_length
from handoff_check import COMMAND_HZ, HANDOFF_S
from native_check import contact_context, motor_command, record_contacts
from rest_signal import make_backend, manifest, pose_record
from solve import save
from station_check import DT, digest, initialize_pose, revision, stamp


ARM_STEP_DEG = 1.0   # Ruling 24 explicitly sets the runtime's arm step.


def freeze(args):
    library = json.loads(args.library.read_text())
    trials = {}
    for side, record in library["sides"].items():
        if record.get("status") == "pending" or args.side is not None and side != args.side:
            continue
        postures = {p["id"]: pose_record(side, p) for p in record["postures"]}
        for origin, routes in record["paths"].items():
            if args.startup_only and origin != "home":
                continue
            for target, path in routes.items():
                held = path.get("held_rest", origin)
                if origin == "home" and (held != target or not path.get("fingers_first")):
                    raise ValueError(f"{side}/{origin}->{target} lacks its neutral startup rest")
                trials[f"{origin}-{target}"] = dict(
                    side=side, origin=postures.get(origin), target=postures[target],
                    held_rest=held, fingers=postures[held]["rest"], path=path,
                    predicted_foreign_contacts=[],
                )
    if not trials:
        raise ValueError("no arm paths matched the requested transit scope")
    frozen = dict(frozen_utc=stamp(), revision=revision(), library_sha256=digest(args.library),
                  scene=library["scene"], gamepad_root_pose=library["gamepad_root_pose"],
                  motion=library["motion"], command_hz=COMMAND_HZ, step_deg=ARM_STEP_DEG,
                  fingers_first_s=HANDOFF_S, trials=trials)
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


def run(args):
    frozen, checksum = manifest(args.out)
    if frozen["revision"] != revision():
        raise ValueError("transit source differs from the preregistration")
    trial = frozen["trials"][args.trial]
    out = args.out / args.trial
    out.mkdir(exist_ok=False)
    backend = make_backend(frozen["scene"], frozen["gamepad_root_pose"], out / "scene", args.resources)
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
    stop = arrival + math.ceil(frozen["motion"]["settle_s"] / DT)
    initialize_pose(backend, side, arm_start, initial, args.trial)
    selected, pads = contact_context(backend, side)
    robot = backend.robots[side]
    arm_key = side + "_arm"
    indices = [backend.joint_order[side].index(name) for name in getattr(backend.spec, arm_key).joint_names]
    initial = {f: np.asarray(q) for f, q in initial.items()}
    delta = {f: np.asarray(after[f]) - q for f, q in initial.items()}
    save(out / "started.json", dict(predictions_sha256=checksum, utc=stamp(), trial=args.trial))
    last = arm_start
    poll = 0
    phases = {name: {} for name in ("before_arm", "transit", "settle")}
    maximum_command_error = np.zeros(7)
    maximum_drive_error = np.zeros(7)
    for tick in range(stop):
        if tick >= -(-poll * physics_hz // poll_hz):
            elapsed = tick * DT
            last = reference_point(waypoints, arc, max(0, tick - start_tick) * DT * speed, frozen["step_deg"])
            fraction = min(1., elapsed / pre_s) if before is None else 1.
            fingers = {f: q + fraction * delta[f] for f, q in initial.items()}
            backend.apply([ArmCommand(side, tuple(last), elapsed), motor_command(side, fingers, elapsed)])
            poll += 1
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("freeze", "run"))
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--library", type=Path)
    parser.add_argument("--trial")
    parser.add_argument("--side", choices=("left", "right"))
    parser.add_argument("--startup-only", action="store_true")
    parser.add_argument("--resources", type=Path, default=os.environ.get("XBOX_GAMEPAD_PHYSICS_RESOURCES"))
    args = parser.parse_args()
    if args.mode == "freeze" and args.library is None or args.mode == "run" and args.trial is None:
        parser.error("freeze requires --library and run requires --trial")
    args.out.mkdir(parents=True, exist_ok=True)
    {"freeze": freeze, "run": run}[args.mode](args)


if __name__ == "__main__":
    main()
