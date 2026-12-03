"""Verify the certified away-finger handoff in native contact on A800."""

import argparse
import json
import math
import os
from pathlib import Path

import numpy as np

from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from dexstation.model.spec import pose_to_matrix
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel
from native_check import DEADBAND_DEG, WINDOW_TICKS, contact_context, motor_command, record_contacts
from rest_signal import make_backend, manifest, pose_hash, pose_record
from solve import reach_setup, save
from station_check import DT, digest, initialize_pose, revision, stamp
from transitions import TransitionModel


# FREE-CTRL free_autopilot.constants.FINGERS_FIRST_S reuses the legacy
# actuator transition time. Ruling 22 specifies linear interpolation.
HANDOFF_S = 0.12
COMMAND_HZ = 60


def freeze(args):
    library = json.loads(args.library.read_text())
    trials = {}
    startup = {}
    selected_side = args.side
    for side, record in library["sides"].items():
        if record.get("status") == "pending" or selected_side is not None and side != selected_side:
            continue
        postures = {p["id"]: pose_record(side, p) for p in record["postures"]}
        neutral = record["neutral"]
        home = record["paths"]["home"][neutral]
        args.side = side
        _, _, model = reach_setup(args)
        hold = postures[neutral]["rest"]
        peer = "left" if side == "right" else "right"
        other = [
            model.geometry.hand(peer, p["approach"]["away_fingers"],
                                model.geometry.arms[peer].hand_pose(p["arm_q"]))
            for p in library["sides"][peer]["postures"]
        ]
        proof = model.verify.path([(q, hold, {}) for q in home["waypoints"]], diagnostics=False, opposite=other)
        if not proof["certified"]:
            raise ValueError(f"{side} home-to-neutral motion fails with {neutral} away fingers held")
        startup[side] = dict(held_rest=neutral, proof=proof)
        transitions = TransitionModel(model, opposite=other)
        for origin, routes in record["paths"].items():
            for target, path in routes.items():
                before = None if origin == "home" else postures[origin]["rest"]
                after = postures[target]
                name = f"{origin}-{target}"
                if origin == "home":
                    handoff = transitions.finger_handoff(transitions.home_hand, after["rest"],
                                                          (model.arm.home,), at="home arm_q")
                else:
                    arm_commands = tuple(np.asarray(postures[p]["arm_q"]) for p in (origin, target))
                    handoff = transitions.finger_handoff(before, after["rest"], arm_commands)
                if not handoff["certified"]:
                    raise ValueError(f"{name} failed geometric handoff recertification: {handoff}")
                trials[name] = dict(origin=origin, target=after, from_rest=before,
                                    at_home=path.get("fingers_first", False),
                                    pose_sha256=pose_hash(after), predicted_foreign_contacts=[],
                                    predicted_deflection_deg=[0.0] * 7, geometry=handoff)
    frozen = dict(frozen_utc=stamp(), revision=revision(), library_sha256=digest(args.library),
                  scene=library["scene"], gamepad_root_pose=library["gamepad_root_pose"],
                  before_ticks=math.ceil(library["motion"]["settle_s"] / DT), command_hz=COMMAND_HZ,
                  handoff_ticks=round(HANDOFF_S / DT), after_ticks=WINDOW_TICKS,
                  deflection_deadband_deg=DEADBAND_DEG, startup=startup, trials=trials)
    path = args.out / "predictions.json"
    with path.open("x") as stream:
        stream.write(json.dumps(frozen, indent=2, allow_nan=False) + "\n")
    checksum = digest(path)
    (args.out / "predictions.sha256").write_text(checksum + "\n")
    print(frozen["frozen_utc"], checksum, len(trials), flush=True)


def run(args):
    frozen, checksum = manifest(args.out)
    if frozen["revision"] != revision():
        raise ValueError("handoff source differs from the preregistration")
    trial = frozen["trials"][args.trial]
    target = trial["target"]
    side = target["side"]
    out = args.out / args.trial
    out.mkdir(exist_ok=False)
    backend = make_backend(frozen["scene"], frozen["gamepad_root_pose"], out / "scene", args.resources)
    arm = ArmModel(backend.spec, side)
    if trial["at_home"]:
        nominal = arm.home
        full = dict(zip(G20_JOINT_NAMES, getattr(backend.spec, side + "_hand").home_q, strict=True))
        from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import FINGER_JOINTS
        before = {f: [full[n] for n in names] for f, names in FINGER_JOINTS.items()}
    else:
        pose = pose_to_matrix(backend.spec.gamepad.root_pose) @ np.asarray(target["hand_in_gamepad"])
        result = arm.solve(pose, target["arm_q"])
        if result.error_m > 0.001 or result.angle_deg > 0.5:
            raise ValueError("handoff wrist does not recover the certified frame")
        nominal, before = result.q, trial["from_rest"]
    after = target["rest"]
    initialize_pose(backend, side, nominal, before, args.trial)
    selected, pads = contact_context(backend, side)
    joints = backend.joint_order[side]
    arm_indices = [joints.index(n) for n in getattr(backend.spec, side + "_arm").joint_names]
    robot = backend.robots[side]
    before_ticks = frozen["before_ticks"]
    handoff_ticks = frozen["handoff_ticks"]
    poll_hz = frozen["command_hz"]
    physics_hz = round(1/DT)
    arrival_poll = -(-(before_ticks + handoff_ticks) * poll_hz // physics_hz)
    arrival = -(-arrival_poll * physics_hz // poll_hz)
    from_values = {f: np.asarray(a) for f, a in before.items()}
    step = {f: np.asarray(after[f]) - a for f, a in from_values.items()}
    save(out / "started.json", dict(predictions_sha256=checksum, pose_sha256=trial["pose_sha256"], utc=stamp()))
    names = [channel.name for channel in backend.gamepad.gamepad_state().layout]
    signals, deviations, pairs = [], [], {}
    poll = 0
    for tick in range(arrival + frozen["after_ticks"]):
        if tick >= -(-poll * physics_hz // poll_hz):
            s = min(1., max(0., (tick - before_ticks) / handoff_ticks))
            hand = {f: a + s * step[f] for f, a in from_values.items()}
            backend.apply([motor_command(side, hand, tick * DT)])
            poll += 1
        backend.step(DT)
        deviations.append(np.degrees(robot.get_qpos()[arm_indices] - nominal))
        signals.append(np.asarray(backend.gamepad.gamepad_state().values, float).copy())
        record_contacts(backend, selected, pads, pairs, tick)
    values = np.asarray(signals)
    maximum = np.max(np.abs(deviations), axis=0)
    if not np.isfinite(values).all() or not np.isfinite(maximum).all() or len(names) != 32:
        raise ValueError("handoff requires finite signals and arm positions")
    foreign = [dict(pair=list(pair), **count) for pair,count in pairs.items() if count["rows"]]
    result = dict(predictions_sha256=checksum, pose_sha256=trial["pose_sha256"], contact_pairs=foreign,
                  measured_max_abs_deflection_deg=maximum.tolist(),
                  after_hold_ticks=frozen["after_ticks"],
                  signal_max=dict(zip(names, values.max(axis=0).tolist(), strict=True)),
                  passed=not foreign and bool(np.all(maximum <= frozen["deflection_deadband_deg"])))
    np.savez_compressed(out / "signals.npz", channels=names, values=values)
    save(out / "result.json", result)
    print(args.trial, result["passed"], maximum.tolist(), foreign, flush=True)


def attach(args):
    library = json.loads(args.library.read_text())
    frozen, checksum = manifest(args.out)
    if digest(args.library) != frozen["library_sha256"]:
        raise ValueError("the handoff library differs from the preregistered input")
    rest_dir = args.native_rest
    rests, rest_hash = manifest(rest_dir)
    for side, record in library["sides"].items():
        if side not in frozen["startup"]:
            library["sides"][side] = dict(status="pending", neutral=None, postures=[], switch_s={}, paths={})
            continue
        neutral = record["neutral"]
        startup = frozen["startup"][side]
        record["paths"]["home"][neutral]["held_rest"] = startup["held_rest"]
        for posture in record["postures"]:
            p = posture["checks"]
            identity = pose_hash(pose_record(side, posture))
            if "native_rest" not in p:
                receipt = json.loads((rest_dir / posture["id"] / "result.json").read_text())
                if (not receipt["passed"] or receipt["pose_sha256"] != identity
                        or receipt["predictions_sha256"] != rest_hash or rests["trials"][posture["id"]]["phase"] != "rest"):
                    raise ValueError(f"{posture['id']} failed its new native rest hold")
                p["native_rest"] = receipt
            evidence = {}
            for origin, routes in record["paths"].items():
                if posture["id"] not in routes:
                    continue
                name = f"{origin}-{posture['id']}"
                result = json.loads((args.out / name / "result.json").read_text())
                if (not result["passed"] or result["pose_sha256"] != identity
                        or result["predictions_sha256"] != checksum):
                    raise ValueError(f"{name} failed native handoff confirmation: {result}")
                routes[posture["id"]]["finger_handoff"] = frozen["trials"][name]["geometry"]
                evidence[origin] = result
            p["native_handoffs"] = evidence
            if posture["id"] == neutral:
                p["startup_arm_proof"] = startup["proof"]
    library["source"]["args"].update(native_handoff_directory=str(args.out), native_handoff_sha256=checksum)
    save(args.out / "free_postures.json", library)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("freeze", "run", "attach"))
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--library", type=Path)
    parser.add_argument("--trial")
    parser.add_argument("--side", choices=("left", "right"))
    parser.add_argument("--native-rest", type=Path)
    parser.add_argument("--resources", type=Path, default=os.environ.get("XBOX_GAMEPAD_PHYSICS_RESOURCES"))
    args = parser.parse_args()
    if args.mode == "run" and args.trial is None or args.mode != "run" and args.library is None:
        parser.error("run requires a trial; freeze and attach require the library")
    if args.mode == "attach" and args.native_rest is None:
        parser.error("attach requires --native-rest for changed rest configurations")
    args.out.mkdir(parents=True, exist_ok=True)
    {"freeze": freeze, "run": run, "attach": attach}[args.mode](args)


if __name__ == "__main__":
    main()
