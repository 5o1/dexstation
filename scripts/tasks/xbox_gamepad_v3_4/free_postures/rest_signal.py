"""Freeze, run, and attach Ruling 18 zero-signal rest trials."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np

from dexstation.backends.gamepad_signals import asset_declarations
from dexstation.backends.sapien_physics import CollectionSapienBackend
from dexstation.control.commands import HandCommand
from dexstation.control.joint_motion import load_profile
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from dexstation.model.spec import pose_to_matrix
from dexstation.profiles.compose import compose, load_task, load_workbench
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel
from solve import save
from station_check import DT, digest, full_hand, initialize_pose, revision, stamp


def pose_record(side, posture):
    return dict(side=side, posture=posture["id"], arm_q=posture["arm_q"],
                hand_in_gamepad=posture["hand_in_gamepad"], rest=posture["approach"]["away_fingers"])


def pose_hash(record):
    return hashlib.sha256(json.dumps(record, sort_keys=True, allow_nan=False).encode()).hexdigest()


def make_backend(scene_name, expected_root, output, resources):
    workbench, task = scene_name.split("/")
    scene = compose(load_workbench(workbench), load_task(task), "sapien", seed=0)
    # The native backend may choose the opposite representative of the
    # same unit quaternion. G0 compares the composed input pose.
    if list(scene.spec.gamepad.root_pose) != expected_root:
        raise ValueError("rest trial requires the certified composed gamepad root pose")
    return CollectionSapienBackend(scene, work_dir=output, render=False,
                                   resource_root=resources, motion_profile=load_profile("station"))


def freeze(args):
    library = json.loads(args.library.read_text())
    backend = make_backend(library["scene"], library["gamepad_root_pose"],
                           args.out / "freeze-scene", args.resources)
    declarations = asset_declarations(backend.gamepad)
    names = declarations["channels"]
    if len(names) != 32:
        raise ValueError("rest trial requires the 32-channel gamepad layout")
    radial_groups = [
        dict(channels=list(group.channels), neutral_threshold=float(group.neutral_epsilon))
        for group in backend.gamepad._signal_controller.radial_groups
    ]
    trials = {}
    for side, data in library["sides"].items():
        if args.side is not None and side != args.side:
            continue
        for posture in data["postures"]:
            record = pose_record(side, posture)
            trials[posture["id"]] = dict(pose=record, pose_sha256=pose_hash(record),
                                         predicted_signal_max={name: 0.0 for name in names})
    if not trials or backend._ticks != 0:
        raise ValueError("rest pre-registration requires posture inputs and zero elapsed physics ticks")
    prediction = dict(frozen_utc=stamp(), revision=revision(), library_sha256=digest(args.library),
                      scene=library["scene"], gamepad_root_pose=library["gamepad_root_pose"],
                      layout_id=declarations["layout_id"], channels=names, radial_groups=radial_groups,
                      minimum_settle_ticks=math.ceil(library["motion"]["settle_s"] / DT),
                      settled_speed_rad_s=math.radians(1), settled_window_ticks=round(0.2 / DT),
                      maximum_settle_ticks=round(5 / DT), observation_ticks=round(1.0 / DT), trials=trials)
    path = args.out / "predictions.json"
    with path.open("x") as stream:
        stream.write(json.dumps(prediction, indent=2, allow_nan=False) + "\n")
    checksum = digest(path)
    (args.out / "predictions.sha256").write_text(checksum + "\n")
    print(prediction["frozen_utc"], checksum, sorted(trials), flush=True)


def manifest(directory):
    path = directory / "predictions.json"
    checksum = (directory / "predictions.sha256").read_text().strip()
    if digest(path) != checksum:
        raise ValueError("rest predictions checksum does not match")
    return json.loads(path.read_text()), checksum


def run(args):
    frozen, checksum = manifest(args.out)
    if frozen["revision"] != revision():
        raise ValueError("rest trial solver revision differs from pre-registration")
    trial = frozen["trials"][args.posture]
    record = trial["pose"]
    side = record["side"]
    out = args.out / args.posture
    out.mkdir(exist_ok=False)
    backend = make_backend(frozen["scene"], frozen["gamepad_root_pose"], out / "scene", args.resources)
    declarations = asset_declarations(backend.gamepad)
    if declarations["layout_id"] != frozen["layout_id"] or declarations["channels"] != frozen["channels"]:
        raise ValueError("rest runner does not have the frozen scene and signal layout")
    arm = ArmModel(backend.spec, side)
    goal = pose_to_matrix(backend.spec.gamepad.root_pose) @ np.asarray(record["hand_in_gamepad"])
    wrist = arm.solve(goal, record["arm_q"])
    if wrist.error_m > 0.001 or wrist.angle_deg > 0.5 or np.max(abs(wrist.q - record["arm_q"])) > math.radians(0.5):
        raise ValueError("rest trial could not recover the recorded wrist command")
    initialize_pose(backend, side, wrist.q, record["rest"], args.posture)
    hand = dict(zip(G20_JOINT_NAMES, full_hand(side, record["rest"]), strict=True))
    save(out / "started.json", dict(utc=stamp(), predictions_sha256=checksum,
                                    pose_sha256=trial["pose_sha256"], posture=args.posture))

    def step(tick):
        backend.apply([HandCommand(side, hand, tick * DT)])
        backend.step(DT)

    settled = 0
    for tick in range(frozen["maximum_settle_ticks"]):
        step(tick)
        if np.max(abs(backend.robots[side].get_qvel())) <= frozen["settled_speed_rad_s"]:
            settled += 1
        else:
            settled = 0
        if tick + 1 >= frozen["minimum_settle_ticks"] and settled >= frozen["settled_window_ticks"]:
            break
    else:
        save(out / "result.json", dict(passed=False, reason="arm and hand did not settle"))
        return
    start = tick + 1
    samples = []
    for i in range(frozen["observation_ticks"]):
        step(start + i)
        samples.append(np.asarray(backend.gamepad.gamepad_state().values, dtype=float).copy())
    signals = np.asarray(samples)
    if not np.isfinite(signals).all():
        raise ValueError("rest trial contains nonfinite signals")
    names = frozen["channels"]
    axial = set()
    radii = {}
    for group in frozen["radial_groups"]:
        x, y = group["channels"]
        axial.update((x, y))
        radii[x] = float(np.hypot(signals[:, names.index(x)], signals[:, names.index(y)]).max())
    violations = [name for i, name in enumerate(names) if name not in axial and np.any(signals[:, i] != 0)]
    violations.extend(group["channels"][0] for group in frozen["radial_groups"]
                      if radii[group["channels"][0]] > group["neutral_threshold"])
    result = dict(passed=not violations, violations=violations, settle_ticks=start, window_ticks=len(signals),
                  rest_signal_max=dict(zip(names, signals.max(axis=0).tolist(), strict=True)),
                  rest_signal_radius_max=radii, pose_sha256=trial["pose_sha256"], predictions_sha256=checksum)
    np.savez_compressed(out / "signals.npz", channels=names, values=signals)
    save(out / "result.json", result)
    print(json.dumps(result), flush=True)


def attach(args):
    library = json.loads(args.library.read_text())
    receipts = {}
    for directory in args.receipts:
        frozen, checksum = manifest(directory)
        for name, trial in frozen["trials"].items():
            result = json.loads((directory / name / "result.json").read_text())
            if (result["passed"] and result["predictions_sha256"] == checksum
                    and result["pose_sha256"] == trial["pose_sha256"]):
                receipts[trial["pose_sha256"]] = result
    for side, data in library["sides"].items():
        if args.side is not None and side != args.side:
            continue
        for p in data["postures"]:
            result = receipts.get(pose_hash(pose_record(side, p)))
            if result is None:
                raise ValueError(f"{p['id']} has no passing rest receipt for its exact geometry")
            p["checks"].update(rest_signal_max=result["rest_signal_max"],
                               rest_signal_radius_max=result["rest_signal_radius_max"],
                               rest_signal_prediction_sha256=result["predictions_sha256"])
    library["source"]["args"]["rest_signal_receipts"] = [str(path) for path in args.receipts]
    save(args.out / "free_postures.json", library)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("freeze", "run", "attach"))
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--library", type=Path)
    parser.add_argument("--side", choices=("left", "right"))
    parser.add_argument("--posture")
    parser.add_argument("--receipts", type=Path, nargs="+")
    parser.add_argument("--resources", type=Path, default=os.environ.get("XBOX_GAMEPAD_PHYSICS_RESOURCES"))
    args = parser.parse_args()
    if args.mode != "run" and args.library is None:
        parser.error("freeze and attach need a library")
    if args.mode == "run" and args.posture is None or args.mode == "attach" and not args.receipts:
        parser.error("run needs a posture and attach needs receipt directories")
    args.out.mkdir(parents=True, exist_ok=True)
    {"freeze": freeze, "run": run, "attach": attach}[args.mode](args)


if __name__ == "__main__":
    main()
