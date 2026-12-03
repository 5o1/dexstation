"""Preregister and replay FREE-CTRL's press trains in the native A800 scene."""

import argparse
from fractions import Fraction
import json
import math
import os
from pathlib import Path

import numpy as np

from dexstation.model.spec import pose_to_matrix
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel, FINGER_JOINTS, GamepadGeometry
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_plan import RAMP_S, TRIGGER_RAMP_S, hover_depth, smooth
from handoff_check import HANDOFF_S
from native_check import contact_context, motor_command, record_contacts
from rest_signal import make_backend, manifest, pose_hash, pose_record
from solve import save, setup
from station_check import DT, digest, initialize_pose, revision, stamp


REQUIRED_COUNTS = (10, 16, 20)
TRIGGERS = {"lt", "rt"}


def runtime_hover(hand, gamepad, palm, entry):
    """From FREE-CTRL 6338d64 free_autopilot/source.py:_path_pose, press class only."""
    points = entry["path"]["waypoints"]
    rest, switch = np.array(points[0]["finger_q"]), np.array(points[-2]["finger_q"])
    target, push = gamepad.target(entry["control"])
    chain = hand.fingers[entry["finger"]]
    local = np.asarray(entry["contact_point"])
    clearance = -hover_depth(entry["finger"])

    def remaining(q):
        return float((target - chain.point(q, palm, local)[0]) @ push)

    if remaining(rest) <= clearance:
        return rest
    if remaining(switch) >= clearance:
        return switch
    low, high = 0., 1.
    delta = switch - rest
    for _ in range(40):
        fraction = (low + high) / 2
        if remaining(rest + fraction * delta) > clearance:
            low = fraction
        else:
            high = fraction
    return rest + high * delta


def schedule(entry, primitive, read_samples, count, window_s, first_tick):
    """FREE-CTRL 6338d64 planner.py:modeled_timing and translate for a single entry."""
    hz = round(1 / DT)
    train = None if primitive is None else (primitive.get("press_trains") or {}).get(str(read_samples))
    if train and train["status"] == "verified":
        ramp = round(primitive["ramp_s"] * hz)
        first_open = train.get("first_opening_delay_s")
        opening = (math.ceil(primitive["fall_delay_s"] * hz - 1e-9) if first_open is None
                   else round(first_open * hz))
        closing = round(primitive["closure_delay_s"] * hz)
        steps = []
        for _ in range(count):
            start = first_tick
            if steps:
                previous, end, prior_open = steps[-1]
                start = max(previous + math.ceil(train["cycle_min_s"] * hz - 1e-9),
                            end + max(ramp, prior_open + read_samples))
                closing = round(train["closure_delay_s"] * hz)
                start = max(start, end + prior_open, end + prior_open + read_samples - closing)
                phase = train.get("phase_ticks", 1)
                start = previous - (-(start - previous) // phase) * phase
                opening = round(train["opening_delay_s"] * hz)
            if start + closing > first_tick + round(window_s * hz):
                break
            steps.append((start, start + max(ramp, closing + read_samples), opening))
        return "modeled", [(a * DT, b * DT, ramp * DT) for a, b, _ in steps]

    # FREE-CTRL's open-loop scaffold when there is no verified train timing.
    # Keep its half-period envelope and outbound clipping in both read modes.
    ramp_s = TRIGGER_RAMP_S if entry["control"] in TRIGGERS else RAMP_S
    if primitive is not None and primitive["ramp_s"] is not None:
        ramp_s = primitive["ramp_s"]
    period = window_s / count
    start = first_tick * DT
    return "scaffold", [(start + i * period, start + i * period + period / 2, ramp_s) for i in range(count)]


def press_point(hover, switch, command, elapsed, duration):
    """FREE-CTRL 6338d64 source.py:press_along_path without the stick landing."""
    if elapsed <= 0:
        return hover
    if elapsed >= duration:
        return command
    first, second = switch - hover, command - switch
    first_length, second_length = np.linalg.norm(first), np.linalg.norm(second)
    length = smooth(elapsed / duration) * (first_length + second_length)
    if length < first_length:
        return hover + (length / first_length) * first
    if second_length > 0:
        return switch + ((length - first_length) / second_length) * second
    return command


def finger_at(trial, now, settle):
    """FREE-CTRL 6338d64 source.py:finger_at, one press-class finger."""
    away, hover, switch, command = trial["waypoints"]
    if now < settle + HANDOFF_S:
        return away + smooth((now - settle) / HANDOFF_S) * (hover - away)
    steps = trial["steps"]
    if not steps:
        return away
    for index, (start, end, ramp) in enumerate(steps):
        following = steps[index + 1][0] if index + 1 < len(steps) else math.inf
        out = min(ramp, following - end)
        if now < start:
            return hover
        if now < end:
            return press_point(hover, switch, command, now - start, min(ramp, end - start))
        if now < end + out:
            return press_point(hover, switch, command, end + out - now, out)
    _, last, duration = steps[-1]
    return hover + smooth((now - last - duration) / HANDOFF_S) * (away - hover)


def freeze(args):
    library = json.loads(args.library.read_text())
    library_hash = digest(args.library)
    source = {} if args.primitives is None else json.loads(args.primitives.read_text())
    if source and source["library_sha256"] != library_hash:
        raise ValueError("FREE-CTRL primitives must match the exact preregistered library")
    native, legacy, profile, asset, world = setup(args.out, args.resources)
    if any(library[key] != legacy[key] for key in ("scene", "gamepad_root_pose")):
        raise ValueError("train scene differs from the recorded geometry")
    cadences = {n: seconds for _, seconds, n in profile["grid"]["value"]["repeated_press"]
                if n in REQUIRED_COUNTS and seconds == 2}
    if set(cadences) != set(REQUIRED_COUNTS):
        raise ValueError("the QTE profile lacks the requested two-second train cadences")
    read_periods = profile["read_periods"]["value"]
    command_hz = profile["population"]["control_hz"]["value"]
    settle = library["motion"]["settle_s"]
    first_tick = round((settle + HANDOFF_S) / DT)
    trials = {}
    gamepad = GamepadGeometry(native.spec)
    for side, record in library["sides"].items():
        for posture in record["postures"]:
            pose = pose_record(side, posture)
            q = np.asarray(pose["arm_q"])
            for index, entry in enumerate(posture["reach"]):
                control = entry["control"]
                if control not in asset.buttons or args.controls and control not in args.controls:
                    continue
                key = json.dumps([side, posture["id"], control, entry["state"], entry["finger"], entry["contact"]],
                                 separators=(",", ":"))
                primitive = source.get("entries", {}).get(key)
                hover = runtime_hover(world.hands[side], gamepad, world.arms[side].hand_pose(q), entry)
                group = f"{posture['id']}-{index:02d}-{control}"
                for period in read_periods:
                    reads = math.ceil(Fraction(period) / Fraction(str(DT)))
                    for count, window in cadences.items():
                        mode, steps = schedule(entry, primitive, reads, count, window, first_tick)
                        name = f"{group}-{count}-{reads}"
                        trials[name] = dict(group=group, pose=pose, pose_sha256=pose_hash(pose), control=control,
                                            finger=entry["finger"], entry_index=index, count=count, window_s=window,
                                            window_start_tick=first_tick, read_period=period, reads=reads,
                                            mode=mode, steps=steps, prior_trial=f"{group}-16-{reads}" if count == 20 else None,
                                            waypoints=[pose["rest"][entry["finger"]], hover.tolist(),
                                                       entry["path"]["waypoints"][-2]["finger_q"], entry["finger_q"]],
                                            prediction=dict(rises=count, releases=count, non_target_edges={},
                                                            non_target_contact_pairs=[]))
    if not trials or native._ticks:
        raise ValueError("train preregistration requires entries and an unstepped scene")
    frozen = dict(frozen_utc=stamp(), revision=revision(), library_sha256=library_hash,
                  scene=library["scene"], gamepad_root_pose=library["gamepad_root_pose"],
                  primitive_sha256=None if args.primitives is None else digest(args.primitives),
                  control_channels={c:b.channel for c,b in asset.buttons.items()},
                  control_links=sorted({b.link for b in asset.buttons.values()} | asset.sticks),
                  target_links={c:b.link for c,b in asset.buttons.items()},
                  trigger_switch=asset.trigger_switch, command_hz=command_hz, settle_s=settle, trials=trials)
    path = args.out / "predictions.json"
    with path.open("x") as stream:
        stream.write(json.dumps(frozen, indent=2, allow_nan=False) + "\n")
    checksum = digest(path)
    (args.out / "predictions.sha256").write_text(checksum + "\n")
    print(frozen["frozen_utc"], checksum, len(trials), flush=True)


def edges(values, threshold):
    high = np.asarray(values) >= threshold
    return (np.flatnonzero(high & ~np.r_[False, high[:-1]]).tolist(),
            np.flatnonzero(~high & np.r_[False, high[:-1]]).tolist())


def run(args):
    frozen, checksum = manifest(args.out)
    if frozen["revision"] != revision():
        raise ValueError("train source differs from the preregistration")
    trial = frozen["trials"][args.trial]
    if trial["prior_trial"] is not None:
        parent = json.loads((args.out / trial["prior_trial"] / "result.json").read_text())
        if not parent["passed"]:
            print(args.trial, "skipped after failed 16-cycle train", flush=True)
            return
    out = args.out / args.trial
    out.mkdir(exist_ok=False)
    pose = trial["pose"]
    side = pose["side"]
    backend = make_backend(frozen["scene"], frozen["gamepad_root_pose"], out / "scene", args.resources)
    arm = ArmModel(backend.spec, side)
    runtime = arm.solve(pose_to_matrix(backend.spec.gamepad.root_pose) @ np.asarray(pose["hand_in_gamepad"]),
                        pose["arm_q"])
    if runtime.error_m > 0.001 or runtime.angle_deg > 0.5:
        raise ValueError("train arm does not recover the certified wrist")
    initialize_pose(backend, side, runtime.q, pose["rest"], args.trial)
    selected, pad = contact_context(backend, side)
    root = getattr(backend.spec, side + "_hand").root_link
    selected = {entity: name for entity, name in selected.items()
                if name.split(":", 1)[1] == root or any(
                    name.split(":", 1)[1].removeprefix("right_").startswith(f + "_") for f in FINGER_JOINTS)}
    names = [c.name for c in backend.gamepad.gamepad_state().layout]
    indices = [backend.joint_order[side].index(name) for name in getattr(backend.spec, side + "_arm").joint_names]
    robot = backend.robots[side]
    arm_rows, joint_rows, values, pairs = [], [], [], {}
    poll = 0
    end = trial["window_start_tick"] + round(trial["window_s"] / DT)
    ticks = end + round((HANDOFF_S + frozen["settle_s"]) / DT)
    trial["waypoints"] = np.asarray(trial["waypoints"])
    physics_hz = round(1 / DT)
    save(out / "started.json", dict(predictions_sha256=checksum, utc=stamp(), trial=args.trial))
    for tick in range(ticks):
        if tick >= -(-poll * physics_hz // frozen["command_hz"]):
            q = finger_at(trial, tick * DT, frozen["settle_s"])
            hand = dict(pose["rest"], **{trial["finger"]: q})
            backend.apply([motor_command(side, hand, tick * DT)])
            poll += 1
        backend.step(DT)
        actual = robot.get_qpos().copy()
        joint_rows.append(actual)
        arm_rows.append(np.degrees(actual[indices] - runtime.q))
        values.append(np.asarray(backend.gamepad.gamepad_state().values, float).copy())
        record_contacts(backend, selected, pad, pairs, tick)
    signals, deflection = np.asarray(values), np.asarray(arm_rows)
    if not np.isfinite(signals).all() or not np.isfinite(deflection).all():
        raise ValueError("train samples contain nonfinite control signals or arm joints")
    control = trial["control"]
    target_link = "gamepad:" + frozen["target_links"][control]
    other_links = {"gamepad:" + name for name in frozen["control_links"]} - {target_link}
    touching = [dict(pair=list(pair), **row) for pair, row in sorted(pairs.items()) if row["rows"]]
    contacts = [item for item in touching if other_links.intersection(item["pair"])]
    rises, falls = {}, {}
    for code, channel in frozen["control_channels"].items():
        threshold = frozen["trigger_switch"] if code in TRIGGERS else 0.5
        rises[code], falls[code] = edges(signals[:, names.index(channel)], threshold)
    target = rises.pop(control)
    releases = falls.pop(control)
    unexpected = {name: ticks for name, ticks in rises.items() if ticks}
    start = trial["window_start_tick"]
    within_rises = [tick for tick in target if start <= tick < end]
    within_falls = [tick for tick in releases if start <= tick < end]
    good_cycles = (len(target) == len(releases) == len(within_rises) == len(within_falls) == trial["count"]
                   and all(a < b for a, b in zip(within_rises, within_falls, strict=True)))
    drift = deflection[start:end] - deflection[start]
    result = dict(predictions_sha256=checksum, pose_sha256=trial["pose_sha256"], mode=trial["mode"],
                  count=trial["count"], window_s=trial["window_s"], command_cycles=len(trial["steps"]),
                  read_period=trial["read_period"], target_rise_ticks=target, target_fall_ticks=releases,
                  non_target_edges=unexpected, non_target_contact_pairs=contacts, contact_pairs=touching,
                  arm_max_deflection_deg=np.max(np.abs(deflection), axis=0).tolist(),
                  arm_drift_max_deg=np.max(np.abs(drift), axis=0).tolist(),
                  arm_last_minus_first_deg=drift[-1].tolist(), passed=good_cycles and not unexpected and not contacts)
    np.savez_compressed(out / "trace.npz", signals=signals, channels=names,
                        joint_names=backend.joint_order[side], qpos=joint_rows, deflection_deg=deflection)
    save(out / "result.json", result)
    print(args.trial, result["passed"], "target cycles", len(target), len(releases),
          "wrong edges", {k:len(v) for k,v in unexpected.items()}, flush=True)


def attach(args):
    library = json.loads(args.library.read_text())
    frozen, checksum = manifest(args.out)
    if digest(args.library) != frozen["library_sha256"]:
        raise ValueError("train library differs from its preregistration")
    initialized = set()
    for name, trial in frozen["trials"].items():
        result_path = args.out / name / "result.json"
        pose = trial["pose"]
        posture = next(p for p in library["sides"][pose["side"]]["postures"] if p["id"] == pose["posture"])
        entry = posture["reach"][trial["entry_index"]]
        evidence = next(row for group in ("entries", "alternative_entries") for row in posture["checks"].get(group, [])
                        if (row["control"], row["state"]) == (entry["control"], entry["state"]))
        if trial["group"] not in initialized:
            evidence["native_train"] = dict(runs={}, highest_passing_by_read={})
            initialized.add(trial["group"])
        receipt = evidence["native_train"]
        if trial["prior_trial"] is not None and not result_path.is_file():
            parent = json.loads((args.out / trial["prior_trial"] / "result.json").read_text())
            if not parent["passed"]:
                continue
        result = json.loads(result_path.read_text())
        if result["predictions_sha256"] != checksum or result["pose_sha256"] != trial["pose_sha256"]:
            raise ValueError(f"{name} differs from its train preregistration")
        receipt["runs"][name] = result
        rate = result["read_period"]
        best = receipt["highest_passing_by_read"].get(rate, 0)
        receipt["highest_passing_by_read"][rate] = max(best, result["count"] if result["passed"] else 0)
        receipt["highest_passing_count_in_2s"] = min(receipt["highest_passing_by_read"].values())
    library["source"]["args"].update(native_train_directory=str(args.out), native_train_sha256=checksum,
                                       native_train_controls=sorted({trial["control"] for trial in frozen["trials"].values()}))
    save(args.out / "free_postures.json", library)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("freeze", "run", "attach"))
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--library", type=Path)
    parser.add_argument("--trial")
    parser.add_argument("--primitives", type=Path)
    parser.add_argument("--controls", nargs="+")
    parser.add_argument("--resources", type=Path, default=os.environ.get("XBOX_GAMEPAD_PHYSICS_RESOURCES"))
    args = parser.parse_args()
    if args.mode == "run" and args.trial is None or args.mode != "run" and args.library is None:
        parser.error("run requires a trial, and freeze and attach require a library")
    args.out.mkdir(parents=True, exist_ok=True)
    {"freeze": freeze, "run": run, "attach": attach}[args.mode](args)


if __name__ == "__main__":
    main()
