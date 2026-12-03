"""Pre-register and check static native contact and compliant-arm deflection."""

import argparse
import json
import os
from pathlib import Path

import numpy as np

from dexstation.control.commands import hand_command_from_packet
from dexstation.control.protocol import HandCommandPacket
from dexstation.examples.ar5_g20.mapping import joint_positions_to_motor_positions
from dexstation.model.spec import pose_to_matrix
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel, load_asset
from solve import save
from reach_solver import REST_BODY_MARGIN_M
from rest_signal import make_backend, manifest, pose_hash, pose_record
from station_check import DT, digest, full_hand, initialize_pose, revision, stamp


WINDOW_TICKS = round(1 / DT)
DEADBAND_DEG = 0.5


def freeze(args):
    library = json.loads(args.library.read_text())
    trials = {}
    for side, record in library["sides"].items():
        if args.side is not None and side != args.side:
            continue
        for posture in record["postures"]:
            if posture["checks"]["rest_body_separation_mm"] < 1000 * REST_BODY_MARGIN_M:
                continue
            pose = pose_record(side, posture)
            name = posture["id"]
            common = dict(pose=pose, pose_sha256=pose_hash(pose), predicted_foreign_contacts=[])
            trials[name] = dict(common, phase="rest", initial=None, drive_finger_q=None,
                                predicted_deflection_deg=[0.0] * 7)
            for i, entry in enumerate(posture["reach"]):
                waypoints = {w["label"]: w for w in entry["path"]["waypoints"]}
                prediction = np.degrees(np.subtract(waypoints["loaded"]["arm_q"], pose["arm_q"])).tolist()
                for label in ("switch", "loaded"):
                    waypoint = waypoints[label]
                    trial_id = f"{name}-{i:02d}-{label}"
                    trials[trial_id] = dict(common, phase=label, initial=waypoint, finger=entry["finger"],
                                           control=entry["control"], state=entry["state"],
                                           drive_finger_q=entry["finger_q"] if label == "loaded" else waypoint["finger_q"],
                                           predicted_deflection_deg=prediction)
    frozen = dict(frozen_utc=stamp(), revision=revision(), library_sha256=digest(args.library), side=args.side,
                  scene=library["scene"], gamepad_root_pose=library["gamepad_root_pose"],
                  window_ticks=WINDOW_TICKS, deflection_deadband_deg=DEADBAND_DEG, trials=trials)
    path = args.out / "predictions.json"
    with path.open("x") as stream:
        stream.write(json.dumps(frozen, indent=2, allow_nan=False) + "\n")
    checksum = digest(path)
    (args.out / "predictions.sha256").write_text(checksum + "\n")
    print(frozen["frozen_utc"], checksum, len(trials), flush=True)


def set_control_coordinates(pad, coordinates):
    if not coordinates:
        return
    articulation = pad.articulation
    positions = articulation.get_qpos().copy()
    names = [joint.name for joint in articulation.get_active_joints()]
    for name, value in coordinates.items():
        positions[names.index(name)] = value
    articulation.set_qpos(positions)
    articulation.set_qvel(np.zeros_like(positions))


def motor_command(side, fingers, seconds):
    """FREE-CTRL source.hand_command's whole-unit motor conversion."""
    motors = [float(round(value)) for value in joint_positions_to_motor_positions(side, full_hand(side, fingers))]
    return hand_command_from_packet(HandCommandPacket(side, "motor", [], motors, [], [], seconds))


def contact_context(backend, side):
    return ({link.entity: f"{side}:{name}" for name, link in backend.links[side].items()},
            {link.entity: "gamepad:" + link.name for link in backend.gamepad.articulation.get_links()})


def record_contacts(backend, selected, pad_entities, pairs, tick, intended=None):
    for contact in backend.scene.get_contacts():
        a, b = (body.entity for body in contact.bodies)
        if a not in selected and b not in selected:
            continue
        pair = tuple(sorted(selected.get(entity, pad_entities.get(entity, entity.name)) for entity in (a, b)))
        counts = pairs.setdefault(pair, dict(rows=0, positive_impulse_rows=0, first_tick=tick + 1,
                                             intended=frozenset(pair) == intended))
        counts["rows"] += len(contact.points)
        counts["positive_impulse_rows"] += sum(bool(np.linalg.norm(p.impulse)) for p in contact.points)


def run(args):
    frozen, checksum = manifest(args.out)
    if frozen["revision"] != revision():
        raise ValueError("native check source differs from the preregistration")
    trial = frozen["trials"][args.trial]
    pose = trial["pose"]
    side = pose["side"]
    out = args.out / args.trial
    out.mkdir(exist_ok=False)
    backend = make_backend(frozen["scene"], frozen["gamepad_root_pose"], out / "scene", args.resources)
    arm = ArmModel(backend.spec, side)
    expected = pose_to_matrix(backend.spec.gamepad.root_pose) @ np.asarray(pose["hand_in_gamepad"])
    runtime = arm.solve(expected, pose["arm_q"])
    if runtime.error_m > 0.001 or runtime.angle_deg > 0.5:
        raise ValueError("native check could not recover the runtime wrist")
    nominal = runtime.q
    fingers = dict(pose["rest"])
    initial, physical_arm = trial["initial"], nominal
    if initial is not None:
        fingers[trial["finger"]] = initial["finger_q"]
        physical_arm = initial["arm_q"]
    initialize_pose(backend, side, physical_arm, fingers, args.trial)
    backend.motion.hold(side + "_arm", nominal)
    if initial is not None:
        set_control_coordinates(backend.gamepad, initial["control"])
        fingers[trial["finger"]] = trial["drive_finger_q"]
    # FREE-CTRL free_autopilot/source.py hand_command: reproduce its
    # whole-unit motor packet. JointMotion decodes the active hand model.
    backend.apply([motor_command(side, fingers, 0.0)])
    selected, pad_entities = contact_context(backend, side)
    intended = None
    if initial is not None:
        target = load_asset("xbox_one_s_controls.json")["controls"][trial["control"]]["link"]
        prefix = "right_" if side == "right" else ""
        intended = frozenset((f"{side}:{prefix}{trial['finger']}_distal", f"gamepad:{target}"))
    save(out / "started.json", dict(predictions_sha256=checksum, utc=stamp(), trial=args.trial,
                                    pose_sha256=trial["pose_sha256"], intended_pair=sorted(intended or ())))
    robot = backend.robots[side]
    joints = backend.joint_order[side]
    arm_indices = [joints.index(name) for name in getattr(backend.spec, side + "_arm").joint_names]
    pairs, deflections, signals = {}, [], []
    for tick in range(frozen["window_ticks"]):
        backend.step(DT)
        deflections.append(np.degrees(robot.get_qpos()[arm_indices] - nominal))
        signals.append(np.asarray(backend.gamepad.gamepad_state().values, float).copy())
        record_contacts(backend, selected, pad_entities, pairs, tick, intended)
    motion = np.asarray(deflections)
    values = np.asarray(signals)
    state = backend.gamepad.gamepad_state()
    names = [channel.name for channel in state.layout]
    if len(names) != 32 or not np.isfinite(values).all() or not np.isfinite(motion).all():
        raise ValueError("native hold requires finite signals from the 32-channel layout")
    residual = np.max(abs(motion - trial["predicted_deflection_deg"]), axis=0)
    foreign = [pair for pair, item in pairs.items() if item["rows"] and not item["intended"]]
    checks = dict(predictions_sha256=checksum, pose_sha256=trial["pose_sha256"],
                  phase=trial["phase"], contact_pairs=[dict(pair=list(pair), **item) for pair, item in sorted(pairs.items())],
                  foreign_contact_pairs=[list(pair) for pair in foreign],
                  measured_max_abs_deflection_deg=np.max(abs(motion), axis=0).tolist(),
                  measured_final_deflection_deg=motion[-1].tolist(),
                  predicted_deflection_deg=trial["predicted_deflection_deg"], residual_max_abs_deg=residual.tolist(),
                  window_ticks=len(motion), signal_max=dict(zip(names, values.max(axis=0).tolist(), strict=True)),
                  passed=not foreign and bool(np.all(residual <= frozen["deflection_deadband_deg"])))
    np.savez_compressed(out / "signals.npz", channels=names, values=values)
    save(out / "result.json", checks)
    print(args.trial, checks["passed"], checks["foreign_contact_pairs"], residual.tolist(), flush=True)


def failure_reason(result):
    if result["foreign_contact_pairs"]:
        return "foreign native contact " + ", ".join(" / ".join(pair) for pair in result["foreign_contact_pairs"])
    return f"native arm deflection residual {max(result['residual_max_abs_deg']):.6f} deg"


def attach(args):
    library = json.loads(args.library.read_text())
    frozen, checksum = manifest(args.out)
    if digest(args.library) != frozen["library_sha256"]:
        raise ValueError("library differs from the native hold preregistration")
    results = {}
    for name, trial in frozen["trials"].items():
        result = json.loads((args.out / name / "result.json").read_text())
        if result["predictions_sha256"] != checksum or result["pose_sha256"] != trial["pose_sha256"]:
            raise ValueError(f"{name} used a different native hold preregistration")
        results[name] = result
    for side, record in library["sides"].items():
        if frozen.get("side") is not None and side != frozen["side"]:
            continue
        if record.get("status") == "pending":
            continue
        keep = []
        dropped = False
        for posture in record["postures"]:
            name = posture["id"]
            rest = results.get(name)
            if rest is None or not rest["passed"]:
                reason = "static rest geometry" if rest is None else failure_reason(rest)
                print(side, name, "omitted", reason, flush=True)
                continue
            checks = posture["checks"]
            checks["native_rest"] = rest
            by_state = {(r["control"], r["state"]): r
                        for field in ("entries", "alternative_entries") for r in checks.get(field, [])}
            entries = []
            for i, entry in enumerate(posture["reach"]):
                key = entry["control"], entry["state"]
                phases = {s: results[f"{name}-{i:02d}-{s}"] for s in ("switch", "loaded")}
                for label, result in phases.items():
                    by_state[key]["native_" + label] = result
                failed = [f"{label}: {failure_reason(result)}" for label, result in phases.items() if not result["passed"]]
                if failed:
                    dropped = True
                    record["uncovered"].append(dict(control=key[0], state=key[1], reason="; ".join(failed)))
                    print(side, name, *key, "; ".join(failed), flush=True)
                else:
                    entries.append(entry)
            keep_states = {(e["control"], e["state"]) for e in entries}
            for field in ("entries", "alternative_entries"):
                if field in checks:
                    checks[field] = [row for row in checks[field] if (row["control"], row["state"]) in keep_states]
            posture["reach"] = entries
            keep.append(posture)
        if len(keep) != len(record["postures"]):
            library["sides"][side] = dict(status="pending", neutral=None, postures=[], switch_s={}, paths={})
            continue
        covered = {(e["control"], e["state"]) for p in keep for e in p["reach"]}
        record["uncovered"] = list({
            (r["control"], r["state"]): r for r in record["uncovered"] if (r["control"], r["state"]) not in covered
        }.values())
        if record["uncovered"]:
            record["solver"]["coverage"] = "partial"
        if dropped:
            record["solver"]["status"] = "witness"
    library["source"]["args"]["native_check"] = str(args.out)
    library["source"]["args"]["native_predictions_sha256"] = checksum
    save(args.out / "free_postures.json", library)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("freeze", "run", "attach"))
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--library", type=Path)
    parser.add_argument("--side", choices=("left", "right"), help="limit the preregistration to one side")
    parser.add_argument("--trial")
    parser.add_argument("--resources", type=Path, default=os.environ.get("XBOX_GAMEPAD_PHYSICS_RESOURCES"))
    args = parser.parse_args()
    if args.mode == "run" and args.trial is None or args.mode != "run" and args.library is None:
        parser.error("run requires a trial; freeze and attach require the library")
    args.out.mkdir(parents=True, exist_ok=True)
    {"freeze": freeze, "run": run, "attach": attach}[args.mode](args)


if __name__ == "__main__":
    main()
