"""Predict a QTE session without instantiating a physics backend."""

import argparse
from dataclasses import replace
from fractions import Fraction
from hashlib import sha256
import json
import math
from pathlib import Path
import subprocess

from ..benchmark.qte.cues import QteRevelation
from ..benchmark.qte.decode import asset_stick_neutral
from ..benchmark.qte.generator import generate, load_profile
from ..benchmark.qte.trials import PHYSICS_HZ, seconds
from .constants import CLOSURE_MODEL, PLANNER_CONSTANTS
from .decisions import final_prediction_fields, prediction_fields
from .library import STICK_CONTROLS, load_library
from .motion import startup_finger_duration
from .planner import EXPIRED, offline_plan
from .primitives import MODEL, load_primitives, primitive_basis, write_primitives

TASK = Path(__file__).resolve().parents[1] / "data/task.json"


def asset_signals(provenance, encoder=None):
    if provenance is not None:
        record = json.loads(provenance.read_text())
        return record["asset_channels"], record.get("neutral_threshold")
    # The task uses RoboTwin's shared motion contract. Its controller declaration
    # is available without loading an articulation or creating a scene.
    try:
        from xbox_gamepad_physics.state import XBOX_ONE_S_CHANNELS
        if encoder is None:
            from xbox_gamepad_physics.motion import load_motion_contract

            task = json.loads(TASK.read_text())
            gamepad = next(item for item in task["objects"] if item["type"] == "xbox_gamepad_physics")
            encoder = load_motion_contract(gamepad["geometry"]["profile"]).signal_controller
    except ImportError as error:
        raise ValueError("asset motion declaration is unavailable; use --channels-from provenance.json") from error
    available = set(encoder.available_channels)
    return [name for name in XBOX_ONE_S_CHANNELS if name in available], asset_stick_neutral(encoder)


def poll_grid(schedule, revelation):
    final = int(seconds(schedule.end_s) * PHYSICS_HZ)
    cadence = seconds(schedule.control_hz)
    seen, poll = 0, 0
    while (tick := math.ceil(poll * PHYSICS_HZ / cadence)) <= final:
        now = Fraction(tick, PHYSICS_HZ)
        visible = revelation.visible(now)
        yield float(now), visible[seen:]
        seen, poll = len(visible), poll + 1


def startup_durations(library, workbench):
    paths = {side: record.paths.get(("home", record.neutral)) for side, record in library.sides.items()}
    durations = {side: path.duration_s for side, path in paths.items() if path is not None}
    missing = [side for side, path in paths.items() if path is None]
    if not missing:
        return durations
    if workbench is None:
        raise ValueError(f"--workbench is required for missing home paths on {', '.join(missing)}")
    from dexstation.profiles.compose import compose, load_task, load_workbench
    from .motion import fallback_startup_durations

    scene = compose(load_workbench(workbench), load_task(TASK), "sapien", seed=0)
    return {**durations, **fallback_startup_durations(scene.spec, library, missing)}


def git_revision():
    result = subprocess.run(["git", "rev-parse", "HEAD"], cwd=Path(__file__).resolve().parent,
                            capture_output=True, text=True)
    return result.stdout.strip() if result.returncode == 0 else None


def plan_record(schedule, library, home_durations, *, stick_neutral=None):
    reveal = QteRevelation(schedule.trials)
    jobs = offline_plan(library, schedule.control_hz, poll_grid(schedule, reveal), home_durations,
                        stick_neutral=stick_neutral)
    trials = sorted(schedule.trials, key=lambda trial: trial.reveal_time_exact)
    rows = []
    for trial, job in zip(trials, jobs, strict=True):
        prediction = job.predicted
        timing = job.timing
        rows.append(dict(
            cue_id=job.cue.id, trial_id=trial.id, control=job.cue.control, kind=job.cue.kind,
            delivered_s=job.delivered, decision=job.decision, side=job.side, posture=job.posture,
            reason=job.reason,
            fingers=[entry.finger for entry in job.entries], contact=job.entries[0].contact if job.entries else None,
            arm_move=job.planned_move, predicted_arm_ready_s=job.planned_ready,
            predicted_first_contact_s=prediction.first_start if prediction else None,
            predicted_closure_s=prediction.predicted_closure if prediction else None,
            predicted_release_s=prediction.release if prediction else None,
            simulated_expired=job.reason == EXPIRED,
            simulated_first_contact_s=timing.first_start if timing is not None else None,
            simulated_release_s=timing.release if timing is not None else None,
            simulated_closure_s=timing.predicted_closure if timing is not None else None,
            **prediction_fields(job),
            **final_prediction_fields(job),
        ))
    record = dict(header=dict(posture_library=str(library.path), posture_library_sha256=library.sha256,
                            profile_id=schedule.profile_id, seed=schedule.seed, constants=PLANNER_CONSTANTS,
                            motion=dict(arm_speed_deg_s=library.arm_speed_deg_s, settle_s=library.settle_s),
                            fingers_first={side: bool(startup_finger_duration(item))
                                           for side, item in library.sides.items()},
                            prediction_fields_stage="decision_time",
                            primitive_basis=primitive_basis(library),
                            git_revision=git_revision(), closure_model=CLOSURE_MODEL), cues=rows)
    if library.primitives is not None:
        record["header"].update(closure_model=MODEL, stick_closure_model=CLOSURE_MODEL,
                                primitives=str(library.primitives.path), primitives_sha256=library.primitives.sha256,
                                excluded_entries=library.primitives.excluded_entries,
                                closure_prediction_basis="entry-model rise and opening delays, including verified press trains when available")
        for row in rows:
            row["closure_model"] = CLOSURE_MODEL if row["control"] in STICK_CONTROLS else MODEL
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-seed", type=int, required=True)
    parser.add_argument("--profile", type=Path)
    parser.add_argument("--split", choices=("development", "held_out"), default="development")
    parser.add_argument("--frozen-controller-revision")
    parser.add_argument("--library", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--channels-from", type=Path, help="Run provenance with the asset channel declaration")
    parser.add_argument("--workbench", type=Path, help="Required for primitive generation or missing home paths")
    parser.add_argument("--resources", type=Path, help="Installed gamepad resources for primitive generation")
    table_args = parser.add_mutually_exclusive_group()
    table_args.add_argument("--primitives", type=Path, help="Generate this primitive table before writing the plan")
    table_args.add_argument("--use-primitives", type=Path, help="Use a generated primitive table")
    args = parser.parse_args()
    library = load_library(args.library)
    try:
        encoder = None
        contact_scene = None
        if args.primitives is not None:
            if args.workbench is None:
                raise ValueError("--workbench is required to generate --primitives")
            paths = (args.primitives, args.out, args.out.with_suffix(".sha256"), args.library)
            if len({path.resolve() for path in paths}) != len(paths):
                raise ValueError("library, primitives, plan, and checksum require distinct paths")
            from dexstation.profiles.compose import compose, load_task, load_workbench
            from .contact_model import ContactScene

            scene = compose(load_workbench(args.workbench), load_task(TASK), "sapien", seed=0)
            asset_profile, = [item["geometry"]["profile"] for item in scene.task["objects"]
                              if item["type"] == "xbox_gamepad_physics"]
            contact_scene = ContactScene(scene.spec, asset_profile, resources=args.resources)
            encoder = contact_scene.signal_controller
        channels, stick_neutral = asset_signals(args.channels_from, encoder)
        durations = startup_durations(library, args.workbench)
        profile = load_profile(channels, args.profile, frozen_controller_revision=args.frozen_controller_revision)
        revision = git_revision() if args.split == "held_out" else None
        schedule = generate(args.session_seed, profile, args.split,
                            provenance={"revision": revision, "controller_revision": revision})
        if contact_scene is not None:
            table = write_primitives(args.primitives, contact_scene, library,
                                     read_periods=profile.read_periods, control_hz=schedule.control_hz)
            library = replace(library, primitives=table)
        elif args.use_primitives is not None:
            if args.use_primitives.resolve() in (args.out.resolve(), args.out.with_suffix(".sha256").resolve()):
                raise ValueError("--use-primitives requires a distinct input path")
            library = replace(library, primitives=load_primitives(args.use_primitives, library))
    except ValueError as error:
        parser.error(str(error))
    record = plan_record(schedule, library, durations, stick_neutral=stick_neutral)
    record["header"].update(split=schedule.split, frozen_controller_revision=schedule.frozen_controller_revision)
    args.out.write_text(json.dumps(record, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    if library.primitives is not None:
        digest = sha256(args.out.read_bytes()).hexdigest()
        args.out.with_suffix(".sha256").write_text(
            f"{library.primitives.sha256}  {library.primitives.path}\n{digest}  {args.out.resolve()}\n",
            encoding="utf-8",
        )


if __name__ == "__main__":
    main()
