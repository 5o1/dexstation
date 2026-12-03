#!/usr/bin/env python3
"""Run and score a QTE session in station simulation."""

import argparse
import importlib
import importlib.metadata
import json
from pathlib import Path
import subprocess
from types import SimpleNamespace
from uuid import uuid4

import numpy as np

from dexstation.backends.gamepad_signals import asset_declarations
from dexstation.contracts.versions import QTE_DEFAULT_PROFILE
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.physical.evidence import PhysicalEvidence
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte import (
    QTE_SPEC_VERSION, identity_label, known_revision,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.generator import generate, load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.runner import (
    NullController, add_session_summary, run_qte_session,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.score import score_trials


ROOT = Path(__file__).resolve().parents[3]
PLUGIN = ROOT / "src/dexstation/task_plugins/xbox_gamepad_v3_4"


def save(path, record):
    path.write_text(json.dumps(record, indent=2, allow_nan=False) + "\n")


def make_controller(selector):
    if selector == "null":
        return NullController()
    module, sep, name = selector.partition(":")
    if not sep or not module or not name:
        raise ValueError("controller must be null, legacy, free, or module:factory")
    return getattr(importlib.import_module(module), name)()


def run_identity(args):
    supplied = {} if args.provenance_file is None else json.loads(args.provenance_file.read_text())
    if not isinstance(supplied, dict):
        raise ValueError("provenance file must contain a revision record")
    if supplied.get("controller", args.controller) != args.controller:
        raise ValueError("provenance file names a different controller")
    revision = args.build_revision if args.build_revision is not None else supplied.get("revision")
    if revision is None:
        try:
            git = subprocess.run(["git", "rev-parse", "--show-prefix", "HEAD"], cwd=ROOT,
                                 capture_output=True, text=True, check=True)
            prefix, head = git.stdout.splitlines()
            revision = head if prefix == "" else None
        except (OSError, subprocess.CalledProcessError):
            pass
    controller_revision = (args.controller_revision if args.controller_revision is not None
                           else supplied.get("controller_revision"))
    if controller_revision is None and args.controller in ("null", "legacy", "free"):
        controller_revision = revision
    identity = {
        "revision": revision.strip() if known_revision(revision) else None,
        "controller_revision": controller_revision.strip() if known_revision(controller_revision) else None,
    }
    return {**identity, "identity": identity_label(identity)}


def schedule_for_run(args, channels, identity):
    profile = load_profile(channels, args.profile, frozen_controller_revision=args.frozen_controller_revision)
    return profile, generate(args.session_seed, profile, args.split, provenance=identity)


def run(args):
    from dexstation.backends.sapien_physics import CollectionSapienBackend
    from dexstation.contracts.takeover import FakeTakeover
    from dexstation.control.joint_motion import load_profile as motion_profile
    from dexstation.control.workspace_limits import load_limits
    from dexstation.profiles.compose import compose, load_task, load_workbench
    from dexstation.runtime.controller import ControlGate

    legacy = args.controller == "legacy"
    free = args.controller == "free"
    primitives_path = getattr(args, "primitives", None)
    if primitives_path is not None and not free:
        raise ValueError("--primitives requires --controller free")
    controller = None if legacy or free else make_controller(args.controller)
    if free:
        from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import DEFAULT_LIBRARY

        library_path = args.posture_library or DEFAULT_LIBRARY
        if not library_path.is_file():
            raise FileNotFoundError(f"free posture library is missing: {library_path}")
        if primitives_path is not None:
            from dataclasses import replace
            from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import load_library
            from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.primitives import load_primitives

            library = load_library(library_path)
            library_path = replace(library, primitives=load_primitives(primitives_path, library))
    identity = run_identity(args)
    declaration = None if args.platform_declaration is None else json.loads(args.platform_declaration.read_text())
    args.output.mkdir(parents=True, exist_ok=False)
    scene = compose(load_workbench(args.workbench), load_task(PLUGIN / "data/task.json"), "sapien", seed=0)
    backend = CollectionSapienBackend(scene, work_dir=args.output / "physics", render=False,
                                      motion_profile=motion_profile("station"),
                                      environment_collisions=True, gamepad_collisions=True,
                                      resource_root=args.resources)
    try:
        signal = asset_declarations(backend.gamepad)
        contract, channels = signal["layout_id"], signal["available_channels"]
        neutral = {"ls": signal["stick_neutral"]["left_x"], "rs": signal["stick_neutral"]["right_x"]}
        profile, schedule = schedule_for_run(args, channels, identity)
        if schedule.start_pose != "composed_scene_home":
            raise ValueError("the station adapter supports only the composed scene home pose")
        if legacy:
            from dexstation.runtime.controller import flatten_observation
            from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.legacy import make_legacy_controller

            controller = make_legacy_controller(scene, backend, end_s=schedule.end_s,
                                                flatten=flatten_observation)
        free_provenance = {}
        if free:
            from dexstation.runtime.controller import flatten_observation
            from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.free import make_free_controller
            from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.constants import CLOSURE_MODEL
            from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.primitives import primitive_basis

            controller = make_free_controller(scene, backend, end_s=schedule.end_s, flatten=flatten_observation,
                                              library_path=library_path, control_hz=schedule.control_hz,
                                              decisions_path=args.output / "controller-decisions.jsonl",
                                              trigger_press_point=profile.record["trigger_press_point"]["value"])
            library = controller.source.library
            free_provenance = dict(posture_library=str(library.path), posture_library_sha256=library.sha256,
                                   pending_sides=library.pending_sides, closure_model=CLOSURE_MODEL,
                                   primitive_basis=primitive_basis(library))
            if library.primitives is not None:
                from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.primitives import MODEL

                free_provenance.update(closure_model=MODEL, stick_closure_model=CLOSURE_MODEL,
                                       primitives=str(library.primitives.path),
                                       primitives_sha256=library.primitives.sha256,
                                       excluded_entries=library.primitives.excluded_entries)
        run_id = args.run_id or str(uuid4())
        limits = load_limits(scene.limits_path, scene).with_task_keep_out(scene.task["keep_out"])
        evidence = PhysicalEvidence(backend, args.output, qte=True,
                                    disabled=() if args.record_body_pose else {"body_pose"})
        if not np.array_equal(evidence.available, [name in channels for name in signal["channels"]]):
            raise ValueError("physical signal availability changed")
        save(args.output / "profile.json", profile.record)
        save(args.output / "schedule.json", schedule.to_record())
        save(args.output / "provenance.json", {
            "run_id": run_id,
            **identity,
            "specification": "docs/benchmark/qte-benchmark.md",
            "specification_version": QTE_SPEC_VERSION,
            "scorer": "benchmark/qte/score.py",
            "generator": schedule.version,
            "controller": args.controller,
            "observation_type": type(backend.observe()).__name__,
            "gamepad_package_version": importlib.metadata.version("xbox-gamepad-physics"),
            "platform_package_version": importlib.metadata.version("sapien"),
            "platform_declaration_path": None if args.platform_declaration is None
            else str(args.platform_declaration.resolve()),
            "asset_id": backend.gamepad.asset_id,
            "asset_profile": backend.gamepad.profile,
            "signal_contract": contract,
            "asset_channels": channels,
            "neutral_threshold": neutral,
            "contact_thresholds": signal["contact_thresholds"],
            "workbench": str(args.workbench.resolve()),
            "resources": str(args.resources.resolve()),
            "disabled_diagnostics": evidence.diagnostics_coverage["disabled"],
            "scene_seed": 0,
            **free_provenance,
        })
        with (args.output / "admission.jsonl").open("w") as decisions:
            session = SimpleNamespace(control_log=decisions, writer=None, last_sim_time_s=0.0)
            gate = ControlGate(scene, backend, session, limits, FakeTakeover())
            backend.motion.admission = gate.admit_targets
            execution = run_qte_session(schedule, backend, controller, evidence)
        if free:
            controller.finish(execution["simulated_s"])
        if legacy:
            evidence.diagnostic(("legacy_actuation",), "write",
                                lambda: save(args.output / "legacy-actuation.json",
                                             controller.actuation_record()))

        raw = np.load(args.output / "signals.npy", mmap_mode="r")[:evidence.count]
        clock = np.load(args.output / "physics_clock.npy", mmap_mode="r")[:evidence.count]
        report = score_trials(
            raw[:, 0], raw[:, 1:], contract, schedule.trials, neutral,
            inventory=channels, recording_end=schedule.end_s, run_id=run_id,
            platform_declaration=declaration, deliveries=execution["deliveries"],
            misoperation_exclusions=profile.misoperation_exclusions,
            native_clock=clock, physics_dt=schedule.physics_dt, execution_error=execution["error"],
        )
        report.update(identity)
        report["specification_version"] = QTE_SPEC_VERSION
        if evidence.diagnostics_coverage["missing"]:
            report["diagnostics_coverage"] = {"missing": evidence.diagnostics_coverage["missing"]}
        if not report["void"]:
            report["split"] = schedule.split
            report["profile_id"] = schedule.profile_id
            for outcome in report["trials"] + report["condition_counts"]:
                outcome["condition"]["start_pose"] = schedule.start_pose
        add_session_summary(report, schedule)
        execution["void_trials"] = report.get("void_trials", [])
        execution["scored_trials"] = len(report.get("trials", []))
        save(args.output / "execution.json", execution)
        save(args.output / "score.json", report)
        print(json.dumps({
            "run_id": run_id,
            "output": str(args.output.resolve()),
            "void": report["void"],
            "recorded_samples": evidence.count,
            "scored_trials": execution["scored_trials"],
            "void_trials": execution["void_trials"],
            "trial_statuses": [outcome["flags"] for outcome in report.get("trials", [])],
            "wrong_control_edges": sum(len(outcome["diagnostics"]["wrong_control_edges"])
                                       for outcome in report.get("trials", [])),
            "recording_end_s": report.get("recording_end_s"),
            "last_decision_point_s": report.get("last_decision_point_s"),
            "void_reasons": report.get("void_reasons", []),
        }, allow_nan=False), flush=True)
        return int(report["void"] or bool(schedule.trials and not execution["scored_trials"]))
    finally:
        backend.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workbench", type=Path, required=True)
    parser.add_argument("--resources", type=Path, required=True)
    parser.add_argument("--session-seed", "--seed", type=int, required=True,
                        help="Seed for the full QTE schedule")
    parser.add_argument("--profile", type=Path,
                        help=f"Profile JSON path (default is {QTE_DEFAULT_PROFILE})")
    parser.add_argument("--split", choices=("development", "held_out"), default="development")
    parser.add_argument("--frozen-controller-revision")
    parser.add_argument("--controller", default="null", help="null, legacy, free, or module:factory")
    parser.add_argument("--posture-library", type=Path, help="Posture JSON for --controller free")
    parser.add_argument("--primitives", type=Path, help="Model-derived ramp table for --controller free")
    parser.add_argument("--record-body-pose", action="store_true",
                        help="Save per-tick body poses for diagnostics")
    parser.add_argument("--build-revision", help="Build revision for a source archive")
    parser.add_argument("--controller-revision", help="Revision of the selected controller")
    parser.add_argument("--provenance-file", type=Path,
                        help="JSON revision record containing revision and controller_revision")
    parser.add_argument("--run-id")
    parser.add_argument("--platform-declaration", type=Path)
    args = parser.parse_args()
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
