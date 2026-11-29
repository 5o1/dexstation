#!/usr/bin/env python3
"""Run and score one development QTE episode in station simulation."""

import argparse
import importlib
import importlib.metadata
import json
from pathlib import Path
import subprocess
from types import SimpleNamespace
from uuid import uuid4

import numpy as np

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.physical.evidence import PhysicalEvidence
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.generator import generate, load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.runner import NullController, run_qte_episode
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.score import score_trials


ROOT = Path(__file__).resolve().parents[3]
PLUGIN = ROOT / "src/dexstation/task_plugins/xbox_gamepad_v3_4"


def save(path, record):
    path.write_text(json.dumps(record, indent=2, allow_nan=False) + "\n")


def asset_declarations(gamepad):
    state = gamepad.gamepad_state()
    # The installed release exposes the declaration on the signal controller
    # owned by the loaded handle, and exposes the same capability mask in state.
    source = gamepad._signal_controller
    channels = source.available_channels
    if callable(channels):
        channels = channels()
    channels = tuple(channels)
    if set(channels) != {name for name, available in zip(CHANNELS, state.available_mask) if available}:
        raise ValueError("asset channel declaration disagrees with the loaded state mask")
    radial_groups = {tuple(group.channels): group.neutral_epsilon for group in source.radial_groups}
    neutral = {"ls": radial_groups[CHANNELS[:2]], "rs": radial_groups[CHANNELS[2:4]]}
    return state.layout_id, channels, neutral


def make_controller(selector):
    if selector == "null":
        return NullController()
    module, sep, name = selector.partition(":")
    if not sep or not module or not name:
        raise ValueError("controller must be null, legacy, or module:factory")
    return getattr(importlib.import_module(module), name)()


def run(args):
    from dexstation.backends.sapien_physics import CollectionSapienBackend
    from dexstation.contracts.takeover import FakeTakeover
    from dexstation.control.joint_motion import load_profile as motion_profile
    from dexstation.control.workspace_limits import load_limits
    from dexstation.profiles.compose import compose, load_task, load_workbench
    from dexstation.runtime.controller import ControlGate

    legacy = args.controller == "legacy"
    controller = None if legacy else make_controller(args.controller)
    revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    declaration = None if args.platform_declaration is None else json.loads(args.platform_declaration.read_text())
    args.output.mkdir(parents=True, exist_ok=False)
    scene = compose(load_workbench(args.workbench), load_task(PLUGIN / "data/task.json"), "sapien", seed=0)
    backend = CollectionSapienBackend(scene, work_dir=args.output / "physics", render=False,
                                      motion_profile=motion_profile("station"),
                                      environment_collisions=True, gamepad_collisions=True,
                                      resource_root=args.resources)
    try:
        contract, channels, neutral = asset_declarations(backend.gamepad)
        profile = load_profile(channels, args.profile)
        schedule = generate(args.seed, profile, "development")
        if schedule.start_pose != "composed_scene_home":
            raise ValueError("the station adapter supports only the composed scene home pose")
        if legacy:
            from dexstation.runtime.controller import flatten_observation
            from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.legacy import make_legacy_controller

            controller = make_legacy_controller(scene, backend, end_s=schedule.end_s,
                                                flatten=flatten_observation)
        run_id = args.run_id or str(uuid4())
        limits = load_limits(scene.limits_path, scene).with_task_keep_out(scene.task["keep_out"])
        evidence = PhysicalEvidence(backend, args.output)
        save(args.output / "profile.json", profile.record)
        save(args.output / "schedule.json", schedule.to_record())
        save(args.output / "provenance.json", {
            "run_id": run_id,
            "revision": revision,
            "specification": "docs/benchmark/qte-benchmark.md",
            "scorer": "benchmark/qte/score.py",
            "generator": schedule.version,
            "controller": args.controller,
            "controller_revision": revision if args.controller in ("null", "legacy") else args.controller_revision,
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
            "workbench": str(args.workbench.resolve()),
            "resources": str(args.resources.resolve()),
            "scene_seed": 0,
        })
        with (args.output / "admission.jsonl").open("w") as decisions:
            session = SimpleNamespace(control_log=decisions, writer=None, last_sim_time_s=0.0)
            gate = ControlGate(scene, backend, session, limits, FakeTakeover())
            backend.motion.admission = gate.admit_targets
            execution = run_qte_episode(schedule, backend, controller, evidence)
        if legacy:
            save(args.output / "legacy-actuation.json", controller.actuation_record())

        raw = np.load(args.output / "signals.npy", mmap_mode="r")[:evidence.count]
        evidence_reasons = [] if execution["evidence_complete"] else ["incomplete_execution_evidence"]
        report = score_trials(
            raw[:, 0], raw[:, 1:], contract, schedule.trials, neutral,
            inventory=channels, recording_end=schedule.end_s, run_id=run_id,
            platform_declaration=declaration, deliveries=execution["deliveries"],
            evidence_reasons=evidence_reasons,
        )
        if not report["void"]:
            report["split"] = schedule.split
            report["profile_id"] = schedule.profile_id
            for outcome in report["trials"] + report["condition_counts"]:
                outcome["condition"]["start_pose"] = schedule.start_pose
        save(args.output / "score.json", report)
        print(json.dumps({
            "run_id": run_id,
            "output": str(args.output.resolve()),
            "void": report["void"],
            "recorded_samples": evidence.count,
            "trial_statuses": [outcome["flags"] for outcome in report.get("trials", [])],
            "wrong_control_edges": sum(len(outcome["diagnostics"]["wrong_control_edges"])
                                       for outcome in report.get("trials", [])),
            "recording_end_s": report.get("recording_end_s"),
            "last_decision_point_s": report.get("last_decision_point_s"),
            "void_reasons": report.get("void_reasons", []),
        }, allow_nan=False), flush=True)
        return int(report["void"])
    finally:
        backend.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workbench", type=Path, required=True)
    parser.add_argument("--resources", type=Path, required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--profile", type=Path)
    parser.add_argument("--controller", default="null", help="null, legacy, or module:factory")
    parser.add_argument("--controller-revision", help="Required for an external controller")
    parser.add_argument("--run-id")
    parser.add_argument("--platform-declaration", type=Path)
    args = parser.parse_args()
    if args.controller not in ("null", "legacy") and not args.controller_revision:
        parser.error("--controller-revision is required for an external controller")
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
