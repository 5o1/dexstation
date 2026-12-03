#!/usr/bin/env python3
"""Build the station model and solve the free-assignment posture library."""

import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from dexstation.backends.gamepad_signals import asset_declarations
from dexstation.backends.sapien_physics import CollectionSapienBackend
from dexstation.control.joint_motion import load_profile
from dexstation.model.spec import pose_to_matrix
from dexstation.profiles.compose import compose, load_task, load_workbench
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel, HandModel, load_asset

from controls import ControlAsset
from verify_geometry import SceneGeometry, TriangleQueries, minimum_clearance


SIDES = ("left", "right")
PROFILE = ROOT / "src/dexstation/task_plugins/xbox_gamepad_v3_4/data/benchmark/profiles/qte-v3.json"


def save(path, record):
    path = Path(path)
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps(record, indent=2, allow_nan=False) + "\n")
    temp.replace(path)


def setup(output, resources):
    scene = compose(load_workbench("ar5_08_g20_bench_bimanual"), load_task("xbox_gamepad_v3_4"), "sapien", seed=0)
    legacy = load_asset("play_poses.json")
    spec = scene.spec
    if spec.name != legacy["scene"] or list(spec.gamepad.root_pose) != legacy["gamepad_root_pose"]:
        raise ValueError("G0: legacy scene identity or gamepad root pose differs")
    output.mkdir(parents=True, exist_ok=True)
    profile = json.loads(PROFILE.read_text())
    native = CollectionSapienBackend(scene, work_dir=output / "native", render=False,
                                    resource_root=resources, motion_profile=load_profile("station"))
    signals = asset_declarations(native.gamepad)
    assets = Path(resources) / "robotwin/full_controls"
    controls = ControlAsset(assets, signals, profile)
    arm = {side: ArmModel(spec, side) for side in SIDES}
    hand = {side: HandModel(spec, side) for side in SIDES}
    moving = {button.link for button in controls.buttons.values()} | controls.sticks
    geometry = SceneGeometry(spec, assets, TriangleQueries(output), arm, hand, moving)
    return native, legacy, profile, controls, geometry


def legacy_rest(output, resources):
    native, legacy, _, controls, geometry = setup(output, resources)
    records = []
    for side in SIDES:
        arm = geometry.arms[side]
        for mode in legacy["sides"][side]["modes"]:
            q = np.asarray(mode["arm_q"])
            target = pose_to_matrix(geometry.spec.gamepad.root_pose) @ mode["hand_in_gamepad"]
            ik = arm.solve(target, q)
            if (ik.error_m > 0.001 or ik.angle_deg > 0.5
                    or np.degrees(np.max(np.abs(ik.q - q))) > 0.5):
                raise ValueError(f"G2: {side} {mode['name']} did not recover its legacy wrist pose")
            fingers = mode["approach"]["away_fingers"]
            hand = geometry.hand(side, fingers, arm.hand_pose(ik.q))
            outer = geometry.arm(side, ik.q)
            solids = hand + outer
            comparisons = {
                "section5": minimum_clearance(solids, geometry.shell + geometry.environment),
                "shell_only": minimum_clearance(hand, geometry.shell),
                "all_pad_links": minimum_clearance(hand, tuple(
                    mesh for meshes in geometry.rest_controls.values() for mesh in meshes
                )),
                "environment_only": minimum_clearance(solids, geometry.environment),
            }
            record = dict(
                side=side, mode=mode["name"], g2_error_mm=ik.error_m * 1000,
                g2_rotation_deg=ik.angle_deg, g2_joint_change_deg=float(np.degrees(abs(ik.q - q)).max()),
                exact={k: asdict(v) for k, v in comparisons.items()},
                dense_rest_clearance_mm=mode["checks"]["dense_rest_clearance_mm"],
            )
            print(json.dumps(record), flush=True)
            records.append(record)
    assert native._ticks == 0
    report = dict(scene=geometry.spec.name, root_pose=list(geometry.spec.gamepad.root_pose),
                  legacy=records, asset_geometry_changes=controls.changes(),
                  environment=[mesh.name for mesh in geometry.environment])
    save(output / "legacy-rest.json", report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--resources", default=os.environ.get("XBOX_GAMEPAD_PHYSICS_RESOURCES"),
                        type=Path, required="XBOX_GAMEPAD_PHYSICS_RESOURCES" not in os.environ)
    parser.add_argument("--legacy-rest", action="store_true", required=True)
    args = parser.parse_args()
    legacy_rest(args.out, args.resources)


if __name__ == "__main__":
    main()
