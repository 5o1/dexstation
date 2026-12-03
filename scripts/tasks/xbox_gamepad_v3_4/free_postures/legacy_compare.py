"""Station Phase D comparison with the paths streamed by the legacy controller."""

import argparse
from itertools import permutations, product
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from dexstation.profiles.compose import compose, load_task, load_workbench
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel, GamepadGeometry, load_asset
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import IkAutopilotSource, _arc_length
from solve import save


def statistics(values):
    return dict(max_s=max(values), median_s=float(np.median(values))) if values else dict(max_s=None, median_s=None)


def compare(library):
    legacy = load_asset("play_poses.json")
    workbench, task = legacy["scene"].split("/")
    scene = compose(load_workbench(workbench), load_task(task), "sapien", seed=0)
    spec = scene.spec
    if list(spec.gamepad.root_pose) != legacy["gamepad_root_pose"] or spec.name != library["scene"]:
        raise ValueError("comparison scene differs from the recorded legacy scene")
    motion = library["motion"]
    speed, settle = motion["arm_speed_deg_s"], motion["settle_s"]
    results = {}
    for side, legacy_side in legacy["sides"].items():
        arm = ArmModel(spec, side)
        shim = SimpleNamespace(arms={side: arm}, geometry=GamepadGeometry(spec))
        poses = [IkAutopilotSource._prepare_mode(shim, side, i, p) for i, p in enumerate(legacy_side["modes"])]
        new = library["sides"][side]
        new_targets = [p for p in new["postures"] if p["id"] != new["neutral"]]
        switches = new["switch_s"]
        by_group = {p["name"]: [
            q["id"] for q in new_targets if any(e["control"] in p["controls"] for e in q["reach"])
        ] for p in poses}
        pairs = []
        for a, b in permutations(poses, 2):
            direct = [a["play_q"], b["play_q"]]
            staged = [a["play_q"], *a["retreat"], *b["descent"]]
            degrees = np.degrees(np.abs(b["play_q"] - a["play_q"]))
            direct_s = float(_arc_length(np.asarray(direct))[-1]) / speed
            streamed = float(_arc_length(np.asarray(staged))[-1]) / speed
            corresponding = [switches[p][q] for p, q in product(by_group[a["name"]], by_group[b["name"]])]
            pairs.append(dict(start=a["name"], end=b["name"], joint_delta_deg=degrees.tolist(),
                              direct_transit_s=direct_s, direct_switch_s=direct_s + settle,
                              legacy_transit_s=streamed, legacy_switch_s=streamed + settle,
                              new_target_switches_s=corresponding, new_summary=statistics(corresponding)))
        old_home = {}
        for p in poses:
            staged = [arm.home, *p["descent"]]
            value = float(_arc_length(np.asarray(staged))[-1]) / speed + settle
            old_home[p["name"]] = dict(from_home_s=value, to_home_s=value)
        target_ids = [p["id"] for p in new_targets]
        new_pairs = [dict(start=a, end=b, switch_s=switches[a][b], model=new["paths"][a][b]["model"])
                     for a, b in permutations(target_ids, 2)]
        results[side] = dict(
            existing_modes=pairs, new_target_pairs=new_pairs, old_home_routes=old_home,
            new_home_to_neutral_s=switches["home"][new["neutral"]],
            new_neutral_routes={
                p: dict(from_neutral_s=switches[new["neutral"]][p], to_neutral_s=switches[p][new["neutral"]])
                for p in target_ids
            },
            direct_legacy=statistics([r["direct_switch_s"] for r in pairs]),
            streamed_legacy=statistics([r["legacy_switch_s"] for r in pairs]),
            new_targets=statistics([r["switch_s"] for r in new_pairs]),
        )
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("library", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    library = json.loads(args.library.read_text())
    if any(s.get("status") == "pending" for s in library["sides"].values()):
        parser.error("Phase D requires both verified sides")
    save(args.output, compare(library))


if __name__ == "__main__":
    main()
