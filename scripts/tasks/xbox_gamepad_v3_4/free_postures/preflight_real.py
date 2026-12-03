#!/usr/bin/env python3
"""Compile every streamed free-controller arm path with the station writer model."""

import argparse
from collections import Counter
from itertools import count, permutations
import json
from pathlib import Path

from dexstation.contracts.versions import ROLLOUT_SCHEMA
from dexstation.control.joint_motion import load_profile
from dexstation.control.rollout_preflight import RolloutError, compile_rollout
from dexstation.profiles.compose import compose, load_task, load_workbench
from dexstation.runtime.controller import load_control_limits, require_control_limits
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import DEFAULT_LIBRARY, SIDES, load_library
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.motion import (
    ArmModel, RESTING_STATES, StreamingArm, prepare_play_pose, scene_geometry,
)

CONTROL_HZ = 60
SETTLE_MARGIN_MS = 200
BAND_DEG = .01


def poll_ms(index):
    return (1000 * index + CONTROL_HZ - 1) // CONTROL_HZ


def stream_rollout(spec, library, side, arm, poses, origin, destination):
    data = library.sides[side]
    stream = StreamingArm(arm, data, poses, library.arm_speed_deg_s, library.settle_s)
    if origin != 'home':
        stream.target = poses[origin].q.copy()
        stream.posture = stream.away_posture = origin
        stream.staging_fingers = False
        stream.switch(destination, 0.)

    seed = {name + '_arm': list(getattr(spec, name + '_arm').home_q) for name in SIDES}
    part = side + '_arm'
    seed[part] = stream.target.tolist()
    segments = []
    for index in count():
        stamp = poll_ms(index)
        # The streamer emits its final target throughout its settle phase.
        # Command echo ends that phase here; the compiler models actual slew.
        stream.measured = stream.target.copy()
        stream.advance(stamp / 1000)
        segments.append(dict(seed, start_ms=stamp, **{part: stream.target.tolist()}))
        if stream.state in RESTING_STATES:
            break
    rollout = dict(schema=ROLLOUT_SCHEMA, time_base='relative_ms', arm_units='rad',
                   duration_ms=poll_ms(index + 1), segments=segments)
    return rollout, seed


def preflight(scene, library):
    limits, status = load_control_limits(scene)
    require_control_limits(status)
    profile = load_profile('station')
    geometry = scene_geometry(scene.spec, library)
    results = []
    for side, data in library.sides.items():
        arm = ArmModel(scene.spec, side)
        poses = {name: prepare_play_pose(arm, geometry, posture) for name, posture in data.postures.items()}
        paths = [('home', data.neutral), *permutations(poses, 2)]
        for origin, destination in paths:
            rollout, seed = stream_rollout(scene.spec, library, side, arm, poses, origin, destination)
            result = dict(id=f'{side}:{origin}->{destination}', target_count=len(rollout['segments']),
                          duration_ms=rollout['duration_ms'])
            try:
                _, warnings, _ = compile_rollout(rollout, seed, scene=scene, limits=limits, profile=profile,
                                                settle_margin_ms=SETTLE_MARGIN_MS, band_deg=BAND_DEG)
            except RolloutError as error:
                result.update(ok=False, error=dict(code=error.code, message=str(error), details=error.details),
                              warning_counts=None, warning_counts_reason='Compiler stopped on a rollout error')
            else:
                result.update(ok=True, warning_counts=dict(Counter(row['code'] for row in warnings)))
            results.append(result)
    return dict(library=str(library.path), library_sha256=library.sha256, control_hz=CONTROL_HZ,
                writer_profile=profile['name'], writer_arm=profile['arm'], settle_margin_ms=SETTLE_MARGIN_MS,
                band_deg=BAND_DEG, paths=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='Path to the JSON report')
    parser.add_argument('--library', type=Path, default=DEFAULT_LIBRARY)
    args = parser.parse_args()
    scene = compose(load_workbench('ar5_08_g20_bench_bimanual'), load_task('xbox_gamepad_v3_4'),
                    'sapien', seed=1)
    result = preflight(scene, load_library(args.library))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    failed = sum(not path['ok'] for path in result['paths'])
    print(f'{len(result["paths"])} paths, {failed} rollout errors. Report {args.output}')


if __name__ == '__main__':
    main()
