#!/usr/bin/env python3
"""Station-only real-geometry probe; never run this on a compute-restricted host.

Compose the shipped workbench with the empty task, time an isolated cold/cache
build, and check initial, hand-in-table, and out-of-facing-range poses. Candidate
search uses existing FK/obstacle utilities, with the other arm and both hands
held at home. No backend, renderer, hardware, or service is started.
"""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import tempfile
import time

import numpy as np

from dexstation.control.workspace_limits import load_limits
from dexstation.profiles.compose import compose, load_task, load_workbench


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache-dir', type=Path,
                        help='new empty directory; default: leave a fresh temporary cache for inspection')
    parser.add_argument('--max-candidates', type=int, default=4096)
    args = parser.parse_args(argv)
    if args.max_candidates < 1:
        parser.error('--max-candidates must be positive')
    cache = args.cache_dir or Path(tempfile.mkdtemp(prefix='dexstation-limits-probe-'))
    if cache.exists() and any(cache.iterdir()):
        parser.error('--cache-dir must be empty for a controlled cold/cache comparison')
    bench = Path(__file__).resolve().parents[1]/'src/dexstation/examples/ar5_g20/data'
    scene = compose(load_workbench(bench), load_task('empty'), 'sapien', seed=17)
    timings = {}
    for label in ('cold_build_s', 'cached_build_s'):
        begin = time.perf_counter()
        limits = load_limits(scene.limits_path, scene, cache_dir=cache).with_task_keep_out(scene.task['keep_out'])
        timings[label] = time.perf_counter()-begin
    arms = {side: list(getattr(scene.spec, side+'_arm').home_q) for side in limits.robots}
    hands = {side: list(getattr(scene.spec, side+'_hand').home_q) for side in limits.robots}

    def checked(name, candidate):
        begin = time.perf_counter()
        report = limits.check(candidate, hands)
        return dict(name=name, arm_q=candidate, hand_q=hands,
                    check_s=time.perf_counter()-begin, report=asdict(report))

    results = [checked('initial', arms)]
    found = {}
    table = next(obstacle for obstacle in limits.obstacles if obstacle.name=='table')
    rng = np.random.default_rng(17)
    for index in range(args.max_candidates):
        for side, robot in limits.robots.items():
            bounds = limits.parameters['joint']['controller_soft_limits'][side]
            q = rng.uniform(np.radians(bounds['lower_deg']), np.radians(bounds['upper_deg']))
            parts, frames = robot.world(q, hands[side])
            candidate = dict(arms, **{side: q.tolist()})
            if 'hand_in_table' not in found and any(
                    np.any(table.signed_distances(points)<0) for kind, points in parts.values() if kind=='hand'):
                result = checked('hand_in_table', candidate)
                if any(v['side']==side and v['link'] in robot.hand_points and v['obstacle']=='table'
                       for v in result['report']['spatial']):
                    found['hand_in_table'] = result
            if 'outside_facing_range' not in found and any(
                    v.reason=='azimuth' for v in limits._angular(side, frames)):
                result = checked('outside_facing_range', candidate)
                if any(v['reason']=='azimuth' for v in result['report']['angular']):
                    found['outside_facing_range'] = result
        if len(found)==2:
            break
    results.extend(found.values())
    passed = results[0]['report']['ok'] and len(found)==2 and all(
        not result['report']['ok'] for result in found.values())
    print(json.dumps(dict(passed=passed, limits_path=str(scene.limits_path), cache_dir=str(cache),
                         cache_files=[str(p) for p in cache.glob('*.npy')], timings=timings,
                         candidates_per_side=index+1, results=results), indent=2))
    return 0 if passed else 1


if __name__=='__main__':
    raise SystemExit(main())
