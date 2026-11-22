"""Re-score saved station signals/results without a backend or an active session.

Usage: PYTHONPATH=src python scripts/tasks/xbox_gamepad_v3_4/rescore_autopilot.py
    RECORDING --output OUTPUT [--tasks TASKS_JSON] [--controls CONTROLS_JSON]

signals.npy contains [absolute simulation seconds, SDL3 channels...]. results.json
identifies the complete scored steps (and their task indices); arm_states.json
contains {t, side, state} samples. Arm state at a start is the last sample at or
before that start, with the last duplicate sample winning, as in the station poll.
"""
import argparse
from bisect import bisect_right
from collections import defaultdict
import hashlib
import json
from pathlib import Path

import numpy as np

from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_eval import (
    FAILURE_CATEGORIES, _score_signal, false_triggers, score_step, summarize,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_tasks import load_tasks, task_steps


def comparison(old, new):
    failures = {code: dict(ready=0, arm_not_ready=0) for code in FAILURE_CATEGORIES}
    for r in new:
        if not r['success']:
            failures[r['failure']]['arm_not_ready' if r['arm_not_ready'] else 'ready'] += 1
    return dict(steps=len(new), old_success=sum(r['success'] for r in old),
                new_success=sum(r['success'] for r in new), failures=failures,
                changed=[dict(step=b['step'], start=b['start'], old_success=a['success'],
                              new_success=b['success'], failure=b['failure'], arm_not_ready=b['arm_not_ready'])
                         for a, b in zip(old, new) if a['success'] != b['success']])


def rescore(recording, output, tasks_path, controls_path):
    old = json.loads((recording / 'results.json').read_text())
    samples = np.load(recording / 'signals.npy', allow_pickle=False)
    times, signals = samples[:, 0], samples[:, 1:]
    states = defaultdict(list)
    for row in json.loads((recording / 'arm_states.json').read_text()):
        states[row['side']].append((row['t'], row['state']))
    # Python's stable sort preserves the final station sample at duplicate times.
    for rows in states.values():
        rows.sort(key=lambda row: row[0])
    state_times = {side: [r[0] for r in rows] for side, rows in states.items()}
    doc = load_tasks(tasks_path)
    asset = json.loads(controls_path.read_text())
    batches = {}
    new, events = [], []
    for previous in old:
        ti, si = map(int, previous['step'].split('.'))
        start = previous['start'] - doc['tasks'][ti]['steps'][si]['t']
        # Round only the batch identity, never the scoring times.
        key = (ti, round(start, 6))
        if key not in batches:
            steps = task_steps(doc, ti, start)
            end = start + doc['tasks'][ti]['duration']
            inside = (times >= start - .2) & (times <= end + .5)
            batches[key] = (steps, times[inside], signals[inside])
            events.extend(dict(e, task=doc['tasks'][ti]['id'], task_start=start)
                          for e in false_triggers(steps, times[inside], signals[inside], asset['controls'],
                                                  asset['signal_axes'], (start, end + .5)))
        steps, bt, bs = batches[key]
        target = steps[si]
        rows = states[target.hand]
        index = bisect_right(state_times[target.hand], target.start) - 1
        if index < 0:
            raise ValueError(f'No recorded arm state at step start: {target.key} {target.start}')
        legacy = _score_signal(target, steps, bt, bs, asset['controls'], asset['signal_axes'])
        if legacy['success'] != previous['success']:
            raise ValueError(f'Existing checks do not reproduce saved success: {target.key} {target.start}')
        result = score_step(target, steps, bt, bs, asset['controls'], asset['signal_axes'], arm_state=rows[index][1])
        result.update(task=previous.get('task', doc['tasks'][ti]['id']))
        new.append(result)
    paths = [recording / name for name in ('signals.npy', 'results.json', 'arm_states.json')]
    paths += [tasks_path, controls_path, Path(__file__),
              Path(__file__).resolve().parents[3] / 'src/dexstation/task_plugins/xbox_gamepad_v3_4/autopilot_eval.py']
    report = dict(recording=str(recording), legacy_success_reproduced=True, first80=comparison(old[:80], new[:80]),
                  full=comparison(old, new), summary=summarize(new, events, task_count=len(batches)),
                  sha256={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths})
    output.mkdir(parents=True, exist_ok=True)
    for name, value in [('results', new), ('false_events', events), ('comparison', report)]:
        (output / f'{name}.json').write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
    print(json.dumps({k: report[k] for k in ('first80', 'full')}, indent=2))
    return report


def main():
    plugin = Path(__file__).resolve().parents[3] / 'src/dexstation/task_plugins/xbox_gamepad_v3_4'
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--tasks', type=Path, default=plugin / 'data/autopilot/game_combos_v1.json')
    parser.add_argument('--controls', type=Path, default=plugin / 'assets/xbox_one_s_controls.json')
    args = parser.parse_args()
    rescore(args.recording, args.output, args.tasks, args.controls)


if __name__ == '__main__':
    main()
