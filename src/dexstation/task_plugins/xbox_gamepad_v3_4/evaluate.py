"""Offline evaluation hook declared by task.json."""
import re

import numpy as np

from dexstation.contracts.versions import GAMEPAD_RECORDING_FORMAT
from dexstation.recording import episode as recording
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_eval import (
    false_triggers, score_step, summarize, task_instances,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import load_asset
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_tasks import load_tasks, task_steps

API_VERSION = 1


def evaluate_episode(path, tasks_path=None):
    """Read the recorded task layer and apply the legacy IK judgments."""
    episode = recording.read_episode(path)
    meta, _ = episode
    if episode.task is None or episode.task.format != GAMEPAD_RECORDING_FORMAT:
        raise ValueError(f'gamepad evaluation requires an {GAMEPAD_RECORDING_FORMAT} task layer')
    notes = [n['text'] for n in meta.get('operator_notes', [])]
    note = next((text for text in notes if text.startswith('IK autopilot task set')), '')
    match = re.match(r'IK autopilot task set (\S+) \((.+), sha256 ([0-9a-f]+)\)', note)
    doc = load_tasks(tasks_path or (match and match.group(2)))
    if match and not doc['sha256'].startswith(match.group(3)):
        raise ValueError('task set file differs from the one recorded in the episode note')

    rows = episode.task.rows
    times = np.array([row['sim_time_s'] for row in rows])
    signals = np.array([row['gamepad']['values'] if 'gamepad' in row else row['gamepad_signal']
                        for row in rows])
    asset = load_asset('xbox_one_s_controls.json')
    controls, axes = asset['controls'], asset['signal_axes']
    index = {task['id']: i for i, task in enumerate(doc['tasks'])}
    results, false_events, scored = [], [], []
    for cycle, task_id, start in task_instances(recording.read_input_events(path, meta=meta)):
        task_index = index[task_id]
        end = start + doc['tasks'][task_index]['duration']
        if start < times[0] or end + .5 > times[-1]:
            continue
        steps = task_steps(doc, task_index, start)
        window = (times >= start - .2) & (times <= end + .5)
        window_times, window_signals = times[window], signals[window]
        judgments = [score_step(step, steps, window_times, window_signals, controls, axes)
                     for step in steps]
        events = false_triggers(steps, window_times, window_signals, controls, axes, (start, end + .5))
        results.extend(dict(judgment, task=task_id, cycle=cycle) for judgment in judgments)
        false_events.extend(dict(event, task=task_id, cycle=cycle) for event in events)
        scored.append(dict(task=task_id, cycle=cycle, start=start, end=end))

    summary = summarize(results, false_events, task_count=len(scored))
    for task in scored:
        task_results = [result for result in results
                        if (result['task'], result['cycle']) == (task['task'], task['cycle'])]
        task.update(steps=len(task_results), success=sum(result['success'] for result in task_results),
                    false_triggers=sum((event['task'], event['cycle']) == (task['task'], task['cycle'])
                                       for event in false_events))
    summary.update(tasks_detail=scored, realtime=meta.get('realtime_metrics'), notes=notes,
                   clock=meta.get('session', {}).get('clock'), platform_validity=meta.get('platform_validity'))
    declaration = episode.task.meta.get('gamepad_signals', {}).get('gamepad', {})
    if 'layout_id' in declaration:
        summary['layout_id'] = declaration['layout_id']
    return summary, results, false_events


def evaluate(episode, *, tasks_path=None):
    return evaluate_episode(episode, tasks_path=tasks_path)
