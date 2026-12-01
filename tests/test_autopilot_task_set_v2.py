"""game_combos_v2 adds a lead-in and runs tasks back to back."""
from decimal import Decimal
import json
from pathlib import Path

from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_tasks import load_tasks

DATA = Path(__file__).resolve().parents[1] / 'src/dexstation/task_plugins/xbox_gamepad_v3_4/data/autopilot'


def test_v2_shifts_v1_tasks_and_sets_a_zero_gap():
    v1 = json.loads((DATA / 'game_combos_v1.json').read_text())
    v2 = load_tasks(DATA / 'game_combos_v2.json')  # validates the schema
    assert v2['gap_s'] == 0 and v1['gap_s'] == 3.5
    for task in v1['tasks']:
        assert task['steps'][0]['t'] == 0.5
        task['duration'] = float(Decimal(str(task['duration'])) + Decimal('1.5'))
        for step in task['steps']:
            step['t'] = float(Decimal(str(step['t'])) + Decimal('1.5'))
    assert v2['tasks'] == v1['tasks']
    assert all(task['steps'][0]['t'] == 2.0 for task in v2['tasks'])
    assert v2['name'] == 'game_combos_v2'
