"""Xbox gamepad task hooks; importing this package does not load physics assets."""
from dexstation.contracts.task_plugin import ActionContext, ReplayEvent

API_VERSION = 1
ACTIONS = {}


def replay_event(task: ActionContext, event: ReplayEvent, sim_time_s: float) -> None:
    from .qte_state import apply_replay_event

    if event['kind'].startswith('qte_'):
        apply_replay_event(task.backend, event, sim_time_s)


def replay_reset(task: ActionContext) -> None:
    from .qte_state import clear_projection

    clear_projection()


def cell_state(task):
    from .qte_state import project

    result = {'signals': task.get('channels', {})}
    qte = project()
    if qte is not None:
        result['qte'] = qte
    return result


def task_sets(data_directory, source=None):
    import json
    from pathlib import Path
    root = Path(data_directory)
    profile = json.loads((root / 'task.json').read_text())
    return sorted(str(path) for declaration in profile['sources']
        if source is None or declaration['id'] == source
        for path in root.glob(declaration.get('task_sets', '')) if path.is_file())
