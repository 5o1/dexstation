"""Xbox gamepad task hooks; importing this package does not load physics assets."""
API_VERSION = 1
ACTIONS = {}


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
