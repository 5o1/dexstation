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


def _extend_gamepad_observer():
    from . import gamepad_types

    # Task activation registers this observer. Keep its recorded values and
    # metadata intact while using the observation boundary for QTE status.
    original = gamepad_types._observe_gamepad

    def observe(backend, obj, channel, raw):
        from .qte_state import observe_clock

        values = original(backend, obj, channel, raw)
        observe_clock(backend)
        return values

    gamepad_types._observe_gamepad = observe


_extend_gamepad_observer()
