"""Xbox gamepad task hooks; importing this package does not load physics assets."""
API_VERSION = 1
ACTIONS = {}


def cell_state(task):
    from .qte_state import project

    channels = task.get('channels', {})
    result = {'signals': {name: value for name, value in channels.items() if name != 'qte_clock'}}
    qte = project(channels.get('qte_clock'))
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


def _register_qte_clock():
    from dexstation.backends.channel_types import ChannelType, register_channel_type
    from dexstation.runtime.plugins import lazy_factory

    register_channel_type(ChannelType('xbox_qte_clock_v1', ((2,), 'int64', 'ticks'),
        lazy_factory(__name__ + '.qte_state', 'observe_clock')))


_register_qte_clock()
