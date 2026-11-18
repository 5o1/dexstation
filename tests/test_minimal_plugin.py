"""Exercise the uninstalled example through entry-point discovery and a fake session."""
import importlib
from importlib.metadata import EntryPoint
from pathlib import Path
import sys

from dexstation.runtime import plugins
from test_registries import entry_points
from test_session_compose import simulated

ROOT = Path(__file__).resolve().parents[1]


def test_example_loads_through_registry_in_fake_session(entry_points, simulated, monkeypatch, tmp_path):
    from dexstation.runtime import controller
    plugins.task_plugins()
    monkeypatch.setattr(plugins, '_TASKS', dict(plugins._TASKS))
    monkeypatch.setattr(plugins, '_discovered', plugins._discovered - {'dexstation.tasks'})
    monkeypatch.syspath_prepend(str(ROOT / 'examples/plugins/minimal_task/src'))
    monkeypatch.delitem(sys.modules, 'minimal_task', raising=False)
    entry_points['dexstation.tasks'] = [EntryPoint(name='minimal_task', value='minimal_task:entry', group='dexstation.tasks')]
    try:
        entry = plugins.task_plugin('minimal_task', required=True)
        assert entry is importlib.import_module('minimal_task').entry
        options = controller.CollectionOptions('sapien', 'udp', tmp_path / 'session', .04,
            task='minimal_task', rate_hz=50, arm_startup='none')
        session = controller.CollectionController(options)
        assert session.run()['ticks'] == 2
        status = session.status()['task']
        assert status['id'] == 'minimal_task'
        assert status['plugin_error'] is None
        assert status['cell_state']['hello']['message'] == 'Hello from a task plugin!'
    finally:
        sys.modules.pop('minimal_task', None)
