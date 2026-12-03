"""Device-free task and source for session option integration tests."""
from copy import deepcopy
import json
from types import SimpleNamespace

from dexstation.contracts.profiles import EMPTY_TASK
from dexstation.inputs.registry import SourceCapabilities, SourceEntry
from dexstation.runtime.health import InputHealth
from dexstation.runtime.plugins import TaskPlugin, register_task, task_plugins


TASK = 'option_fixture'
SOURCE = 'option_fixture_source'
DECLARATIONS = {
    'strategy': dict(type='enum', values=['steady', 'quick'], default='steady',
                     label='Strategy', sources=[SOURCE], modes=['simulation']),
    'attempts': dict(type='integer', minimum=1, maximum=5, default=2,
                     label='Attempts', sources=[SOURCE], modes=['simulation']),
    'gain': dict(type='number', minimum=0, default=0.5,
                 label='Gain', sources=[SOURCE], modes=['simulation']),
    'enabled': dict(type='boolean', default=False,
                    label='Enabled', sources=[SOURCE], modes=['simulation']),
    'annotation': dict(type='string', default='', label='Annotation',
                       sources=[SOURCE], modes=['simulation']),
    'alternate': dict(type='boolean', default=True, label='Alternate',
                      sources=['udp'], modes=['simulation']),
    'physical': dict(type='boolean', default=True, label='Physical',
                     sources=[SOURCE], modes=['real_robot']),
}


class FixtureSource:
    decode_errors = 0

    def __init__(self, options):
        self.health = InputHealth()
        self.options = options

    def poll(self, now):
        return []

    def drain_events(self):
        return []

    def boundary(self):
        return [], 0

    def close(self):
        pass

    def status_fields(self):
        return {'fixture_source_options': self.options}


def make_source(context):
    return FixtureSource(context.task_options)


def echo_options(context, params):
    return context.task_options


def register_fixture(directory):
    task_plugins()
    profile = dict(deepcopy(EMPTY_TASK), id=TASK, title='Session options fixture',
                   recording={'format': 'option-fixture-test'}, session_options=DECLARATIONS,
                   sources=[{'id': SOURCE, 'module': 'fixture_source'}],
                   actions={'echo_options': {'plugin': 'echo_options', 'while_recording': 'allowed'}})
    directory.mkdir(exist_ok=True, parents=True)
    (directory / 'task.json').write_text(json.dumps(profile))
    hook = SimpleNamespace(ACTIONS={'echo_options': echo_options})
    entry = SourceEntry(SOURCE, make_source, SourceCapabilities(clock='simulation', task_declared=True),
                        modes=('simulation',))
    register_task(TaskPlugin(TASK, hook, directory, directory, (entry,),
                             modules={'fixture_source': hook}))
