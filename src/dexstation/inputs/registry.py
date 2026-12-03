"""Input source factories and the capabilities consumed by orchestration."""
from collections.abc import Mapping
from copy import deepcopy
from dataclasses import dataclass, field
import re
from typing import Callable

from dexstation.config.defaults import CLOCK_OPTION, LEGACY_CLOCK_NOTE
from dexstation.runtime.plugins import discover_plugins, lazy_factory, register_group, task_sources


@dataclass(frozen=True)
class SourceCapabilities:
    clock: str = 'wall'
    hardware_lease: bool = False
    teleop_calibration: bool = False
    motion_profile: str = 'legacy'
    real_robot_mirror: bool = False
    task_declared: bool = False
    latest_input: bool = False
    replay: bool = False
    ros_topics: bool = False
    input_chain: bool = False
    health_gate: bool = False
    glove_recording: bool = False
    flattened_observation: bool = False
    task_set_option: str | None = None

    default_clock: str | None = None
    async_realtime: bool = False

    def __post_init__(self):
        if self.default_clock is None:
            # Existing source plugins declare their input time domain.
            object.__setattr__(self, 'default_clock', {'wall': 'realtime', 'simulation': 'lockstep'}.get(self.clock))


@dataclass(frozen=True)
class SourceEntry:
    name: str
    factory: Callable
    capabilities: SourceCapabilities = SourceCapabilities()
    validate: Callable | None = None
    api_order: int = 100
    modes: tuple[str, ...] = field(kw_only=True)
    requires: Mapping[str, list[str] | bool] | None = None

    @property
    def requires_linkerta_can(self):
        return (self.requires or {}).get('linkerta_can', False)

    @property
    def required_workbenches(self):
        return (self.requires or {}).get('workbench', [])


@dataclass
class SourceContext:
    options: object
    spec: object
    mapper: object
    scene: object
    profile: object
    replay_episode: object = None
    replay_meta: object = None
    initial: object = None
    geometry_provider: object = None
    topics: object = None
    recording: object = None
    task_options: dict = field(init=False)

    def __post_init__(self):
        self.task_options = deepcopy(getattr(self.options, 'task_options', {}))


_ENTRIES = {}


def validate_source_entry(entry):
    if not isinstance(entry, SourceEntry) or not isinstance(entry.name, str) or not entry.name.strip() or not callable(entry.factory):
        raise ValueError('source entry needs a name and callable factory')
    if not isinstance(entry.capabilities, SourceCapabilities) or entry.capabilities.clock not in ('wall', 'simulation'):
        raise ValueError('source capabilities need a wall or simulation clock')
    if entry.capabilities.default_clock not in CLOCK_OPTION['values']:
        raise ValueError('source default clock must be lockstep or realtime')
    if entry.validate is not None and not callable(entry.validate):
        raise ValueError('source validator must be callable')
    if type(entry.api_order) is not int:
        raise ValueError('source API order must be an integer')
    if not isinstance(entry.modes, tuple) or not entry.modes or any(not isinstance(mode, str) or not mode.strip() for mode in entry.modes):
        raise ValueError('source modes must be a nonempty tuple of mode IDs')
    if entry.requires is not None and (not isinstance(entry.requires, Mapping) or set(entry.requires) - {'workbench', 'linkerta_can'}):
        raise ValueError('source requires supports workbench and linkerta_can')
    if type(entry.requires_linkerta_can) is not bool:
        raise ValueError('source requires.linkerta_can must be a boolean')
    required = entry.required_workbenches
    if not isinstance(required, list) or any(not isinstance(wb, str) or not re.fullmatch(r'[a-z][a-z0-9_]*', wb) for wb in required):
        raise ValueError('source requires.workbench must be a list of workbench IDs')


def register_source(entry):
    validate_source_entry(entry)
    if entry.name in _ENTRIES:
        raise ValueError(f'source already registered: {entry.name}')
    _ENTRIES[entry.name] = entry


def register_task_sources():
    for entry in task_sources():
        if entry.name not in _ENTRIES:
            register_source(entry)


def source_entries(*, api=False, mode=None, lineage=None):
    register_task_sources()
    discover_plugins('dexstation.sources')
    entries = tuple(entry for entry in _ENTRIES.values()
                    if (mode is None or mode in entry.modes) and
                    (lineage is None or source_supports_workbench(entry, lineage)))
    return tuple(sorted(entries, key=lambda e: e.api_order)) if api else entries


def source_names(*, api=False, mode=None, lineage=None):
    return tuple(e.name for e in source_entries(api=api, mode=mode, lineage=lineage))


def get_source(name):
    try:
        return next(entry for entry in source_entries() if entry.name == name)
    except StopIteration:
        raise ValueError(f'unknown collection source: {name}') from None


def source_capabilities(name):
    return get_source(name).capabilities


class SourceModeError(ValueError):
    code = 'source_mode_incompatible'


def validate_source_mode(name, mode):
    entry = get_source(name)
    if mode not in entry.modes:
        raise SourceModeError(f'Source {name!r} is not compatible with mode {mode!r}.')
    return entry


class SourceWorkbenchError(ValueError):
    code = 'source_workbench_incompatible'


def source_supports_workbench(entry, lineage):
    required = entry.required_workbenches
    return not required or any(identifier in required for identifier in lineage)


def validate_source_workbench(entry, lineage):
    if not source_supports_workbench(entry, lineage):
        required = ', '.join(entry.required_workbenches)
        raise SourceWorkbenchError(
            f'Source {entry.name!r} requires one of [{required}] in requires.workbench. '
            f'Workbench {lineage[0]!r} does not satisfy that lineage requirement.')


def resolve_clock(source, mode, clock=None, realtime=None):
    if realtime is not None and type(realtime) is not bool:
        raise ValueError('realtime must be a boolean')
    if clock is not None and clock not in CLOCK_OPTION['values']:
        raise ValueError('clock must be lockstep or realtime')
    note = LEGACY_CLOCK_NOTE if realtime is not None else None
    if mode not in CLOCK_OPTION['modes']:
        if clock not in (None, 'realtime'):
            raise ValueError(f'clock is fixed to realtime in {mode}')
        return 'realtime', note
    return clock or ('lockstep' if note else source.default_clock), note

def validate_source(options):
    from dexstation.backends.registry import get_backend
    entry = validate_source_mode(options.source, get_backend(options.backend).modes[0])
    if entry.validate:
        entry.validate(options)
    return entry


def _require_replay(options):
    if getattr(options, 'rollout', None) is not None:
        if options.loop_replay or options.replay:
            raise ValueError('Invalid certified replay options.')
        return
    if options.backend == 'real':
        raise ValueError('Real replay requires a certified rollout.')
    if options.replay is None:
        raise ValueError('--replay is required')


register_source(SourceEntry('ros2', lazy_factory('dexstation.inputs.factories', 'ros2'),
    SourceCapabilities(default_clock='realtime', hardware_lease=True, teleop_calibration=True, motion_profile='station',
        real_robot_mirror=True, latest_input=True, ros_topics=True, input_chain=True, health_gate=True, glove_recording=True), api_order=0,
    modes=('simulation', 'real_robot'), requires={'linkerta_can': True}))
register_source(SourceEntry('udp', lazy_factory('dexstation.inputs.factories', 'udp'),
    SourceCapabilities(default_clock='realtime', teleop_calibration=True, motion_profile='station', latest_input=True), api_order=2,
    modes=('simulation', 'real_robot')))
register_source(SourceEntry('replay', lazy_factory('dexstation.inputs.factories', 'replay'),
    SourceCapabilities(clock='simulation', replay=True, default_clock='lockstep'), validate=_require_replay, api_order=1,
    modes=('simulation', 'real_robot')))
register_group('dexstation.sources', register_source)
