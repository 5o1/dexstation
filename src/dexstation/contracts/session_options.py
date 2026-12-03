"""Validation shared by task profiles and the session-start API."""

from functools import cache
import json
from pathlib import Path

from dexstation.contracts.validation import _json_text, _validate


SESSION_OPTION_KEYS = (
    'backend', 'source', 'task', 'workbench', 'scene_variant', 'seed', 'rate_hz',
    'replay', 'loop_replay', 'autopilot_tasks', 'motion_profile', 'retarget',
    'duration', 'arm_startup', 'ros_topic_prefix', 'diagnostics', 'clock', 'task_options',
)


@cache
def _task_schema():
    return json.loads((Path(__file__).parent / 'schemas/task.schema.json').read_text())


def _validate_value(value, option, label):
    if option['type'] == 'enum':
        try:
            _json_text(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f'{label}: expected a JSON value') from exc
        # JSON has one numeric type, but booleans remain distinct from numbers.
        for choice in option['values']:
            if _json_equal(value, choice):
                return choice
        raise ValueError(f'{label}: invalid choice, expected one of {option["values"]!r}')
    schema = {key: option[key] for key in ('type', 'minimum', 'maximum') if key in option}
    _validate(value, schema, label=label)
    return value


def _json_equal(left, right):
    if isinstance(left, dict) and isinstance(right, dict):
        return left.keys() == right.keys() and all(_json_equal(left[key], right[key]) for key in left)
    if isinstance(left, list) and isinstance(right, list):
        return len(left) == len(right) and all(_json_equal(a, b) for a, b in zip(left, right))
    if isinstance(left, bool) or isinstance(right, bool):
        return type(left) is type(right) and left == right
    return left == right


def validate_task_options(declarations, *, sources=None):
    schema = _task_schema()
    _validate(declarations, schema['properties']['session_options'], schema, 'session_options')
    for name, option in declarations.items():
        label = f'session_options.{name}'
        if name in SESSION_OPTION_KEYS:
            raise ValueError(f'{label}: name is reserved by the session API')
        if sources is not None:
            unknown = set(option['sources']) - sources
            if unknown:
                raise ValueError(f'{label}.sources: unknown source IDs {sorted(unknown)}')
        _validate_value(option['default'], option, f'{label}.default')


def resolve_task_options(declarations, supplied, *, source, mode):
    if not isinstance(supplied, dict):
        raise ValueError('task_options must be an object')
    applicable = {name: option for name, option in declarations.items()
                  if source in option['sources'] and mode in option['modes']}
    for name in supplied:
        if name not in declarations:
            raise ValueError(f'Unknown task option {name!r}')
        if name not in applicable:
            raise ValueError(f'Task option {name!r} does not apply to source {source!r} in mode {mode!r}')
    return {name: _validate_value(supplied.get(name, option['default']), option, f'task_options.{name}')
            for name, option in applicable.items()}
