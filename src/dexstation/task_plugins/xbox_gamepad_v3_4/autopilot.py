"""Registered IK source adapter declared by task.json."""
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import IkAutopilotSource

API_VERSION = 1


def validate_options(options):
    if options.autopilot_tasks is None:
        raise ValueError('the IK autopilot needs a task set')


def make_source(context):
    external = getattr(context.options, 'autopilot_external_clock', None)
    if external is not None:
        return IkAutopilotSource(context.spec, context.options.autopilot_tasks,
                                 scene=context.scene, external_clock=external)
    return IkAutopilotSource(context.spec, context.options.autopilot_tasks, scene=context.scene)
