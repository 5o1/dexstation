"""Adapt the free-assignment source to the lockstep QTE runner."""

from ...free_autopilot.library import load_library
from ...free_autopilot.release import EventRelease
from ...free_autopilot.source import FreeAutopilotSource
from .decode import PRESS_POINT, asset_stick_neutral


class _FreeController:
    def __init__(self, source, flatten):
        self.source, self.flatten = source, flatten

    def deliver(self, cues, *, origin_s):
        self.source.deliver(cues, origin_s=origin_s)

    def observe(self, observation):
        self.source.observe(self.flatten(observation))

    def poll(self, now):
        return self.source.poll(now)

    def finish(self, now):
        self.source.finish(now)


def make_free_controller(scene, backend, *, end_s, flatten, library_path, decisions_path, control_hz,
                         trigger_press_point=PRESS_POINT):
    library = load_library(library_path)
    feedback = EventRelease(trigger_press_point) if getattr(library.primitives, "timed", False) else None
    encoder = getattr(getattr(backend, "gamepad", None), "_signal_controller", None)
    stick_neutral = asset_stick_neutral(encoder) if encoder is not None else None
    source = FreeAutopilotSource(scene.spec, library, scene=scene, decisions_path=decisions_path,
                                control_hz=control_hz, feedback=feedback, stick_neutral=stick_neutral)
    return _FreeController(source, flatten)
