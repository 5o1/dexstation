"""Adapt the free-assignment source to the lockstep QTE runner."""

from ...free_autopilot.library import load_library
from ...free_autopilot.source import FreeAutopilotSource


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


def make_free_controller(scene, backend, *, end_s, flatten, library_path, decisions_path, control_hz):
    library = load_library(library_path)
    source = FreeAutopilotSource(scene.spec, library, scene=scene, decisions_path=decisions_path,
                                control_hz=control_hz)
    return _FreeController(source, flatten)
