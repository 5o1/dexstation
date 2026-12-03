"""Selection rules shared by simulation, the station, and configuration APIs."""
from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol

from dexstation.contracts.profiles import recorded_cameras


@dataclass(frozen=True)
class TopicStamp:
    sim_time_s: float | None
    monotonic_ns: int


@dataclass(frozen=True)
class TopicSample:
    topic: str
    value: object
    stamp: TopicStamp


class TopicPublisher(Protocol):
    def publish(self, topic: str, value: object, *, stamp: TopicStamp | None = None) -> TopicSample: ...

    def subscribe(self, topic_or_pattern: str, callback: Callable[[TopicSample], None]) -> Callable[[], None]: ...


class RecordingRegistry(Protocol):
    def register_encoder(self, name: str, factory: object) -> None: ...


def select_cameras(catalog, recording, *, real=False):
    recording = recording or {}
    selected = {item['name']: item['fps'] for item in recording.get('cameras', ())}
    if real:
        return [dict(camera, recording_fps=selected[camera['name']]) for camera in catalog
                if camera['real'] and camera['name'] in selected]
    defaults = set() if recording.get('mode') == 'replace' else {
        camera['name'] for camera in recorded_cameras(catalog)}
    return [dict(camera, recording_fps=selected[name]) if name in selected else camera
            for camera in catalog if camera['sim'] or camera.get('auxiliary')
            if (name := camera['name']) in defaults or name in selected]
