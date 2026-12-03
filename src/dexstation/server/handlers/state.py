"""Shared application state and response helpers for collection routes."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Callable, TextIO, TYPE_CHECKING
from collections import deque
import asyncio

from aiohttp import web, ClientSession
from dexstation.control.teleop_status import arm_input_status
from dexstation.contracts.services import Services, CanService, CameraService
from dexstation.contracts.profiles import primary_camera_name
from dexstation.server import app as server

if TYPE_CHECKING:
    from dexstation.contracts.profiles import RuntimeScene
    from dexstation.render.snapshots import SceneSnapshots


@dataclass
class AppState:
    """The mutable state formerly captured by make_app's closures."""
    manager: server.SessionManager
    services: Services
    can_system: CanService
    startup_code: dict
    root: Path
    pane_weights: dict
    scene: RuntimeScene
    camera: CameraService
    snapshots: SceneSnapshots
    glove_recorder: server.WebGloveRecording
    cookie: str
    remote_enabled: bool
    safety: dict
    stream: dict | None
    frame_row: dict
    client: ClientSession | None
    recent: deque
    revision: int
    audit: TextIO
    recording_lock: asyncio.Lock
    idle: server.IdleSession
    managed: bool
    frame_provider: Callable | None
    modes: object
    stop_control: object = None
    rollouts: object = None

    def current_scene(self, status):
        if self.manager.scene is not None and status.get('session_state') in ('starting', 'running', 'stopping'):
            return self.manager.scene
        return self.scene

    def snapshot(self):
        current=self.modes.status()
        if self.stop_control is not None and self.modes.active.id == 'real_robot' and self.manager.output:
            stop = self.stop_control.status
            if stop.get('session_id') == str(self.manager.output.absolute()):
                current['real_stop'] = stop.get('records', {})
                if stop.get('halted') and current.get('session_state') in ('running', 'starting'):
                    current['session_state'] = 'stopping'
        scene = self.current_scene(current)
        current['camera_declarations'] = list(scene.camera_catalog)
        current['simulation_main_camera'] = primary_camera_name(
            camera['name'] for camera in scene.camera_catalog if camera['sim'])
        current.setdefault('session_options', None)
        current.setdefault('task',dict(id=self.scene.task['id'],version=self.scene.task['version'],title=self.scene.task['title'],channels={},actions={},cell_state={},plugin_error=None))
        current.setdefault('workbench',scene.identity['workbench'])
        current.setdefault('takeover',{})
        current.setdefault('limits',dict(enabled=False,reason='limits not loaded'))
        current.setdefault('hardware_lease',dict(held=False,owner=None))
        current.setdefault('scene_check',dict(checked=False,reason='initial-state geometry check pending WP5'))
        if self.frame_provider:
            current.update(self.frame_provider())
        if self.stream and 'auxiliary_stream' in self.frame_row:
            current['auxiliary_stream'] = self.frame_row['auxiliary_stream']
        if self.frame_row and self.modes.active.id == 'simulation':
            for key in ('overlay','gamepad_signal','gamepad_mask','sim_time_s','arm_clamps','view'):
                if key in self.frame_row:current[key]=self.frame_row[key]
        current['arm_input'] = arm_input_status(current.get('input_health', {}))
        free=server.shutil.disk_usage(self.manager.root).free
        status=current.get('recording_status',{})
        episode_id = None
        if (output := self.manager.output) is not None and status.get('episode'):
            # The CLI's attached view serves status from a child directory.
            identifier = output.relative_to(self.manager.root) if output.is_relative_to(self.manager.root) else output.name
            episode_id = str(identifier).replace('/', '~') + '~' + status['episode']
        current.update(service_code=dict(self.startup_code), server_wall_time_ns=server.time.time_ns(), safety=self.safety, stream=current.get('stream') if self.frame_provider else self.stream, remote_control_enabled=self.remote_enabled,
            disk=dict(free_bytes=free,warning=free<server.DISK_MIN_BYTES),
            integrity=status.get('integrity') or dict(episode_id=None,state='pending',phase='idle',passed=None), recent_control_events=list(self.recent), revision=self.revision,
            scene_snapshot=self.snapshots.status(), glove_recording=self.glove_recorder.status(),
            session_id=self.manager.output.name if self.manager.output else None,
            episode_id=episode_id)
        return current

    def event(self, endpoint, who, values):

        self.revision+=1
        self.idle.touch()
        self.recent.append(dict(wall_time_ns=server.time.time_ns(),operation=endpoint,client=who,parameters=values))

    def response(self, value=None):
        state=self.snapshot()
        return web.json_response(dict(value or {},state=state,safety=state['safety']))

    def running(self):
        s=self.manager.refresh()
        if not self.manager.worker or not self.manager.worker.is_alive() or s.get('session_state')!='running':
            raise server.ApiError(409,'session_not_running','Simulation session not ready. Start it and wait until ready.')
        return s


APP_STATE = web.AppKey("collection_state", AppState)
