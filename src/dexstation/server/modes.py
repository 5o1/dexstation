"""Console modes wrap session ownership; panes consume only their capabilities."""
import asyncio
from dataclasses import dataclass, field
from typing import Callable


PARTS = ('left_arm', 'right_arm', 'left_hand', 'right_hand')
ACTION_CAPABILITIES = {'part.set': 'parts.sync', 'twin.set': 'sim_twin', 'camera.set': 'camera.bindings'}


@dataclass
class Mode:
    id: str
    label: str
    capabilities: dict = field(default_factory=dict)
    status_provider: Callable = dict
    actions: dict = field(default_factory=dict)
    cameras: tuple = ()
    enabled: bool = True

    def status(self):
        return self.status_provider()

    async def start(self):
        """Activate the mode. Session Start remains a separate action."""

    async def stop(self):
        """Return only after all owned activity is stopped."""

    async def prepare_recording(self):
        """Prepare mode-owned inputs before the recording command."""


class SimulationMode(Mode):
    """The existing session manager, with no changes to its controller."""
    def __init__(self, session, cameras=(), *, arm_init=False):
        super().__init__('simulation', 'Simulation', cameras=tuple(cameras))
        self.session = session
        self.arm_init = arm_init
        self.actions = {'session.start': self.start_session, 'session.stop': self.stop_session}

    def status(self):
        state = dict(self.session.refresh(), **self.session.active_options)
        # The feedback mirror remains a simulation input source, not a mode.
        mirror = state.get('signal_source') == 'real_robot'
        initializing = (state.get('init_parts') or state.get('arm_init')) and state.get('session_state') in (
            'starting', 'running', 'stopping')
        self.capabilities = {'parts.sync': False, 'sim_twin': False,
                             'arms.init': self.arm_init, 'hands.init': True,
                             'camera.simulation': True,
                             'recording': not mirror and not initializing, 'arm_input_cue': not mirror,
                             'input.feedback': mirror}
        scene = getattr(self.session, 'scene', None)
        if scene is not None and state.get('session_state') in ('starting', 'running', 'stopping'):
            state['cameras'] = [camera['name'] for camera in scene.camera_catalog]
        state.setdefault('parts', simulation_parts(state))
        state.setdefault('input_health', {})
        state.setdefault('arm_following', state.get('takeover', {}))
        state.setdefault('mode_status', {})
        return state

    async def start_session(self, params, client):
        from dexstation.backends.registry import get_backend
        from dexstation.server.app import defaults
        backend = params.get('backend', getattr(self.session, 'default_values', {}).get('backend', defaults()['backend']))
        if self.id not in get_backend(backend, online=True).modes:
            raise ValueError(f'Backend {backend} is unavailable in {self.id}')
        return await self.session.start(params)

    def resolve_session_options(self, params, *, mode=None):
        from dexstation.server.app import resolve_start_options, describe_session_options
        options = resolve_start_options(params, default_values=getattr(self.session, 'default_values', {}),
                                        episode=getattr(self.session, 'episode', None), mode=mode)
        options.validate(getattr(self.session, 'services', None))
        return describe_session_options(options, episode=params.get('episode'))

    async def stop_session(self, params, client):
        return await self.session.stop(client)

    async def stop(self):
        await self.session.stop('mode-switch')

    async def action(self, name, params, client):
        if name in self.actions:
            return await self.actions[name](params, client)
        if self.session.refresh().get('session_state') != 'running':
            raise ValueError('Session not running')
        return await self.session.command(dict(action='task-action', name=name, params=params, client=client))


def simulation_parts(state):
    """Shared four-state presentation, including the inactive session."""
    live = state.get('session_state') in ('starting', 'running') and state.get('source') in ('ros2', 'udp')
    result = {}
    initializing = state.get('init_parts', ()) if state.get('session_state') == 'running' else ()
    for part in PARTS:
        side, kind = part.split('_')
        decision = state.get('takeover', {}).get(side, {})
        health = state.get('input_health', {}).get(part, {})
        age = health.get('age_s')
        fresh = isinstance(age, (int, float)) and 0 <= age <= .25 and not health.get('warning')
        value = 'following' if part in initializing else 'off'
        if live:
            if kind == 'hand':
                value = 'disconnected' if not fresh else 'matching' if decision.get('hand_release') is False else 'following'
            elif decision.get('state') == 'following':
                value = 'following'
            elif decision.get('state') == 'hold':
                value = 'matching'
            elif decision.get('state') == 'waiting' and (not fresh or decision.get('master_input', {}).get('available') is False or state.get('arm_input', {}).get(side, {}).get('available') is False):
                value = 'disconnected'
        result[part] = dict(state=value, reason=value)
    return result


class ModeRegistry:
    def __init__(self, simulation):
        self.modes = {}
        self.register(simulation)
        self.active = simulation
        self.lock = asyncio.Lock()

    def register(self, mode):
        if mode.id in self.modes:
            raise ValueError(f'Duplicate mode: {mode.id}')
        self.modes[mode.id] = mode

    def status(self):
        state = self.active.status()
        return dict(state, mode=self.active.id,
                    modes=[dict(id=m.id, label=m.label, enabled=m.enabled) for m in self.modes.values()],
                    capabilities=dict(self.active.capabilities), cameras=state.get('cameras', list(self.active.cameras)))

    async def switch(self, identifier):
        async with self.lock:
            if identifier not in self.modes or not self.modes[identifier].enabled:
                raise ValueError(f'Mode unavailable: {identifier}')
            next_mode, previous = self.modes[identifier], self.active
            if next_mode is previous:
                return self.status()
            # Never publish a new active ID or start it until stop succeeds.
            await previous.stop()
            try:
                await next_mode.start()
            except Exception:
                await next_mode.stop()
                await previous.start()
                raise
            self.active = next_mode
            return self.status()

    async def action(self, name, params=None, client='web'):
        params = {} if params is None else params
        if not isinstance(name, str) or not isinstance(params, dict):
            raise ValueError('Action needs a name and params object')
        async with self.lock:
            required = ACTION_CAPABILITIES.get(name)
            self.status()  # Refresh dynamic capabilities before checking them.
            if required and not self.active.capabilities.get(required):
                raise ValueError(f'Capability unavailable: {required}')
            handler = self.active.actions.get(name)
            if handler:
                return await handler(params, client)
            fallback = getattr(self.active, 'action', None)
            if fallback:
                return await fallback(name, params, client)
            raise ValueError(f'Action unavailable: {name}')
