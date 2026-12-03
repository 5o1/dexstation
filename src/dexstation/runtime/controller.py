"""Single simulation/recording path used by CLI and local web sessions."""
from dexstation.contracts.session_clock import ClockStats
from dexstation.contracts.versions import CONTROLLER_SNAPSHOT_VERSION, VIDEO_EPISODE_FORMATS
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, asdict, field, replace
import json
from contextlib import suppress
import copy
import math
from pathlib import Path
import queue
import time

from dexstation.config.site import configure_runtime, repository_root, site_value
from dexstation.inputs.arm_mapping import ArmMapper, MasterIntentMapper
from dexstation.inputs.master_mapping import LIVE_MAPPING_PARAMS, MasterPoseMapper, pose_gaps
from dexstation.control.workspace_limits import WorkspaceLimits, decide_release, read_limits, ReleaseDecision
from dexstation.control.replay_admission import assess_replay_arm_goals
from dexstation.contracts.limits import LimitReport
from dexstation.contracts.takeover import ArmDecision, ArmState
from dexstation.control.arm_init import solve_arm_init
from dexstation.control.commands import ArmCommand, HandCommand, command_part
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES, joint_positions_to_motor_positions
import numpy as np
from dexstation.recording.session import Session, create_backend as _legacy_create_backend
from dexstation.recording.task_streams import EncoderRegistry
from dexstation.topics import TopicBus
from dexstation.contracts.profiles import RuntimeScene
from dexstation.contracts.backend import ControlTickError, StepObservation
from dexstation.contracts.takeover import FakeTakeover
from dexstation.runtime.health import HardwareLease
from dexstation.runtime.part_init import PartInit
from dexstation.config.service_defaults import configured_services
from dexstation.runtime.health import require_loopback
from dexstation.runtime.loop import LatestInput, RealtimeFactor, RealtimeSchedule, RealtimeSource, LIVE_INPUT_MAX_DELAY_S
from dexstation.control.teleop_status import TeleopMonitor
from dexstation.config.defaults import DEFAULT_WORKBENCH, DEFAULT_TASK
from dexstation.backends.registry import backend_availability, backend_names, get_backend
from dexstation.inputs.registry import get_source, resolve_clock, source_capabilities, source_names, validate_source, validate_source_workbench, SourceContext

_LIVE_INPUT_MAX_DELAY_NS = round(LIVE_INPUT_MAX_DELAY_S*1e9)


def preflight_linkerta():
    """Forward the existing entry point for external callers."""
    from dexstation.inputs.linkerta_reader import preflight_linkerta as preflight
    return preflight()


def input_source_meta(source, replay, loop):
    """Episode input_source. The site default replay file is not this episode's input unless the source is replay."""
    if not source_capabilities(source).replay:
        return dict(kind=source, replay=None, loop=False)
    return dict(kind=source, replay=None if replay is None else str(replay), loop=bool(loop))


def flatten_observation(observation):
    """Expose robot fields and named task channels to flat-observation sources."""
    from types import SimpleNamespace
    fields = dict(**asdict(observation.robot), **observation.task)
    if observation.control is not None:
        fields['control'] = observation.control
    return SimpleNamespace(**fields)


def create_backend(name, scene, **kwargs):
    if isinstance(scene, RuntimeScene):
        from dexstation.recording.session import create_registered_backend as registered_backend
        check = backend_availability(name)
        if not check['available']:
            raise ValueError(f"Backend import+version check failed: {check['reason']}")
        return registered_backend(name, scene, **kwargs)
    return _legacy_create_backend(name, scene, **kwargs)


def validate_initial_state(scene):
    """WP5 replaces this with its shared collision/keep-out geometry check."""
    return dict(checked=False, reason='initial-state geometry check pending WP5')


def compose_options(options, *, mode=None):
    from dexstation.profiles.compose import load_workbench, load_task, compose
    scene = compose(load_workbench(options.workbench), load_task(options.task), options.backend,
                    seed=options.seed, mode=mode)
    declaration = scene.task.get('recording', {})
    if scene.task['id'] != 'empty' and not (declaration.get('format') or declaration.get('mode')):
        raise ValueError(f"Task {scene.task['id']}: Non-empty task needs a recording format")
    return scene


def declares_limits(scene):
    """Only a profile file path declares limits; replay placeholders do not.

    Missing files still count as declared so loading them fails loudly.
    Frozen episode reconstruction supplies Path('.') or no path and must not
    acquire limits from the current workbench configuration.
    """
    path = getattr(scene, 'limits_path', None)
    return (bool(scene.workbench.get('limits')) and path is not None
            and Path(path) != Path('.') and not Path(path).is_dir())


def control_limits_status(scene):
    """Validate the declaration before enabling or disabling workspace limits."""
    if not declares_limits(scene):
        return dict(enabled=False, reason='workbench declares no workspace limits')
    path = Path(scene.limits_path)
    try:
        config = read_limits(path)
    except (OSError, ValueError) as exc:
        raise ValueError(f'Cannot load workspace limits from {path}: {exc}') from exc
    if not any(config[k]['enabled'] for k in ('spatial', 'angular')):
        return dict(enabled=False, reason='spatial and angular limits are both disabled in the configuration')
    return dict(enabled=True, reason=None)


def load_control_limits(scene):
    """Load declared safety, or visibly disable it for an undeclared workbench."""
    status = control_limits_status(scene)
    if not status['enabled']:
        return None, status
    from dexstation.control.workspace_limits import load_limits
    path = Path(scene.limits_path)
    try:
        return load_limits(path, scene).with_task_keep_out(scene.task['keep_out']), status
    except (OSError, ValueError) as exc:
        raise ValueError(f'Cannot load workspace limits from {path}: {exc}') from exc


def require_control_limits(status):
    if not status['enabled']:
        raise ValueError(f"Real robot mode requires configured workspace limits: {status['reason']}")


def _json_value(value):
    from dexstation.recording.episode import _json
    return json.loads(_json(value))


def scene_from_episode(episode):
    """Rebuild from frozen layer metadata, without loading current profiles."""
    from dataclasses import replace
    from dexstation.contracts.profiles import ChannelSpec, EMPTY_TASK
    from dexstation.profiles.task_objects import render_runtime
    wb = episode.workbench.meta
    task_meta = episode.task.meta if episode.task else {}
    task = task_meta.get('task_profile')
    if task is None:
        task = EMPTY_TASK
    task = copy.deepcopy(task)
    if 'task_recording' in episode.meta and not task_meta:
        task['recording'] = copy.deepcopy(episode.meta['task_recording'])
    workbench = json.loads(wb['workbench_profile_text'])
    cameras = [dict(camera) for camera in wb['cameras']]
    if episode.meta['format'] not in VIDEO_EPISODE_FORMATS:
        # Legacy frozen profiles predate the required recording declaration.
        # Preserve their cameras for replay without inferring a video selection.
        cameras = [dict({'record': False}, **c) for c in cameras]
        for camera in [*task.get('cameras', ()), *task.get('auxiliary_cameras', ())]:
            camera.setdefault('record', False)
    # Older frozen profiles used the 60 Hz operator stream for every view.
    # Apply that historical rate only when rebuilding their runtime declarations.
    task_cameras = [*task.get('cameras', ()), *task.get('auxiliary_cameras', ())]
    if any('fps' not in camera for camera in [*workbench.get('cameras', ()), *cameras, *task_cameras]):
        names = {camera.get('name', camera.get('id')) for camera in [*cameras, *task_cameras]}
        if 'table' not in names:
            table = dict(EMPTY_TASK['auxiliary_cameras'][0], fps=60)
            task.setdefault('auxiliary_cameras', []).append(table)
        elif not task_meta:
            task['auxiliary_cameras'][0]['fps'] = 60
        for camera in [*cameras, *task_cameras]:
            camera.setdefault('fps', 60)
    pairs = {camera['name']: camera for camera in cameras}
    for camera in workbench.get('cameras', ()):
        for key in ('record', 'fps'):
            if key not in camera:
                camera[key] = pairs[camera['name']][key]
    partial = render_runtime(None, dict(spec=wb['geometry'], task=task,
        objects=task_meta.get('runtime_objects', []), cameras=cameras))
    frozen = dict(workbench_text=wb['workbench_profile_text'],
        task_text=task_meta.get('task_profile_text', json.dumps(task)), seed=task_meta.get('seed'))
    if 'inherited_camera_owners' in wb:
        frozen['workbench_camera_owners'] = wb['inherited_camera_owners']
    return replace(partial, workbench=workbench, channels=tuple(ChannelSpec(**c) for c in task_meta.get('channels', [])),
        objects=tuple(replace(obj,initial_pose_world=tuple(obj.initial_pose_world)) for obj in partial.objects),
        cells=tuple(task['cells']), actions=task['actions'], calibration=wb['calibration'],
        identity=episode.meta['identity'], frozen=frozen)


class TaskRuntime:
    """Task callbacks run exclusively in the physics controller process."""
    def __init__(self, scene, task_options=None, *, topics=None, recording=None):
        from dexstation.runtime.plugins import task_plugin
        import numpy as np
        self.scene = scene
        self.topics = topics if topics is not None else TopicBus()
        self.recording = recording if recording is not None else EncoderRegistry()
        self.task_options = copy.deepcopy(task_options) if task_options is not None else {}
        self.backend = None
        self.generator = np.random.default_rng(scene.frozen.get('seed'))
        self.initial_rng_state = copy.deepcopy(self.generator.bit_generator.state)
        self.actions = {}
        self.module = None
        self.plugin = task_plugin(scene.task['id'])
        plugin_actions = {name: action['plugin'] for name, action in scene.actions.items() if 'plugin' in action}
        try:
            self.module = self.plugin.resolve() if self.plugin else None
            if plugin_actions and self.module is None:
                raise ValueError('no registered task plugin')
            for name, symbol in plugin_actions.items():
                callback = getattr(self.module, 'ACTIONS', {}).get(symbol, getattr(self.module, symbol, None))
                if not callable(callback):
                    raise TypeError(f'{symbol} is not callable')
                self.actions[name] = callback
        except Exception as exc:
            raise ValueError(f"Task {scene.task['id']} plugin load failed: {' '.join(str(exc).split())}") from exc
        self.cell_callback = getattr(self.module, 'cell_state', None)
        self.observation_callback = getattr(self.module, 'observe', None)
        self.configure_recording = getattr(self.module, 'configure_recording', None)
        self.replay_event = getattr(self.module, 'replay_event', None)
        self.replay_reset = getattr(self.module, 'replay_reset', None)
        self.on_plugin_error = None
        self.last_plugin_error = None
        self.latest = {}
        self.online = (scene.task.get('evaluation') or {}).get('online') or {}
        self.lift_episode = None
        self.lift_since = None
        self.lift_success = False

    def observe(self, observation, episode):
        self.latest = observation.task
        if self.observation_callback is not None:
            self.observation_callback(self, observation)
        if self.online.get('kind') != 'object_lifted':
            return
        if episode != self.lift_episode:
            self.lift_episode = episode
            self.lift_since = None
            self.lift_success = False
        pose = observation.object_poses.get(self.online['object'])
        tabletop = self.scene.spec.table.pose[2] + self.scene.spec.table.half_extents[2]
        if pose is None or pose[2] - tabletop < self.online['height_m']:
            self.lift_since = None
            self.lift_success = False
            return
        now = observation.robot.sim_time_s
        if self.lift_since is None:
            self.lift_since = now
        self.lift_success = now - self.lift_since >= self.online['hold_s']

    def set_object_state(self, name, pose, twist=None):
        if name not in {obj.name for obj in self.scene.objects}:
            raise ValueError(f'Unknown task object: {name}')
        self.backend.set_object_state(name, pose, twist)

    def state(self):
        return self.backend.observe()

    def rng(self):
        return self.generator

    def status(self):
        task = self.scene.task
        if task['id'] == 'empty':
            return dict(id='empty', version=task['version'], title=task['title'], channels={}, actions={}, cell_state={}, plugin_error=None)
        value = dict(id=task['id'], version=task['version'], title=task['title'],
                     channels=_json_value(self.latest),
                     actions={name: dict(while_recording=action.get('while_recording')) for name, action in self.scene.actions.items()})
        for name, declaration in getattr(self.backend, 'gamepad_signals', {}).items():
            if name in value['channels']:
                value['channels'][name].update(declaration)
        cells = {}
        for cell in self.scene.cells:
            if 'builtin' not in cell:
                continue
            source = cell.get('source', {})
            if isinstance(source, dict) and 'channels' in source:
                cells[cell['id']] = {k: value['channels'].get(k) for k in source['channels']}
            elif isinstance(source, dict) and source.get('evaluation') == 'online':
                if self.online.get('kind') == 'object_lifted':
                    cells[cell['id']] = dict(success=self.lift_success,
                                             text='Success' if self.lift_success else 'Not yet')
                else:
                    cells[cell['id']] = dict(value=None, error='online evaluation not available')
        plugin_error = None
        if callable(self.cell_callback):
            try:
                plugin_cells = self.cell_callback(copy.deepcopy(dict(value, plugin_error=None)))
                if not isinstance(plugin_cells, dict) or any(not isinstance(key, str) for key in plugin_cells):
                    raise TypeError('cell_state must return an object with string cell ids')
                # Validate the entire result before merging any plugin payload.
                plugin_cells = _json_value(plugin_cells)
            except Exception as exc:
                plugin_error = f"{type(exc).__name__}: {' '.join(str(exc).split())}"
            else:
                cells.update(plugin_cells)
        if plugin_error != self.last_plugin_error:
            self.last_plugin_error = plugin_error
            if self.on_plugin_error is not None:
                self.on_plugin_error(plugin_error)
        return dict(value, cell_state=cells, plugin_error=plugin_error)

    def action(self, name, params):
        action = self.scene.actions[name]
        if 'plugin' in action:
            return self.actions[name](self, params)
        from dexstation.profiles.compose import _sample_pose, _frames
        objects = {obj['name']: obj for obj in self.scene.task['objects']}
        initial = {obj.name: obj.initial_pose_world for obj in self.scene.objects}
        poses = {}
        for obj in action.get('objects', []):
            if action['builtin'] == 'resample_objects':
                poses[obj] = _sample_pose(objects[obj], _frames(self.scene.workbench), self.generator)
            elif action['builtin'] == 'restore_initial':
                poses[obj] = initial[obj]
            else:
                raise ValueError(f"Unknown builtin action: {action['builtin']}")
        for obj, pose in poses.items():
            self.set_object_state(obj, pose, [0.] * 6)
        return dict(object_poses=poses)


class _TaskReplay:
    """Project the recorded journal on the backend clock."""
    def __init__(self, task, layer, recording_origin, replay_origin, cycle_s):
        self.task = task
        self.recording_origin = recording_origin
        self.replay_origin = replay_origin
        self.cycle_s = cycle_s
        self.events = []
        audio = layer.meta.get('audio_available') if layer is not None else None
        self.audio_available = audio if isinstance(audio, bool) else None
        if task.replay_event is not None and layer is not None:
            offset = 0.
            for event in layer.events:
                payload = event['payload']
                if isinstance(payload, dict):
                    if self.audio_available is None and isinstance(payload.get('audio'), bool):
                        self.audio_available = payload['audio']
                    stamp = payload.get('sim_time_s')
                    if type(stamp) in (int, float) and math.isfinite(stamp):
                        offset = max(offset, stamp - recording_origin)
                self.events.append((offset, event))
        self.last_time = None
        self.cycle = 0
        self.reset()

    def reset(self):
        self.index = 0
        if self.task.replay_reset is not None:
            self.task.replay_reset(self.task)

    def _deliver(self, origin, through):
        while self.index < len(self.events):
            offset, recorded = self.events[self.index]
            due = origin + offset
            if due > through + 1e-10:
                break
            event = dict(kind=recorded['kind'], payload=copy.deepcopy(recorded['payload']),
                         recording_start_sim_time_s=self.recording_origin,
                         audio_available=self.audio_available)
            self.task.replay_event(self.task, event, due)
            self.index += 1

    def advance(self, now):
        if self.last_time is not None and now < self.last_time - 1e-10:
            self.cycle = 0 if self.cycle_s is None else max(
                0, int((now - self.replay_origin + 1e-10) // self.cycle_s))
            self.reset()
        self.last_time = now
        origin = self.replay_origin
        if self.cycle_s is not None:
            origin += self.cycle * self.cycle_s
            while now + 1e-10 >= self.replay_origin + (self.cycle + 1) * self.cycle_s:
                boundary = self.replay_origin + (self.cycle + 1) * self.cycle_s
                self._deliver(origin, boundary)
                self.cycle += 1
                origin = boundary
                self.reset()
        self._deliver(origin, now)


class InitTargetGate:
    def check_init_target(self, command):
        if isinstance(command, ArmCommand):
            arms = dict(self.last, **{command.side: command.positions})
            _, accepted = assess_replay_arm_goals(self.limits, self.mechanical_bounds, arms, self.hands)
            if not accepted[command.side]:
                raise RuntimeError('Arm Init target was refused by the command-issue gate.')


class LiveControlGate(InitTargetGate):
    """Input intents never reach a backend; only released, checked targets do.

    filter() supplies WP12 outputs. filter_targets() admits those exact goals
    after freshness/bench checks, before the actuator reference generator.
    Both boundaries use reject/hold, never clipping. Replay uses ControlGate.
    """
    def __init__(self, scene, backend, session, limits, takeover, *, source=None, mappers=None,
                 clock=None, udp_targets=False):
        self.scene, self.backend, self.session = scene, backend, session
        from dexstation.model.mechanics import command_limits
        self.mechanical_bounds={s:command_limits(scene.spec,s) for s in ('left','right')}
        self.limits, self.takeover, self.source, self.clock = limits, takeover, source, clock or time.monotonic_ns
        self.udp_targets = udp_targets
        self.mappers = mappers or dict.fromkeys(('left', 'right'))
        self.last = {s: copy.deepcopy(getattr(backend, 'applied_reference', {}).get(s+'_arm',
                              getattr(scene.spec, s+'_arm').home_q)) for s in self.mappers}
        self.hands = {s: list(getattr(scene.spec, s+'_hand').home_q) for s in self.mappers}
        self.accepted = {s: None for s in self.mappers}
        self.pending = {}
        self.latest, self.received = {}, {}
        self.decisions, self.previous_events = {}, {}
        self.report = None
        self.commands = {}
        self.input_commands = {}
        self.pending_events = []
        self._next_map_s = 0.
        self._native_conditions = None
        self._issued_release = None
        self.hand_clip_samples = {}

    def _admission_conditions(self):
        now = self.clock()
        source_flags = getattr(self.source, 'arm_input_flags', None)
        source_arms = source_flags() if source_flags is not None else {}
        rows = []
        for side in self.mappers:
            arm, hand = side+'_arm', side+'_hand'
            command = self.latest.get(arm)
            arm_fresh = (command is not None and (command.raw_master_deg is not None or self.udp_targets)
                         and arm in self.received and now-self.received[arm] <= _LIVE_INPUT_MAX_DELAY_NS
                         and source_arms.get(side, True))
            hand_fresh = (hand in self.latest and hand in self.received and
                          now-self.received[hand] <= _LIVE_INPUT_MAX_DELAY_NS)
            rows.append((arm_fresh, hand_fresh, self.decisions.get(side, {}).get('release', False)))
        return tuple(rows)

    def admission_transition(self):
        current = self._admission_conditions()
        previous = self._native_conditions
        if previous is None or previous == current:
            return None
        if any(old[i] and not new[i] for old, new in zip(previous, current) for i in (0, 1)):
            return 'expiry'
        if any(new[i] and not old[i] for old, new in zip(previous, current) for i in (0, 1)):
            return 'fresh_input'
        return 'takeover'

    def receive(self, events):
        sample_time = getattr(self.source, 'arm_sample_time_ns', None)
        for event in events:
            channel = event['channel']
            if event.get('error') or event.get('converted_command') is None:
                # A newly invalid sample invalidates the old side immediately.
                self.latest.pop(channel, None)
                continue
            from dexstation.control.commands import command_from_event
            self.latest[channel] = command_from_event(event)
            received = event['received_monotonic_ns']
            if sample_time and channel.endswith('_arm') and event.get('source') != 'real_robot':
                received = sample_time(event)
            self.received[channel] = received

    def _time(self):
        value = self.backend.observe()
        return float(value.robot.sim_time_s if isinstance(value, StepObservation) else value.sim_time_s)

    def _current(self):
        observation = self.backend.observe()
        robot = observation.robot if isinstance(observation, StepObservation) else observation
        q = getattr(robot, 'arm_q', None)
        return {s: None if q is None or np.shape(q) != (2, 7) or not np.isfinite(q[i]).all()
                   else np.asarray(q[i], float) for i, s in enumerate(('left', 'right'))}

    def _input(self, side):
        channel = side+'_arm'
        age = None if channel not in self.received else max(0., (self.clock()-self.received[channel])/1e9)
        command = self.latest.get(channel)
        reason = None
        if command is None:
            reason = 'no_valid_master_input'
        elif command.raw_master_deg is None and not self.udp_targets:
            reason = 'master_degrees_required'
        elif age is None or age > LIVE_INPUT_MAX_DELAY_S:
            reason = 'stale_input'
        if self.source is not None and hasattr(self.source, 'arm_status'):
            row = self.source.arm_status().get(side, {})
            if not row.get('available', False):
                reason = row.get('reason') or 'master_unavailable'
        age = None if channel not in self.received else max(0., (self.clock()-self.received[channel])/1e9)
        if reason is None and (age is None or age > LIVE_INPUT_MAX_DELAY_S):
            reason = 'stale_input'
        return command, dict(available=reason is None, reason=reason, age_s=age)

    def _log(self, side, *, native=False):
        value = self.decisions[side]
        if native and self.previous_events.get((side, 'native')) == (value['state'], value['reason']):
            return
        self.previous_events[(side, 'native')] = (value['state'], value['reason'])
        # Mapper and measurement diagnostics are recorded, not only transitions.
        payload = dict(side=side, decision=copy.deepcopy(value), report=self.report,
                       sim_time_s=self._time(), native_reference=native)
        signature = json.dumps(payload, sort_keys=True, allow_nan=False)
        if signature == self.previous_events.get(side):
            return
        self.previous_events[side] = signature
        kind = 'limit' if (value['reason'] and 'limit' in value['reason']) or value.get('hand_release') is False else 'takeover'
        self.pending_events.append((kind, payload))

    def flush_events(self):
        """Disk writes happen outside native input/apply, like the input journal."""
        journal = getattr(self.session, 'control_log', None)
        for kind, payload in self.pending_events:
            if journal is not None:
                journal.write(json.dumps(dict(action='control/decision', **payload))+'\n')
            if self.session.writer:
                self.session.writer.event('workbench', kind, payload)
        self.pending_events.clear()

    def _set(self, side, decision, **fields):
        self.decisions[side] = dict(asdict(decision), state=decision.state.value,
            reference_rad=copy.deepcopy(self.last[side]), **fields)
        self._measured_reference(side)

    def _measured_reference(self, side):
        """Display-only FK: measured joints never feed acceptance."""
        row, mapper, reference = self.decisions[side], self.mappers[side], self.last[side]
        row['reference_rad'] = copy.deepcopy(reference)
        if mapper is None or np.shape(reference) != (7,) or not np.isfinite(reference).all():
            return
        measured = self._current()[side]
        row['measured_rad'] = None if measured is None else measured.tolist()
        if measured is None:
            row['measured_gaps_m'], row['measured_orientation_rad'] = None, None
        else:
            row['measured_gaps_m'], row['measured_orientation_rad'] = pose_gaps(mapper, measured, reference)

    def _hold(self, side, reason):
        decision = self.takeover.hold(self._time(), side, reason)
        self.decisions[side].update(state=decision.state.value, release=False, reason=reason)
        self.pending.pop(side, None)

    def _limit_details(self, side, result):
        mapper = self.mappers[side]
        joints = []
        for active in result.active_limits:
            joint, bound = active.split(':')
            index = int(joint[1:]) - 1
            joints.append(dict(joint=joint, bound=bound, margin_deg=mapper.params.margin_deg,
                               boundary_deg=float(np.degrees(getattr(mapper, bound)[index]))))
        return dict(joints=joints)

    def _motion_bounds(self, side, kind):
        motion = getattr(self.backend, 'motion', None)
        if motion is not None:
            lower, upper = motion.bounds(side+'_'+kind)
        elif kind == 'hand':
            from dexstation.examples.ar5_g20.mapping import G20_JOINT_LIMITS
            lower, upper = getattr(self.backend, 'teleop_hand_bounds', {}).get(side,
                tuple(np.array([G20_JOINT_LIMITS[side][n][i] for n in G20_JOINT_NAMES]) for i in (0, 1)))
        else:
            bounds = self.mechanical_bounds[side]
            lower, upper = bounds['lower_rad'], bounds['upper_rad']
        if kind == 'arm':
            bounds = self.mechanical_bounds[side]
            lower = np.maximum(lower, bounds['lower_rad'])
            upper = np.minimum(upper, bounds['upper_rad'])
        return np.asarray(lower), np.asarray(upper)

    def _inside_motion_bounds(self, side, kind, values):
        lower, upper = self._motion_bounds(side, kind)
        q = np.asarray(values)
        return bool(np.isfinite(q).all() and np.all(q >= lower) and np.all(q <= upper))

    def _limits(self, arms, hands):
        if any(np.shape(q) != (7,) or not np.isfinite(q).all() for q in arms.values()):
            sides = tuple(self.mappers)
            result = ReleaseDecision(copy.deepcopy(self.last), copy.deepcopy(self.hands),
                dict.fromkeys(sides, False), dict.fromkeys(sides, False),
                {s: ['limits_unavailable'] for s in sides}, LimitReport(False, [], [], {}, {}))
        else:
            result = decide_release(self.limits, self.last, self.hands, arms, hands)
            direct = {s: self.mechanical_bounds[s] for s in self.mappers if
                      self.udp_targets and (c := self.latest.get(s+'_arm')) is not None and c.raw_master_deg is None}
            if direct:
                _, accepted = assess_replay_arm_goals(self.limits, direct, arms, hands, report=result.report)
                for side, ok in accepted.items():
                    if not ok and result.arm_release[side]:
                        result.arm_release[side] = False
                        result.arm_q[side] = self.last[side].copy()
                        result.reasons[side].append('arm_limit')
        self.report = asdict(result.report)
        return result

    def filter(self, commands=()):
        """Map at the collection rate; freshness is checked again at native apply."""
        t = self._time()
        arms, hands = copy.deepcopy(self.last), copy.deepcopy(self.hands)
        proposed, arm_commands, hand_commands = {}, {}, {}
        self.pending.clear()
        self._issued_release = None
        for side, mapper in self.mappers.items():
            command, status = self._input(side)
            reference = self.last[side]
            reference_ok = np.shape(reference) == (7,) and np.isfinite(reference).all()
            if status['available'] and command.raw_master_deg is None:
                target = np.asarray(command.positions, float)
                valid = target.shape == (7,) and self._inside_motion_bounds(side, 'arm', target)
                decision = (ArmDecision(ArmState.FOLLOWING, True, [], None) if valid else
                            self.takeover.hold(t, side, 'arm_model_limit'))
                self._set(side, decision, master_input=status, limit_details={})
                if valid:
                    arms[side] = target.tolist()
                    proposed[side] = target
                    arm_commands[side] = command
                continue
            if not status['available'] or not reference_ok:
                reason = status['reason'] or 'no_commanded_reference'
                self._set(side, self.takeover.waiting(t, side, reason), master_input=status)
                continue
            raw = np.asarray(command.raw_master_deg, float)
            if raw.shape != (7,) or not np.isfinite(raw).all():
                self._set(side, self.takeover.waiting(t, side, 'invalid_input'), master_input=status)
                continue
            if mapper is None:
                mapper = self.mappers[side] = MasterPoseMapper(self.scene, side, LIVE_MAPPING_PARAMS)
            q = np.asarray(reference, float)
            result = mapper.command(raw, self.accepted[side], np.degrees(q))
            decision = self.takeover.update(t, side, result)
            self._set(side, decision, master_input=status,
                      limit_details=self._limit_details(side, result),
                      mapper=dict(hold_reason=result.hold_reason, reachable=result.reachable,
                                  sweep_enabled=mapper.params.sweep_enabled,
                                  candidate_errors=result.candidate_errors,
                                  best_hand_errors=result.best_hand_errors,
                                  active_limits=list(result.active_limits),
                                  margin_deg=mapper.params.margin_deg,
                                  q_now_deg=list(result.q_now_deg),
                                  candidate_q_deg=list(result.candidate_q_deg),
                                  output_q_deg=None if result.q_deg is None else list(result.q_deg),
                                  certificate=result.certificate))
            if not result.reachable:
                if result.hold_reason == 'unreachable' and result.active_limits:
                    self._hold(side, 'limit')
                continue
            target = np.radians(result.q_deg)
            # A solve cannot renew the master input's receipt time.
            _, final_status = self._input(side)
            self.decisions[side]['master_input'] = final_status
            if not final_status['available']:
                old = self.decisions[side]
                decision = self.takeover.waiting(t, side, final_status['reason'])
                old.update(state=decision.state.value, release=False, reason=decision.reason)
                continue
            if not self._inside_motion_bounds(side, 'arm', target):
                self._hold(side, 'arm_model_limit')
                lower, upper = self._motion_bounds(side, 'arm')
                self.decisions[side]['limit_details']['model'] = [
                    dict(joint=f'J{i+1}', value_deg=float(np.degrees(target[i])),
                         lower_deg=float(np.degrees(lower[i])), upper_deg=float(np.degrees(upper[i])))
                    for i in np.flatnonzero((target < lower) | (target > upper))]
                continue
            arms[side] = target.tolist()
            proposed[side] = target
            arm_commands[side] = replace(command, positions=tuple(target))
        hand_invalid = set()
        for side in self.mappers:
            channel = side+'_hand'
            command = self.latest.get(channel)
            if command is not None and (self.clock()-self.received[channel])/1e9 <= LIVE_INPUT_MAX_DELAY_S:
                values = [command.joint_positions[n] for n in G20_JOINT_NAMES]
                if not np.isfinite(values).all():
                    hand_invalid.add(side)
                    continue
                hands[side] = np.clip(values, *self._motion_bounds(side, 'hand')).tolist()
                amounts = np.abs(np.subtract(values, hands[side]))
                if np.any(amounts):
                    previous, previous_episode = self.hand_clip_samples.get(side, (None, None))
                    writer = getattr(self.session, 'writer', None)
                    episode = writer.path if writer else None
                    if previous is not command or previous_episode != episode:
                        record_clips = getattr(self.session, 'record_hand_clips', None)
                        if record_clips is not None:
                            record_clips(side, amounts, new_input=previous is not command)
                        self.hand_clip_samples[side] = (command, episode)
                    positions = dict(zip(G20_JOINT_NAMES, hands[side]))
                    motors = command.motor_positions
                    if motors is not None:
                        motors = tuple(joint_positions_to_motor_positions(side, positions,
                            hand_model=getattr(self.scene.spec, 'hand_model', None)))
                    command = replace(command, joint_positions=positions, motor_positions=motors)
                hand_commands[side] = command
        release = self._limits(arms, hands) if self.limits is not None and (arm_commands or hand_commands) else None
        if type(self.limits) is WorkspaceLimits and release is not None and release.report.ok:
            self._issued_release = (self.limits, release)
        output = []
        for side in self.mappers:
            if side in arm_commands:
                if release is not None and not release.arm_release[side]:
                    self._hold(side, 'workspace_limit')
                    self.decisions[side]['limit_details']['workspace'] = self.report
                    self.decisions[side]['limit_details']['reasons'] = release.reasons[side]
                else:
                    target = proposed[side]
                    self.pending[side] = target.tolist()
                    self.decisions[side]['accepted_target_rad'] = target.tolist()
                    output.append(arm_commands[side])
            self.decisions[side]['hand_release'] = side not in hand_invalid and (release is None or release.hand_release[side])
            self.decisions[side]['hand_reasons'] = (['invalid_hand_input'] if side in hand_invalid else
                                                    [] if release is None or release.hand_release[side] else release.reasons[side])
            if side in hand_commands and (release is None or release.hand_release[side]):
                output.append(hand_commands[side])
            self._log(side)
        for command in output:
            self.input_commands[command.side+('_arm' if isinstance(command, ArmCommand) else '_hand')] = command
        return output

    def _expire_targets(self, t, arms, hands):
        changed = False
        for side in self.mappers:
            _, status = self._input(side)
            if not status['available']:
                decision = self.takeover.waiting(t, side, status['reason'])
                self.decisions[side].update(state=decision.state.value, release=False,
                    reason=decision.reason, master_input=status)
                changed |= not np.array_equal(arms[side], self.last[side])
                arms[side] = copy.deepcopy(self.last[side])
            channel = side+'_hand'
            if channel not in self.latest or (self.clock()-self.received[channel])/1e9 > LIVE_INPUT_MAX_DELAY_S:
                changed |= not np.array_equal(hands[side], self.hands[side])
                hands[side] = self.hands[side].copy()
        return changed

    def filter_targets(self, commands, *, check_workspace=True):
        """Admit exact WP12 goals; JointMotion generates actuator references later."""
        t = self._time()
        arms, hands = copy.deepcopy(self.last), copy.deepcopy(self.hands)
        commands = list(commands)
        for side in self.mappers:
            _, status = self._input(side)
            if not status['available']:
                old = self.decisions.get(side)
                decision = self.takeover.waiting(t, side, status['reason'])
                if old is None:
                    self._set(side, decision, master_input=status)
                else:
                    old.update(state=decision.state.value, release=False, reason=decision.reason,
                               master_input=status)
            elif side in self.decisions:
                self.decisions[side]['master_input'] = status
        for command in commands:
            side = command.side
            if isinstance(command, ArmCommand) and self.decisions.get(side, {}).get('release', False):
                if side in self.pending:
                    arms[side] = self.pending[side].copy()
            elif isinstance(command, HandCommand):
                channel = side+'_hand'
                if channel in self.latest and channel in self.received and (self.clock()-self.received[channel])/1e9 <= LIVE_INPUT_MAX_DELAY_S:
                    hands[side] = [command.joint_positions[n] for n in G20_JOINT_NAMES]
        # Limits can consume the remaining freshness budget.
        # A reverted side changes dual-arm geometry, so check that combination
        # again. Bound retries; if both checks expire new inputs, hold references.
        issued, self._issued_release = self._issued_release, None
        release = None
        if check_workspace and self.limits is not None:
            coupled = getattr(self.limits, 'coupled_goals', True)
            for attempt in range(2):
                release = None
                if attempt == 0 and issued is not None and issued[0] is self.limits:
                    approved = issued[1]
                    vectors = [(arms, approved.arm_q)]
                    if self.limits.checks_hands:
                        vectors.append((hands, approved.hand_q))
                    if all(np.asarray(goals[s], float).tobytes() == np.asarray(checked[s], float).tobytes()
                           for goals, checked in vectors for s in self.mappers):
                        release = replace(approved, hand_q=hands)
                if release is None:
                    release = self._limits(arms, hands)
                arms, hands = release.arm_q, release.hand_q
                for side in self.mappers:
                    if not release.arm_release[side] and self.decisions[side]['state'] != 'waiting':
                        self._hold(side, 'workspace_limit')
                        self.decisions[side].setdefault('limit_details', {})['workspace'] = self.report
                        self.decisions[side]['limit_details']['reasons'] = release.reasons[side]
                if not self._expire_targets(t, arms, hands) or not coupled:
                    break
            else:
                arms, hands = copy.deepcopy(self.last), copy.deepcopy(self.hands)
        else:
            self._expire_targets(t, arms, hands)
        for side in self.mappers:
            if side in self.pending and self.decisions[side]['release'] and np.array_equal(arms[side], self.pending[side]):
                self.accepted[side] = tuple(np.degrees(arms[side]))
        self.last, self.hands = arms, hands
        for side in self.mappers:
            self._measured_reference(side)
        output = []
        for command in commands:
            if isinstance(command, ArmCommand):
                # Before first release there is no arm target at all.
                if self.accepted[command.side] is None:
                    continue
                command = replace(command, positions=tuple(arms[command.side]))
            else:
                command = replace(command, joint_positions=dict(zip(G20_JOINT_NAMES, hands[command.side])))
            output.append(command)
            channel = command.side+('_arm' if isinstance(command, ArmCommand) else '_hand')
            self.commands[channel] = command
            held_hand = isinstance(command, HandCommand) and (channel not in self.latest or
                (self.clock()-self.received[channel])/1e9 > LIVE_INPUT_MAX_DELAY_S or
                (release is not None and not release.hand_release[command.side]))
            if isinstance(command, ArmCommand) or held_hand:
                self.input_commands[channel] = command
        for side in self.mappers:
            if self.decisions[side]['state'] in ('waiting', 'hold'):
                self._log(side, native=True)
        self.held = {s+'_arm' for s in self.mappers if not self.decisions[s]['release']}
        self.held.update(s+'_hand' for s in self.mappers if
            s+'_hand' not in self.latest or
            (self.clock()-self.received[s+'_hand'])/1e9 > LIVE_INPUT_MAX_DELAY_S or
            (release is not None and not release.hand_release[s]))
        return output

    def admit_targets(self, commands):
        """Return accepted goals and channels whose submitted state must freeze."""
        output = self.filter_targets(commands)
        self._native_conditions = self._admission_conditions()
        return output, self.held

    def admit_transition(self, commands):
        if getattr(self.limits, 'coupled_goals', True):
            return self.admit_targets(commands)
        output = self.filter_targets(commands, check_workspace=False)
        self._native_conditions = self._admission_conditions()
        return output, self.held


class ControlGate(InitTargetGate):
    """Arm-only goal admission before reference generation; hands always pass."""
    def __init__(self, scene, backend, session, limits, takeover):
        from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
        self.scene, self.backend, self.session = scene, backend, session
        from dexstation.model.mechanics import command_limits
        self.mechanical_bounds={s:command_limits(scene.spec,s) for s in ('left','right')}
        self.limits, self.takeover = limits, takeover
        self.last = {s: list(getattr(backend,'applied_reference',{}).get(s+'_arm',getattr(scene.spec,s+'_arm').home_q)) for s in ('left','right')}
        self.hands = {s: list(getattr(scene.spec, s+'_hand').home_q) for s in ('left', 'right')}
        self.joint_names = G20_JOINT_NAMES
        self.decisions = {}
        self.report = None
        self.previous_events = {}

    def filter(self, commands, *, require_release=False):
        from dexstation.control.commands import ArmCommand, HandCommand
        from dataclasses import asdict, replace
        commands = list(commands)
        arm = copy.deepcopy(self.last)
        for c in commands:
            if isinstance(c, ArmCommand):
                arm[c.side] = list(c.positions)
            elif isinstance(c, HandCommand):
                self.hands[c.side] = [c.joint_positions[n] for n in self.joint_names]
        report, accepted = assess_replay_arm_goals(self.limits, self.mechanical_bounds, arm, self.hands)
        self.report = None if report is None else asdict(report)
        result = {}
        for side in ('left', 'right'):
            violated = not accepted[side]
            current = getattr(self.backend, 'applied_reference', {}).get(side+'_arm', self.last[side])
            time_s = self.backend._ticks*self.backend.timestep_s if hasattr(self.backend,'_ticks') and hasattr(self.backend,'timestep_s') else getattr(self.session,'last_sim_time_s',0.)
            decision = self.takeover.update(time_s, side, arm[side], current, not violated)
            released = decision.release and not violated
            if released:
                self.last[side] = arm[side]
            self.decisions[side] = dict(asdict(decision), state=decision.state.value, release=released)
            if violated:
                self.decisions[side].update(state='hold', reason=decision.reason or 'Workspace limit violation')
            signature = (self.decisions[side]['state'], released, self.decisions[side]['reason'])
            if commands and signature != self.previous_events.get(side):
                payload = dict(side=side, decision=self.decisions[side], report=None if report is None else asdict(report))
                self.session.control_log.write(json.dumps(dict(action='control/decision', **_json_value(payload)))+'\n')
                if self.session.writer:
                    self.session.writer.event('workbench', 'limit' if violated else 'takeover', _json_value(payload))
                self.previous_events[side] = signature
            result[side] = tuple(self.last[side])
        if require_release and any(not self.decisions[c.side]['release'] for c in commands):
            raise RuntimeError('Certified rollout goal was refused by the command-issue gate.')
        return [replace(c, positions=result[c.side]) if isinstance(c, ArmCommand) else c for c in commands]

    def admit_targets(self, commands):
        output = self.filter(commands)
        return output, {s+'_arm' for s in self.decisions if not self.decisions[s]['release']}


@dataclass
class CollectionOptions:
    backend: str
    source: str
    output: Path
    duration: float | None
    workbench: str = DEFAULT_WORKBENCH
    task: str = DEFAULT_TASK
    seed: int | None = None
    hardware_lease: dict | None = None
    runtime_scene: RuntimeScene | None = None
    scene_variant: str = 'full'
    mujoco_workers: int = 1
    replay: Path | None = None
    rollout: object = None
    ros_topic_prefix: str = ''
    loop_replay: bool = False
    resource_root: Path | None = None
    rate_hz: int = 30
    realtime: bool | None = None  # Compatibility for one release.
    record: bool = False
    note: str = ''
    view: bool = False
    diagnostics: bool = False
    view_config: Path | None = None
    host: str = '127.0.0.1'
    port: int = 8780
    udp_host: str = '127.0.0.1'
    udp_port: int = 50200
    arm_startup: str = 'spec'
    motion_profile: str | dict = 'auto'
    retarget: str | None = None
    autopilot_tasks: Path | None = None
    clock: str | None = None
    clock_deprecation: str | None = field(init=False, default=None)
    task_options: dict = field(default_factory=dict)

    def validate(self, services=None):
        services = services or configured_services()
        if self.retarget is None:
            self.retarget = services.defaults.get('retarget', 'manus_anatomical')
        if self.retarget not in services.retarget_methods:
            raise ValueError('invalid retarget method')
        if self.backend not in backend_names() or self.source not in source_names():
            raise ValueError('invalid simulation backend or source')
        if self.scene_variant not in ('full', 'free-space'):
            raise ValueError('invalid scene variant')
        if (self.duration is not None and (self.duration <= 0 or not __import__('math').isfinite(self.duration))) or self.rate_hz <= 0:
            raise ValueError('duration and rate must be positive (null duration means unlimited)')
        if self.mujoco_workers < 1 or (not get_backend(self.backend).supports_workers and self.mujoco_workers != 1):
            raise ValueError('--mujoco-workers must be positive and applies only to MuJoCo')
        if self.rollout is not None:
            from dexstation.runtime.rollouts import VerifiedRollout
            if not isinstance(self.rollout, VerifiedRollout):
                raise ValueError('Invalid certified replay options.')
        source = validate_source(self)
        self.clock, self.clock_deprecation = resolve_clock(source.capabilities,
            get_backend(self.backend).modes[0], self.clock, self.realtime)
        if self.record and self.scene_variant == 'free-space':
            raise ValueError('free-space cannot be recorded')
        if self.seed is not None and (type(self.seed) is not int or self.seed < 0):
            raise ValueError('seed must be a nonnegative integer')
        if type(self.diagnostics) is not bool:
            raise ValueError('diagnostics must be a boolean')
        if not isinstance(self.task_options, dict):
            raise ValueError('task_options must be an object')
        try:
            json.dumps(self.task_options, allow_nan=False)
        except (TypeError, ValueError) as exc:
            raise ValueError('task_options must contain JSON values') from exc
        require_loopback(self.host)


@dataclass
class _RunProgress:
    begin: float
    ticks: int = 0
    stopped_by: str | None = None


class CollectionController:
    def __init__(self, options, *, controls=None, stop=None, publish=None, limits=None, takeover=None, services=None):
        self.services = services or configured_services()
        if self.services.register_backends is not None:
            self.services.register_backends()
        options.validate(self.services)
        self.options = options
        self.controls = controls if controls is not None else queue.Queue()
        self.stop = stop
        self.publish = publish or (lambda state: None)
        self.topics = TopicBus()
        self.recording = EncoderRegistry()
        self.session = self.source = self.backend = self.view = None
        self.last_row = {}
        self.state = 'starting'
        self.error = None
        self.receiver_start = 0
        self.last_publish = 0.
        self.control_result = None
        self.input_clock_origin_ns = None
        self.live_input = None
        self.live_pose = False
        self.rtf = None
        self.clock_stats = self.realtime_schedule = None
        self.clock_receipts = {}
        self.realtime_source = None
        self.live_sequences = {}
        self.live_commands = {}
        self.initializing = {}
        self.init_errors = {}
        self.init_commands = {}
        self.arm_init_solver = None
        self.arm_init_solutions = {}
        self.pending_input_journal = []
        self.teleop_monitor = TeleopMonitor()
        self.scene = self.task_runtime = self.gate = None
        self.limits = limits
        self.takeover = takeover or FakeTakeover()
        self.takeover_supplied = takeover is not None
        self.limits_status = dict(enabled=False, reason='limits not loaded')
        self.scene_check = dict(checked=False, reason='initial-state geometry check pending WP5')
        self.hardware = None
        self.replay_task_events = []
        self.replay_task_index = 0
        self.replay_task_origin = 0.
        self.task_replay = None

    def record_plugin_error(self, error):
        journal = self.session.control_log
        if not journal.closed:
            journal.write(json.dumps(dict(action='task/plugin-error',
                task=self.scene.task['id'], plugin_error=error, wall_time_ns=time.time_ns()), ensure_ascii=False)+'\n')

    def observation_time(self):
        observation = self.backend.observe()
        return observation.robot.sim_time_s if isinstance(observation, StepObservation) else observation.sim_time_s

    def realtime_metrics(self):
        metrics = self.live_input.status(time.monotonic_ns()) if self.live_input else {}
        if self.clock_stats is None:
            metrics.pop('stale_input_drops', None)
        return dict(rtf=None if self.rtf is None else self.rtf.value, **metrics)

    def status(self, *, include_inputs=False):
        motion=getattr(self.backend,'motion',None)
        result = dict(self.last_row, session_state=self.state, error=self.error,
                    backend=self.options.backend, scene_variant=self.options.scene_variant, source=self.options.source, retarget=self.options.retarget,
                    clock=self.options.clock,
                    motion_profile_resolved=None if self.backend is None else ('station' if motion is not None else 'legacy'),
                    motion_profile_name=getattr(motion,'profile',{}).get('name'),
                    control_result=self.control_result,
                    initializing=list(self.initializing), init_error=' · '.join(self.init_errors.values()) or None,
                    operator_view_error=getattr(self, "view_fault", None),
                    control_tick_error=getattr(self, "control_tick_error", None),
                    recording_status=self.session.status() if self.session else dict(state='idle'),
                    input_health=self.source.health.snapshot() if self.source else {},
                    glove_health=self.source.glove_status() if hasattr(self.source, 'glove_status') else {},
                    signal_source=getattr(self.source, 'mode', 'teleop'),
                    real_robot=self.source.real_status() if hasattr(self.source, 'real_status') else {},
                    autopilot=None,
                    output=str(self.options.output))
        if self.realtime_source is not None:
            result.update(self.realtime_source.status)
        elif hasattr(self.source, 'status_fields'):
            result.update(self.source.status_fields())
        if hasattr(self.backend, 'status_fields'):
            result.update(self.backend.status_fields())
        if self.session is not None:
            main_view = self.session.meta.get('session', {}).get('main_view_renderer')
            if main_view is not None:
                result['main_view_renderer'] = main_view
        result['realtime_metrics'] = self.realtime_metrics()
        if not include_inputs:
            result['topics'] = self.topics.list()
        if self.clock_stats is not None:
            result['platform_validity'] = self.clock_stats.validity()
            result['time_scale'] = self.clock_stats.time_scale_status()
        elif stats := getattr(self.session, 'session_clock_stats', None):
            result['platform_validity'] = stats.validity()
        result.update(task=self.task_runtime.status() if self.task_runtime else dict(id=self.options.task, channels={}, actions={}, cell_state={}, plugin_error=None),
            workbench=None if self.scene is None else self.scene.identity['workbench'],
            takeover={} if self.gate is None else self.gate.decisions, limits=dict(self.limits_status,report=None if self.gate is None else self.gate.report), scene_check=self.scene_check,
            hardware_lease=self.hardware.status() if self.hardware else self.options.hardware_lease or dict(held=False, owner=None))
        if self.teleop_monitor.latest is not None:
            result['teleop'] = self.teleop_monitor.latest
        if include_inputs:
            from dexstation.inputs.replay import snapshot_input_events, ros_command_topics
            result['input_topics'] = ros_command_topics(self.options.ros_topic_prefix) if source_capabilities(self.options.source).ros_topics else {}
            result['glove_overlay'] = getattr(self.source, 'glove_samples', {})
            result['glove_overlay_error'] = getattr(self.source, 'glove_error', None)
            result['glove_layers'] = getattr(self, 'glove_layers', None)
            result['snapshot_inputs'] = snapshot_input_events(self.source) if self.source else {}
            result['mapping_versions'] = self.session.meta.get('mapping_versions', {}) if self.session else {}
            result['arm_mapping'] = self.session.meta.get('arm_mapping') if self.session else None
        return result

    def emit(self, force=False):
        if force or time.monotonic()-self.last_publish >= .1:
            state = self.status()
            self.publish(state)
            if hasattr(self.view, 'publish_topic_catalog'):
                self.view.publish_topic_catalog(state['topics'])
            if force and self.last_row:
                self.publish_view()
            self.last_publish = time.monotonic()

    def fail_video(self, exc):
        self.view_fault = str(exc)
        if self.session.writer:
            self.session.finish_video = None
            self.session.finish(error=f'Episode video: {exc}')
        else:
            self.session.control_log.write(json.dumps(dict(action='operator_view/failed', reason=str(exc)))+'\n')

    def publish_view(self, **kwargs):
        if (self.view is None or getattr(self, 'view_fault', None) or
                self.session.writer and self.session.recording_state == 'saving'):
            return
        if getattr(getattr(self.view, 'episode_ticks', None), 'needs_restart', False):
            self.view_fault = self.session.last_failure['reason']
            return
        from dexstation.render.episode_video import EpisodeVideoError
        try:
            state = self.status(include_inputs=True)
            # Keep the topic catalog off the per-tick render payload.
            self.view.publish(state, **kwargs)
        except EpisodeVideoError as exc:
            self.fail_video(exc)

    def boundary(self):
        events, count = self.source.boundary()
        self.consume_events(events)
        self.flush_input_journal()
        return count

    def flush_input_journal(self):
        if self.live_pose and self.gate is not None:
            self.gate.flush_events()
        if self.pending_input_journal:
            events, self.pending_input_journal = self.pending_input_journal, []
            self.session.record_inputs(events)

    def consume_events(self,events,sim_time_s=None, *, measure_input=False):
        motion=getattr(self.backend,'motion',None)
        if self.initializing:
            input_events = [event for event in events if event['channel'] not in self.initializing]
        else:
            input_events = events
        if self.live_input is not None:
            if sim_time_s is None:
                sim_time_s=motion.ticks*.001 if motion is not None else self.observation_time()
            selected,journal=self.live_input.select(events,time.monotonic_ns(),sim_time_s, measure=measure_input)
            if self.initializing:
                selected = [e for e in selected if e['channel'] not in self.initializing]
            if self.gate is not None and self.live_pose:
                self.gate.receive([e for e in journal if e['channel'] not in self.initializing and not e.get('realtime_discarded', False)])
                self.live_sequences.update({e['channel']:e['sequence'] for e in selected})
            elif motion is not None:
                motion.schedule_events(selected,self.input_clock_origin_ns)
            else:
                from dexstation.control.commands import command_from_event
                self.live_commands.update({e['channel']:command_from_event(e) for e in selected})
                if selected:self.backend.apply([command_from_event(e) for e in selected])
                self.live_sequences.update({e['channel']:e['sequence'] for e in selected})
            # Filesystem stalls must happen outside the native-step input/apply
            # boundary. The next step samples fresh targets after a slow flush.
            self.pending_input_journal.extend(journal)
            return
        if self.clock_stats is not None:
            for event in events:
                if event.get('converted_command') is not None and not event.get('error') and not event.get('realtime_discarded'):
                    channel, sequence = event['channel'], event['sequence']
                    self.clock_receipts.setdefault(channel, {})[sequence] = event['received_monotonic_ns']
                    if motion is None:
                        self.live_sequences[channel] = sequence
        if motion is not None and self.input_clock_origin_ns is not None:
            motion.schedule_events(input_events,self.input_clock_origin_ns)
        if self.realtime_source is not None:
            self.pending_input_journal.extend(events)
        else:
            self.session.record_inputs(events)

    def replay_actions(self, sim_time_s):
        while self.replay_task_index < len(self.replay_task_events):
            payload=self.replay_task_events[self.replay_task_index]['payload']
            if payload['sim_time_s']-self.replay_task_origin > sim_time_s+1e-10:break
            self.replay_task_index+=1
            if payload['reply'].get('accepted'):
                self.control(dict(action='task-action',name=payload['name'],params=payload['params'],client='replay'))

    def before_replay_step(self, sim_time_s):
        if self.task_replay is not None:
            self.task_replay.advance(sim_time_s)
        self.replay_actions(sim_time_s)

    def before_live_step(self,sim_time_s):
        self.consume_events(self.source.drain_events(),sim_time_s, measure_input=self.clock_stats is not None)
        if self.gate is not None and self.live_pose:
            # IK runs on the collection grid. Native apply also detects input
            # expiry between issued goals.
            if sim_time_s + 1e-10 >= self.gate._next_map_s:
                commands = self.gate.filter()
                self.gate._next_map_s = sim_time_s + 1/self.options.rate_hz
                self.backend.apply(commands)
            elif getattr(self.backend, 'motion', None) is None:
                self.backend.apply([])

    def after_live_input(self):
        motion=getattr(self.backend,'motion',None)
        sequences=self.live_sequences if self.live_pose else motion.input_sequences if motion is not None else self.live_sequences
        self.live_input.mark_applied(sequences,time.monotonic_ns())

    def snapshot_recording_state(self):
        physical=self.backend.snapshot_motion_state()
        value=dict(version=CONTROLLER_SNAPSHOT_VERSION,physical=physical,commands=copy.deepcopy(self.session.commands),
                   input_clock_origin_ns=self.input_clock_origin_ns,takeover=self.takeover.snapshot(),
                   released_targets=None if self.gate is None else copy.deepcopy(self.gate.last))
        if self.scene is not None:
            value['physical']=physical['workbench']
            return dict(workbench=value, task=dict(physical=physical.get('task', {}),
                rng=copy.deepcopy(self.task_runtime.generator.bit_generator.state)))
        return value

    def warm_realtime_view(self):
        if not getattr(self.view, 'episode_ticks', None):
            return
        if hasattr(self.source, 'freeze_gloves'):
            self.source.freeze_gloves()
        self.view.warm_recording_view(native=True, inputs=dict(
            glove_overlay=getattr(self.source, 'glove_samples', {}),
            glove_layers=getattr(self, 'glove_layers', None)))

    def control(self, event):
        action = event.get('action')
        if action == 'topic-latest':
            from dexstation.recording.episode import _store_json

            sample = self.topics.latest(event['name'])
            value = dict(name=sample.topic, stamp=asdict(sample.stamp), value=sample.value) if sample else None
            with suppress(FileNotFoundError):
                reply = Path(event['reply'])
                try:
                    _store_json(reply, {'sample': value})
                except (ValueError, TypeError) as exc:
                    _store_json(reply, {'error': str(exc)})
            return
        request_id = event.get('request_id')
        self.control_result = dict(request_id=request_id, accepted=True, changed_wall_time_ns=time.time_ns())
        if action == 'init':
            self.start_init(event['parts'])
            self.emit(True)
            return
        if action == 'backend-action':
            part = event.get('params', {}).get('part')
            if event['name'] == 'part.set' and part in self.initializing:
                if event['params']['on']:
                    self.initializing[part].enabled_before = True
                else:
                    self.end_init(part, 'cancelled')
            try:
                self.control_result.update(self.backend.handle_control(event['name'], event.get('params', {})))
            except Exception as exc:
                self.control_result.update(accepted=False, error=str(exc))
            self.emit(True)
            return
        if self.options.rollout is not None and action in ('task-action', 'signal-source', 'retarget'):
            self.control_result.update(accepted=False, error='The source and task are fixed during certified replay.')
            self.emit(True)
            return
        if action == 'task-action':
            name, params = event.get('name'), event.get('params', {})
            recording = self.session.writer is not None
            try:
                if self.task_runtime is None or name not in self.scene.actions:
                    raise ValueError('Unknown task action')
                if recording and self.scene.actions[name].get('while_recording') == 'forbidden':
                    self.control_result.update(accepted=False, error_code='recording_active', error='Task action forbidden while recording')
                else:
                    self.control_result['result'] = _json_value(self.task_runtime.action(name, params))
            except Exception as exc:
                self.control_result.update(accepted=False, error=' '.join(str(exc).split()))
            payload = _json_value(dict(name=name, params=params, reply=self.control_result,sim_time_s=self.observation_time()))
            self.session.control_log.write(json.dumps(dict(action='task/action', **payload))+'\n')
            if recording and self.scene is not None and self.scene.task['id']!='empty':
                self.session.writer.event('task', 'action', payload)
            self.emit(True)
            return
        if action == 'retarget':
            if self.session.writer or self.session.recording_state in ('recording','saving','checking'):
                self.control_result.update(accepted=False,error_code='recording_active')
                self.emit(True)
                return
            self.options.retarget = event['method']
            self.source.retarget = event['method']
            self.source.glove_geometry = None
            self.session.meta['retarget'] = event['method']
            self.session.control_log.write(json.dumps(dict(event,wall_time_ns=time.time_ns()))+'\n')
            self.session.control_log.flush()
            self.emit(True)
            return
        if action == 'signal-source':
            recording = self.session.writer or self.session.recording_state in ('recording','saving','checking')
            if recording or not hasattr(self.source, 'switch'):
                self.control_result.update(accepted=False,error_code='recording_active' if recording else 'source_fixed')
                self.emit(True)
                return
            try:
                self.source.switch(event['source'])
            except (ValueError, OSError) as exc:
                self.control_result.update(accepted=False,error_code='source_failed',error=str(exc))
                self.emit(True)
                return
            self.session.control_log.write(json.dumps(dict(event,wall_time_ns=time.time_ns()))+'\n')
            self.session.control_log.flush()
            self.emit(True)
            return
        if action == 'glove-overlay':
            self.glove_layers = event['layers']
            self.emit(True)
            return
        if action == 'view':
            if self.view is None:
                raise ValueError('this session has no operator view')
            self.view.set_view(event['view'])
            self.emit(True)
            return
        if action == 'start':
            if self.options.scene_variant == 'free-space':
                self.control_result.update(accepted=False,error_code='debug_variant',error='free-space cannot be recorded')
                self.emit(True)
                return
            from dexstation.recording.video import FPS
            if getattr(self.view, 'episode_ticks', None) is not None and self.options.rate_hz != FPS:
                self.control_result.update(accepted=False, error_code='recording_rate',
                    error=f'Episode video requires a {FPS} Hz control rate.')
                self.emit(True)
                return
            health = self.source.health.snapshot()
            unhealthy = [k for k,c in health.items() if c['warning']]
            error = ('recording_active' if self.session.writer else
                     'real_robot_source' if getattr(self.source, 'mode', 'teleop') == 'real_robot' else
                     'input_unhealthy' if source_capabilities(self.options.source).health_gate and unhealthy and
                     not (event.get('force') or event.get('is_web')) else None)
            if error:
                self.control_result = dict(request_id=request_id, accepted=False, error_code=error, unhealthy=unhealthy)
                self.emit(True)
                return
            event = dict(event, health_snapshot=health)
        if action == 'start' and self.session.writer is None:
            if self.realtime_source is not None:
                self.realtime_source.wait()
            self.receiver_start = self.boundary()
            self.session.record_runtime_metrics(self.realtime_metrics())
            self.session.control(event)
            self.session.writer.meta.update(receive_start_sequence=self.receiver_start,
                                             receive_end_sequence=self.receiver_start, received_input_messages=0)
            if self.view:
                from dexstation.render.episode_video import EpisodeVideoError
                try:
                    if getattr(self, 'view_fault', None):
                        self.view.restart_recording_workers()
                        self.view_fault = None
                    if video := getattr(self.view, 'episode_ticks', None):
                        if self.options.clock == 'realtime':
                            self.warm_realtime_view()
                        else:
                            self.view.warm_recording_view()
                        self.session.writer.meta['recording_cameras'] = self.view.recording_cameras
                        video.start(self.session.writer.path.name, self.recording_receipt)
                        self.session.finish_video = video.finish
                except EpisodeVideoError as exc:
                    self.fail_video(exc)
                    self.control_result.update(accepted=False, error_code='recording_failed', error=str(exc))
            if self.session.writer:
                for part in self.initializing:
                    self.init_event(part, 'start', boundary='recording_started')
                if self.task_runtime and self.task_runtime.replay_reset is not None:
                    self.task_runtime.replay_reset(self.task_runtime)
                if hasattr(self.source, 'recording_started'):
                    self.source.recording_started()
                    self.session.control(dict(action='note', text=self.source.episode_note()))
        elif action == 'stop' and self.session.writer:
            for part in self.initializing:
                self.init_event(part, 'end', boundary='recording_stopped')
            if hasattr(self.source, 'summary_note'):
                if self.realtime_source is not None:
                    self.realtime_source.wait()
                self.session.control(dict(action='note', text=self.source.summary_note()))
            count = self.boundary()
            self.session.record_runtime_metrics(self.realtime_metrics())
            if self.session.writer:
                self.session.writer.meta.update(receive_end_sequence=count, received_input_messages=count-self.receiver_start)
                self.session.control(event)
        else:
            self.session.control(event)
        self.emit(True)

    def run(self):
        a = self.options
        entry = get_source(a.source)
        capabilities = entry.capabilities
        self.live_pose = capabilities.teleop_calibration
        success = False
        progress = _RunProgress(begin=time.monotonic())
        if a.clock == 'realtime' and 'simulation' in get_backend(a.backend).modes:
            self.clock_stats = ClockStats(a.output.name, a.rate_hz)
        try:
            loop_inputs = self._setup_run(entry, capabilities, progress)
            self._run_steps(capabilities, progress, *loop_inputs)
            success = True
        except KeyboardInterrupt:
            success = False  # CLI retains interrupted status on Ctrl+C
        except Exception as exc:
            self.mark_failure(exc, progress.ticks + 1)
            raise
        finally:
            try:
                self._finalize_run(success)
            except Exception as exc:
                if self.clock_stats is not None and self.error is None:
                    self.mark_failure(exc)
                    self.state = 'failed'
                    self.emit(True)
                raise
        result = dict(clock=a.clock, ticks=progress.ticks, sim_time_s=self.last_row.get('sim_time_s', 0),
                      wall_elapsed_s=time.monotonic()-progress.begin, decode_errors=self.source.decode_errors,
                      source_cycles=getattr(self.source, 'cycles', 0))
        if progress.stopped_by is not None:
            result['stopped_by'] = progress.stopped_by
        if self.clock_stats is not None:
            result.update(platform_validity=self.clock_stats.validity(), clock_metrics=self.clock_stats.summary(),
                          time_scale=self.clock_stats.time_scale())
            if pipeline := self.clock_stats.recording_pipeline():
                result['recording_pipeline'] = pipeline
        elif stats := getattr(self.session, 'session_clock_stats', None):
            result['platform_validity'] = stats.validity()
        (a.output/'result.json').write_text(json.dumps(result, indent=2)+'\n')
        return result

    def _setup_run(self, entry, capabilities, progress):
        """Prepare inputs, physics, recording, and the view in their original order."""
        a = self.options
        configure_runtime()
        from dexstation.control.joint_motion import resolve_profile
        replay_episode = None
        replay_meta = {}
        if capabilities.replay and a.replay is not None and a.replay.is_dir():
            if (a.replay/'episode.json').is_file():
                from dexstation.recording.episode import read_episode
                replay_episode=read_episode(a.replay)
                if replay_episode.meta.get('task_recording', {}).get('mode') == 'replace':
                    raise ValueError('Replay requires the global robot and input recording.')
                replay_meta=replay_episode[0]
        motion_option=a.motion_profile
        if replay_episode is not None and motion_option == 'auto':
            motion_option=(replay_meta.get('motion_model') or {}).get('profile') or 'legacy'
        profile=resolve_profile(motion_option,a.source,None if replay_episode is not None else a.replay)
        initial=(replay_episode.workbench.meta.get('initial_state') if replay_episode is not None else
                 replay_meta.get('motion_initial_state') if profile else None)
        environment_collisions=a.scene_variant=='full'
        gamepad_collisions=a.scene_variant!='free-space'
        if replay_episode is not None:
            if replay_episode.meta['identity']['backend']['name'] != a.backend:
                raise ValueError('Stateful replay requires the recorded physics backend')
            self.scene=scene_from_episode(replay_episode)
            if replay_episode.task:
                self.replay_task_events=[e for e in replay_episode.task.events if e['kind']=='action']
                self.replay_task_origin=0. if initial else replay_meta.get('recording_start_sim_time_s',0.)
            spec=self.scene.spec
        else:
            self.scene=a.runtime_scene or compose_options(a)
        if self.scene:
            if entry.required_workbenches:
                from dexstation.profiles.workbenches import selected_workbench_lineage, workbench_lineage
                identifier = self.scene.identity['workbench']['name']
                lineage = workbench_lineage(identifier)
                if replay_episode is None and len(lineage) == 1 and a.workbench != identifier:
                    selected = selected_workbench_lineage(a.workbench)
                    if selected[0] == identifier:
                        lineage = selected
                validate_source_workbench(entry, lineage)
            self.task_runtime=TaskRuntime(self.scene, a.task_options, topics=self.topics, recording=self.recording)
            if capabilities.task_declared and not any(item['id']==a.source for item in self.scene.task['sources']):
                raise ValueError(f"Task {self.scene.task['id']} does not declare source {a.source}")
            if capabilities.task_declared:
                declaration = next(item for item in self.scene.task['sources'] if item['id'] == a.source)
                if self.task_runtime.plugin is None:
                    raise ValueError('task source needs a registered plugin')
                self.task_runtime.plugin.resolve(declaration['module'])
            self.scene_check=validate_initial_state(self.scene)
            if self.scene_check.get('checked') and self.scene_check.get('ok') is False:
                raise ValueError('Initial-state geometry check failed: '+self.scene_check.get('reason', 'invalid scene'))
            if self.limits is None:
                self.limits,self.limits_status=load_control_limits(self.scene)
            else:
                self.limits=self.limits.with_task_keep_out(self.scene.task['keep_out'])
                self.limits_status=dict(enabled=True,reason=None)
            spec=self.scene.spec
        if 'real_robot' in get_backend(a.backend).modes:
            require_control_limits(self.limits_status)
        from dexstation.model.station_math import StationMath
        from dexstation.model.mechanics import mechanical_parameters
        if capabilities.teleop_calibration:
            from dexstation.control.takeover import load_takeover
            mapper = MasterIntentMapper(self.scene, startup=a.arm_startup,
                margin_deg=mechanical_parameters(spec)['soft_limit_margin_deg'])
            if not self.takeover_supplied:
                self.takeover = load_takeover(self.scene.takeover_path)
        else:
            # Legacy mapper metadata/old raw recording diagnostics only;
            # replay and task autopilots retain their existing target paths.
            mapper = ArmMapper({s: getattr(spec, s+'_arm').home_q for s in ('left', 'right')},
                startup=a.arm_startup, station_math=StationMath() if profile else None,
                margin_deg=mechanical_parameters(spec)['soft_limit_margin_deg'])
        if capabilities.hardware_lease and not a.hardware_lease:
            self.hardware=HardwareLease()
            self.hardware.acquire(port=a.port,task=self.scene.task['id'] if self.scene else a.task)
        context = SourceContext(a, spec, mapper, self.scene, profile,
            replay_episode, replay_meta, initial, self.services.geometry_provider,
            topics=self.topics, recording=self.recording)
        self.source = entry.factory(context)
        if capabilities.real_robot_mirror:
            self.source = self.services.wrap_source(self.source, context)
        self.backend = create_backend(a.backend, self.scene or spec, work_dir=a.output.with_name(a.output.name+'-physics'),
            render=False, resource_root=a.resource_root, environment_collisions=environment_collisions,
            gamepad_collisions=gamepad_collisions, motion_profile=profile)
        view_spec=self.scene
        self.backend.reset()
        if a.rollout is not None:
            if a.backend == 'real':
                self.backend.configure_rollout(a.rollout, self.limits)
            else:
                self.backend.initialize_rollout(a.rollout.certificate['start_pose_rad'])
                if a.rollout.rollout.get('interpolation') == 'arm_init':
                    self.backend.motion.synchronized_arm_duration_ms = a.rollout.rollout['duration_ms']
                for commands in self.source.events:
                    for command in commands:
                        self.backend.motion.schedule(command, command.stamp)
        if initial:
            physical=initial['physical']
            if replay_episode is not None:
                physical=dict(workbench=physical, task=replay_episode.task.meta.get('initial_state', {}).get('physical', {}) if replay_episode.task else {})
            self.backend.restore_motion_state(physical)
            self.takeover.restore(initial.get('takeover', {}))
        if getattr(self.source, 'pose_target_replay', False):
            self.source.row_time_origin_s = self.observation_time()
        hand_bounds = getattr(self.backend, 'teleop_hand_bounds', {})
        if get_backend(a.backend).supports_workers and a.mujoco_workers > 1:
            self.backend.mj.mju_threadpool(self.backend.data, a.mujoco_workers)
        self.session = getattr(self.backend, 'session_factory', Session)(a.output, self.scene or spec, self.backend,
            input_source_meta(a.source, a.replay, a.loop_replay),
            mapper=mapper, fps=a.rate_hz, topics=self.topics, recording=self.recording, **(dict(task_format=self.scene.task.get('recording', {}).get('format'),
                workbench_meta=dict(scene_check=self.scene_check, limits=self.limits_status,started_cameras=[]),
                task_meta=dict(solver_record={'objects':getattr(self.backend,'solver_record',{}).get('objects',{})},seed=self.scene.frozen.get('seed'), action_rng_initial_state=self.task_runtime.initial_rng_state, runtime_objects=_json_value([asdict(o) for o in self.scene.objects]))) if self.scene else {}))
        self.session.meta['task_options'] = copy.deepcopy(a.task_options)
        if a.rollout is not None:
            self.session.meta['rollout'] = a.rollout.certificate
            if a.backend == 'real':
                self.session.meta['rollout_recording'] = dict(clock_domain='host_monotonic_ns',
                    cameras={name: dict(video=f'videos/{name}/color.mkv', frames=f'videos/{name}/frames.jsonl',
                                        summary=f'videos/{name}/archive-summary.json') for name in a.rollout.cameras})
        if self.scene:
            if replay_episode is not None and replay_episode.task and 'initial_state' in replay_episode.task.meta:
                rng_state=replay_episode.task.meta['initial_state'].get('rng')
                if rng_state:self.task_runtime.generator.bit_generator.state=rng_state
            self.session.meta['solver_record']={'robots':getattr(self.backend,'solver_record',{}).get('robots',{})}
            self.task_runtime.backend=self.backend
            self.topics.set_sim_time(self.observation_time())
            if self.task_runtime.configure_recording is not None:
                self.task_runtime.configure_recording(self.task_runtime)
            self.task_runtime.on_plugin_error=self.record_plugin_error
            if capabilities.teleop_calibration:
                self.gate = LiveControlGate(self.scene, self.backend, self.session, self.limits,
                                            self.takeover, source=self.source, udp_targets=a.source == 'udp')
            else:
                self.gate=ControlGate(self.scene,self.backend,self.session,self.limits,self.takeover)
            self.backend.control_gate = self.gate
            if initial and initial.get('released_targets'):self.gate.last=copy.deepcopy(initial['released_targets'])
            target_method='_apply_targets' if hasattr(self.backend,'_apply_targets') else 'apply'
            apply_targets=getattr(self.backend,target_method)
            self.init_apply_targets = apply_targets
            motion = getattr(self.backend, 'motion', None)
            if motion is not None:
                # Gate goals once, then slew/filter once. Native writers receive
                # only the generated reference and cannot substitute a goal.
                motion.admission = self.gate.admit_targets
                if capabilities.teleop_calibration:
                    motion.admission_transition = self.gate.admission_transition
                    motion.transition_admission = self.gate.admit_transition
            elif capabilities.teleop_calibration:
                setattr(self.backend, target_method,
                        lambda commands: apply_targets(self.gate.filter_targets(self.source_commands(commands))))
            elif a.rollout is not None:
                setattr(self.backend, target_method,
                        lambda commands: apply_targets(self.gate.filter(commands, require_release=True)) if commands else None)
            else:
                setattr(self.backend,target_method,lambda commands: apply_targets(self.gate.filter(self.source_commands(commands))))
        if get_backend(a.backend).supports_workers:
            self.session.meta['mujoco_workers'] = a.mujoco_workers
        motion = getattr(self.backend, 'motion', None)
        self.session.meta['motion_model'] = (dict(motion.metadata(), drives=self.backend.motion_drives)
                                              if motion is not None else None)
        if motion is not None or self.scene is not None:
            self.session.initial_state_provider=self.snapshot_recording_state
            self.session.last_sim_time_s=self.observation_time()
            self.session.meta['controller_placeholders']={}
            self.session.meta['input_sequence_semantics']='last event delivered to the controller, not latest received'
            if initial:self.session.commands=copy.deepcopy(initial['commands'])
        if capabilities.replay and self.task_runtime and (
                self.task_runtime.replay_event is not None or self.task_runtime.replay_reset is not None):
            self.task_replay = _TaskReplay(
                self.task_runtime, replay_episode.task if replay_episode is not None else None,
                replay_meta.get('recording_start_sim_time_s', 0.), self.session.last_sim_time_s,
                getattr(self.source, 'cycle_s', None) if a.loop_replay else None)
        self.session.meta['retarget'] = a.retarget
        from dexstation.render.camera_shaders import cap_letters_enabled
        self.session.meta.setdefault('session', {}).update(
            clock=a.clock, simulated_camera_render=dict(cap_letters=cap_letters_enabled()))
        if self.clock_stats is not None:
            self.session.session_clock_stats = self.clock_stats
        self.session.on_status = lambda: self.emit(True)
        if a.note:
            self.control(dict(action='note', text=a.note))
        if a.view:
            from dexstation.render.operator_view import OperatorView
            view_config = a.view_config or Path(__file__).parents[1]/'render/data/operator_view.yaml'
            self.view = getattr(self.backend, 'view_factory', OperatorView)(self.backend, view_config,
                a.output/'view', view_spec, a.port, collection=True, host=a.host, resources=a.resource_root, diagnostics=a.diagnostics,
                geometry_provider=self.services.geometry_provider, retarget=a.retarget)
            self.session.recording_cameras = getattr(self.view, 'recording_cameras', [])
            self.session.recording_camera_settings = getattr(self.view, 'recording_camera_settings', [])
            if main_view := getattr(self.view, 'main_view_renderer', None):
                self.session.meta['session']['main_view_renderer'] = main_view
            self.emit(True)
            self.view.wait_ready(self.stop)
        self.state = 'running'
        progress.begin = time.monotonic()
        physics_start=self.observation_time()
        self.input_clock_origin_ns = self.session.meta.get(
            'monotonic_origin_ns', time.monotonic_ns() - round(physics_start * 1e9))
        self.session.meta['input_clock_origin_ns']=self.input_clock_origin_ns
        self.rtf=RealtimeFactor(progress.begin,physics_start)
        if capabilities.latest_input:
            from dexstation.runtime.health import CHANNELS
            self.live_input=LatestInput(required_channels=CHANNELS if capabilities.health_gate else ())
            self.backend.before_step=self.before_live_step
            self.backend.after_input=self.after_live_input
            self.session.meta['realtime_input_policy']=dict(mode='latest_per_native_step',
                max_delay_s=self.live_input.max_delay_s,
                stale='discard new stale targets; hold previous target; report stale_channels')
        if self.task_replay is not None or self.replay_task_events:
            self.backend.before_step = self.before_replay_step
        if a.record:
            self.control(dict(action='start'))
            if self.control_result.get('error_code') == 'recording_rate':
                raise ValueError(self.control_result['error'])
            if a.rollout is not None and not self.session.writer:
                raise RuntimeError('Certified execution requires recording before arm enable.')
        if hasattr(self.source, 'attach_session'):
            self.source.attach_session(self.session)
        if a.clock == 'realtime':
            if not a.record and not (self.stop and self.stop.is_set()):
                from dexstation.render.episode_video import EpisodeVideoError
                try:
                    self.warm_realtime_view()
                except EpisodeVideoError as exc:
                    self.fail_video(exc)
            self.realtime_schedule = RealtimeSchedule(time.monotonic_ns(), physics_start, a.rate_hz)
            if self.clock_stats is not None and capabilities.async_realtime:
                self.realtime_source = RealtimeSource(self.source)
                self.backend.before_step = self.before_realtime_source_step
        if a.rollout is None and 'simulation' in get_backend(a.backend).modes:
            source_step = getattr(self.backend, 'before_step', None)

            def step_input(sim_time_s):
                if source_step is not None:
                    source_step(sim_time_s)
                if self.initializing:
                    self.advance_init(sim_time_s)

            self.backend.before_step = step_input
        n = None if a.duration is None else max(1, round(a.duration*a.rate_hz))
        if a.rollout and n is not None:
            n = math.ceil(a.duration * a.rate_hz)
        return motion, hand_bounds, physics_start, n

    def source_commands(self, commands):
        return [c for c in commands if command_part(c) not in self.initializing] if self.initializing else commands

    def init_reference(self, part):
        reference = self.backend.applied_reference.get(part)
        if reference is not None:
            return reference
        side, kind = part.split('_')
        observation = self.backend.observe()
        robot = observation.robot if isinstance(observation, StepObservation) else observation
        return getattr(robot, kind + '_q')[0 if side == 'left' else 1]

    def set_init_reference(self, command):
        part = command_part(command)
        if isinstance(command, ArmCommand):
            self.gate.last[command.side] = list(command.positions)
        else:
            self.gate.hands[command.side] = [command.joint_positions[name] for name in G20_JOINT_NAMES]
        self.init_commands[part] = command

    def apply_init_target(self, command):
        self.init_apply_targets([command])
        motion = getattr(self.backend, 'motion', None)
        if motion is not None:
            motion.set_init_reference(command)
        self.set_init_reference(command)

    def init_event(self, part, phase, *, outcome=None, boundary=None):
        payload = dict(part=part, phase=phase, sim_time_s=self.observation_time(), wall_time_ns=time.time_ns())
        if outcome is not None:
            payload['outcome'] = outcome
        if boundary is not None:
            payload['boundary'] = boundary
        else:
            self.session.control_log.write(json.dumps(dict(action='init', **payload)) + '\n')
            self.session.control_log.flush()
        if self.session.writer:
            self.session.writer.event('workbench', 'init', payload)

    def start_init(self, parts):
        hardware = self.options.backend == 'real'
        for part in parts:
            if part in self.initializing:
                continue
            self.init_errors.pop(part, None)
            if self.options.rollout is not None:
                self.init_errors[part] = 'Init is unavailable during certified rollout execution.'
                continue
            init = PartInit(part, hardware, time.monotonic())
            self.initializing[part] = init
            self.init_event(part, 'start')
            try:
                if hardware:
                    init.enabled_before = self.backend.prepare_part_init(part)
                if part.endswith('_arm'):
                    if self.arm_init_solver is None:
                        self.arm_init_solver = ThreadPoolExecutor(max_workers=2, thread_name_prefix='arm-init')
                    if part not in self.arm_init_solutions:
                        arm = getattr(self.scene.spec, part)
                        self.arm_init_solutions[part] = self.arm_init_solver.submit(solve_arm_init, arm, part.removesuffix('_arm'))
                    init.solution = self.arm_init_solutions[part]
                motion = getattr(self.backend, 'motion', None)
                if motion is not None:
                    motion.begin_init(part)
                if isinstance(self.gate, LiveControlGate):
                    side, kind = part.split('_')
                    for mapping in (self.gate.latest, self.gate.received, self.gate.input_commands, self.gate.commands):
                        mapping.pop(part, None)
                    if kind == 'arm':
                        self.gate.accepted[side] = None
                        self.gate.pending.pop(side, None)
                self.live_commands.pop(part, None)
                self.live_sequences.pop(part, None)
            except (OSError, RuntimeError, ValueError) as exc:
                self.end_init(part, 'failed', str(exc))

    def end_init(self, part, outcome, error=None):
        init = self.initializing.pop(part)
        motion = getattr(self.backend, 'motion', None)
        if motion is not None:
            motion.initializing.discard(part)
        if init.enabled_before is not None:
            try:
                self.backend.finish_part_init(part, init.enabled_before, outcome)
            except (OSError, RuntimeError, ValueError) as exc:
                error = error or str(exc)
                outcome = 'failed'
        if error is not None:
            self.init_errors[part] = f"{part.replace('_', ' ').capitalize()} Init: {error}"
        self.init_event(part, 'end', outcome=outcome)
        self.emit(True)

    def advance_init(self, now):
        for part, init in list(self.initializing.items()):
            try:
                complete = init.advance(self, now)
            except (OSError, RuntimeError, ValueError) as exc:
                self.end_init(part, 'failed', str(exc))
            else:
                if complete:
                    self.end_init(part, 'complete')

    def _run_steps(self, capabilities, progress, motion, hand_bounds, physics_start, n):
        """Advance collection while retaining partial progress if a step is interrupted."""
        a = self.options
        schedule = self.realtime_schedule
        simulated = 'simulation' in get_backend(a.backend).modes
        last_boundary_ns = last_writer = None
        if schedule is not None:
            # A full period is due before the first native advance.
            self.pace_until(schedule.deadline(schedule.origin_ns), cancellable=True)
        while (n is None or progress.ticks < n) and not (self.stop and self.stop.is_set()):
            if getattr(self.source, 'complete', False) and not self.initializing:
                break
            tick = progress.ticks + 1
            if motion is None and self.live_input is None and self.clock_stats is None:
                self.consume_events(self.source.drain_events())
            while True:
                try:
                    self.control(self.controls.get_nowait())
                except queue.Empty:
                    break
            if self.view:
                for event in self.view.events():
                    self.control(event)
            if schedule is not None:
                started_ns = time.monotonic_ns()
                previous_sim_s = self.last_row.get('sim_time_s', schedule.sim_origin_s)
            if self.live_input is not None:
                self.live_input.tick_breaks.clear()
            video = getattr(self.view, 'episode_ticks', None) if self.session.writer else None
            if video:
                from dexstation.render.episode_video import EpisodeVideoError
                try:
                    occupancy, queue_wait_s = video.await_slot()
                except EpisodeVideoError as exc:
                    self.fail_video(exc)
                    video = None
            now = {
                'simulation': lambda: ((progress.ticks+(1 if motion is not None else 0))/a.rate_hz
                    if capabilities.replay else self.last_row.get('sim_time_s', physics_start)),
                'wall': time.monotonic,
            }[capabilities.clock]()
            if a.rollout is not None and not simulated:
                self.backend.check_rollout()
                if self.backend.rollout_ready and a.rollout is not self.backend.rollout:
                    a.rollout = self.backend.rollout
                    self.source.cycle_s = a.rollout.certificate['ticks'] / 1000
                    self.gate.last = {side: a.rollout.certificate['start_pose_rad'][side+'_arm']
                                      for side in ('left', 'right')}
                    metadata = dict(rollout=a.rollout.certificate, rollout_preflight=self.backend.rollout_diagnostics)
                    self.session.meta.update(metadata)
                    if self.session.writer:
                        self.session.writer.meta.update(metadata)
                now = time.monotonic()
                if self.source.start is not None and now - self.source.start >= self.source.cycle_s:
                    if self.source.last_index != (0, len(self.source.times) - 1):
                        raise RuntimeError('Rollout ended before its final segment was issued.')
                    if self.session.writer:
                        self.session.writer.meta['stopped_by'] = 'duration_limit'
                    break
                commands = self.source.poll(now) if self.backend.rollout_ready else []
                if commands:
                    from dexstation.control.rollout_preflight import segment_commands
                    segment = int(self.source.last_index[1])
                    planned = a.rollout.rollout['segments']
                    started = planned[segment]['start_ms']
                    ended = planned[segment + 1]['start_ms'] if segment + 1 < len(planned) else a.rollout.rollout['duration_ms']
                    self.backend.apply(c for c in segment_commands(planned[segment])
                                       if c.side+'_arm' in self.backend.rollout_moving)
                    if self.session.writer:
                        self.session.writer.event('workbench', 'rollout_segment', dict(
                            certificate_id=a.rollout.id, ordinal=segment, label=planned[segment].get('label'),
                            start_ms=started, end_ms=ended, issued_monotonic_ns=dict(self.backend.rollout_issue_ns),
                            first_output_monotonic_ns=None))
            else:
                commands = self.source.poll(now) if self.realtime_source is None else []
            try:
                if self.live_input is not None and capabilities.teleop_calibration and motion is None:
                    self.before_live_step(self.observation_time())
                if self.realtime_source is not None:
                    self.realtime_source.check()
                    if motion is None:self.before_realtime_source_step(self.observation_time())
                elif self.live_input is None:
                    if a.rollout is not None and simulated:
                        self.session.record_inputs(self.source.drain_events())
                    elif motion is not None or self.clock_stats is not None:
                        self.consume_events(self.source.drain_events())
                    if motion is None and a.rollout is None:
                        self.backend.apply(commands)
                if self.task_replay is not None or self.replay_task_events:
                    self.before_replay_step(self.observation_time())
                if self.initializing and not simulated:
                    self.advance_init(time.monotonic())
                applied_ns = time.monotonic_ns()
                self.backend.step(schedule.period if self.clock_stats is not None else 1/a.rate_hz)
            except ControlTickError as exc:
                if a.rollout is not None:
                    raise
                if self.session.writer:
                    self.session.finish(error=f'Control tick: {exc}')
                elif getattr(self, 'control_tick_error', None) != str(exc):
                    self.session.control_log.write(json.dumps(dict(action='control/tick_failed', reason=str(exc)))+'\n')
                self.control_tick_error = str(exc)
                progress.ticks += 1
                self.emit(True)
                if schedule is not None:
                    self.pace_until(schedule.deadline(started_ns))
                continue
            self.control_tick_error = None
            self.flush_input_journal()
            motion_state = None if motion is None else motion.status()
            if capabilities.teleop_calibration:commands=list(self.gate.input_commands.values())
            elif motion is not None:commands=list(motion.input_commands.values())
            elif self.live_input is not None or self.realtime_source is not None:
                commands = list(self.live_commands.values())
            if self.init_commands:
                current = {command_part(c): c for c in commands}
                current.update(self.init_commands)
                commands = list(current.values())
                self.init_commands = {part: c for part, c in self.init_commands.items() if part in self.initializing}
            observation=self.backend.observe()
            robot = observation.robot if isinstance(observation, StepObservation) else observation
            if simulated:
                for name in ('sim_time_s', 'arm_q', 'hand_q', 'palm_pose_world', 'fingertip_pose_world'):
                    if not np.isfinite(getattr(robot, name)).all():
                        raise FloatingPointError(f'Non-finite physics observation: {name}')
                if isinstance(observation, StepObservation):
                    for name, pose in observation.object_poses.items():
                        if not np.isfinite(pose).all():
                            raise FloatingPointError(f'Non-finite physics observation: {name} pose')
            self.topics.set_sim_time(robot.sim_time_s)
            stamp = self.topics.stamp()
            if isinstance(observation, StepObservation):
                self.topics.publish('robot', vars(robot), stamp=stamp)
                self.topics.publish('task', observation.task, stamp=stamp)
                self.topics.publish('task/object_poses', observation.object_poses, stamp=stamp)
                for name, value in observation.task.items():
                    self.topics.publish(f'task/{name}', value, stamp=stamp)
                if observation.control is not None:
                    self.topics.publish('robot/control', observation.control, stamp=stamp)
            else:
                self.topics.publish('robot', vars(robot), stamp=stamp)
            if self.task_replay is not None:
                self.task_replay.advance(robot.sim_time_s)
            if self.realtime_source is None or (tick != n and self.realtime_source.ready()):
                if hasattr(self.source, 'sense_contacts') and hasattr(self.backend, 'contact_force'):
                    contact = self.backend.contact_force
                    if hasattr(self.source, 'contact_reader'):
                        contact = self.source.contact_reader(self.backend)
                    self.source.sense_contacts(contact)
                source_observation = (flatten_observation(observation) if capabilities.flattened_observation and
                                      isinstance(observation, StepObservation) else observation)
                if self.realtime_source is not None:
                    sim_time_s = observation.robot.sim_time_s if isinstance(observation, StepObservation) else observation.sim_time_s
                    self.realtime_source.submit(source_observation, sim_time_s)
                elif hasattr(self.source, 'observe'):
                    self.source.observe(source_observation)
            writer = self.session.writer
            if self.task_runtime and isinstance(observation, StepObservation):
                self.task_runtime.observe(observation, writer.path.name if writer else None)
            self.rtf.update(time.monotonic(),observation.robot.sim_time_s if isinstance(observation,StepObservation) else observation.sim_time_s)
            self.session.record_runtime_metrics(self.realtime_metrics())
            sequences = (self.live_sequences if self.live_pose else motion.input_sequences if motion is not None else
                         self.live_sequences if self.live_input is not None or self.clock_stats is not None else
                         getattr(self.source, 'polled_sequences', None))
            if writer is not None and self.session.unhealthy_at_start:
                self.session.record_input_recoveries(self.source.health.snapshot())
            row = self.session.record(observation, commands,
                applied_monotonic_ns=applied_ns, input_sequences=sequences,
                motion_reference=None if motion_state is None else
                    dict(control_time_s=motion_state['control_time_s'],reference=copy.deepcopy(self.backend.applied_reference),
                         **{key:motion_state[key] for key in ('accepted_goal','submitted_command','filtered_drive_reference')
                            if key in motion_state}))
            if row is None:
                progress.ticks += 1
                self.emit()
                if schedule is not None:
                    self.pace_until(schedule.deadline(started_ns))
                continue
            self.last_row = row
            if isinstance(observation,StepObservation):
                self.last_row.update(_json_value(asdict(observation.robot)))
                self.last_row.update(_json_value(observation.task))
            if motion is not None:
                self.last_row['motion_state'] = motion_state
            self.teleop_monitor.update(observation.robot if isinstance(observation,StepObservation) else observation, self.last_row.get('commands', {}),
                getattr(self.backend, 'applied_reference', {}), hand_bounds, time.monotonic())
            if video and self.session.writer:
                self.publish_view(recording_tick=dict(
                    step=writer.meta['rows']-1, realtime=schedule is not None,
                    queue_occupancy=occupancy, queue_wait_s=queue_wait_s))
            else:
                self.publish_view()
            progress.ticks += 1
            self.emit()
            if schedule is not None:
                finished_ns = time.monotonic_ns()
                self.pace_until(schedule.deadline(started_ns))
                paced_ns = time.monotonic_ns()
                if self.clock_stats is not None:
                    ages = self.command_ages(sequences, finished_ns)
                    # Include inter-tick journal work, and start a new wall interval
                    # when a recording boundary blocks to arm or save an episode.
                    wall_start_ns = started_ns if writer is not last_writer else last_boundary_ns
                    sample = schedule.sample(tick, started_ns, finished_ns, paced_ns, previous_sim_s,
                                             self.last_row['sim_time_s'], ages, wall_start_ns=wall_start_ns)
                    last_boundary_ns, last_writer = paced_ns, writer
                    if self.live_input is not None:
                        sample['input_breaks'] = sorted(self.live_input.tick_breaks)
                    if video:
                        sample['recording_queue_wait_s'] = queue_wait_s
                    self.clock_stats.add(sample)
                    self.session.record_clock_tick(sample)
        writer = getattr(self.session, 'writer', None)
        if getattr(self.source, 'complete', False):
            progress.stopped_by = 'source_complete'
            if writer is not None:
                writer.meta['stopped_by'] = progress.stopped_by
        elif n is not None and progress.ticks >= n and writer is not None and writer.meta.get('stopped_by') is None:
            # The session length, not a person or the session stop, ended this recording.
            writer.meta['stopped_by'] = 'duration_limit'

    def pace_until(self, deadline_ns, *, cancellable=False):
        while (remaining_ns := deadline_ns - time.monotonic_ns()) > 0:
            if cancellable and self.stop:
                if self.stop.wait(remaining_ns / 1e9):
                    break
            else:
                time.sleep(remaining_ns / 1e9)

    def recording_receipt(self, receipt):
        self.session.record_video_receipt(receipt)
        if self.clock_stats is not None:
            self.clock_stats.add_recording(receipt)

    def before_realtime_source_step(self, sim_time_s):
        events = [dict(event, scheduled_sim_time_s=sim_time_s) if event.get('converted_command') is not None
                  else event for event in self.source.drain_events()]
        if not events:
            return
        self.consume_events(events)
        if getattr(self.backend, 'motion', None) is None:
            from dexstation.control.commands import command_from_event
            for event in events:
                command = command_from_event(event)
                if command is not None and event['channel'] not in self.initializing:
                    self.live_commands[event['channel']] = command
                    self.live_sequences[event['channel']] = event['sequence']
            self.backend.apply(list(self.live_commands.values()))

    def command_ages(self, sequences, now_ns):
        if self.live_input is not None:
            return self.live_input.status(now_ns)['input_age_s']
        ages = {}
        for channel, sequence in (sequences or {}).items():
            received = self.clock_receipts.get(channel, {})
            if sequence in received:
                ages[channel] = max(0., (now_ns-received[sequence])/1e9)
            for older in tuple(received):
                if older < sequence:
                    del received[older]
        return ages

    def mark_failure(self, exc, tick=None):
        self.error = str(exc)
        if self.options.rollout and self.session and self.session.writer:
            if hasattr(self.backend, 'drain_recording_events'):
                for event in self.backend.drain_recording_events():
                    self.session.writer.event('real_backend', event['kind'], event)
            self.session.writer.event('workbench', 'rollout_failed', dict(
                certificate_id=self.options.rollout.id, reason=self.error,
                error_code=getattr(self.backend, 'rollout_error_code', None) or 'rollout_interrupted',
                monotonic_ns=time.monotonic_ns()))

        if tick is None:
            stats = self.clock_stats or getattr(self.session, 'clock_stats', None)
            tick = stats.last_tick + 1 if stats is not None else 1
        sim_time_s = self.last_row.get('sim_time_s', getattr(self.session, 'last_sim_time_s', 0.))
        if self.clock_stats is not None:
            self.clock_stats.add_break('session_failure', tick, sim_time_s, sim_time_s, detail=self.error)
            if self.session and self.session.writer:
                self.session.record_clock_break('session_failure', tick, sim_time_s, detail=self.error)

    def _finalize_run(self, success):
        """Close owned resources and preserve interrupted realtime recording metadata."""
        close_session = True
        try:
            for part in list(self.initializing):
                self.end_init(part, 'cancelled')
            if self.arm_init_solver is not None:
                self.arm_init_solver.shutdown(cancel_futures=True)
            if success and hasattr(self.backend, 'end_session'):
                self.backend.end_session()
            if self.realtime_source is not None:
                try:
                    self.realtime_source.close()
                finally:
                    if self.source:
                        self.source.close()
            elif self.source:
                self.source.close()
        except Exception as exc:
            if self.options.rollout is not None:
                self.mark_failure(exc)
                success = False
            elif self.clock_stats is None:
                close_session = False
            else:
                self.mark_failure(exc)
                success = False
            raise
        finally:
            self._close_recording_and_view(success, close_session=close_session)

    def _close_recording_and_view(self, success, *, close_session):
        try:
            if self.session and close_session:
                try:
                    count = self.boundary()
                    if self.session.writer:
                        self.session.record_runtime_metrics(self.realtime_metrics())
                        self.session.writer.meta.update(receive_end_sequence=count, received_input_messages=count-self.receiver_start)
                except Exception as exc:
                    if self.clock_stats is not None:
                        self.mark_failure(exc)
                        success = False
                        self.session.close('interrupted')
                    raise
                self.session.close('complete' if success else 'interrupted')
        finally:
            try:
                if self.view:
                    closing_view, self.view = self.view, None
                    close_options = dict(cancelled=bool(self.stop and self.stop.is_set()))
                    if getattr(self, 'view_fault', None):
                        close_options['tolerate_worker_failure'] = True
                    closing_view.close(**close_options)
            finally:
                try:
                    if self.backend:
                        self.backend.close()
                finally:
                    if self.hardware:self.hardware.close()
                self.state = 'stopped' if success or not self.error else 'failed'
                self.emit(True)


def run_managed(options, controls, stop, statuses, services=None):
    """Spawn target: all simulator and ROS ownership remains in this child."""
    def publish(state):
        # Health/status is latest-only; command journals never use this queue.
        try:
            statuses.put_nowait(state)
        except queue.Full:
            try:
                statuses.get_nowait()
                statuses.put_nowait(state)
            except (queue.Empty, queue.Full):
                pass
    controller = None
    try:
        controller = CollectionController(options, controls=controls, stop=stop, publish=publish, services=services)
        controller.run()
    except Exception as exc:
        if controller is None or controller.clock_stats is None:
            publish(dict(session_state='failed', error=str(exc), recording_status=dict(state='failed')))
        raise
