"""Loopback collection desk; owns simulation and registered read-only inputs."""
import asyncio
from copy import deepcopy
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import queue
import shutil
import secrets
from collections import deque
from dataclasses import asdict
import socket
import sys
import time
from uuid import uuid4
from tempfile import TemporaryDirectory

from dexstation.server.input_journal import InputStateJournal
from dexstation.config.site import site_value, workspace_root, repository_root, data_root
from dexstation.runtime.controller import CollectionOptions, run_managed, compose_options, scene_from_episode, TaskRuntime, backend_availability
from dexstation.runtime.real_stop import StopControl
from dexstation.runtime.health import HardwareLease, HardwareConflict, HardwareLockUnavailable, detect_safety, require_loopback, DISK_MIN_BYTES, SAFETY_INTERVAL_S
from dexstation.recording.episode import read_episode_manifest
from dexstation.recording.integrity import discard_episode, read_integrity
from dexstation.contracts.services import CameraConflict, InputConflict, ForeignPublisherError
from dexstation.contracts.session_options import SESSION_OPTION_KEYS, resolve_task_options, validate_task_options
from dexstation.config.service_defaults import configured_services
from dexstation.inputs.glove_recording import WebGloveRecording, GloveRecordingConflict, PROTOCOL
from dexstation.config.defaults import DEFAULT_WORKBENCH, DEFAULT_TASK
from dexstation.backends.registry import backend_entries
from dexstation.inputs.registry import get_source, resolve_clock, source_names, source_capabilities, validate_source_mode, validate_source_workbench
from dexstation.runtime.plugins import plugin_status, task_plugin, task_plugins
from dexstation.contracts.versions import API_PREFIX


def defaults():
    return dict(workbench=site_value('collection.workbench',DEFAULT_WORKBENCH),
                task=site_value('collection.task', DEFAULT_TASK), seed=None,
                backend=site_value('collection.backend'), source=site_value('collection.source'),
                scene_variant='full', duration=site_value('collection.duration'),
                rate_hz=site_value('collection.rate_hz'), replay=site_value('collection.replay'),
                loop_replay=site_value('collection.loop_replay'),
                motion_profile=site_value('collection.motion_profile','auto'), retarget='manus_anatomical',
                ros_topic_prefix=site_value('collection.ros_topic_prefix', ''),
                autopilot_tasks=None)


def describe_session_options(options, *, episode=None):
    """JSON-safe accepted start settings, independent of worker status packets."""
    result = dict({key: str(value) if isinstance(value, Path) else deepcopy(value)
                   for key in SESSION_OPTION_KEYS for value in (getattr(options, key),)}, episode=episode)
    if options.clock_deprecation:
        result['clock_deprecation'] = options.clock_deprecation
    return result


def resolve_start_options(values, *, default_values=None, episode=None, output=Path('.'), port=0, mode=None, rollout=None):
    """Resolve accepted request fields once for simulation and mode adapters."""
    v = dict(defaults(), **(default_values or {}))
    v.update(values)
    if 'duration_s' in values:
        v['duration'] = values['duration_s']
    replay = v.get('replay')
    if v.get('episode'):
        path = episode(v['episode'])
        meta = episode_metadata(path)
        v.update(source='replay', replay=str(path), backend=meta['backend_name'],
            scene_variant=meta['scene_variant']['name'] if isinstance(meta['scene_variant'],dict) else meta['scene_variant'],
            task=meta.get('identity',{}).get('task',{}).get('id','empty'),rate_hz=int(meta['fps']),
            duration=meta['rows']/float(meta['fps']), loop_replay=False)
        replay = v['replay']
    from dexstation.backends.registry import get_backend
    backend = get_backend(v['backend'], online=True)
    if mode is not None and mode not in backend.modes:
        raise ValueError(f'Backend {backend.name} is unavailable in {mode}')
    mode = mode or backend.modes[0]
    source = validate_source_mode(v['source'], mode)
    from dexstation.profiles.workbenches import selected_workbench_lineage, task_supports_workbench, workbench_available, workbench_catalog
    entries = {entry['id']: entry for entry in workbench_catalog()}
    workbench = entries.get(str(v['workbench']))
    if workbench is None and mode == 'real_robot':
        from dexstation.profiles.compose import load_workbench
        identifier = load_workbench(v['workbench'])['manifest']['name']
        workbench = entries.get(identifier)
    physical = site_value('real_robot.workbench', DEFAULT_WORKBENCH)
    if (workbench is None and mode == 'real_robot' or
            workbench is not None and not workbench_available(workbench, mode, physical)):
        raise ValueError(f'Workbench {v["workbench"]} is unavailable in {mode} for station {physical}')
    if source.required_workbenches:
        lineage = [workbench['id'], *workbench['ancestors']] if workbench else selected_workbench_lineage(v['workbench'])
        validate_source_workbench(source, lineage)
    task = next((item for item in task_catalog(include_task_sets=False) if item['id'] == v['task']), None)
    if task is not None and workbench is not None and not task_supports_workbench(task, [workbench['id'], *workbench['ancestors']]):
        raise ValueError(f'Task {task["id"]} does not support workbench {workbench["id"]}')
    if task is None and isinstance(v['task'], (str, Path)):
        task_path = Path(v['task'])
        if task_path.is_file() or (task_path / 'task.json').is_file():
            from dexstation.profiles.compose import load_task
            task = load_task(task_path)
    declarations = (task or {}).get('session_options', {})
    if declarations or not isinstance(declarations, dict):
        validate_task_options(declarations, sources=set(source_names()))
    task_options = resolve_task_options(declarations, v.get('task_options', {}), source=source.name, mode=mode)
    task_set_option = source.capabilities.task_set_option
    tasks = v.get(task_set_option) if task_set_option else None
    if task_set_option:
        entry = task_plugins().get(v['task'])
        files = sorted(entry.task_sets(source.name)) if entry else []
        if tasks is None and task_set_option == 'autopilot_tasks' and entry:
            tasks = entry.default_task_set(source.name) or next(iter(files), None)
        if tasks is not None and str(tasks) not in files:
            raise ValueError('unknown task set; choose one listed by the station configuration')
    clock, clock_deprecation = resolve_clock(source.capabilities, mode, v.get('clock'), values.get('realtime'))
    options = CollectionOptions(backend=v['backend'], source=v['source'], output=output,
        duration=None if v['duration'] is None else float(v['duration']),
        rate_hz=int(v['rate_hz']), scene_variant=v['scene_variant'],
        replay=Path(replay).expanduser().resolve() if replay else None,
        ros_topic_prefix=v.get('ros_topic_prefix',''), loop_replay=bool(v.get('loop_replay')),
        workbench=v['workbench'], task=v['task'], seed=v.get('seed'),
        arm_startup=v.get('arm_startup') or site_value('collection.arm_startup','spec'),
        motion_profile=v.get('motion_profile',site_value('collection.motion_profile','auto')),
        retarget=v.get('retarget','manus_anatomical'),
        autopilot_tasks=Path(tasks) if tasks else None,
        task_options=task_options,
        resource_root=Path(site_value('collection.resource_root')) if site_value('collection.resource_root') else None,
        view=True, clock=clock, realtime=values.get('realtime'), host='127.0.0.1', port=port,
        diagnostics=values.get('diagnostics', False),
        udp_host=site_value('udp.bind_host','127.0.0.1'), udp_port=site_value('udp.port',50200))
    options.rollout = rollout
    if rollout is not None:
        options.motion_profile = rollout.profile
        options.record = mode == 'real_robot' and rollout.rollout.get('interpolation') != 'arm_init'
    options.clock_deprecation = clock_deprecation
    return options


def task_set_files(task_id=None, source=None):
    entries = task_plugins()
    selected = [entries[task_id]] if task_id in entries else entries.values()
    return sorted(path for entry in selected for path in entry.task_sets(source))


def episode_metadata(path):
    manifest=read_episode_manifest(path)
    workbench=json.loads((path/'workbench/meta.json').read_text())
    return workbench | manifest | manifest.get('session', {})


def task_web_directory(task_id):
    entry = task_plugin(task_id, required=True)
    return Path(entry.web_directory)


def task_catalog(*, include_task_sets=True):
    from dexstation.contracts.profiles import EMPTY_TASK
    entries = task_plugins()
    profiles = {p.parent.parent.name: p for p in (Path(__file__).parents[1]/'task_plugins').glob('*/data/task.json')}
    profiles.update({entry.id: Path(entry.data_directory)/'task.json' for entry in entries.values()})
    tasks = {'empty': EMPTY_TASK}
    for task_id, path in profiles.items():
        try:
            tasks[task_id] = json.loads(path.read_text())
        except (OSError, ValueError):
            continue
    rows = []
    for task_id, profile in sorted(tasks.items()):
        row = {key: profile[key] for key in ('id', 'title', 'version', 'workbenches')}
        if 'recording' in profile:
            row['recording'] = profile['recording']
        if 'session_options' in profile:
            row['session_options'] = profile['session_options']
        if include_task_sets:
            entry = entries.get(task_id)
            row['task_sets'] = {
                source.name: dict(files=sorted(entry.task_sets(source.name)),
                                  default=entry.default_task_set(source.name))
                for source in (entry.sources if entry else ()) if source.capabilities.task_set_option
            }
        rows.append(row)
    return rows


class IdleSession:
    """Track operator and API activity for open-ended sessions."""
    def __init__(self, timeout_s=7200, clock=time.monotonic):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError('idle timeout must be finite and positive')
        self.timeout_s, self.clock = timeout_s, clock
        self.connections = 0
        self.touch()

    def touch(self):
        self.last_activity = self.clock()

    def expired(self, state, pending=False):
        duration = (state.get('session_options') or {}).get('duration')
        if (self.connections or pending or duration is not None or
                state.get('session_state') not in ('starting', 'running') or
                state.get('recording_status', {}).get('state') in ('recording', 'saving', 'checking')):
            self.touch()
            return False
        return self.clock() - self.last_activity >= self.timeout_s


class SessionManager:
    def __init__(self, root=None, default_values=None, *, input_chain_factory=None, services=None):
        self.services = services or configured_services()
        self.root = Path(root or (self.services.data_root or data_root)()/'sessions').expanduser().resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.ctx = mp.get_context('spawn')
        self.worker = self.controls = self.stop_event = self.statuses = None
        self.latest = dict(session_state='idle', recording_status=dict(state='idle'))
        self.port = None
        self.output = None
        self.lock = asyncio.Lock()
        self.export_process = None
        self.pending_start = False
        self.active_options = {}
        self.session_options = None
        self.default_values = dict(self.services.defaults, **(default_values or {}))
        self.input_chain_factory = input_chain_factory or self.services.input_chain_factory
        self.input_chain = None
        self.input_task = None
        self.input_end = None
        self.input_state = dict(state='stopped', components={})
        self.timings = {}
        self.timing_pending = {}
        self.started_monotonic_s = None
        self.hardware = None
        self.service_port = None
        self.scene = None
        self.input_journal = None

    def timing(self, name, monotonic_s):
        if name in self.timings or self.started_monotonic_s is None:
            return
        self.timings[name] = max(0., monotonic_s-self.started_monotonic_s)
        self.timing_pending[name] = monotonic_s
        self.flush_timings()

    def flush_timings(self):
        if not self.timing_pending or not self.output or not self.output.is_dir():
            return
        # Directory creation is earlier than journal readiness. Never create
        # this file here: Session owns its exclusive creation.
        try:
            descriptor=os.open(self.output/'events.jsonl',os.O_WRONLY|os.O_APPEND)
        except FileNotFoundError:
            return
        # At most four records per session; never a per-frame production log.
        with os.fdopen(descriptor,'w') as stream:
            for name, stamp in self.timing_pending.items():
                stream.write(json.dumps(dict(action='session/timing', name=name,
                    elapsed_s=self.timings[name], monotonic_s=stamp,
                    started_monotonic_s=self.started_monotonic_s))+'\n')
        self.timing_pending.clear()

    async def manage_inputs(self, chain):
        try:
            await asyncio.to_thread(chain.launch)
            while not self.input_end.is_set():
                self.input_state = await asyncio.to_thread(chain.status)
                for name, component in self.input_state.get('components', {}).items():
                    stamp = component.get('first_data_monotonic_s')
                    if stamp is not None:
                        self.timing('first_'+name+'_data_s', stamp)
                self.refresh()
                if self.input_state.get('state') == 'failed' or not self.worker.is_alive():
                    break
                await asyncio.sleep(.05)
        except Exception as exc:
            self.input_state = dict(self.input_state, state='failed', error=str(exc))
        finally:
            failure = self.input_state.get('error')
            try:
                await asyncio.to_thread(chain.stop)
                self.input_state = await asyncio.to_thread(chain.status)
                if failure:
                    self.input_state.update(state='failed', error=failure)
            except Exception as exc:
                self.input_state.update(state='failed', error=str(exc), receiver_released=False)
            self.journal_inputs()

    async def finish_inputs(self):
        if self.input_task:
            self.input_end.set()
            await asyncio.shield(self.input_task)

    def refresh(self):
        if self.statuses:
            while True:
                try:
                    self.latest = self.statuses.get_nowait()
                    self.journal_inputs()
                except queue.Empty:
                    break
        if self.worker and not self.worker.is_alive() and self.latest.get('session_state') not in ('stopped','failed'):
            error = f'session worker exited: {self.worker.exitcode}'
            self.latest = dict(self.latest, session_state='failed', error=error)
            if validity := self.latest.get('platform_validity'):
                tick = validity['ticks'] + 1
                sim_time_s = self.latest.get('sim_time_s', 0.)
                cutoff = dict(reason='session_failure', first_tick=tick, last_tick=tick, count=1,
                              start_sim_time_s=sim_time_s, end_sim_time_s=sim_time_s, detail=error)
                self.latest['platform_validity'] = dict(validity, status='invalid',
                    invalid_intervals=[*validity['invalid_intervals'], cutoff])
        if self.latest.get('recording_status',{}).get('state') == 'recording':
            self.pending_start = False
        self.flush_timings()
        if self.output and 'first_frame_s' not in self.timings:
            marker = self.output/'view/first_frame'
            if marker.exists():
                # The existing renderer writes its monotonic timestamp here.
                try:
                    stamp = float(marker.read_text().strip())
                except (ValueError, FileNotFoundError):
                    pass  # writer may have created the marker before filling it
                else:
                    self.timing('first_frame_s', stamp)
        self.journal_inputs()
        self.latest.update(input_chain=dict(self.input_state, timings=dict(self.timings),
            started_monotonic_s=self.started_monotonic_s))
        if self.worker and self.worker.is_alive() and self.latest.get('session_state') == 'stopped':
            return dict(self.latest, session_state='stopping', session_options=deepcopy(self.session_options))
        if self.hardware and self.worker and not self.worker.is_alive() and (not self.input_task or self.input_task.done()):
            self.hardware.close()
        self.latest['session_options'] = deepcopy(self.session_options) if self.latest.get('session_state') in ('starting','running','stopping') else None
        self.latest['hardware_lease']=self.hardware.status() if self.hardware else dict(held=False,owner=None)
        return self.latest

    def journal_inputs(self):
        if self.input_journal is not None:
            self.input_journal.observe(dict(self.latest, **self.active_options, input_chain=self.input_state))

    def episode(self, identifier):
        path = (self.root/identifier.replace('~','/')).resolve()
        if not path.is_relative_to(self.root) or not (path/'episode.json').is_file():
            raise ValueError('episode not found within collection root')
        return path

    def episodes(self, task=None):
        items = []
        paths = [*self.root.glob('session-*/episode-*/episode.json'),
                 *self.root.glob('*/session-*/episode-*/episode.json')]
        for path in sorted(paths, reverse=True):
            try:
                meta=episode_metadata(path.parent)
                task_id=meta.get('identity',{}).get('task',{}).get('id','empty')
                if task is not None and task_id != task:continue
                current=self.latest.get('recording_status',{})
                live=(meta.get('status')=='recording' and self.output==path.parent.parent and current.get('episode')==path.parent.name)
                duration=(meta['recording_end_sim_time_s']-meta['recording_start_sim_time_s']
                          if 'recording_end_sim_time_s' in meta else None)
                items.append(dict(id=str(path.parent.relative_to(self.root)).replace('/','~'), episode=path.parent.name,
                    task=task_id, camera_videos=[camera['name'] for camera in meta.get('camera_videos', [])], created_wall_time_ns=meta.get('created_wall_time_ns'),
                    rows=current.get('rows') if live else meta.get('rows') if meta.get('status')!='recording' else None,
                    duration_s=current.get('duration_s') if live else duration,
                    notes=current.get('notes',[]) if live else meta.get('operator_notes',[]), status=meta.get('status'),
                    stopped_by=meta.get('stopped_by'), integrity=read_integrity(path.parent), discarded=path.with_name('discarded.json').exists()))
            except (OSError,ValueError) as exc:
                items.append(dict(id=str(path.parent.relative_to(self.root)).replace('/','~'),status='failed',error=str(exc)))
        return items

    async def start(self, values, *, rollout=None):
        clicked = time.monotonic()
        async with self.lock:
            if self.worker and self.worker.is_alive():
                raise ValueError('only one simulation session is allowed; stop it first')
            stamp = time.strftime('%Y%m%d-%H%M%S')
            output = self.root/f'session-{stamp}-{uuid4().hex[:6]}'
            with socket.socket() as sock:
                sock.bind(('127.0.0.1',0))
                port = sock.getsockname()[1]
            options = resolve_start_options(values, default_values=self.default_values,
                                            episode=self.episode, output=output, port=port, rollout=rollout)
            if options.backend == 'real' and options.source == 'replay' and rollout is None:
                raise ApiError(409, 'certificate_required', 'Real replay requires a certified rollout.')
            options.validate(self.services)
            if rollout is not None:
                self.scene = rollout.scene
            elif options.replay and options.replay.is_dir() and (options.replay/'episode.json').is_file():
                from dexstation.recording.episode import read_episode
                self.scene=scene_from_episode(read_episode(options.replay))
            else:
                self.scene=compose_options(options)
            TaskRuntime(self.scene, options.task_options)  # Resolve plugin actions before any input or physics start.
            from dexstation.backends.registry import get_backend
            from dexstation.runtime.controller import validate_initial_state, control_limits_status, require_control_limits
            if 'real_robot' in get_backend(options.backend).modes:
                require_control_limits(control_limits_status(self.scene))
            check=validate_initial_state(self.scene)
            if check.get('checked') and check.get('ok') is False:
                raise ValueError('Initial-state geometry check failed: '+check.get('reason','invalid scene'))
            options.runtime_scene=self.scene
            output=self.root/self.scene.task['id']/output.name
            options.output=output
            if options.replay and not options.replay.exists():
                raise ValueError('replay file does not exist; select a file in station configuration')
            await self.finish_inputs()
            source_entry = get_source(options.source)
            chain = self.input_chain_factory() if source_entry.capabilities.input_chain else None
            if source_entry.capabilities.hardware_lease:
                self.hardware=HardwareLease()
                options.hardware_lease=self.hardware.acquire(port=self.service_port,task=options.task)
            if chain or source_entry.requires_linkerta_can:
                # Only read-only conflict and device inspection precede simulation spawn.
                try:
                    if chain:
                        chain.retarget = options.retarget
                        await asyncio.to_thread(chain.preflight)
                        if hasattr(chain, 'check_publishers'):
                            await asyncio.to_thread(chain.check_publishers)
                    if source_entry.requires_linkerta_can:
                        if check_can := getattr(chain, 'check_can', None):
                            await asyncio.to_thread(check_can)
                        else:
                            from dexstation.inputs.linkerta_reader import CanSystem
                            can = self.services.can_system or CanSystem()
                            await asyncio.to_thread(can.require, 'linkerta')
                except InputConflict as exc:
                    self.input_state = dict(state='failed', components={}, error=str(exc))
                    if self.hardware:self.hardware.close()
                    raise
                except Exception:
                    if self.hardware:self.hardware.close()
                    raise
            self.controls = self.ctx.Queue(maxsize=32)
            self.statuses = self.ctx.Queue(maxsize=8)
            self.stop_event = self.ctx.Event()
            self.latest = dict(session_state='starting', recording_status=dict(state='idle'),
                               task=dict(id=self.scene.task['id']), workbench=self.scene.identity['workbench'])
            self.session_options = None
            self.port, self.output = port, output
            self.input_journal = InputStateJournal(output)
            # Session() owns creation of output. A sibling journal would split
            # provenance, so timing records are deferred until it creates it.
            self.started_monotonic_s = clicked
            self.timings = {}
            self.timing_pending = {}
            self.input_chain = chain
            self.input_state = dict(state='starting' if chain else 'stopped', components={})
            self.active_options = dict(backend=options.backend, source=options.source, scene_variant=options.scene_variant,
                                       motion_profile=options.motion_profile, retarget=options.retarget, clock=options.clock)
            self.pending_start = False
            if rollout is not None:
                self.active_options['rollout_id'] = rollout.id
            args = (options, self.controls, self.stop_event, self.statuses, self.services)
            self.worker = self.ctx.Process(target=run_managed, args=args)
            previous = {key:os.environ.get(key) for key in ('ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY')}
            try:
                if chain:
                    os.environ.update(ROS_DOMAIN_ID='88',ROS_LOCALHOST_ONLY='1')
                self.worker.start()
                self.session_options = describe_session_options(options, episode=values.get('episode'))
                self.session_options.update(task=self.scene.task['id'], seed=self.scene.frozen['seed'])
            except BaseException:
                if self.hardware:self.hardware.close()
                raise
            finally:
                for key, value in previous.items():
                    if value is None:
                        os.environ.pop(key,None)
                    else:
                        os.environ[key] = value
            if chain:
                self.input_end = asyncio.Event()
                self.input_task = asyncio.create_task(self.manage_inputs(chain))
            self.journal_inputs()
            return dict(started=True)

    async def stop(self, client="service"):
        try:
            return await self.stop_worker(client)
        finally:
            await self.finish_inputs()
            if self.hardware and (not self.worker or not self.worker.is_alive()):self.hardware.close()
            self.refresh()

    async def stop_worker(self, client):
        if getattr(self, "glove_recorder", None):
            await self.glove_recorder.cancel()
        if (self.worker and self.worker.is_alive() and not self.active_options.get("rollout_id")
                and self.refresh().get("recording_status",{}).get("state")=="recording"):
            await self.command(dict(action="stop",client=client))
            deadline=time.monotonic()+30
            while self.refresh().get("recording_status",{}).get("state") in ("recording","saving","checking"):
                if time.monotonic()>deadline:
                    raise RuntimeError("Saving timed out. Check the collection log.")
                await asyncio.sleep(.025)
        async with self.lock:
            if self.worker and self.worker.is_alive():
                self.stop_event.set()
                await asyncio.to_thread(self.worker.join, 30)
                if self.worker.is_alive():
                    # No pgrep/pkill or hardware stop. Keep ownership for retry/diagnosis.
                    raise RuntimeError('owned session did not stop in 30 s; inspect its log')
            self.refresh()
            return dict(stopped=True, state=self.latest)

    async def command(self, event):
        event = dict(event, request_id=uuid4().hex)
        self.control(event)
        deadline=time.monotonic()+10
        while time.monotonic()<deadline:
            result=self.refresh().get('control_result') or {}
            if result.get('request_id')==event['request_id']:
                return result
            if not self.worker.is_alive():
                raise RuntimeError('Session exited. Check the log before restarting.')
            await asyncio.sleep(.01)
        raise RuntimeError('Command acknowledgement timed out. Check status before retrying.')

    async def latest_topic(self, name):
        if self.refresh().get('session_state') != 'running' or not self.worker or not self.worker.is_alive():
            return {'sample': None}
        # Managed and CLI-attached sessions already share the controls transport.
        # The reply stays out of status/SSE and the renderer's fixed-size mmap.
        with TemporaryDirectory(prefix='dexstation-topic-') as directory:
            reply = Path(directory) / 'value.json'
            self.control(dict(action='topic-latest', name=name, reply=str(reply)))
            deadline = time.monotonic() + 10
            while self.worker.is_alive() and time.monotonic() < deadline:
                try:
                    return json.loads(reply.read_text())
                except FileNotFoundError:
                    await asyncio.sleep(.01)
        return {'error': 'The topic request timed out or the session ended.'}

    def control(self, event):
        if event.get('action') not in ('start','stop','note','view','glove-overlay','retarget','signal-source','task-action','backend-action','init','topic-latest'):
            raise ValueError('expected start/stop/note/view/glove-overlay/retarget/signal-source')
        if not self.worker or not self.worker.is_alive():
            raise ValueError('start a simulation session first')
        self.controls.put_nowait(event)
        return dict(queued=True)

    async def export(self, identifier):
        path = self.episode(identifier)
        status = json.loads((path/'episode.json').read_text())['status']
        if status not in ('complete', 'partial'):
            raise ValueError('cannot export an incomplete episode')
        if os.environ.get('DEXSTATION_ROS_OVERLAY'):
            executable = Path(sys.executable)
        else:
            executable = Path(site_value('collection.export_python') or workspace_root()/'envs/data-tools-py310/bin/python').expanduser()
        if not executable.is_file():
            raise ValueError('LeRobot export environment unavailable. Set collection.export_python to the existing data-tools Python; no packages were installed.')
        if self.export_process and self.export_process.returncode is None:
            raise ValueError('an export is already running')
        target = path.parent/(path.name+'-lerobot')
        self.export_process = await asyncio.create_subprocess_exec(str(executable),
            str(repository_root()/'scripts/export_lerobot.py'), str(path), '--output', str(target),
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
        output, _ = await self.export_process.communicate()
        if self.export_process.returncode:
            raise ValueError('LeRobot export failed (check data-tools environment): '+output.decode(errors='replace')[-2000:])
        return dict(exported=True, output=str(target.relative_to(self.root)), status=status)


class ApiError(Exception):
    def __init__(self, status, code, message):
        self.status,self.code,self.message=status,code,message


def make_app(manager=None, *, enable_remote_control=True, video_handler=None, auxiliary_video_handler=None, frame_provider=None, managed=True, camera=None, idle_timeout_s=None, clock=time.monotonic, snapshots=None, glove_recorder=None, can_system=None, services=None):
    from dexstation.server.handlers.state import APP_STATE, AppState
    from dexstation.server.handlers import session, recording, inputs, capture, video, tasks, status, modes, rollouts, topics
    from dexstation.server.modes import ModeRegistry, SimulationMode
    from aiohttp import web
    from dexstation.runtime.provenance import code_provenance
    from dexstation.runtime.rollouts import RolloutStore
    services = services or (manager.services if manager is not None else configured_services())
    can_system = can_system or services.can_system
    startup_code = code_provenance(repository_root())
    if services.code_provenance is not None:
        startup_code['private'] = deepcopy(services.code_provenance())
    if manager is not None and manager.services is not services:
        if manager.input_chain_factory == manager.services.input_chain_factory:
            manager.input_chain_factory = services.input_chain_factory
        manager.services = services
        manager.default_values = dict(services.defaults, **manager.default_values)
    manager=manager or SessionManager(services=services)
    root=Path(__file__).with_name('web')
    pane_weights=site_value('web.pane_weights', {})
    scene=compose_options(CollectionOptions('sapien','udp',manager.root,None,
        workbench=getattr(manager,'default_values',{}).get('workbench',defaults()['workbench']),
        task=getattr(manager,'default_values',{}).get('task',defaults()['task'])))
    auxiliary_root = services.auxiliary_root(manager.root) if services.auxiliary_root else manager.root.parent
    camera=camera or services.camera_factory((services.data_root or data_root)(), cameras=tuple(pair for pair in scene.camera_pairs if pair.real))
    from dexstation.render.snapshots import SceneSnapshots
    snapshots = snapshots or SceneSnapshots(
        auxiliary_root/'snapshots',
        delay_s=site_value('snapshots.delay_s',30), max_bytes=site_value('snapshots.max_bytes',64*1024*1024),
        width=site_value('snapshots.width',1280), height=site_value('snapshots.height',720))
    glove_recorder = glove_recorder or services.glove_recorder_factory(
        auxiliary_root/"glove_raw")
    manager.glove_recorder = glove_recorder
    mode_registry = ModeRegistry(SimulationMode(manager, (c['name'] for c in scene.camera_catalog)))
    mode_registry.camera = camera
    mode_registry.scene = scene
    if services.register_modes:
        services.register_modes(mode_registry)
    cookie=secrets.token_urlsafe(32)
    remote_enabled=bool(enable_remote_control)
    safety={}
    stream=None
    frame_row={}
    client=None
    recent=deque(maxlen=10)
    revision=0
    audit=(manager.root/'api_audit.jsonl').open('a',buffering=1)
    recording_lock=asyncio.Lock()
    idle=IdleSession(site_value('collection.idle_timeout_s',7200) if idle_timeout_s is None else idle_timeout_s, clock)
    app_state = AppState(
        manager=manager,
        services=services,
        can_system=can_system,
        startup_code=startup_code,
        root=root,
        pane_weights=pane_weights,
        scene=scene,
        camera=camera,
        snapshots=snapshots,
        glove_recorder=glove_recorder,
        cookie=cookie,
        remote_enabled=remote_enabled,
        safety=safety,
        stream=stream,
        frame_row=frame_row,
        client=client,
        recent=recent,
        revision=revision,
        audit=audit,
        recording_lock=recording_lock,
        idle=idle,
        managed=managed,
        frame_provider=frame_provider,
        modes=mode_registry,
        rollouts=RolloutStore(manager.root),
        stop_control=StopControl(services.stop_control_socket()) if managed and services.stop_control_socket else None)


    app=web.Application(middlewares=[status.revalidate_page_code,status.presence,status.contract])
    app[APP_STATE] = app_state
    app['glove_recorder']=app_state.glove_recorder
    app['scene_snapshots']=app_state.snapshots
    app['idle_session']=app_state.idle
    app['stop_idle']=lambda: status.stop_idle(app_state)
    app.cleanup_ctx.append(status.lifecycle)
    app.router.add_get('/',status.index)
    app.router.add_get('/video',video_handler or video.video)
    app.router.add_get('/aux-video',auxiliary_video_handler or video.video)
    app.router.add_get('/auxiliary-panel.mjs',lambda request:web.FileResponse(app_state.root/'auxiliary-panel.mjs'))
    app.router.add_get('/teleop-table.mjs',lambda request:web.FileResponse(app_state.root/'teleop-table.mjs'))
    app.router.add_post(API_PREFIX + '/can/bring-up',session.can_bring_up)
    app.router.add_get('/camera-panel.mjs',capture.camera_module)
    app.router.add_get('/task-cells.mjs',lambda request:web.FileResponse(app_state.root/'task-cells.mjs'))
    app.router.add_get(API_PREFIX + '/tasks/{task_id}/cells',tasks.task_cells)
    app.router.add_get(API_PREFIX + '/topics',topics.inventory)
    app.router.add_get(API_PREFIX + '/topics/{name:.+}',topics.latest)
    app.router.add_get('/tasks/{task_id}/web/{file:.+}',tasks.task_web)
    app.router.add_post(API_PREFIX + '/task/action',tasks.task_action)
    app.router.add_post(API_PREFIX + '/mode/switch',modes.switch)
    app.router.add_post(API_PREFIX + '/action',modes.action)
    app.router.add_get('/console-modes.mjs',lambda request:web.FileResponse(app_state.root/'console-modes.mjs'))
    app.router.add_get('/announcer.mjs',lambda request:web.FileResponse(app_state.root/'announcer.mjs'))
    app.router.add_get('/glove-recording.mjs',lambda request:web.FileResponse(app_state.root/'glove-recording.mjs'))
    app.router.add_get('/session-controls.mjs',lambda request:web.FileResponse(app_state.root/'session-controls.mjs'))
    app.router.add_get('/twin-panel.mjs',lambda request:web.FileResponse(app_state.root/'twin-panel.mjs'))
    app.router.add_get('/real-camera.mjs',lambda request:web.FileResponse(app_state.root/'real-camera.mjs'))
    app.router.add_post(API_PREFIX + '/glove-recording',capture.glove_recording_start)
    app.router.add_post(API_PREFIX + '/glove-recording/cancel',capture.glove_recording_cancel)
    app.router.add_post(API_PREFIX + '/snapshot',capture.scene_snapshot_start)
    app.router.add_post(API_PREFIX + '/snapshot/cancel',capture.scene_snapshot_cancel)
    app.router.add_get(API_PREFIX + '/snapshots',capture.scene_snapshots)
    app.router.add_get(API_PREFIX + '/snapshots/{name:.+}',capture.scene_snapshot_file)
    app.router.add_get(API_PREFIX + '/camera/status',capture.camera_status)
    app.router.add_get(API_PREFIX + '/cameras',capture.camera_inventory)
    app.router.add_post(API_PREFIX + '/cameras/main',capture.camera_main)
    app.router.add_post(API_PREFIX + '/cameras/aux',capture.camera_aux)
    app.router.add_get(API_PREFIX + '/camera/preview.jpg',capture.camera_preview)
    app.router.add_get(API_PREFIX + '/camera/still.jpg',capture.camera_still)
    app.router.add_get(API_PREFIX + '/camera/photos',capture.camera_photos)
    app.router.add_get(API_PREFIX + '/camera/photos/{name}',capture.camera_photo)
    app.router.add_get(API_PREFIX + '/camera/record/state',capture.camera_record_state)
    app.router.add_post(API_PREFIX + '/camera/{action:start|stop|snapshot|record/start|record/stop}',capture.camera_write)
    app.router.add_get(API_PREFIX + '/twin/still.png',capture.twin_still)
    app.router.add_get('/concept/twin-camera_3.png',capture.twin_still)
    app.router.add_static('/concept',app_state.root/'concept')
    app.router.add_static('/overlay',app_state.root/'overlay')
    app.router.add_static('/web',app_state.root.parents[1]/'render/web')
    app.router.add_static('/tools',app_state.root.parents[1]/'web_tools')
    app.router.add_get(API_PREFIX + '/episodes/{id}/video/{camera}', recording.video)
    app.router.add_post(API_PREFIX + '/rollouts/preflight', rollouts.preflight)
    app.router.add_get(API_PREFIX + '/rollouts/preflight/{id}', rollouts.preflight_status)
    app.router.add_post(API_PREFIX + '/rollouts/preview', rollouts.preview)
    app.router.add_post(API_PREFIX + '/rollouts/execute', rollouts.execute)
    app.router.add_post(API_PREFIX + '/arms/init', session.arm_init)
    app.router.add_post(API_PREFIX + '/hands/init', session.hand_init)
    app.router.add_get(API_PREFIX + '/real/arm-joints', rollouts.arm_joints)
    app.router.add_post(API_PREFIX + '/real/arm-joints/acquire', rollouts.acquire_arm_joints)
    for path,handler in [('config',status.config),('status',status.status),('events',status.events),('episodes',recording.episodes),('episodes/{id}',recording.episode)]:
        app.router.add_get(API_PREFIX + '/'+path,handler)
    for path,handler in [('retarget/switch',inputs.retarget_switch),('signal-source/switch',inputs.signal_source_switch),('session/start',session.start),('session/stop',session.stop),('real/halt',session.halt),('real/estop',session.estop),('recording/start',recording.recording_start),('recording/stop',recording.recording_stop),
                         ('notes',recording.notes),('episodes/{id}/void',recording.void),('episodes/{id}/export',recording.export),('remote-control',status.remote),('view',inputs.view),('glove-overlay',inputs.glove_overlay)]:
        app.router.add_post(API_PREFIX + '/'+path,handler)
    return app


def main():
    import argparse
    from aiohttp import web
    from dexstation.config.site import configure_runtime
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host',default=site_value('operator.bind_host','127.0.0.1'))
    parser.add_argument('--port',type=int,default=site_value('operator.port',8780))
    # Remote control is on by default; the page has no switch. --enable-remote-control is kept
    # (no effect) for existing launch scripts.
    parser.add_argument('--enable-remote-control',action='store_true',help=argparse.SUPPRESS)
    parser.add_argument('--disable-remote-control',action='store_true',
                        help='reject write requests from clients other than the local web page')
    parser.add_argument('--idle-timeout-s',type=float,default=site_value('collection.idle_timeout_s',7200))
    parser.add_argument('--source',choices=source_names())
    parser.add_argument('--workbench',default=DEFAULT_WORKBENCH)
    parser.add_argument('--task',default=site_value('collection.task',DEFAULT_TASK))
    parser.add_argument('--seed',type=int)
    parser.add_argument('--scene-variant',choices=('full','free-space'))
    parser.add_argument('--arm-startup',choices=('spec','first_command','none'))
    parser.add_argument('--motion-profile',help='auto, station, legacy, or a maintained profile JSON')
    parser.add_argument('--output-root',type=Path)
    parser.add_argument('--ros-topic-prefix')
    args=parser.parse_args();require_loopback(args.host);configure_runtime()
    values={k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items() if k in ('source','workbench','task','seed','scene_variant','arm_startup','motion_profile','ros_topic_prefix') and v is not None}
    manager=SessionManager(args.output_root,default_values=values)
    manager.service_port=args.port
    web.run_app(make_app(manager,enable_remote_control=not args.disable_remote_control,idle_timeout_s=args.idle_timeout_s),host=args.host,port=args.port,shutdown_timeout=2,access_log=None)
