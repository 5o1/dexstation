"""Real observations keep unknown measurements nullable, separate from physics episodes."""
from dataclasses import asdict
import json
from pathlib import Path
import time

from dexstation.recording.session import Session
from dexstation.recording.camera_frames import check_images, store_images
from dexstation.contracts.session_clock import ClockStats
from dexstation.contracts.task_recording import select_cameras
from dexstation.contracts.versions import LEGACY_REAL_RECORDING_FORMAT, REAL_RECORDING_FORMAT
from dexstation.control.protocol import PHYSICAL


FORMAT = REAL_RECORDING_FORMAT


def difference(command, measured):
    if command is None or measured is None:
        return None
    if len(command) != len(measured):
        raise ValueError('command and measurement lengths differ')
    return [None if q is None else float(c)-float(q) for c, q in zip(command, measured)]


class RealEpisodeWriter:
    def __init__(self, path, meta, task_cameras=()):
        self.path = Path(path)
        (self.path/'workbench').mkdir(parents=True)
        self.meta = dict(meta, format=FORMAT, hand_motor_convention=PHYSICAL,
                         rows=0, status='recording', created_wall_time_ns=time.time_ns())
        self.clock_only = self.meta.get('task_recording', {}).get('mode') == 'replace'
        self.steps = (self.path/'workbench'/'steps.jsonl').open('w')
        self.inputs = (self.path/'inputs.jsonl').open('w')
        self.events = (self.path/'events.jsonl').open('w')
        self.task_steps = None
        self.task_camera_names = {camera['name'] for camera in task_cameras}
        if self.task_camera_names:
            task = task_cameras[0]['owner_id']
            self.task_path = Path('task') / task
            directory = self.path / self.task_path
            directory.mkdir(parents=True)
            self.task_steps = (directory/'steps.jsonl').open('w')
            self.meta['task_camera_layer'] = self.task_path.as_posix()
            (directory/'meta.json').write_text(json.dumps(dict(task=task, cameras=task_cameras), indent=2)+'\n')
        self._metadata()

    def _metadata(self):
        text = json.dumps(self.meta, allow_nan=False, indent=2)+'\n'
        (self.path/'episode.json').write_text(text)
        (self.path/'workbench'/'meta.json').write_text(text)

    def append(self, row, cameras, virtual_frames=None):
        if self.clock_only:
            clock = {key: row[key] for key in ('sim_time_s', 'wall_time_ns', 'tick_monotonic_ns')}
            self.steps.write(json.dumps(dict(clock, step=self.meta['rows']), allow_nan=False)+'\n')
            self.steps.flush()
            self.meta['rows'] += 1
            return
        frames = dict(virtual_frames or {})
        frames.update({name: capture() for name, capture in cameras.items()})
        step = self.meta['rows']
        images = store_images(self.path, 'images', step, {
            name: frame for name, frame in frames.items() if name not in self.task_camera_names})
        if self.task_steps is not None:
            task_images = store_images(self.path, self.task_path/'images', step, {
                name: frame for name, frame in frames.items() if name in self.task_camera_names})
            self.task_steps.write(json.dumps(dict(step=step, sim_time_s=row['sim_time_s'],
                wall_time_ns=row['wall_time_ns'], cameras=task_images), allow_nan=False)+'\n')
        self.steps.write(json.dumps(dict(row, step=step, cameras=images), allow_nan=False)+'\n')
        self.steps.flush()
        self.meta['rows'] += 1

    def append_inputs(self, events):
        if self.clock_only:
            return
        for event in events:
            self.inputs.write(json.dumps(event, allow_nan=False)+'\n')

    def event(self, layer, kind, payload):
        if not self.clock_only:
            self.events.write(json.dumps(dict(layer=layer, kind=kind, payload=payload), allow_nan=False)+'\n')

    def note(self, text):
        self.meta.setdefault('operator_notes', []).append(dict(text=text, wall_time_ns=time.time_ns()))

    def close(self, status='complete'):
        for stream in (self.steps, self.inputs, self.events):
            stream.close()
        if self.task_steps is not None:
            self.task_steps.close()
        self.meta['status'] = status
        self._metadata()


class RealRecordingSession(Session):
    """Use the shared session/input journal; real rows never enter a physics schema."""
    def __init__(self, output, spec, backend, source, **kwargs):
        super().__init__(output, spec, backend, source, **kwargs)
        self.backend = backend
        backend.attach_session(self.output)
        metadata = backend.session_metadata()
        (self.output/'session.json').write_text(json.dumps(metadata, allow_nan=False, indent=2)+'\n')
        self.meta.update(format=FORMAT, real_robot_stage=backend.stage, session_metadata='../session.json',
                         monotonic_origin_ns=metadata['monotonic_origin_ns'],
                         task_readers={name: dict(ledger_path='../' + entry['ledger_path'])
                                       for name, entry in metadata['task_readers'].items()})
        self.session_clock_stats = ClockStats(self.output.name, self.meta['fps'])

    def start_camera_archives(self):
        return {camera['name']: dict(error='No real camera archive provider') for camera in self.archive_cameras}

    def finish_camera_archives(self):
        return {}

    def control(self, event):
        action = event['action']
        self.control_log.write(json.dumps(dict(event, wall_time_ns=time.time_ns()))+'\n')
        if action == 'start' and self.writer is None:
            metadata = dict(self.meta, recording_start_sim_time_s=self.last_sim_time_s,
                            started_by=event.get('client', 'cli'))
            task_cameras = [camera for camera in self.runtime_scene.camera_catalog if camera['owner'] == 'task'] if self.runtime_scene else []
            if self.task_recording is not None:
                metadata['task_recording'] = self.task_recording
                self.archive_cameras = select_cameras(self.runtime_scene.camera_catalog, self.task_recording, real=True)
                names = {camera['name'] for camera in self.archive_cameras}
                task_cameras = [] if self.task_recording['mode'] == 'replace' else [
                    camera for camera in task_cameras if camera['name'] not in names]
            self.writer = RealEpisodeWriter(self.output/f'episode-{self.episode_index:06d}', metadata, task_cameras)
            self.start_task_streams()
            if self.task_recording is not None and self.archive_cameras:
                self.writer.meta['camera_archives'] = self.start_camera_archives()
            self.clock_stats = None
            self.episode_index += 1
            self.recording_state = 'recording'
            for note in self.pending_notes:
                self.writer.note(note)
            self.pending_notes.clear()
        elif action == 'stop' and self.writer is not None:
            self.finish()
        elif action == 'note':
            if self.writer:
                self.writer.note(event.get('text', ''))
            else:
                self.pending_notes.append(event.get('text', ''))
        elif action not in ('start', 'stop'):
            raise ValueError('unknown recording event')

    def record(self, observation, commands, **kwargs):
        self.last_sim_time_s = observation.robot.sim_time_s
        self.commands.update({c.side+('_arm' if hasattr(c, 'positions') else '_hand'): asdict(c) for c in commands})
        row = dict(sim_time_s=self.last_sim_time_s, wall_time_ns=observation.robot.wall_time_ns,
                   tick_monotonic_ns=self.meta['monotonic_origin_ns'] + round(self.last_sim_time_s * 1e9),
                   **self.backend.recording_state(), input_sequences=kwargs.get('input_sequences') or {})
        events = self.backend.drain_recording_events()
        for event in events:
            if event['kind'].startswith(('hand_fault_', 'hand_init_')):
                self.control_log.write(json.dumps(dict(action='watchdog/' + event['kind'], event=event,
                                                        wall_time_ns=time.time_ns())) + '\n')
        control = observation.control
        if control is not None:
            row['control'] = control
        breaks = _platform_breaks(control, events, self.backend.stop_level)
        tick = self.session_clock_stats.last_tick + 1
        elapsed = self.last_sim_time_s
        self.session_clock_stats.add_validity_tick(tick, elapsed, elapsed, breaks)
        if self.writer:
            self.episode_clock_stats().add_validity_tick(tick, elapsed, elapsed, breaks)
            for event in events:
                self.writer.event('real_backend', event['kind'], event)
            self.writer.append(row, self.episode_camera_captures())
        return dict(row, robot=asdict(observation.robot), commands=dict(self.commands),
                    applied_monotonic_ns=kwargs.get('applied_monotonic_ns'),
                    recording=self.writer is not None, recording_status=self.status())

    def episode_camera_captures(self):
        if self.task_recording is None:
            return self.backend.camera_captures
        if self.writer.clock_only:
            return {}
        return {name: capture for name, capture in self.backend.camera_captures.items()
                if name not in self.writer.meta.get('camera_archives', {})}

    def status(self):
        cameras = []
        if self.writer:
            cameras = [*self.episode_camera_captures(), *self.writer.meta.get('camera_archives', {})]
        return dict(super().status(), cameras=cameras)

    def finish(self, status='complete', *, error=None):
        writer = self.writer
        if 'camera_archives' in writer.meta:
            writer.meta['camera_archives'].update(self.finish_camera_archives())
        self.finish_task_streams(writer)
        self.writer = None
        if error:
            writer.meta['recording_error'] = str(error)
            status = 'failed'
        writer.meta['recording_end_sim_time_s'] = self.last_sim_time_s
        if self.clock_stats is not None:
            writer.meta['platform_validity'] = self.clock_stats.validity()
        writer.close(status)
        self.last_saved = dict(episode=writer.path.name, rows=writer.meta['rows'],
                              duration_s=self.last_sim_time_s-writer.meta['recording_start_sim_time_s'],
                              notes=writer.meta.get('operator_notes', []))
        from dexstation.recording.integrity import store_integrity
        self.current_integrity = check_real_integrity(writer.path)
        store_integrity(writer.path, self.current_integrity)
        self.last_saved['integrity'] = self.current_integrity
        self.recording_state = 'saved' if self.current_integrity['passed'] else 'failed'


def _platform_breaks(control, events, stop_level):
    breaks = []
    for part, item in (control or {}).items():
        if item['state'] in ('halted', 'disconnected'):
            breaks.append(('part_halted', part))
        elif item['state'] == 'error':
            breaks.append(('part_error', part))
        elif item['reason'] == 'measured_stale':
            breaks.append(('measured_stale', part))
    if stop_level is not None or any(event['kind'] == 'watchdog_stop' for event in events):
        breaks.append(('watchdog_stop', None))
    return breaks


def check_real_integrity(path):
    """Read back real rows, input boundaries, nullable errors, and camera files."""
    from dexstation.recording.integrity import episode_id
    path = Path(path)
    result = dict(episode_id=episode_id(path), state='failed', passed=False, errors=[], checks={})
    try:
        meta = json.loads((path/'episode.json').read_text())
        rows = [json.loads(line) for line in (path/'workbench/steps.jsonl').read_text().splitlines()]
        inputs = [json.loads(line) for line in (path/'inputs.jsonl').read_text().splitlines()]
        if 'task_streams' in meta:
            result['task_streams'] = meta['task_streams']
        clock_only = meta.get('task_recording', {}).get('mode') == 'replace'
        if meta['format'] not in (LEGACY_REAL_RECORDING_FORMAT, FORMAT) or meta['status'] != 'complete' or not rows or len(rows) != meta['rows']:
            raise ValueError('real episode is incomplete or row count differs')
        if meta['format'] == FORMAT and meta.get('hand_motor_convention') != PHYSICAL:
            raise ValueError(f"{FORMAT} requires hand_motor_convention={PHYSICAL!r}")
        previous = meta['recording_start_sim_time_s']
        for index, row in enumerate(rows):
            if row['step'] != index or row['sim_time_s'] <= previous:
                raise ValueError('real row sequence or clock differs')
            previous = row['sim_time_s']
            if clock_only:
                if set(row) != {'step', 'sim_time_s', 'wall_time_ns', 'tick_monotonic_ns'}:
                    raise ValueError('invalid real clock-only row')
                continue
            for part, measured in row['measured'].items():
                if row['command_minus_measured'][part] != difference(row['command'].get(part), measured):
                    raise ValueError('real command minus measured differs')
            check_images(path, row['cameras'], 'images')
        if 'task_camera_layer' in meta:
            layer = Path(meta['task_camera_layer'])
            if len(layer.parts) != 2 or layer.parts[0] != 'task' or not layer.name.isidentifier():
                raise ValueError('Invalid task camera layer path')
            task_rows = [json.loads(line) for line in (path/layer/'steps.jsonl').read_text().splitlines()]
            if len(task_rows) != len(rows):
                raise ValueError('Task camera row count differs')
            for row, task_row in zip(rows, task_rows):
                if any(task_row[key] != row[key] for key in ('step', 'sim_time_s', 'wall_time_ns')):
                    raise ValueError('Task camera row does not match its workbench row')
                check_images(path, task_row['cameras'], layer/'images')
        if meta.get('received_input_messages') != len(inputs):
            raise ValueError('real input journal differs from receiver count')
        sequences = [event['sequence'] for event in inputs]
        if sequences and sequences != list(range(meta['receive_start_sequence'], meta['receive_end_sequence'])):
            raise ValueError('real input sequences differ from receiver boundaries')
        checks = dict(real_rows=True, camera_files=True, receiver_count_and_sequences=True)
        if not clock_only:
            checks = dict(real_rows=True, nullable_errors=True, camera_files=True, receiver_count_and_sequences=True)
        if 'camera_archives' in meta:
            result['camera_archives'] = meta['camera_archives']
            for name, archive in meta['camera_archives'].items():
                if archive.get('error'):
                    raise ValueError(f"{name}: {archive['error']}")
                if not all((path / archive[key]).is_file() for key in ('video', 'frames', 'summary')):
                    raise ValueError(f'Missing camera archive files for {name}')
            checks['camera_archives'] = True
        result.update(state='passed', passed=True, rows=len(rows), checks=checks)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        result['errors'].append(str(exc))
    return result
