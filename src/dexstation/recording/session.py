"""Collection session lifecycle shared by CPU simulators and operator controls."""
from dexstation.contracts.versions import SDL3_LAYOUT_ID, TASK_RECORDING_FORMAT
from concurrent.futures import ProcessPoolExecutor
import multiprocessing as mp
from dataclasses import asdict
import importlib.metadata
from itertools import islice
from dexstation.examples.ar5_g20.model import LEGACY_G20_HAND_MODEL
import json
import os
from pathlib import Path
import sys
import time

import numpy as np

from dexstation.contracts.session_clock import ClockStats
from dexstation.recording.integrity import check_and_store, pending_integrity, read_integrity, store_integrity, episode_id
from dexstation.control.commands import ArmCommand, HandCommand
from dexstation.recording.episode import EpisodeWriter, FILES, SIDES, fingertip_offsets, _json
from dexstation.recording.video import frame_count, frame_step, video_fps
from dexstation.recording.task_streams import EncoderRegistry, TaskStreams
from dexstation.topics import TopicBus
from dexstation.contracts.backend import StepObservation
from dexstation.contracts.profiles import RuntimeScene
from dexstation.inputs.arm_mapping import VERSION as ARM_MAPPING_VERSION
from dexstation.model.spec import spec_to_dict


# Forwarding names preserve callers while the registry owns all backend entries.
from dexstation.backends.registry import create_registered_backend, get_backend


def create_backend(name, spec, **kwargs):
    return get_backend(name).factory(spec, **kwargs)


def overlay_state(obs, gamepad_signals=None):
    declarations = gamepad_signals or {}
    declaration = declarations.get('gamepad')
    if isinstance(obs, StepObservation):
        sim_time = obs.robot.sim_time_s
        channel = next((name for name in declarations if name in obs.task), None)
        if channel is not None:
            declaration = declarations[channel]
            signal, mask = obs.task[channel]['values'], obs.task[channel]['available_mask']
        elif 'gamepad_signal' in obs.task:
            signal, mask = obs.task['gamepad_signal'], obs.task['gamepad_mask']
        else:
            return None
    else:
        signal, mask, sim_time = obs.gamepad_signal, obs.gamepad_mask, obs.sim_time_s
    return dict(declaration or dict(layout_id=SDL3_LAYOUT_ID, device_id=1),
                values=np.asarray(signal).tolist(),
                available_mask=np.asarray(mask, bool).tolist(),
                task_mask=[False] * len(signal), source="post_physics_contact", sim_time_s=sim_time)


class VideoFrameMismatch(AssertionError):
    """A completed camera stream did not contain one frame per recorded row."""

    def __init__(self, detail, first_missing_row):
        super().__init__(detail)
        self.first_missing_row = first_missing_row


class Session:
    def __init__(self, output, spec, backend, source, *, mapper=None, fps=30, task_format=None,
                 workbench_meta=None, task_meta=None, topics=None, recording=None):
        self.runtime_scene = spec if isinstance(spec, RuntimeScene) else None
        declaration = self.runtime_scene.task.get('recording', {}) if self.runtime_scene else {}
        self.task_recording = declaration if 'mode' in declaration else None
        self.topics = topics if topics is not None else TopicBus()
        self.recording = recording if recording is not None else EncoderRegistry()
        self.task_streams = None
        self.task_format = task_format or declaration.get('format')
        if self.task_recording and self.task_format is None:
            self.task_format = TASK_RECORDING_FORMAT
        self.workbench_meta, self.task_meta = workbench_meta, task_meta
        self.gamepad_signals = getattr(backend, 'gamepad_signals', {})
        if self.gamepad_signals:
            self.task_meta = dict(task_meta or {}, gamepad_signals=self.gamepad_signals)
        if self.runtime_scene is not None:
            spec = self.runtime_scene.spec
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=False)
        scene = spec_to_dict(spec)
        if scene.get('appearance') and not Path(scene['appearance']).is_absolute() and spec.source_dir:
            scene['appearance']=str((spec.source_dir/scene['appearance']).resolve())
        environment_collisions = getattr(backend, "environment_collisions", True)
        gamepad_collisions = getattr(backend, "gamepad_collisions", environment_collisions)
        name = ("full" if environment_collisions else
                "gamepad-contact" if gamepad_collisions else "free-space")
        scene["collection_variant"] = dict(name=name,
            environment_collisions=environment_collisions, gamepad_collisions=gamepad_collisions,
            robot_self_collision="backend_existing",
            definition="free-space: table, gamepad, fixtures have no collision; gamepad-contact: only the "
                       "gamepad collides with robots; model/mount unchanged; drive profile recorded separately")
        self.meta = dict(scene_spec_text=json.dumps(scene, sort_keys=True),
                         scene_variant=scene["collection_variant"],
                         backend_name=backend.name, backend_version=(self.runtime_scene.identity['backend']['version']
                            if self.runtime_scene else importlib.metadata.version(backend.name)),
                         asset_versions=({"robot": "v4.4-AR5-0.8R-L25-right"} if self.runtime_scene else
                            {"gamepad": importlib.metadata.version("xbox-gamepad-physics"), "robot": "v4.4-AR5-0.8R-L25-right"}),
                         mapping_versions={"arm": ARM_MAPPING_VERSION, "hand": "station-g20-20261014"},
                         arm_mapping=None if mapper is None else mapper.metadata(),
                         input_source=source, fps=fps, operator_notes=[],
                         right_hand_mount_status="assumed", fingertip_offsets_m=fingertip_offsets(spec),
                         fingertip_definition="distal orientation; local [0,0,max_z(collision_mesh)]",
                         units={"hand_q": "rad", "arm_q": "rad", "hand_motor": "motor_0_255",
                                "raw_master": "deg", "slave_target": "rad", "pose_position": "m",
                                "control_joints": "hinge:rad;slide:m", "wall_time_ns": "Unix epoch ns"})
        if (workers := getattr(backend, 'native_cpu_workers', None)) is not None:
            self.meta['native_cpu_workers'] = workers
        module = sys.modules[type(backend).__module__]
        placeholders = {kind: dict(getattr(module, kind, {})) for kind in ("HAND_GAINS", "ARM_GAINS")}
        if getattr(backend, 'motion', None) is None and (drive_set := getattr(backend, 'drive_set', None)):
            placeholders['drive_set'] = drive_set
        self.meta["controller_placeholders"] = placeholders
        self.meta["physics_timestep_s"] = (float(backend.timestep_s) if self.runtime_scene else
                                         get_backend(backend.name).timestep(backend))
        self.meta["hand_model"] = getattr(spec, "hand_model", None) or LEGACY_G20_HAND_MODEL
        if self.runtime_scene:
            joint_hash = self.runtime_scene.identity['workbench'].get('joint_sections_sha256')
            if joint_hash is not None:
                self.meta["joint_sections_sha256"] = joint_hash
            self.meta.update(identity=self.runtime_scene.identity, solver_record=backend.solver_record,
                             timestep_source=backend.timestep_source)
        elif getattr(backend, 'mimic', None) is not None:
            self.meta['identity'] = dict(workbench=dict(mimic=backend.mimic),
                                         backend=dict(name=backend.name, version=self.meta['backend_version']))
        if getattr(backend, "gamepad_solver", None) is not None:
            self.meta["gamepad_solver"] = backend.gamepad_solver
        self.input_sequences = {}
        self.commands = {f"{side}_{kind}": None for side in SIDES for kind in ("hand", "arm")}
        self.writer = None
        self.last_sim_time_s = 0.
        self.episode_index = 0
        self.pending_notes = []
        self.recording_state = "idle"
        self.last_saved = None
        self.on_status = lambda: None
        self.save_pool = None
        self.save_futures = {}
        self.unhealthy_at_start = {}
        # Session alone creates the journal. Both it and the manager append:
        # a startup timing may be written before our first control event.
        descriptor=os.open(self.output/'events.jsonl',os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_APPEND,0o666)
        self.control_log = os.fdopen(descriptor,"w",buffering=1)
        self.initial_state_provider = backend.snapshot_motion_state if self.runtime_scene else None
        self.runtime_metrics = self.clock_stats = None
        self.finish_video = None
        self.session_clock_stats = None
        self.hand_joint_clips = 0
        self.last_failure = None
        self.latest_runtime_metrics = {}
        self.runtime_dropped_start = 0
        self.runtime_stale_start = 0

    def start_task_streams(self):
        if getattr(self, 'task_recording', None) is not None:
            self.task_streams = TaskStreams(self.writer.path, self.task_recording, self.topics, self.recording)

    def finish_task_streams(self, writer):
        if getattr(self, 'task_streams', None) is not None:
            writer.meta['task_streams'] = self.task_streams.close()
            self.task_streams = None
        if writer.meta.get('task_recording', {}).get('mode') == 'replace':
            writer.meta.update(received_input_messages=0, receive_start_sequence=0, receive_end_sequence=0)

    def control(self, event):
        action = event["action"]
        self.control_log.write(json.dumps(dict(event, wall_time_ns=time.time_ns()), ensure_ascii=False) + "\n")
        if action == "start" and self.writer is None:
            health = event.get('health_snapshot', {})
            self.unhealthy_at_start = {channel: values['age_s'] for channel, values in health.items()
                                       if values['warning']}
            initial = self.initial_state_provider() if getattr(self,'initial_state_provider',None) else None
            metadata = dict(self.meta, recording_start_sim_time_s=self.last_sim_time_s,
                            motion_initial_state=initial, started_by=event.get('client', 'cli'),
                            stopped_by=None, forced=bool(event.get('force', False)),
                            recording_start_health=health)
            if getattr(self, 'task_recording', None) is not None:
                metadata['task_recording'] = self.task_recording
                if self.task_recording['mode'] == 'replace':
                    metadata['motion_initial_state'] = None
            if cameras := getattr(self, 'recording_cameras', []):
                metadata.update(recording_cameras=cameras,
                                recording_camera_settings=getattr(self, 'recording_camera_settings', []))
            self.writer = EpisodeWriter(self.output / f"episode-{self.episode_index:06d}", metadata,
                                        scene=getattr(self, 'runtime_scene', None),
                                        task_format=getattr(self, 'task_format', None),
                                        workbench_meta=getattr(self, 'workbench_meta', None),
                                        task_meta=getattr(self, 'task_meta', None))
            self.start_task_streams()
            self.episode_index += 1
            self.runtime_metrics = self.clock_stats = None
            previous_metrics = getattr(self, 'latest_runtime_metrics', {})
            self.runtime_dropped_start = previous_metrics.get('dropped_inputs', 0)
            self.runtime_stale_start = previous_metrics.get('stale_input_drops', 0)
            self.recording_state = "recording"
            self.current_integrity = pending_integrity(self.writer.path,"recording")
            for note in self.pending_notes:
                self.writer.note(note)
            self.pending_notes.clear()
        elif action == "stop" and self.writer is not None:
            self.writer.meta["stopped_by"] = event.get("client", "cli")
            self.finish()
        elif action == "note":
            if self.writer:
                self.writer.note(event.get("text", ""))
            else:
                self.pending_notes.append(event.get("text", ""))
        elif action not in {"start", "stop", "note"}:
            raise ValueError("unknown recording event")

    def record_hand_clips(self, side, amounts, *, new_input):
        from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
        if new_input:
            self.hand_joint_clips += sum(amount > 0 for amount in amounts.tolist())
        if self.writer:
            joints = self.writer.meta.setdefault('hand_joint_clips', {}).setdefault(side, {})
            for name, amount in zip(G20_JOINT_NAMES, amounts.tolist()):
                if amount > 0:
                    stats = joints.setdefault(name, dict(max_rad=0., count=0))
                    stats['max_rad'] = max(stats['max_rad'], amount)
                    stats['count'] += 1

    def record_input_recoveries(self, health):
        for channel, start_age in list(self.unhealthy_at_start.items()):
            if channel in health and not health[channel]['warning']:
                self.writer.event('workbench', 'recording_input_recovered', dict(
                    channel=channel, start_age_s=start_age, age_s=health[channel]['age_s'],
                    wall_time_ns=time.time_ns()))
                del self.unhealthy_at_start[channel]

    def record_inputs(self, events):
        if self.writer:
            try:
                self.writer.append_inputs(events)
            except (ValueError, KeyError, TypeError) as exc:
                self.finish(error=f'Input journal: {exc}')

    def episode_clock_stats(self):
        if self.clock_stats is None:
            self.clock_stats = ClockStats(episode_id(self.writer.path), self.writer.meta['fps'])
        return self.clock_stats

    def record_clock_break(self, reason, tick, sim_time_s, *, detail):
        self.episode_clock_stats().add_break(reason, tick, sim_time_s, sim_time_s, detail=detail)

    def record_clock_tick(self, sample):
        self.control_log.write(json.dumps(dict(action='clock/tick', **sample))+'\n')
        if self.writer:
            self.episode_clock_stats().add(sample)
            self.writer.event('workbench', 'clock_tick', sample)

    def record_video_receipt(self, receipt):
        if self.writer:
            self.episode_clock_stats().add_recording(receipt)

    def record_runtime_metrics(self, metrics):
        """Optional episode metadata; original observation/action schema is unchanged."""
        self.latest_runtime_metrics = metrics
        if not self.writer or self.writer.meta.get('task_recording', {}).get('mode') == 'replace':return
        if self.runtime_metrics is None:
            self.runtime_metrics = dict(samples=0, rtf={}, input_delay_s={},
                dropped_inputs=0, dropped_start=self.runtime_dropped_start)
        stats=self.runtime_metrics
        stats['samples']+=1
        for name in ('rtf','input_delay_s'):
            value=metrics.get(name)
            if value is None:continue
            s=stats[name]
            s.update(count=s.get('count',0)+1, sum=s.get('sum',0.)+value,
                     min=min(s.get('min',value),value), max=max(s.get('max',value),value))
            s['mean']=s['sum']/s['count']
        stats['dropped_inputs']=metrics.get('dropped_inputs',0)-stats['dropped_start']
        stats['input_delay_limit_s']=metrics.get('input_delay_limit_s')
        if 'stale_input_drops' in metrics:
            stats['stale_input_drops'] = metrics['stale_input_drops'] - self.runtime_stale_start
        self.writer.meta['realtime_metrics']=dict(stats, sampling='post-frame and recording boundaries; RTF trailing 1 s wall window')

    def record(self, observation, commands, *, applied_monotonic_ns=None, input_sequences=None,
               motion_reference=None):
        self.update_save()
        self.last_sim_time_s = observation.robot.sim_time_s if isinstance(observation, StepObservation) else observation.sim_time_s
        for c in commands:
            kind = "hand" if isinstance(c, HandCommand) else "arm"
            self.commands[c.side + "_" + kind] = asdict(c)
        self.input_sequences.update(input_sequences or {})
        row_failed = False
        if self.writer:
            try:
                self.writer.append(observation, self.commands, applied_monotonic_ns=applied_monotonic_ns,
                                   input_sequences=self.input_sequences, arm_clamps=self.arm_clamps(),
                                   motion_reference=motion_reference)
            except (ValueError, KeyError, TypeError) as exc:
                self.finish(error=f'Control row: {exc}')
                row_failed = True
        try:
            overlay = overlay_state(observation, getattr(self, 'gamepad_signals', None))
            values = json.loads(_json(asdict(observation))) if isinstance(observation, StepObservation) else observation.to_dict()
        except (ValueError, KeyError, TypeError):
            if not row_failed:
                raise
            return None
        if isinstance(observation, StepObservation):
            values = dict(values, sim_time_s=observation.robot.sim_time_s)
            if observation.control is None:
                values.pop('control', None)
        return dict(values, commands=dict(self.commands), overlay=overlay,
                    recording=self.writer is not None, arm_clamps=self.arm_clamps(), recording_status=self.status(), applied_monotonic_ns=applied_monotonic_ns,
                    input_sequences=dict(self.input_sequences))

    def arm_clamps(self):
        return {side: None if self.commands[side+'_arm'] is None else self.commands[side+'_arm'].get('clamp_flags')
                for side in SIDES}

    def status(self):
        self.update_save()
        writer = self.writer
        return dict(state=self.recording_state, integrity=getattr(self,"current_integrity",None),
                    episode=writer.path.name if writer else (self.last_saved or {}).get('episode'),
                    rows=writer.meta['rows'] if writer else (self.last_saved or {}).get('rows', 0),
                    notes=writer.meta.get('operator_notes',[]) if writer else (self.last_saved or {}).get('notes',[]),
                    cameras=getattr(self, 'recording_cameras', []),
                    last_failure=getattr(self, 'last_failure', None),
                    hand_joint_clips=getattr(self, 'hand_joint_clips', 0),
                    unhealthy_at_start=dict(self.unhealthy_at_start) if writer else {},
                    duration_s=max(0., self.last_sim_time_s-writer.meta['recording_start_sim_time_s']) if writer else
                               (self.last_saved or {}).get('duration_s', 0.), last_saved=self.last_saved)

    def record_frame_mismatch(self, writer, error):
        stats = self.episode_clock_stats()
        first_row = error.first_missing_row
        rows = writer.meta['rows']
        # Realtime has session tick numbers. For lockstep, use one-based episode rows.
        first_tick = (stats.first_tick or 1) + first_row
        last_tick = max(first_tick, (stats.first_tick or 1) + rows - 1)
        start = writer.meta['recording_start_sim_time_s']
        end = writer.meta['recording_end_sim_time_s']
        if first_row == rows:
            start = end
        elif first_row:
            with (writer.path/'workbench'/FILES['steps']).open() as stream:
                start = json.loads(next(islice(stream, first_row-1, first_row)))['sim_time_s']
        stats.add_break('recording_frame_lost', first_tick, start, end, detail=str(error), last_tick=last_tick)
        if getattr(self, 'session_clock_stats', None) is not None:
            self.session_clock_stats.add_break('recording_frame_lost', first_tick, start, end,
                                               detail=str(error), last_tick=last_tick)

    def finish(self, status='complete', *, error=None):
        writer = self.writer
        self.recording_state = 'saving'
        self.current_integrity = pending_integrity(writer.path,'saving')
        self.on_status()
        if writer.meta.get('stopped_by') is None:
            writer.meta['stopped_by'] = 'session_end'
        writer.meta['recording_end_sim_time_s'] = (
            writer.last_sim_time if writer.meta['rows'] else writer.meta['recording_start_sim_time_s'])
        if finish_video := getattr(self, 'finish_video', None):
            self.finish_video = None
            try:
                writer.meta['camera_videos'] = finish_video()
                rows = writer.meta['rows']
                videos = {camera['name']: camera for camera in writer.meta['camera_videos']}
                settings = {camera['name']: camera for camera in writer.meta.get('recording_camera_settings', [])}
                expected = set(writer.meta.get('recording_cameras', videos))
                mismatches = []
                first_missing_row = rows
                for camera in sorted(expected | videos.keys()):
                    fps = video_fps(settings.get(camera, videos.get(camera, {})))
                    count = videos.get(camera, {}).get('frame_count', 0)
                    target = frame_count(rows, fps) if camera in expected else 0
                    if count != target:
                        detail = f'{camera} has {count} frames for {rows} rows'
                        mismatches.append(f'{detail} (expected {target})' if target != rows else detail)
                        first_missing_row = min(first_missing_row, frame_step(count, fps))
                if mismatches:
                    raise VideoFrameMismatch('Episode video frame count differs from control rows: ' +
                                             ', '.join(mismatches), first_missing_row)
            except Exception as exc:
                if isinstance(exc, VideoFrameMismatch):
                    self.record_frame_mismatch(writer, exc)
                reason = f'Could not finalize episode video: {exc}'
                error = f'{error}; {reason}' if error else reason
        if error:
            status = 'failed' if status == 'complete' else status
            writer.meta['recording_error'] = error
            self.last_failure = dict(episode=writer.path.name, episode_id=episode_id(writer.path),
                                     reason=error, wall_time_ns=time.time_ns())
            writer.event('workbench', 'recording_failed', self.last_failure)
            self.control_log.write(json.dumps(dict(action='recording/failed', **self.last_failure))+'\n')
            self.current_integrity = dict(pending_integrity(writer.path), state='failed', passed=False, errors=[error])
            self.recording_state = 'failed'
        if getattr(self, 'clock_stats', None) is not None:
            if self.clock_stats.ticks or self.clock_stats.intervals:
                writer.meta['platform_validity'] = self.clock_stats.validity()
            if time_scale := self.clock_stats.time_scale():
                writer.meta['time_scale'] = time_scale
            metrics = writer.meta.setdefault('realtime_metrics', {})
            metrics['control_ticks'] = self.clock_stats.summary()
            if pipeline := self.clock_stats.recording_pipeline():
                metrics['recording_pipeline'] = pipeline
        self.finish_task_streams(writer)
        writer.close(status)
        self.last_saved = dict(episode=writer.path.name, episode_id=episode_id(writer.path), rows=writer.meta['rows'], notes=writer.meta.get('operator_notes',[]),
                               duration_s=writer.meta['recording_end_sim_time_s']-writer.meta['recording_start_sim_time_s'], integrity=self.current_integrity)
        store_integrity(writer.path,self.current_integrity)
        self.writer = None
        if not error:
            if getattr(self,'save_pool',None) is None:
                self.save_pool = ProcessPoolExecutor(max_workers=1,mp_context=mp.get_context('spawn'))
            self.save_futures[writer.path] = self.save_pool.submit(check_and_store, writer.path)
        self.on_status()

    def update_save(self):
        for path, future in list(self.save_futures.items()):
            latest = self.last_saved['episode_id'] == episode_id(path)
            if future.done():
                try:
                    result = future.result()
                    if result.get('episode_id') != episode_id(path):
                        raise ValueError('integrity episode mismatch')
                except Exception as exc:
                    result = dict(pending_integrity(path), state='failed', passed=False, errors=[str(exc)])
                    store_integrity(path, result)
                del self.save_futures[path]
            elif latest and time.monotonic() - getattr(self, 'last_integrity_poll', 0) >= .05:
                self.last_integrity_poll = time.monotonic()
                result = read_integrity(path)
            else:
                continue
            if latest:
                self.last_saved = dict(self.last_saved, integrity=result)
                if self.writer is None:
                    self.current_integrity = result
                    state = result['state']
                    self.recording_state = {'pending': 'saving', 'running': 'checking',
                                            'passed': 'saved', 'failed': 'failed'}[state]

    def wait_saved(self):
        if self.save_pool is not None:
            self.save_pool.shutdown(wait=True)
            self.save_pool = None
        self.update_save()
        self.on_status()

    def close(self, status="complete"):
        try:
            if self.writer:
                self.finish(status)
        finally:
            try:
                self.wait_saved()
            finally:
                self.control_log.close()
