"""Collection session lifecycle shared by CPU simulators and operator controls."""
from dexstation.contracts.versions import SDL3_LAYOUT_ID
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
        self.interval = None


class Session:
    def __init__(self, output, spec, backend, source, *, mapper=None, fps=30, task_format=None,
                 workbench_meta=None, task_meta=None):
        self.runtime_scene = spec if isinstance(spec, RuntimeScene) else None
        self.task_format = task_format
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
        module = sys.modules[type(backend).__module__]
        self.meta["controller_placeholders"] = {kind: dict(getattr(module, kind, {})) for kind in ("HAND_GAINS", "ARM_GAINS")}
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
        self.latest_runtime_metrics = {}
        self.runtime_dropped_start = 0
        self.runtime_stale_start = 0

    def control(self, event):
        action = event["action"]
        self.control_log.write(json.dumps(dict(event, wall_time_ns=time.time_ns()), ensure_ascii=False) + "\n")
        if action == "start" and self.writer is None:
            health = event.get('health_snapshot', {})
            self.unhealthy_at_start = {channel: values['age_s'] for channel, values in health.items()
                                       if values['warning']}
            initial = self.initial_state_provider() if getattr(self,'initial_state_provider',None) else None
            self.writer = EpisodeWriter(self.output / f"episode-{self.episode_index:06d}",
                                        dict(self.meta, recording_start_sim_time_s=self.last_sim_time_s,
                                             motion_initial_state=initial,
                                             started_by=event.get('client','cli'), stopped_by=None,
                                             forced=bool(event.get('force',False)),
                                             recording_start_health=health),
                                        scene=getattr(self, 'runtime_scene', None),
                                        task_format=getattr(self, 'task_format', None),
                                        workbench_meta=getattr(self, 'workbench_meta', None),
                                        task_meta=getattr(self, 'task_meta', None))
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

    def record_input_recoveries(self, health):
        for channel, start_age in list(self.unhealthy_at_start.items()):
            if channel in health and not health[channel]['warning']:
                self.writer.event('workbench', 'recording_input_recovered', dict(
                    channel=channel, start_age_s=start_age, age_s=health[channel]['age_s'],
                    wall_time_ns=time.time_ns()))
                del self.unhealthy_at_start[channel]

    def record_inputs(self, events):
        if self.writer:
            self.writer.append_inputs(events)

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
        self.episode_clock_stats().add_recording(receipt)

    def record_runtime_metrics(self, metrics):
        """Optional episode metadata; original observation/action schema is unchanged."""
        self.latest_runtime_metrics = metrics
        if not self.writer:return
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
        overlay = overlay_state(observation, getattr(self, 'gamepad_signals', None))
        if self.writer:
            self.writer.append(observation, self.commands, applied_monotonic_ns=applied_monotonic_ns,
                               input_sequences=self.input_sequences, arm_clamps=self.arm_clamps(),
                               motion_reference=motion_reference)
        values = json.loads(_json(asdict(observation))) if isinstance(observation, StepObservation) else observation.to_dict()
        if isinstance(observation, StepObservation):
            values = dict(values, sim_time_s=observation.robot.sim_time_s)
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
                    unhealthy_at_start=dict(self.unhealthy_at_start) if writer else {},
                    duration_s=max(0., self.last_sim_time_s-writer.meta['recording_start_sim_time_s']) if writer else
                               (self.last_saved or {}).get('duration_s', 0.), last_saved=self.last_saved)

    def record_frame_mismatch(self, writer, error):
        stats = self.episode_clock_stats()
        first_row = error.first_missing_row
        rows = writer.meta['rows']
        if first_row < rows:
            first_tick = stats.first_tick or min((i['first_tick'] for i in stats.intervals), default=1)
            start_sim_time_s = writer.meta['recording_start_sim_time_s']
            if first_row:
                with (writer.path/'workbench'/FILES['steps']).open() as stream:
                    start_sim_time_s = json.loads(next(islice(stream, first_row-1, first_row)))['sim_time_s']
            error.interval = (first_tick+first_row, start_sim_time_s, self.last_sim_time_s, first_tick+rows-1)
        else:
            error.interval = (stats.last_tick+1, self.last_sim_time_s, self.last_sim_time_s, stats.last_tick+1)
        first, start, end, last = error.interval
        stats.add_break('recording_frame_lost', first, start, end, detail=str(error), last_tick=last)

    def finish(self, status='complete'):
        writer = self.writer
        self.recording_state = 'saving'
        self.current_integrity = pending_integrity(writer.path,'saving')
        self.on_status()
        if writer.meta.get('stopped_by') is None:
            writer.meta['stopped_by'] = 'session_end'
        writer.meta['recording_end_sim_time_s'] = self.last_sim_time_s
        video_error = None
        if finish_video := getattr(self, 'finish_video', None):
            self.finish_video = None
            try:
                writer.meta['camera_videos'] = finish_video()
                rows = writer.meta['rows']
                counts = {camera['name']: camera['frame_count'] for camera in writer.meta['camera_videos']}
                expected = writer.meta.get('recording_cameras', counts)
                if (rows and set(counts) != set(expected)) or any(count != rows for count in counts.values()):
                    first_missing_row = min([rows, *(counts.get(camera, 0) for camera in expected)])
                    raise VideoFrameMismatch(f'Episode video frame counts {counts} differ from {rows} control rows'
                                             f' for cameras {list(expected)}', first_missing_row)
            except Exception as exc:
                video_error = exc
                status = 'interrupted'
                writer.meta['recording_error'] = str(exc)
                if writer.meta.get('session', {}).get('clock') == 'realtime':
                    if isinstance(exc, VideoFrameMismatch):
                        self.record_frame_mismatch(writer, exc)
                    else:
                        self.record_clock_break('session_failure', self.episode_clock_stats().last_tick + 1,
                                                self.last_sim_time_s, detail=str(exc))
        if self.clock_stats is not None:
            if self.clock_stats.ticks or self.clock_stats.intervals:
                writer.meta['platform_validity'] = self.clock_stats.validity()
            if time_scale := self.clock_stats.time_scale():
                writer.meta['time_scale'] = time_scale
            metrics = writer.meta.setdefault('realtime_metrics', {})
            metrics['control_ticks'] = self.clock_stats.summary()
            if pipeline := self.clock_stats.recording_pipeline():
                metrics['recording_pipeline'] = pipeline
        writer.close(status)
        self.last_saved = dict(episode=writer.path.name, episode_id=episode_id(writer.path), rows=writer.meta['rows'], notes=writer.meta.get('operator_notes',[]),
                               duration_s=self.last_sim_time_s-writer.meta['recording_start_sim_time_s'], integrity=self.current_integrity)
        store_integrity(writer.path,self.current_integrity)
        self.writer = None
        if getattr(self,'save_pool',None) is None:
            self.save_pool = ProcessPoolExecutor(max_workers=1,mp_context=mp.get_context('spawn'))
        self.save_futures[writer.path] = self.save_pool.submit(check_and_store, writer.path)
        self.on_status()
        if video_error is not None:
            if isinstance(video_error, VideoFrameMismatch):
                raise video_error
            raise RuntimeError('Could not finalize episode video') from video_error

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
