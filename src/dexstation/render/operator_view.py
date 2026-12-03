"""Downstream adapter for the asset repository's latest-state/NVENC stream.

Live display takes the latest state. Episode video transports completed ticks
in order to the same render workers.
"""
from dexstation.contracts.versions import GAMEPAD_CHANNEL_KIND
import argparse
import asyncio
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from dexstation.config.site import site_value
from dexstation.render.camera_shaders import CameraRenderer, cap_letters_enabled
from dexstation.render.episode_video import EpisodeVideoError, EpisodeTicks, POLL_S, RenderRecording, TickRing
from dexstation.render.frame_budget import MAIN_TIMING, MARGIN_NS, AuxiliaryBudget, FrameTurn, completed_slot, time_left
from dexstation.render.snapshot_ipc import pack_snapshot, unpack_snapshot
from dexstation.runtime.logs import diagnostic_file, CappedProcessLog


def load_config(path):
    import yaml
    cfg = yaml.safe_load(Path(path).read_text())
    main = site_value('operator.main_view_renderer')
    # Preserve the existing explicit YAML overrides used by collection probes.
    main['renderer'] = cfg.pop('candidate', main['renderer'])
    if main['renderer'] not in ('rt', 'raster') or cfg['fps'] < 30:
        raise ValueError('expected rt/raster and fps >= 30')
    samples = cfg.pop('rt_samples_per_pixel', main['samples_per_pixel'])
    if type(samples) is not int or samples < 1:
        raise ValueError('rt_samples_per_pixel must be a positive integer')
    main['samples_per_pixel'] = samples
    cfg['main_view_renderer'] = main
    cfg['aux_min_fps'] = site_value('operator.aux_min_fps')
    size = cfg.get('collection_main', {})
    if size.get('exact_size') and any(type(size.get(axis)) is not int or size[axis] < 2 or size[axis] % 2
                                      for axis in ('width', 'height')):
        raise ValueError('exact collection_main size requires positive even width and height')
    cfg['cap_letters'] = cap_letters_enabled()
    return cfg


def child_environment(overrides=None):
    """Copy the selected environment and resolve paths before child cwd changes."""
    env = dict(os.environ if overrides is None else overrides)
    env['PYTHONPATH'] = os.pathsep.join(str(Path(p or '.').resolve())
        for p in env.get('PYTHONPATH', '').split(os.pathsep))
    return env


def episode_camera_settings(catalog, cfg, recording=None):
    from dexstation.contracts.task_recording import select_cameras
    from dexstation.render.auxiliary_views import tile_size

    roles = {}
    for camera in select_cameras(catalog, recording):
        name = camera['name']
        main = name == cfg['view']
        settings = cfg['main_view_renderer'] if main else None
        if settings is None or settings['renderer'] == 'raster':
            settings = dict(renderer='raster', samples_per_pixel=1, denoiser='none', path_depth=None)
        intrinsics = camera['sim']['intrinsics'] if camera['sim'] is not None else None
        size = [intrinsics['width'], intrinsics['height']] if intrinsics else list(tile_size(cfg))
        descriptor = dict(name=name, owner=camera['owner'], resolution=size,
                          renderer=dict(settings, cap_letters=cfg['cap_letters']))
        if 'recording_fps' in camera:
            descriptor['recording_fps'] = camera['recording_fps']
        roles.setdefault('render' if main else 'auxiliary', []).append(descriptor)
    return roles


class OperatorView:
    """Backend proxy; adds completed-state publication, never render/encode IO."""
    def __init__(self, backend, config, run, spec, port=8780, *, collection=False, host="127.0.0.1", resources=None, diagnostics=False, geometry_provider=None, retarget='manus_anatomical', child_env=None, real_twin=False):
        from xbox_gamepad_physics.teleop.stream.ipc import Latest, SNAPSHOT_CAPACITY
        from dexstation.runtime.health import require_loopback
        require_loopback(host)
        self.backend = backend
        self.run = Path(run).resolve()
        self.run.mkdir(parents=True, exist_ok=False)
        cfg = load_config(config)
        self.main_view_renderer = cfg.get('main_view_renderer')
        cfg.update(collection=collection, host=host, resources=None if resources is None else str(resources),
                   diagnostics=diagnostics is True, diagnostics_started=time.monotonic())
        from dexstation.contracts.profiles import RuntimeScene, primary_camera_name
        from dexstation.profiles.task_objects import render_payload, render_spec
        runtime = spec if isinstance(spec, RuntimeScene) else None
        if runtime is not None:
            cfg['runtime_scene'] = render_payload(runtime)
            from dexstation.model.spec import spec_to_dict
            definition = render_spec(runtime)
        self.primary_camera = 'camera_3'
        if collection:
            from dexstation.render.scene_snapshot import code_identity
            cfg.update(spec_text=json.dumps(spec_to_dict(definition)) if runtime else Path(spec).read_bytes().decode('utf-8'), spec_name=definition.name if runtime else Path(spec).name, code_identity=code_identity(geometry_provider=geometry_provider, retarget=retarget))
            from dexstation.model.spec import load_spec
            cameras = {camera.name: camera for camera in (definition if runtime else load_spec(spec)).cameras}
            self.primary_camera = primary_camera_name(cameras)
            size = cfg.get('collection_main', {})
            primary = cameras.get(self.primary_camera)
            width, height = (primary.intrinsics.width, primary.intrinsics.height) if primary else (0, 0)
            if size.get('exact_size'):
                width, height = size['width'], size['height']
            else:
                width, height = max(width, size.get('width', 1280)), max(height, size.get('height', 720))
            cfg.update(width=width, height=height, view=self.primary_camera)
            cfg['pip'] = dict(enabled=False)
            if runtime is not None:
                from dexstation.render.auxiliary_views import available_views
                cfg['auxiliary_views'] = list(available_views(cfg=cfg))
                cfg['camera_fps'] = {camera['name']: int(camera['fps']) for camera in runtime.camera_catalog}
                cfg['fps'] = cfg['camera_fps'][self.primary_camera]
                if not real_twin:
                    cfg['episode_cameras'] = episode_camera_settings(runtime.camera_catalog,
                        dict(cfg, cap_letters=cfg['cap_letters'] and definition.gamepad is not None),
                        runtime.task.get('recording'))
            else:
                cfg.update(auxiliary_views=[], camera_fps={})
            if real_twin and runtime is not None:
                from dexstation.render.twin_stills import still_identities
                cfg['twin_still_identities'] = still_identities(runtime, cfg)
                cfg['twin_aux_frames'] = [name for name in cfg['auxiliary_views'] if name != self.primary_camera]
                if self.main_view_renderer['renderer'] == 'rt':
                    cfg['twin_aux_frames'].append(self.primary_camera)
        self.collection = collection
        self.roles = ('render', 'auxiliary', 'gateway') if collection else ('render', 'gateway')
        self.port = port
        self._event_offset = 0
        (self.run/'controls.jsonl').touch()
        (self.run/'config.json').write_text(json.dumps(cfg, indent=2))
        (self.run/'spec_path.txt').write_text('' if runtime else str(Path(spec).resolve()))
        self.snapshot = Latest(self.run/'snapshot.mmap', SNAPSHOT_CAPACITY, True)
        from dexstation.render.auxiliary_views import frame_capacity, auxiliary_frame_capacity
        frame = Latest(self.run/'frame.mmap', frame_capacity(cfg['width'],cfg['height']), True)
        frame.close()
        video_roles = cfg.get('episode_cameras', {})
        self.recording_camera_settings = [camera for cameras in video_roles.values() for camera in cameras]
        self.recording_cameras = [camera['name'] for camera in self.recording_camera_settings]
        self.episode_ticks = EpisodeTicks(TickRing(self.run, video_roles), self.worker_error) if video_roles else None
        if collection:
            for name, capacity in (('aux-frame', auxiliary_frame_capacity(cfg)), ('aux-demand', 4096),
                                   ('main-timing', MAIN_TIMING.size)):
                mmap = Latest(self.run/(name+'.mmap'), capacity, True)
                mmap.close()
        self.children = []
        self.logs = []
        self.last_commands = []
        self.command_id = 0
        self.command_ns = None
        self.applied_ns = time.monotonic_ns()
        self.step_id = 0
        self.last_tick_ns = None
        self.timing = diagnostic_file(self.run, 'physics_timing.jsonl', cfg)
        self.child_env = child_environment(child_env)
        self._start_workers()

    def publish_topic_catalog(self, topics):
        from dexstation.recording.episode import _store_json

        _store_json(self.run / 'topics.json', topics)

    def _start_workers(self):
        for role in self.roles:
            log = CappedProcessLog(self.run/f'{role}.log')
            self.logs.append(log)
            self.children.append(subprocess.Popen(
                [sys.executable, '-u', '-m', __name__, role, '--run', str(self.run), '--port', str(self.port)],
                cwd=self.run, env=self.child_env, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True))
        (self.run/'pids.json').write_text(json.dumps({'physics':os.getpid(),
            **{role: child.pid for role, child in zip(self.roles, self.children)},'port':self.port}))

    def worker_error(self, *, closing=False):
        for index, child in enumerate(self.children):
            code = child.poll() if not closing else child.returncode
            if code is not None and (code or not closing):
                role = self.roles[index]
                failure = self.run / f'{role}-error.txt'
                reason = failure.read_text().strip() if failure.is_file() else f'exit code {code}'
                return f'operator view {role} worker failed: {reason}; see {self.run / (role + ".log")}'
        return None

    def wait_ready(self, cancelled=None, timeout=120):
        deadline = time.monotonic()+timeout
        while not (self.run/'ready').exists():
            if error := self.worker_error():
                raise RuntimeError(error)
            if cancelled and cancelled.is_set():return False
            if time.monotonic()>deadline:raise RuntimeError('operator view startup exceeded 120 s')
            time.sleep(.05)
        return True

    def warm_recording_view(self, *, native=False, inputs=None):
        """Publish the initial live preview before arming the episode clock."""
        if not (self.run/'first_frame').exists():
            if self.step_id == 0:
                self.observe()
            deadline = time.monotonic() + 60
            while not (self.run/'first_frame').exists():
                if error := self.worker_error():
                    raise EpisodeVideoError(error)
                if time.monotonic() >= deadline:
                    raise EpisodeVideoError('Timed out warming the episode camera preview')
                time.sleep(.005)
        if native:
            state = unpack_snapshot(self.snapshot.read()[1])
            state.pop('episode_step', None)
            return self.episode_ticks.warm(state | (inputs or {}))

    def publish(self, row, *, recording_tick=None):
        if error := self.worker_error():
            raise EpisodeVideoError(error)
        state = dict(row, step=self.step_id, applied_ns=row['applied_monotonic_ns'],
                     signals=row.get('gamepad_signal', []), command_id=0, command_applied_ns=None)
        state.setdefault('object_poses', {})
        if self.__dict__.get('backend') is not None and getattr(self.backend, 'runtime_scene', None) is not None:
            state['object_q'] = {name: obj.body.get_qpos().tolist() for name, obj in self.backend.objects.items() if obj.articulation is not None}
        payload = pack_snapshot(state)
        if recording_tick is not None:
            self.episode_ticks.submit(payload, recording_tick, applied_ns=state['applied_ns'])
        self.snapshot.write(payload)
        self.step_id += 1

    def events(self):
        with (self.run/'controls.jsonl').open() as f:
            f.seek(self._event_offset)
            rows = f.readlines()
            self._event_offset = f.tell()
        return [json.loads(row) for row in rows]

    def set_view(self, view):
        if self.collection:
            if view != self.primary_camera:
                raise ValueError(f'Collection main view is fixed to {self.primary_camera}. Use the positioning panes.')
        elif view not in ('camera_3', 'operator'):
            raise ValueError('unknown camera view')
        temporary = self.run/'view.tmp'
        temporary.write_text(json.dumps(dict(view=view)))
        temporary.replace(self.run/'view.json')

    def __getattr__(self, key):
        return getattr(self.backend, key)

    def apply(self, commands):
        self.backend.apply(commands)
        self.applied_ns = time.monotonic_ns()
        if commands and (len(commands) != len(self.last_commands) or
                         any(a is not b for a,b in zip(commands,self.last_commands))):
            self.last_commands = list(commands)
            self.command_id += 1
            self.command_ns = self.applied_ns
            self.timing.json({'kind':'command','command_id':self.command_id,
                                         'applied_ns':self.command_ns,'step':self.step_id,
                                         'stamps':[c.stamp for c in commands]})

    def observe(self):
        observation = self.backend.observe()
        from dexstation.contracts.backend import StepObservation
        if isinstance(observation, StepObservation):
            from dataclasses import asdict
            robot = {key: value.tolist() if hasattr(value, 'tolist') else value
                     for key, value in asdict(observation.robot).items()}
            row = dict(robot, task=observation.task,
                       object_poses=observation.object_poses, applied_monotonic_ns=self.applied_ns)
            self.publish(row)
            return observation
        start = time.monotonic_ns()
        b = self.backend
        snapshot = dict(step=self.step_id, applied_ns=self.applied_ns,
            command_id=self.command_id, command_applied_ns=self.command_ns,
            left_q=b.robot.get_qpos().tolist(),
            right_q=None if b.right_robot is None else b.right_robot.get_qpos().tolist(),
            gamepad_q=None if b.gamepad is None else b.gamepad.articulation.get_qpos().tolist(),
            signals=observation.gamepad_signal.tolist())
        self.snapshot.write(pack_snapshot(snapshot))
        end = time.monotonic_ns()
        self.timing.json({'kind':'tick','step':self.step_id,'applied_ns':self.applied_ns,
            'published_ns':end,'publish_ns':end-start,
            'interval_ns':None if self.last_tick_ns is None else end-self.last_tick_ns})
        self.last_tick_ns = end
        self.step_id += 1
        return observation

    def close(self, *, cancelled=False, tolerate_worker_failure=False):
        if self.collection and not cancelled and (self.run/'ready').exists():
            deadline=time.monotonic()+10
            while not (self.run/'first_frame').exists() and all(c.poll() is None for c in self.children) and time.monotonic()<deadline:
                time.sleep(.025)
        self._stop_workers()
        self.timing.close()
        self.snapshot.close()
        if self.episode_ticks is not None:
            self.episode_ticks.ring.close()
        if self.backend is not None:self.backend.close()
        if not tolerate_worker_failure and (error := self.worker_error(closing=True)):
            raise RuntimeError(error)

    def _stop_workers(self):
        (self.run/'stop').touch()
        for child in self.children:
            try:
                child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                try:child.wait(timeout=3)
                except subprocess.TimeoutExpired:os.killpg(child.pid, signal.SIGKILL);child.wait()
        for log in self.logs:log.close()
        statuses = {role:child.returncode for role,child in zip(self.roles,self.children)}
        (self.run/'worker_exit.json').write_text(json.dumps(statuses))

    def restart_recording_workers(self):
        """Reopen the worker transport after a broken recording."""
        self._stop_workers()
        self.children.clear()
        self.logs.clear()
        for marker in ('stop', 'ready', 'first_frame', *(f'{role}-error.txt' for role in self.roles)):
            (self.run/marker).unlink(missing_ok=True)
        if self.episode_ticks is not None:
            ring = self.episode_ticks.ring
            roles = tuple(ring.responses)
            ring.close()
            self.episode_ticks = EpisodeTicks(TickRing(self.run, roles), self.worker_error)
        self._start_workers()


def apply_render_state(backend, state, *, collection=True, update_render=True):
    """Apply one completed physical state to the existing operator scene."""
    import numpy as np
    if collection:
        backend.set_review_state({side+'_'+kind: state[kind+'_q'][i]
            for i, side in enumerate(('left', 'right')) for kind in ('arm', 'hand')})
        if backend.gamepad is not None and 'control_joint_positions' in state:
            backend.gamepad.articulation.set_qpos(np.array([state['control_joint_positions'][j.name]
                for j in backend.gamepad.articulation.get_active_joints()]))
    else:
        backend.robot.set_qpos(np.array(state['left_q']))
        if backend.right_robot is not None:
            backend.right_robot.set_qpos(np.array(state['right_q']))
        if backend.gamepad is not None:
            backend.gamepad.articulation.set_qpos(np.array(state['gamepad_q']))
    for name, pose in state.get('object_poses', {}).items():
        backend.set_object_state(name, pose)
    for name, q in state.get('object_q', {}).items():
        backend.objects[name].body.set_qpos(np.asarray(q))
    runtime = getattr(backend, 'runtime_scene', None)
    if runtime is not None:
        for channel in runtime.task.get('observations', []):
            value = state.get('task', {}).get(channel['name'])
            if value is not None and channel['kind'] == 'articulation_q':
                backend.objects[channel['object']].body.set_qpos(np.asarray(value))
            elif value is not None and channel['kind'] == GAMEPAD_CHANNEL_KIND:
                pad = backend.objects[channel['object']].gamepad
                pad.articulation.set_qpos(np.asarray([value['control_joint_positions'][j.name]
                    for j in pad.articulation.get_active_joints()]))
    if update_render:
        backend.scene.update_render()


def load_render_scene(run, cfg):
    if 'runtime_scene' in cfg:
        from dexstation.profiles.task_objects import render_runtime
        return render_runtime(None, cfg['runtime_scene'])
    from dexstation.model.spec import load_spec
    return load_spec((run/'spec_path.txt').read_text())


def require_oidn(sapien):
    from ctypes import c_bool, c_int
    from dexstation.config.environment import environment

    library = getattr(getattr(sapien, '_oidn_tricks', None), 'oidn_dll', None)
    if library is None:
        raise RuntimeError('SAPIEN could not load the Open Image Denoise (OIDN) library')
    try:
        device = sapien.Device(environment('RENDER_DEVICE') or 'cuda')
        supported = library.oidnIsCUDADeviceSupported
        supported.argtypes = (c_int,)
        supported.restype = c_bool
        if device.is_cuda() and supported(device.cuda_id):
            return
    except (RuntimeError, AttributeError) as error:
        raise RuntimeError(f'OIDN CUDA device detection failed: {error}') from error
    raise RuntimeError(f'OIDN does not support the selected CUDA device: {device}')


def configure_operator_rendering(cfg, *, auxiliary=False):
    import sapien
    settings = None if auxiliary else cfg['main_view_renderer']
    if settings and settings['renderer'] == 'rt':
        from xbox_gamepad_physics.robotwin import apply_review_rendering
        denoiser = settings['denoiser']
        if denoiser == 'oidn':
            require_oidn(sapien)
        apply_review_rendering(samples_per_pixel=settings['samples_per_pixel'], denoiser=denoiser)
        sapien.render.set_ray_tracing_path_depth(settings['path_depth'])
        return 'rt'
    sapien.render.set_camera_shader_dir('default')
    if cfg.get('collection'):
        # The operator pipeline produces RGB8. Avoid downloading RGBA float32
        # (4x the bytes) before converting to the same 8-bit display format.
        sapien.render.set_picture_format('Color', 'r8g8b8a8unorm')
    return 'default'


def render_auxiliary(run):
    """Render native episode ticks and use spare live slots for positioning panes."""
    import cv2
    import numpy as np
    from xbox_gamepad_physics.teleop.stream.ipc import Latest, SNAPSHOT_CAPACITY, packet
    from dexstation.render.auxiliary_views import AuxiliaryCameras, auxiliary_frame_capacity, atlas_tiles, set_point_light_shadows, tile_size
    from dexstation.backends.sapien_render import SapienBackend
    from dexstation.cameras.image import color_to_rgb8
    from dexstation.inputs.glove_overlay import update_live_overlay
    from dexstation.render.exposure import LiveColor
    from dexstation.render.scene_snapshot import render_pending_snapshot
    from dexstation.render.twin_stills import open_aux_frames

    cfg = json.loads((run/'config.json').read_text())
    source = Latest(run/'snapshot.mmap', SNAPSHOT_CAPACITY)
    demand = Latest(run/'aux-demand.mmap', 4096)
    main_timing = Latest(run/'main-timing.mmap', MAIN_TIMING.size)
    output = Latest(run/'aux-frame.mmap', auxiliary_frame_capacity(cfg))
    recording = RenderRecording(run, cfg, 'auxiliary')
    native = {camera['name']: tuple(camera['resolution']) for camera in recording.cameras}
    twin_frames = open_aux_frames(run, cfg, create=True)
    primary = cfg['view'] if cfg.get('twin_still_identities') else None
    available = cfg['auxiliary_views']
    to_warm = dict.fromkeys([*available, *twin_frames])
    rates = cfg['camera_fps']
    main_period = round(1e9 / cfg['fps'])
    minimum_fps = cfg['aux_min_fps']
    budget = AuxiliaryBudget(rates, minimum_fps)
    turn = FrameTurn(run, minimum_fps > 0)
    borrowed_slot = None
    last_slot = None
    timing = diagnostic_file(run, 'aux_render_timing.jsonl', cfg)
    previews = {}
    names, sizes, tiles = [], None, {}
    atlas = None
    demand_version = None
    backend = cameras = primary_still = live_color = None
    last_job = None
    frame_id = 0
    job_path = run/'scene-snapshot-request.json'

    def prepare():
        nonlocal backend, cameras, live_color
        if backend is None:
            configure_operator_rendering(cfg, auxiliary=True)
            if cfg.get('resources'):
                os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'] = cfg['resources']
            spec = load_render_scene(run, cfg)
            backend = SapienBackend(spec, render=True, work_dir=run/'aux-render-work')
            cameras = AuxiliaryCameras(backend, cfg)
            live_color = LiveColor(backend.scene)

    def prepare_camera(name, size):
        nonlocal primary_still
        if name == primary:
            if primary_still is None:
                primary_still = create_collection_camera(backend, cfg, cameras.renderer)
            backend.scene.update_render()
            return primary_still
        cameras.prepare([name], {name: size}, native={name: size})
        return cameras.cameras[name]

    def wait_for_slot(key, *, cold, overdue):
        nonlocal last_slot, borrowed_slot
        limit = time.monotonic_ns() + main_period
        while (now := time.monotonic_ns()) < limit:
            main = main_timing.read()
            if main is not None and MAIN_TIMING.unpack(main[1])[2] == 0:
                return None
            slot = completed_slot(main, now)
            if slot is not None:
                last_slot = slot
                remaining = time_left(slot, now, main_period)
                fits = remaining >= MARGIN_NS if cold else budget.fits(key, remaining)
                if fits or (overdue and borrowed_slot != slot.start):
                    if turn.acquire(wait=False):
                        if main == main_timing.read():
                            if not fits:
                                borrowed_slot = slot.start
                            return slot.due, remaining - MARGIN_NS, not fits
                        turn.release()
            time.sleep(.00025)
        return None

    def update_tile(name, image):
        x, y, width, height = (tiles[name][key] for key in ('x', 'y', 'width', 'height'))
        atlas[y:y+height, x:x+width] = image

    def publish(state, name, rgb, capture_ns):
        nonlocal frame_id
        previews[name] = capture_ns, rgb
        update_tile(name, rgb)
        height, width = atlas.shape[:2]
        view_frames = {view: captured for view, (captured, _) in previews.items()}
        metadata = dict(frame_id=frame_id, width=width, height=height, views=names, tiles=tiles,
                        view_frames=view_frames, capture_ns=capture_ns,
                        applied_ns=state['applied_ns'], step=state.get('step'), stream='auxiliary')
        output.write(packet(metadata, atlas.tobytes()))
        frame_id += 1

    try:
        while not (run/'stop').exists():
            if job_path.exists():
                job = json.loads(job_path.read_text())
                if job['id'] != last_job:
                    prepare()
                    reduced = not cameras.options['point_light_shadows']
                    if reduced:
                        # Snapshots are full-quality pictures; only live aux views drop point shadows.
                        set_point_light_shadows(backend.scene, True)
                    try:
                        render_pending_snapshot(backend, job, cfg)
                    finally:
                        if reduced:
                            set_point_light_shadows(backend.scene, False)
                    last_job = job['id']
                    continue
            tick = recording.request(prepare=prepare)
            if recording.active and tick is None:
                time.sleep(POLL_S)
                continue

            wanted = demand.read()
            if wanted and wanted[0] != demand_version:
                demand_version = wanted[0]
                requested = json.loads(wanted[1])
                names = requested['views'] if isinstance(requested, dict) else requested
                names = [name for name in names if name in available]
                sizes = requested.get('sizes') if isinstance(requested, dict) else None
                tiles = atlas_tiles(cfg, names=names, sizes=sizes)
                previews = {name: (captured, image) for name, (captured, image) in previews.items()
                            if name in tiles and image.shape[:2] ==
                            (tiles[name]['height'], tiles[name]['width'])}
                width = max((tile['x'] + tile['width'] for tile in tiles.values()), default=0)
                height = max((tile['y'] + tile['height'] for tile in tiles.values()), default=0)
                atlas = np.zeros((height, width, 3), dtype=np.uint8)
                for name, (_, image) in previews.items():
                    update_tile(name, image)

            if tick:
                # Every recorded camera retains its native exposure for every ordered tick.
                start = time.monotonic_ns()
                prepare()
                state = tick['state']
                apply_render_state(backend, state, update_render=False)
                update_live_overlay(backend, state)
                captured_tiles = atlas_tiles(cfg, backend, list(native), native=native)
                recording_atlas = cameras.capture(list(native), native=native)
                end = time.monotonic_ns()
                images = {}
                for name, tile in captured_tiles.items():
                    x, y, w, h = (tile[key] for key in ('x', 'y', 'width', 'height'))
                    images[name] = recording_atlas[y:y+h, x:x+w]
                recording.captured(tick, {name: image.tobytes() for name, image in images.items()},
                                   dict(render_ns=end-start))
                for name in images.keys() & tiles.keys():
                    if not budget.due(name, start):
                        continue
                    budget.captured(name, start)
                    width, height = (tiles[name][key] for key in ('width', 'height'))
                    image = images[name]
                    if image.shape[:2] != (height, width):
                        image = cv2.resize(image, (width, height), interpolation=cv2.INTER_AREA)
                    publish(state, name, image, end)
                continue

            if not names and not twin_frames and not to_warm:
                time.sleep(.002 if recording.cameras else .05)
                continue
            now = time.monotonic_ns()
            main = main_timing.read()
            last_slot = completed_slot(main, now) or last_slot
            allowance = time_left(last_slot, last_slot.ready, main_period) if last_slot else 0
            live = minimum_fps and main is not None and MAIN_TIMING.unpack(main[1])[2] > 0
            overdue = [name for name in names
                       if budget.needs_minimum(name, now) and budget.due(name, now)] if live else []
            candidates = {name: (tile['width'], tile['height']) for name, tile in tiles.items()}
            for name in twin_frames.keys() - candidates.keys():
                candidates[name] = (cfg['width'], cfg['height']) if name == primary else tile_size(cfg, [480, 270])
            if to_warm:
                name = next(iter(to_warm))
                size = candidates.get(name, tile_size(cfg))
            else:
                eligible = overdue or [name for name, size in candidates.items()
                                       if (budget.fits((name, size), allowance) or
                                           ((name, size) not in budget.cost and allowance >= MARGIN_NS)) and
                                       budget.due(name, now, interval=0 if name in tiles else 100_000_000)]
                if not eligible:
                    time.sleep(.001)
                    continue
                name = min(eligible, key=lambda candidate: budget.last_start.get(candidate, 0))
                size = candidates[name]
            data = source.read()
            if not data:
                time.sleep(.002)
                continue
            prepare()
            key = name, size
            state = unpack_snapshot(data[1])
            apply_render_state(backend, state, update_render=False)
            update_live_overlay(backend, state)
            camera = prepare_camera(name, size)
            sample = None
            cold = key not in budget.cost

            def remember(start, submitted, ready):
                nonlocal sample
                elapsed = ready - start
                overrun = bool(due and ready > due)
                sample = start, elapsed, overrun
                if cold:
                    budget.seed(key, ready - submitted, main_period)
                    budget.captured(name, start)
                else:
                    # Once main's next slot opens the wait can include main's
                    # GPU work. Bound that sample by the original aux grant.
                    budget.observed(key, start, min(elapsed, granted) if overrun and not borrowed else elapsed)

            # Stage this camera while main still has the GPU. Wait until a
            # completed main exposure opens a slot, then check its deadline.
            if to_warm:
                if not turn.acquire(wait=False):
                    continue
                due, granted, borrowed = 0, 0, False
            else:
                admission = wait_for_slot(key, cold=cold, overdue=name in overdue)
                if admission is None:
                    continue
                due, granted, borrowed = admission
            try:
                color = live_color.expose(camera, remember)
            finally:
                turn.release()
            to_warm.pop(name, None)
            start, gpu_ns, overrun = sample
            if cold:
                timing.json(dict(view=name, size=size, start_ns=start, capture_ns=time.monotonic_ns(),
                                 gpu_ns=gpu_ns, cost_ns=budget.cost[key], warmup=True))
                continue
            rgb = color_to_rgb8(color)
            end = time.monotonic_ns()
            timing.json(dict(view=name, size=size, start_ns=start, capture_ns=end, gpu_ns=gpu_ns,
                             cost_ns=budget.cost[key], overrun=overrun, borrowed=borrowed))
            if name in twin_frames:
                width, height = key[1]
                twin_frames[name].write(packet(dict(width=width, height=height,
                    capture_wall_ns=time.time_ns()), rgb.tobytes()))
            if name in tiles:
                publish(state, name, rgb, end)
    finally:
        source.close()
        demand.close()
        main_timing.close()
        turn.close()
        output.close()
        recording.close()
        timing.close()
        for frame in twin_frames.values():
            frame.close()
        if backend is not None:
            backend.close()


def create_collection_camera(backend, cfg, renderer):
    from xbox_gamepad_physics.examples.scene import look_at
    from dexstation.render.auxiliary_views import FOVY, NEAR, scaled_camera_definition, table_vectors
    from dexstation.render.review import create_spec_camera
    name, width, height = (cfg[key] for key in ('view', 'width', 'height'))
    definition = next((camera for camera in backend.spec.cameras if camera.name == name), None)
    if definition is not None:
        return create_spec_camera(backend, scaled_camera_definition(definition, width, height), renderer=renderer)
    camera = renderer.add(name, width, height, FOVY, NEAR, 20.)
    camera.entity.set_pose(look_at(*table_vectors(cfg)))
    return camera


def render(run):
    import numpy as np
    import cv2
    from PIL import Image
    import sapien
    from xbox_gamepad_physics.examples.scene import look_at
    from xbox_gamepad_physics.teleop.stream.ipc import Latest, SNAPSHOT_CAPACITY, packet
    from dexstation.backends.sapien_render import SapienBackend
    from dexstation.model.spec import load_spec, pose_to_matrix
    from dexstation.render.exposure import LiveColor
    from dexstation.render.review import create_spec_camera
    cfg = json.loads((run/'config.json').read_text())
    spec = load_render_scene(run, cfg)
    source = Latest(run/'snapshot.mmap', SNAPSHOT_CAPACITY)
    from dexstation.render.auxiliary_views import frame_capacity
    output = Latest(run/'frame.mmap', frame_capacity(cfg['width'],cfg['height']))
    main_timing = Latest(run/'main-timing.mmap', MAIN_TIMING.size) if cfg.get('collection') else None
    shared_turn = bool(main_timing and cfg['aux_min_fps'])
    turn = FrameTurn(run, shared_turn)
    # SAPIEN's render configuration is process-global. Set it before scene creation.
    kind = configure_operator_rendering(cfg)
    if cfg.get('resources'):
        os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'] = cfg['resources']
    backend = SapienBackend(spec, render=True, work_dir=run/'render_work')
    live_color = LiveColor(backend.scene) if main_timing else None
    renderer = CameraRenderer(backend, cfg, kind=kind)
    spec = backend.spec
    camera = None
    if spec.gamepad is not None and (not cfg.get('collection') or cfg.get('review_camera')):
        c = cfg['camera']
        camera = renderer.add('operator_only', cfg['width'],cfg['height'],
                                         math.radians(c['fovy_degrees']), .001, 20.)
        transform = pose_to_matrix(spec.gamepad.root_pose)
        def world(point):return (transform @ np.r_[point,1])[:3]
        camera.entity.set_pose(look_at(world(c['position_gamepad']),world(c['target_gamepad']),
                                      transform[:3,:3] @ np.array(c['up_gamepad'])))
    pip = dict(cfg.get('pip', {}))
    if spec.gamepad is None:
        pip['enabled'] = False
    ego = None
    if cfg.get('collection'):
        ego = create_collection_camera(backend, cfg, renderer)
    elif pip.get('enabled') or camera is None:
        name = pip.get('camera', 'camera_3')
        definition = next((camera for camera in spec.cameras if camera.name == name), None)
        if definition is None:
            raise ValueError(f'Unknown calibrated camera: {name}')
        ego = create_spec_camera(backend, definition, renderer=renderer)
    over = cfg.get('overview', {})
    overview = None
    if over.get('enabled') and not cfg.get('collection'):
        # World-fixed debug camera above the table centre, looking straight down;
        # never a calibrated dataset camera.
        overview = renderer.add('overview_only', over.get('render_width', 640),
                                            over.get('render_height', 360),
                                            math.radians(over['fovy_degrees']), .01, 20.)
        overview.entity.set_pose(look_at(over['position'], over['target'], over['up']))
    frame_id = 0
    deadline = time.monotonic()
    captures = set()
    recording = RenderRecording(run, cfg, 'render')
    main_period_ns = round(1e9 / cfg['fps'])
    tick_period_ns, last_tick_ns = main_period_ns, None
    native_camera = ego
    if recording.cameras:
        width, height = recording.cameras[0]['resolution']
        if (width, height) != (cfg['width'], cfg['height']):
            native_camera = create_collection_camera(backend, dict(cfg, width=width, height=height), renderer)
    try:
        with diagnostic_file(run, 'render_timing.jsonl', cfg) as timing:
            while not (run/'stop').exists():
                tick = recording.request()
                if recording.active and tick is None:
                    # Keep the last tick's slot: auxiliary views may use it until its due time.
                    time.sleep(POLL_S)
                    continue
                if tick:
                    start = time.monotonic_ns()
                    state = tick['state']
                else:
                    data = source.read()
                    if not data:
                        time.sleep(.002 if recording.cameras else .005)
                        continue
                    delay = deadline-time.monotonic()
                    if delay > 0:
                        time.sleep(delay)
                    start = time.monotonic_ns()
                    # Read again after sleeping: render the newest completed state.
                    data = source.read() or data
                    state = unpack_snapshot(data[1])
                if shared_turn:
                    turn.acquire()
                    start = time.monotonic_ns()
                deadline = start/1e9 if tick else max(deadline+1/cfg['fps'], start/1e9)
                next_due = 0 if tick or recording.active else round(deadline * 1e9)
                slot_due = next_due
                if tick:
                    # Ticks keep their native exposure path. Auxiliary views get the GPU
                    # between ticks, until the next tick is expected.
                    if last_tick_ns is not None and start - last_tick_ns < 1_000_000_000:
                        tick_period_ns = round(.75 * tick_period_ns + .25 * (start - last_tick_ns))
                    last_tick_ns = start
                    slot_due = start + max(main_period_ns, tick_period_ns)
                if main_timing:
                    main_timing.write(MAIN_TIMING.pack(start, 0, slot_due, 0))
                apply_render_state(backend, state, collection=cfg.get('collection'), update_render=False)
                from dexstation.inputs.glove_overlay import update_live_overlay
                if cfg.get('collection'):
                    update_live_overlay(backend, state)
                backend.scene.update_render()
                updated_ns = time.monotonic_ns()
                selected = cfg.get('view','operator')
                if not cfg.get('collection') or cfg.get('review_camera'):
                    if (run/'view.json').is_file():selected=json.loads((run/'view.json').read_text())['view']
                active_camera = native_camera if tick else ego if (selected != 'operator' or camera is None) else camera
                from dexstation.cameras.image import color_to_rgb8, render_target_rgb8
                main_gpu_ns = 0
                taken_ns = updated_ns

                def gpu_ready(exposure_start, submitted, ready):
                    nonlocal taken_ns, main_gpu_ns
                    taken_ns = submitted
                    main_gpu_ns = ready - exposure_start
                    main_timing.write(MAIN_TIMING.pack(start, ready, next_due, main_gpu_ns))

                if live_color is not None and next_due:
                    color = live_color.expose(active_camera, gpu_ready)
                else:
                    active_camera.take_picture()
                    taken_ns = time.monotonic_ns()
                    color = active_camera.get_picture('Color')
                downloaded_ns = time.monotonic_ns()
                if tick and main_timing:
                    # Readback has returned, so main's GPU work for this tick is done.
                    main_timing.write(MAIN_TIMING.pack(start, downloaded_ns, slot_due, 0))
                turn.release()
                rgb = render_target_rgb8(color) if tick or live_color is not None else color_to_rgb8(color)
                main_ns = time.monotonic_ns()
                pixels = None
                if tick:
                    pixels = rgb.tobytes()
                    recording.captured(tick, {cfg['view']: pixels},
                        dict(update_ns=updated_ns-start, exposure_submit_ns=taken_ns-updated_ns,
                             readback_ns=downloaded_ns-taken_ns, rgb_ns=main_ns-downloaded_ns))
                    if rgb.shape[:2] != (cfg['height'], cfg['width']):
                        rgb = cv2.resize(rgb, (cfg['width'], cfg['height']), interpolation=cv2.INTER_AREA)
                        pixels = None
                if ego is not None and pip.get("enabled"):
                    ego.take_picture()
                    small = cv2.cvtColor(cv2.convertScaleAbs(ego.get_picture('Color'),alpha=255),cv2.COLOR_RGBA2RGB)
                    width = pip.get('width',320)
                    height = round(width*small.shape[0]/small.shape[1])
                    rgb[8:8+height,-width-8:-8] = cv2.resize(small,(width,height))
                    status = 'coarse' if definition.status == '\u7c97\u914d\u51c6' else definition.status
                    cv2.putText(rgb,f'ego ({status})',(cfg['width']-width,28),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1)
                if overview is not None:
                    overview.take_picture()
                    small = color_to_rgb8(overview.get_picture('Color'))
                    width = over.get('width', 480)
                    height = round(width*small.shape[0]/small.shape[1])
                    rgb[8:8+height,8:8+width] = cv2.resize(small,(width,height))
                    cv2.putText(rgb,'overview',(16,28),cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255),1)
                end = time.monotonic_ns()
                meta = dict(view=selected, frame_id=frame_id,width=cfg['width'],height=cfg['height'],capture_ns=end,
                            render_ns=end-start,update_ns=updated_ns-start,
                            main_camera_ns=main_ns-updated_ns,pip_ns=end-main_ns,
                            camera_render_ns=taken_ns-updated_ns,camera_download_ns=downloaded_ns-taken_ns,
                            color_convert_ns=main_ns-downloaded_ns)
                if main_gpu_ns:
                    meta['gpu_ns'] = main_gpu_ns
                # Only the live stream needs overlay data; never journal simulation state.
                meta.update({k:state[k] for k in ('step','episode_step','applied_ns','command_id','command_applied_ns') if k in state})
                if tick and tick['kind'] == 'warm':
                    meta['warmup'] = True
                live = dict(meta, **{k:state[k] for k in ('overlay','signals','gamepad_signal','sim_time_s','arm_clamps','candidate_side') if k in state})
                live['main_view_renderer'] = cfg['main_view_renderer']
                if cfg.get('twin_still_identities') and selected not in cfg['twin_aux_frames']:
                    live['capture_wall_ns'] = time.time_ns()
                output.write(packet(live, pixels if pixels is not None else rgb.tobytes()))
                timing.json(meta)
                # Three evidence frames, after a new command has physically settled.
                slot = state['command_id']
                if timing.enabled and slot in (1,2,3) and slot not in captures and state['command_applied_ns'] and end-state['command_applied_ns']>700_000_000:
                    Image.fromarray(rgb).save(run/f'operator_command_{slot}.jpg',quality=92)
                    captures.add(slot)
                frame_id += 1
    finally:
        recording.close()
        source.close()
        output.close()
        if main_timing:
            main_timing.close()
        turn.close()
        backend.close()


async def gateway(run, port):
    from aiohttp import web
    from dexstation.render.operator_stream import OperatorStream, AuxiliaryStreams
    cfg = json.loads((run/'config.json').read_text())
    main_stream = OperatorStream(run, cfg)
    auxiliary = AuxiliaryStreams(run, cfg, main_ready=lambda: main_stream.encoded_count > 0) if cfg.get('collection') else None
    streams = [main_stream] + ([auxiliary] if auxiliary else [])
    browser = diagnostic_file(run, 'browser_timing.jsonl', cfg)

    def frame_state():
        result = main_stream.state()
        if auxiliary:
            result['auxiliary_stream'] = auxiliary.state()['stream']
        return result

    async def health(request):
        return web.json_response(dict(ready=main_stream.encoded_count>0,
            encoded=main_stream.encoded_count, clients=len(main_stream.peers),
            encoder_alive=bool(main_stream.encoder and main_stream.encoder.returncode is None),
            auxiliary=auxiliary.state()['stream'] if auxiliary else None))

    async def clock(request):
        return web.json_response({'server_ns':time.monotonic_ns()})

    async def telemetry(request):
        data = await request.json()
        browser.json(dict(server_received_ns=time.monotonic_ns(), browser=dict(frames=[
            {k:v for k,v in frame.items() if k in ('encoded_ns','command_id','server_clock_estimate_ns',
                'clock_rtt_ms','presented_ms','received_ms') and (v is None or isinstance(v,(int,float)))}
            for frame in data.get('frames',[])[:120]])))
        return web.Response(status=204)

    if cfg.get('collection'):
        from types import SimpleNamespace
        from dexstation.server.app import make_app, SessionManager, configured_services
        from xbox_gamepad_physics.teleop.stream.ipc import Latest, SNAPSHOT_CAPACITY
        physical = Latest(run/'snapshot.mmap', SNAPSHOT_CAPACITY)
        class Controls:
            def put_nowait(self,event):
                with (run/'controls.jsonl').open('a') as f:
                    f.write(json.dumps(event)+'\n')
        class AttachedManager(SessionManager):
            def __init__(self):
                # Same station services as the owning SessionManager (make_app reads them).
                self.services=configured_services()
                self.input_chain_factory=self.services.input_chain_factory
                self.default_values=dict(self.services.defaults)
                self.root=run; self.output=run.parent; self.controls=Controls()
                self.worker=SimpleNamespace(is_alive=lambda:not (run/'stop').exists())
                self.port=None; self.active_options={}; self.latest={}; self.pending_start=False; self.export_process=None
                self.view_run=run
                self.scene=None
            def refresh(self):
                data=physical.read()
                self.latest=dict(unpack_snapshot(data[1]) if data else {},session_state='running')
                try:
                    self.latest['topics'] = json.loads((run/'topics.json').read_text())
                except FileNotFoundError:
                    self.latest['topics'] = []
                self.latest.pop('snapshot_inputs',None)  # Snapshot worker reads the mmap directly.
                return self.latest
            async def start(self,values):
                raise ValueError('CLI owns this session. End it in the CLI terminal.')
            async def stop(self,client='web'):
                raise ValueError('Stop the simulation session in the CLI terminal.')
        app = make_app(AttachedManager(), video_handler=main_stream.video,
            auxiliary_video_handler=auxiliary.video, frame_provider=frame_state, managed=False)
        async def state(request):
            return web.json_response(frame_state())
        app.router.add_get('/state',state)
    else:
        app=web.Application()
        app.router.add_get('/video',main_stream.video)
        root=Path(__file__).with_name('web')
        app.router.add_get('/',lambda request:web.FileResponse(root/'index.html'))
        app.router.add_static('/web/',root)
    app.router.add_get('/health',health)
    app.router.add_get('/clock',clock)
    app.router.add_post('/telemetry',telemetry)
    runner = web.AppRunner(app, access_log=None)
    try:
        await runner.setup()
        await web.TCPSite(runner,cfg.get('host',site_value('operator.bind_host','127.0.0.1')),port).start()
        (run/'ready').touch()
        for stream in streams:
            stream.start()
        while not (run/'stop').exists():
            for stream in streams:
                for task in stream.tasks:
                    if task.done():
                        task.result()
            await asyncio.sleep(.1)
    finally:
        for stream in streams:
            await stream.close()
        await runner.cleanup()
        if cfg.get('collection'):
            physical.close()
        browser.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('role',choices=('render','auxiliary','gateway'))
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--port',type=int,default=8780)
    args = parser.parse_args()
    signal.signal(signal.SIGTERM,lambda *_:(args.run/'stop').touch())
    try:
        if args.role=='render':render(args.run)
        elif args.role=='auxiliary':render_auxiliary(args.run)
        else:asyncio.run(gateway(args.run,args.port))
    except Exception as error:
        (args.run/f'{args.role}-error.txt').write_text(f'{type(error).__name__}: {error}\n')
        raise


if __name__=='__main__':main()
