"""HTTP endpoints for offline certification and explicit playback."""
import asyncio
import json
from uuid import uuid4

from aiohttp import web

from dexstation.control.rollout_preflight import ARMS, RolloutError
from dexstation.runtime.rollouts import CAMERAS, resolve_rollout_inputs, validate_submission
from dexstation.server import app as server
from dexstation.server.handlers.state import APP_STATE


def _unique_object(pairs):
    value = {}
    for key, child in pairs:
        if key in value:
            raise ValueError(f'Duplicate JSON key {key!r}.')
        value[key] = child
    return value


def _in_mode(state, expected):
    if state.modes.active.id != expected:
        raise server.ApiError(409, 'rollout_mode_mismatch', f'Switch to {expected} mode first.')


def _idle(state):
    worker = state.manager.worker
    if worker and worker.is_alive():
        raise server.ApiError(409, 'session_active', 'Stop the current session before starting this rollout.')


def _response(state, value, status=200):
    return web.json_response(dict(value, state=state.snapshot(), safety=state.safety), status=status)


async def _compile(store, job, values, services, code):
    loop = asyncio.get_running_loop()
    job['status'] = 'running'

    def update(ticks):
        loop.call_soon_threadsafe(job.update, {'checked_ticks': ticks})

    try:
        certificate, warnings, facing = await asyncio.to_thread(store.compile, values, services, code, update)
    except RolloutError as exc:
        job.update(status='failed', error=dict(error_code=exc.code, message=str(exc), **exc.details))
    except Exception as exc:
        job.update(status='failed', error=dict(error_code='rollout_preflight_failed', message=str(exc)))
    else:
        job.update(status='certified', checked_ticks=certificate['ticks'],
                   certificate=certificate, warnings=warnings, facing=facing)


async def preflight(request):
    state = request.app[APP_STATE]
    try:
        values = validate_submission(json.loads(await request.read(), object_pairs_hook=_unique_object))
    except (ValueError, KeyError, TypeError, OverflowError) as exc:
        raise server.ApiError(400, 'invalid_rollout', str(exc)) from exc
    store = state.rollouts
    if store.tasks:
        raise server.ApiError(409, 'rollout_preflight_busy', 'A rollout preflight is already running.')
    identifier = uuid4().hex
    job = dict(preflight_id=identifier, status='queued', checked_ticks=0, total_ticks=values[0]['duration_ms'])
    store.jobs[identifier] = job
    task = asyncio.create_task(_compile(store, job, values, state.services, state.startup_code))
    store.tasks.add(task)
    task.add_done_callback(store.tasks.discard)
    return _response(state, job, status=202)


async def preflight_status(request):
    state = request.app[APP_STATE]
    job = state.rollouts.jobs.get(request.match_info['id'])
    if job is None:
        raise server.ApiError(404, 'preflight_unknown', 'This service instance cannot find that preflight.')
    return _response(state, job)


async def _start(request, mode):
    state = request.app[APP_STATE]
    values = request['values']
    hardware = mode == 'real_robot'
    if set(values) - ({'certificate_id', 'recording'} if hardware else {'certificate_id'}):
        raise server.ApiError(400, 'invalid_rollout', 'Unexpected certified start field.')
    cameras = ()
    if hardware and 'recording' in values:
        recording = values['recording']
        if not isinstance(recording, dict) or set(recording) != {'cameras'}:
            raise server.ApiError(400, 'invalid_rollout', 'Expected a recording.cameras list.')
        selected = recording['cameras']
        if (not isinstance(selected, list) or any(name not in CAMERAS for name in selected)
                or len(selected) != len(set(selected))):
            raise server.ApiError(400, 'invalid_rollout', 'Select each rollout camera at most once.')
        cameras = tuple(selected)
    _in_mode(state, mode)
    _idle(state)
    try:
        rollout = await asyncio.to_thread(state.rollouts.open, values.get('certificate_id'), state.services, state.startup_code)
    except RolloutError as exc:
        raise server.ApiError(404 if exc.code == 'certificate_unknown' else 409, exc.code, str(exc)) from exc
    rollout.cameras = cameras

    async with state.modes.lock:
        return await _start_certified(request, mode, rollout)


async def _start_certified(request, mode, rollout):
    state = request.app[APP_STATE]
    hardware = mode == 'real_robot'
    _in_mode(state, mode)
    _idle(state)
    if not state.remote_enabled and not request['is_web']:
        raise server.ApiError(403, 'remote_control_disabled', 'Ask the station operator to enable remote control.')
    state.manager.service_port = request.url.port
    options = dict(backend='real' if hardware else 'sapien', source='replay',
        workbench=rollout.scene.identity['workbench']['name'],
        task=rollout.scene.task['id'], seed=rollout.scene.frozen['seed'], clock='realtime', scene_variant='full',
        replay=None, loop_replay=False, duration=None if hardware else rollout.certificate['ticks'] / 1000)
    try:
        if hardware:
            await state.modes.active.start_rollout(options, rollout, request['client'])
        else:
            await state.manager.start(options, rollout=rollout)
    except RolloutError as exc:
        raise server.ApiError(403 if exc.code == 'real_stage_inactive' else 409, exc.code, str(exc)) from exc
    state.event('rollouts/execute' if hardware else 'rollouts/preview', request['client'],
                dict(certificate_id=rollout.id))
    return _response(state, dict(session_id=state.manager.output.name, certificate_id=rollout.id,
                                status='arming' if hardware else 'starting'), status=202)


async def arm_init(request):
    from dexstation.control.arm_init import arm_init_plan

    state = request.app[APP_STATE]
    if request['values']:
        raise server.ApiError(400, 'invalid_request', 'Arm init takes an empty object.')
    mode = state.modes.active.id
    async with state.recording_lock, state.modes.lock:
        _in_mode(state, mode)
        status = state.modes.status()
        if not status['capabilities'].get('arms.init'):
            raise server.ApiError(409, 'arm_init_unavailable', 'Arm init is unavailable in this mode.')
        if status.get('arm_init') and status.get('session_state') in ('starting', 'running', 'stopping'):
            return _response(state, dict(session_id=state.manager.output.name), status=202)
        worker = state.manager.worker
        running = worker is not None and worker.is_alive()
        if running:
            await state.modes.active.actions['session.stop']({}, request['client'])

        try:
            inputs = await asyncio.to_thread(resolve_rollout_inputs, state.services, state.startup_code, 'empty', None)
            if mode == 'real_robot':
                measured = await state.modes.active.acquire_arm_joints(inputs.scene)
                start = {part: measured['arms'][part]['q_rad'] for part in ARMS}
            else:
                latest = state.manager.refresh().get('arm_q') if running else None
                start = dict(zip(ARMS, latest, strict=True)) if latest is not None else {
                    part: getattr(inputs.scene.spec, part).home_q for part in ARMS}

            def certify():
                plan = arm_init_plan(inputs.scene, start)
                values = validate_submission(dict(rollout=plan,
                    start_pose_rad={part: list(start[part]) for part in ARMS}))
                certificate, _, _ = state.rollouts.certify(*values[:3], inputs)
                return state.rollouts.open(certificate['certificate_id'], state.services, state.startup_code)

            rollout = await asyncio.to_thread(certify)
        except RolloutError as exc:
            raise server.ApiError(409, exc.code, str(exc)) from exc
        return await _start_certified(request, mode, rollout)


async def preview(request):
    return await _start(request, 'simulation')


async def execute(request):
    return await _start(request, 'real_robot')


async def arm_joints(request):
    state = request.app[APP_STATE]
    _in_mode(state, 'real_robot')
    return _response(state, state.modes.active.arm_joints())


async def acquire_arm_joints(request):
    state = request.app[APP_STATE]
    if request['values']:
        raise server.ApiError(400, 'invalid_request', 'Idle arm acquisition takes an empty object.')
    async with state.modes.lock:
        _in_mode(state, 'real_robot')
        _idle(state)
        try:
            value = await state.modes.active.acquire_arm_joints()
        except (ValueError, RuntimeError) as exc:
            raise server.ApiError(409, 'start_pose_unavailable', str(exc)) from exc
        return _response(state, value)
