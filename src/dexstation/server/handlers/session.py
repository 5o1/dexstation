"""Session routes and supporting operations."""
from aiohttp import web

from dexstation.inputs.registry import source_capabilities
from dexstation.server import app as server
from dexstation.server.handlers.state import APP_STATE

async def start(request):
    app_state = request.app[APP_STATE]
    if app_state.modes.active.id == 'simulation' and app_state.manager.worker and app_state.manager.worker.is_alive():
        raise server.ApiError(409,'session_active','Simulation session already active. Stop it first.')
    v=dict(request['values'])
    if 'duration_s' in v:v['duration']=v.pop('duration_s')
    app_state.manager.service_port=request.url.port
    await app_state.modes.action('session.start', v, request['client'])
    app_state.event('session/start',request['client'],v)
    return app_state.response()


async def init_parts(request, kind):
    state = request.app[APP_STATE]
    values = request['values']
    side = values.get('side')
    options = values.get('session', {})
    if (set(values) - {'side', 'session'} or ('side' in values and side not in ('left', 'right'))
            or not isinstance(options, dict)):
        raise server.ApiError(400, 'invalid_request', 'Expected an optional side and session settings.')
    parts = [f'{name}_{kind}' for name in ((side,) if side else ('left', 'right'))]
    async with state.modes.lock:
        mode = state.modes.active
        status = state.modes.status()
        operation = 'arms' if kind == 'arm' else 'hands'
        if not status['capabilities'].get(f'{operation}.init'):
            raise server.ApiError(409, f'{kind}_init_unavailable', 'Init is unavailable in this mode.')
        manager = state.manager
        if not (manager.worker and manager.worker.is_alive()):
            source = options.get('source', manager.default_values.get('source', server.defaults()['source']))
            # A plain idle-start session has no replay or task program to exhaust.
            options = dict(options, duration=None, duration_s=None, episode=None, replay=None,
                           loop_replay=False)
            if source_capabilities(source).clock != 'wall':
                options.update(source='udp', clock='realtime', task_options={})
            manager.service_port = request.url.port
            await mode.actions['session.start'](options, request['client'])
        manager.control(dict(action='init', parts=parts))
        state.event(f'{operation}/init', request['client'], dict(parts=parts))
        return web.json_response(dict(session_id=manager.output.name, state=state.snapshot(),
                                      safety=state.safety), status=202)


async def arm_init(request):
    return await init_parts(request, 'arm')


async def hand_init(request):
    return await init_parts(request, 'hand')


async def stop(request):
    app_state = request.app[APP_STATE]
    async with app_state.recording_lock:
        await app_state.glove_recorder.cancel()
        await app_state.modes.action('session.stop', {}, request['client'])
    app_state.event('session/stop',request['client'],{})
    return app_state.response()

async def real_stop(request, level):
    received_ns = request['stop_received_ns']
    state = request.app[APP_STATE]
    if state.modes.active.id != 'real_robot' or state.stop_control is None or not state.manager.output:
        return web.json_response(dict(level=level, writer='no_real_session', hands='no_real_session',
                                      server_received_ns=received_ns, signal_sent_ns=None))
    click_ms = request['values'].get('clicked_wall_ms')
    if type(click_ms) not in (int, float) or not -1e16 < click_ms < 1e16:
        click_ms = None
    result = await state.stop_control.request(level, clicked_wall_ms=click_ms,
        server_received_ns=received_ns, session_id=str(state.manager.output.absolute()))
    return web.json_response(result)


async def halt(request):
    return await real_stop(request, 'halt')


async def estop(request):
    return await real_stop(request, 'estop')


async def can_bring_up(request):
    app_state = request.app[APP_STATE]
    values = request['values']
    if values.get('role') != 'linkerta':
        raise server.ApiError(400, 'invalid_role', 'Only the LinkerTA CAN role is supported.')
    if not hasattr(app_state.can_system, 'bring_up') or not app_state.services.can_bring_up:
        raise server.ApiError(409, 'bring_up_unavailable', 'CAN bring-up not available')
    result = await server.asyncio.to_thread(app_state.can_system.bring_up, 'linkerta', values.get('password'))
    return web.json_response(result, status=200 if result['ok'] else 409)
