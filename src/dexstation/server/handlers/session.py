"""Session routes and supporting operations."""
from aiohttp import web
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
    stop = getattr(state.manager, 'real_stop', None)
    if state.modes.active.id != 'real_robot' or not state.managed or stop is None:
        return web.json_response(dict(level=level, writer='pid_unknown', hands='no_real_session',
                                      server_received_ns=received_ns, signal_sent_ns=None))
    click_ms = request['values'].get('clicked_wall_ms')
    if type(click_ms) not in (int, float) or not -1e16 < click_ms < 1e16:
        click_ms = None
    result, changed = stop.request(level, click_ms, received_ns)
    if changed:
        # Dispatch happened above. Journal I/O runs independently of this reply.
        server.asyncio.get_running_loop().run_in_executor(None, stop.record, level, result)
    return web.json_response(dict(result, level=level))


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
