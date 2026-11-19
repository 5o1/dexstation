"""Mode actions use the same authentication, errors and audit as other writes."""
from aiohttp import web
from dexstation.server.handlers.state import APP_STATE


async def switch(request):
    state = request.app[APP_STATE]
    async with state.recording_lock:
        await state.modes.switch(request['values'].get('mode'))
    state.event('mode/switch', request['client'], request['values'])
    return state.response()


async def action(request):
    state = request.app[APP_STATE]
    values = request['values']
    result = await state.modes.action(values.get('action'), values.get('params', {}), request['client'])
    state.event('action', request['client'], values)
    return web.json_response(result or {})
