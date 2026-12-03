"""Read the active session's in-process topics from the platform API."""
from aiohttp import web

from dexstation.server import app as server
from dexstation.server.handlers.state import APP_STATE


async def inventory(request):
    state = request.app[APP_STATE].manager.refresh()
    topics = state.get('topics', []) if state.get('session_state') == 'running' else []
    return web.json_response({'topics': topics})


async def latest(request):
    manager = request.app[APP_STATE].manager
    name = request.match_info['name']
    reply = await manager.latest_topic(name)
    if 'error' in reply:
        raise server.ApiError(422, 'topic_value_unavailable', reply['error'])
    if reply['sample'] is None:
        raise server.ApiError(404, 'topic_missing', f'No sample for topic {name!r}.')
    return web.json_response(reply['sample'])
