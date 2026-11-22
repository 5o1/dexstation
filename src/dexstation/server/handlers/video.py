"""Video routes and supporting operations."""
from aiohttp import web, ClientError, WSMsgType
from dexstation.server import app as server
from dexstation.server.handlers.state import APP_STATE

async def video(request):
    app_state = request.app[APP_STATE]
    if not app_state.manager.worker or not app_state.manager.worker.is_alive():raise web.HTTPServiceUnavailable(text='no active simulation')
    try:
        upstream=await app_state.client.ws_connect(f'http://127.0.0.1:{app_state.manager.port}{request.rel_url}')
    except (ClientError,OSError,server.asyncio.TimeoutError):return web.Response(status=503,text='stream unavailable')
    result=web.WebSocketResponse()
    await result.prepare(request)
    async def forward():
        async for message in upstream:
            if message.type==WSMsgType.BINARY:await result.send_bytes(message.data)
            elif message.type==WSMsgType.TEXT:await result.send_str(message.data)
    async def closed():
        async for message in result:
            if request.path=='/aux-video' and message.type==WSMsgType.TEXT:
                await upstream.send_str(message.data)
    tasks=[server.asyncio.create_task(forward()),server.asyncio.create_task(closed())]
    try:await server.asyncio.wait(tasks,return_when=server.asyncio.FIRST_COMPLETED)
    finally:
        for task in tasks:task.cancel()
        await server.asyncio.gather(*tasks,return_exceptions=True)
        await upstream.close();await result.close()
    return result
