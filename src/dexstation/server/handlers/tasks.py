"""Tasks routes and supporting operations."""
from aiohttp import web
from dexstation.server import app as server
from dexstation.server.handlers.state import APP_STATE
from dexstation.runtime.plugins import task_panes

async def task_cells(request):
    app_state = request.app[APP_STATE]
    from dexstation.profiles.compose import load_task
    task=load_task(request.match_info['task_id'])
    cells=server.json.loads(server.json.dumps(task['cells']))
    panes=task_panes(task,app_state.pane_weights)
    for cell in [*cells,*panes]:
        for key in ('module','css'):
            if key in cell:
                cell[key]='/tasks/'+task['id']+'/'+cell[key]
    return web.json_response(dict(cells=cells,panes=panes,actions=task['actions']))

async def task_web(request):
    app_state = request.app[APP_STATE]
    from dexstation.profiles.compose import load_task
    try:task=load_task(request.match_info['task_id'])
    except ValueError:raise web.HTTPNotFound()
    base=server.task_web_directory(task['id']).resolve()
    path=(base/request.match_info['file']).resolve()
    if not path.is_relative_to(base) or not path.is_file():raise web.HTTPNotFound()
    return web.FileResponse(path)

async def task_action(request):
    app_state = request.app[APP_STATE]
    app_state.running()
    values=request['values']
    if not isinstance(values.get('action'),str) or not isinstance(values.get('params',{}),dict):
        raise server.ApiError(400,'invalid_request','Task action needs an action string and params object.')
    reply=await app_state.manager.command(dict(action='task-action',name=values['action'],params=values.get('params',{}),client=request['client']))
    app_state.event('task/action',request['client'],values)
    if reply.get('error_code')=='recording_active':
        return web.json_response(reply,status=409)
    return web.json_response(reply)
