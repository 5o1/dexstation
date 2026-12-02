"""Tasks routes and supporting operations."""
from aiohttp import web
from dexstation.server import app as server
from dexstation.server.handlers.state import APP_STATE
from dexstation.contracts.profiles import camera_catalog, primary_camera_name
from dexstation.runtime.plugins import ordered_panes, task_panes


def camera_panes(task, cameras, weights):
    by_name = {camera['name']: camera for camera in cameras}
    panes = [pane for pane in task_panes(task)
             if not pane.get('camera') or pane['camera'] in by_name]
    represented = {pane.get('camera') for pane in panes}
    for pane in panes:
        camera = by_name.get(pane.get('camera'))
        if camera:
            pane.update(owner=camera['owner'], owner_id=camera['owner_id'], record=camera['record'], fps=camera['fps'])
    primary = primary_camera_name(camera['name'] for camera in cameras if camera['sim'])
    for name, camera in by_name.items():
        if name == primary or name in represented or not (camera['sim'] or camera.get('auxiliary')):
            continue
        title = camera.get('auxiliary', {}).get('title', name)
        panes.append(dict(id=name, title=title, camera=name, modes=['simulation'],
                          owner=camera['owner'], owner_id=camera['owner_id'], record=camera['record'], fps=camera['fps']))
    return ordered_panes(panes, weights)


async def task_cells(request):
    app_state = request.app[APP_STATE]
    from dexstation.profiles.compose import load_task
    task=load_task(request.match_info['task_id'])
    cells=server.json.loads(server.json.dumps(task['cells']))
    scene = app_state.current_scene(app_state.modes.status())
    workbench = scene.workbench
    owners = scene.frozen.get("workbench_camera_owners")
    selection = request.query.get('workbench')
    if selection and selection != workbench['manifest']['name']:
        from dexstation.profiles.compose import load_workbench
        from dexstation.profiles.workbenches import workbench_catalog
        if selection not in {entry['id'] for entry in workbench_catalog()}:
            raise ValueError(f'Unknown workbench: {selection}')
        workbench = load_workbench(selection)
        owners = workbench.camera_owners
    panes = camera_panes(task, camera_catalog(workbench, task, owners), app_state.pane_weights)
    for cell in [*cells,*panes]:
        for key in ('module','css'):
            if key in cell:
                if not cell[key].startswith('/'):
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
    values=request['values']
    if not isinstance(values.get('action'),str) or not isinstance(values.get('params',{}),dict):
        raise server.ApiError(400,'invalid_request','Task action needs an action string and params object.')
    reply=await app_state.modes.action(values['action'], values.get('params',{}), request['client'])
    app_state.event('task/action',request['client'],values)
    if reply.get('error_code')=='recording_active':
        return web.json_response(reply,status=409)
    return web.json_response(reply)
