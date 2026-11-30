"""Capture routes and supporting operations."""
from aiohttp import web
from dexstation.server import app as server
from dexstation.server.handlers.state import APP_STATE

async def glove_recording_start(request):
    app_state = request.app[APP_STATE]
    async with app_state.recording_lock:
        if app_state.glove_recorder.active:
            raise server.GloveRecordingConflict('A glove recording is already running')
        state = app_state.running()
        source = app_state.manager.active_options.get('source', state.get('source'))
        if not server.source_capabilities(source).glove_recording:
            raise server.ApiError(409, 'glove_recording_requires_ros2', 'Glove recording needs the ROS2 source')
        values = request['values']
        hand = values.get('hand')
        if hand not in ('left', 'right'):
            raise ValueError('hand must be left or right')
        if state.get('glove_health', {}).get(hand, {}).get('state') != 'ready':
            raise server.ApiError(409, 'glove_unhealthy', ('Left' if hand == 'left' else 'Right')+' glove has no data or stale data')
        if not app_state.manager.output:
            raise server.ApiError(409, 'session_not_running', 'Simulation session directory is not ready')
        def alive():
            return bool(app_state.manager.worker and app_state.manager.worker.is_alive() and
                        app_state.manager.refresh().get('session_state') == 'running')
        result = app_state.glove_recorder.start(hand, values.get('label', 'subject01'), app_state.manager.output, alive)
        app_state.event('glove-recording', request['client'], values)
        return app_state.response(dict(glove_recording=result))

async def glove_recording_cancel(request):
    app_state = request.app[APP_STATE]
    async with app_state.recording_lock:
        result = await app_state.glove_recorder.cancel()
        app_state.event('glove-recording/cancel', request['client'], {})
        return app_state.response(dict(glove_recording=result))

async def scene_snapshot_start(request):
    app_state = request.app[APP_STATE]
    app_state.running()
    run = getattr(app_state.manager,'view_run',None) or (app_state.manager.output/'view' if app_state.manager.output else None)
    if run is None or not (run/'snapshot.mmap').is_file():
        raise server.ApiError(409,'session_not_running','Wait until the simulation view is ready before taking a snapshot.')
    values=request['values']
    result=app_state.snapshots.start(run,delay_s=values.get('delay_s'),label=values.get('label',''))
    app_state.event('snapshot',request['client'],dict(delay_s=result['delay_s'],label=result['label']))
    return app_state.response(dict(snapshot=result))

async def scene_snapshot_cancel(request):
    app_state = request.app[APP_STATE]
    result=await app_state.snapshots.cancel()
    app_state.event('snapshot/cancel',request['client'],{})
    return app_state.response(dict(snapshot=result))

async def scene_snapshots(request):
    app_state = request.app[APP_STATE]
    return web.json_response(await server.asyncio.to_thread(app_state.snapshots.list))

async def scene_snapshot_file(request):
    app_state = request.app[APP_STATE]
    name=request.match_info['name']
    try:
        if name.endswith(('.png','.json')):
            return web.FileResponse(app_state.snapshots.file(name))
        meta=app_state.snapshots.file(name+'/meta.json')
        return web.json_response(dict(name=name,meta=server.json.loads(meta.read_text()),
            files=sorted(p.name for p in meta.parent.iterdir() if p.is_file())))
    except FileNotFoundError:
        raise web.HTTPNotFound()

def camera_kwargs(request):
    return dict(camera_name=request.query['camera_name']) if 'camera_name' in request.query else {}

def active_camera(app_state):
    panel = getattr(app_state.modes.active, 'camera_bindings', None)
    return app_state.camera if panel is None else panel

async def camera_module(request):
    app_state = request.app[APP_STATE]
    module = (app_state.root/'camera-panel.mjs').read_text().replace('/* camera-service-presentation */', app_state.services.camera_presentation)
    return web.Response(text=module, content_type='text/javascript')

async def camera_status(request):
    app_state = request.app[APP_STATE]
    scene = app_state.current_scene(app_state.modes.status())
    status = await server.asyncio.to_thread(app_state.camera.status, **camera_kwargs(request))
    return web.json_response(dict(status, declared=list(scene.camera_catalog)), headers={'Cache-Control':'no-store'})

async def camera_preview(request):
    app_state = request.app[APP_STATE]
    camera = active_camera(app_state)
    pixels=await server.asyncio.to_thread(camera.preview_jpeg, **camera_kwargs(request))
    return web.Response(body=pixels,content_type='image/jpeg',headers={'Cache-Control':'no-store'})

async def camera_still(request):
    app_state = request.app[APP_STATE]
    panel = getattr(app_state.modes.modes.get('real_robot'), 'camera_bindings', None)
    pixels = panel.still_jpeg(request.query.get('camera_name')) if panel is not None else None
    if pixels is None:
        raise web.HTTPNotFound()
    return web.Response(body=pixels, content_type='image/jpeg', headers={'Cache-Control':'no-store'})

async def twin_still(request):
    app_state = request.app[APP_STATE]
    reader = getattr(app_state.modes.active, 'read_twin_still', None)
    camera = 'camera_3' if request.path == '/concept/twin-camera_3.png' else request.query.get('camera')
    if reader is not None:
        try:
            pixels = await server.asyncio.to_thread(reader, camera, request.query.get('workbench'),
                                                     request.query.get('task'), request.query.get('scene'))
        except (OSError, ValueError, KeyError, TypeError):
            pixels = None
        if pixels is not None:
            return web.Response(body=pixels, content_type='image/png', headers={'Cache-Control': 'no-store'})
    raise web.HTTPNotFound(headers={'Cache-Control': 'no-store'})


def binding_mode(app_state):
    mode = app_state.modes.modes.get('real_robot')
    if mode is None or not mode.capabilities.get('camera.bindings'):
        raise server.ApiError(409, 'capability_unavailable', 'Camera bindings unavailable')
    return mode

async def camera_inventory(request):
    app_state = request.app[APP_STATE]
    mode = app_state.modes.modes.get('real_robot')
    panel = getattr(mode, 'camera_bindings', None)
    inventory = await server.asyncio.to_thread(panel.inventory) if panel is not None else dict(cameras=[], disconnected=[])
    return camera_inventory_response(app_state, inventory)


def camera_inventory_response(app_state, inventory):
    scene = app_state.current_scene(app_state.modes.status())
    return web.json_response(dict(inventory, declared=list(scene.camera_catalog)),
                             headers={'Cache-Control':'no-store'})

async def change_camera_binding(request, operation):
    app_state = request.app[APP_STATE]
    mode = binding_mode(app_state)
    async with app_state.recording_lock, app_state.modes.lock:
        active = app_state.modes.active is mode
        state = app_state.manager.refresh()
        if active and (app_state.manager.pending_start or
                       state.get('recording_status', {}).get('state') in ('recording', 'saving', 'checking')):
            raise server.ApiError(409, 'recording_active', 'Stop recording before changing camera bindings.')
        inventory = await mode.bind_camera(operation, request['values'], active=active)
        app_state.event('cameras/'+operation, request['client'], request['values'])
    return camera_inventory_response(app_state, inventory)

async def camera_main(request):
    return await change_camera_binding(request, 'main')

async def camera_aux(request):
    return await change_camera_binding(request, 'aux')

async def camera_photos(request):
    app_state = request.app[APP_STATE]
    camera = active_camera(app_state)
    return web.json_response(await server.asyncio.to_thread(camera.photos, **camera_kwargs(request)))

async def camera_photo(request):
    app_state = request.app[APP_STATE]
    try:
        path=active_camera(app_state).photo(request.match_info['name'], **camera_kwargs(request))
    except FileNotFoundError:
        raise web.HTTPNotFound()
    return web.FileResponse(path)

async def camera_write(request):
    app_state = request.app[APP_STATE]
    action = request.match_info['action']
    async with app_state.modes.lock:
        camera = active_camera(app_state)
        if action == 'snapshot':
            value = await server.asyncio.to_thread(camera.snapshot, request['values'].get('label', ''),
                                                   **camera_kwargs(request))
        else:
            if camera is not app_state.camera:
                raise server.ApiError(409, 'capability_unavailable',
                                      'Use camera.set for real camera previews and the session recording controls.')
            methods = {'start':camera.start, 'stop':camera.stop,
                       'record/start':camera.record_start, 'record/stop':camera.record_stop}
            method = methods.get(action)
            if method is None:
                raise web.HTTPNotFound()
            value = await server.asyncio.to_thread(method)
    app_state.event('camera/'+action,request['client'],request['values'])
    # Recording responses remain exactly as returned by the station tool.
    return web.json_response(value,headers={'Cache-Control':'no-store'})

async def camera_record_state(request):
    app_state = request.app[APP_STATE]
    return web.json_response(await server.asyncio.to_thread(app_state.camera.record_state),headers={'Cache-Control':'no-store'})
