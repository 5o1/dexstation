"""Recording routes and supporting operations."""
from aiohttp import web
from dexstation.server import app as server
from dexstation.server.handlers.state import APP_STATE

async def recording_start(request):
    app_state = request.app[APP_STATE]
    async with app_state.recording_lock, app_state.modes.lock:
        if app_state.modes.status()['capabilities'].get('recording') is False:
            raise server.ApiError(409, 'capability_unavailable', 'Recording unavailable')
        s=app_state.running()
        if app_state.manager.pending_start or s.get('recording_status',{}).get('state') == 'recording':
            raise server.ApiError(409,'recording_active','Recording already in progress.')
        if app_state.manager.input_state.get('components',{}).get('retarget',{}).get('state') == 'starting':
            raise server.ApiError(409,'retarget_switching','Wait for retarget data before recording.')
        v=request['values']
        if type(v.get('force',False)) is not bool:
            raise server.ApiError(400,'invalid_request','force must be a boolean.')
        await app_state.modes.active.prepare_recording()
        result=await app_state.manager.command(dict(action='start',client=request['client'],force=v.get('force',False), is_web=request['is_web']))
        if not result['accepted']:
            code=result['error_code']
            if code in ('debug_variant', 'recording_rate'):
                raise server.ApiError(409,code,result['error'])
            if code=='real_robot_source':
                raise server.ApiError(409,code,'Recording is off while the signal source is Real robot. Switch to Teleop first.')
            if code=='recording_active':
                raise server.ApiError(409,code,'Recording already in progress.')
            raise server.ApiError(409,code,'Unhealthy inputs: '+', '.join(result.get('unhealthy',[]))+'; restore inputs before retrying, or explicitly use force if authorized.')
        if v.get('note'):
            await app_state.manager.command(dict(action='note',client=request['client'],text=str(v['note'])))
        app_state.event('recording/start',request['client'],v)
        return app_state.response(dict(episode_id=app_state.snapshot()['episode_id']))

async def recording_stop(request):
    app_state = request.app[APP_STATE]
    async with app_state.recording_lock:
        if app_state.manager.active_options.get('rollout_id') and app_state.manager.worker and app_state.manager.worker.is_alive():
            raise server.ApiError(409, 'recording_active', 'Stop the certified session to finish recording.')
        s=app_state.manager.refresh()
        episode_id=app_state.snapshot()['episode_id']
        if app_state.manager.worker and app_state.manager.worker.is_alive() and s.get('recording_status',{}).get('state')=='recording':
            # Returns immediately; saving/checking runs in the controller process.
            app_state.manager.control(dict(action='stop',client=request['client']))
        app_state.event('recording/stop',request['client'],{})
        return app_state.response(dict(episode_id=episode_id))

async def notes(request):
    app_state = request.app[APP_STATE]
    app_state.running()
    text=request['values'].get('text')
    if not isinstance(text,str):raise server.ApiError(400,'invalid_request','Note text must be a string.')
    await app_state.manager.command(dict(action='note',client=request['client'],text=text))
    app_state.event('notes',request['client'],dict(text=text))
    return app_state.response()

async def episodes(request):
    app_state = request.app[APP_STATE]
    return web.json_response(await server.asyncio.to_thread(app_state.manager.episodes, **({'task':request.query['task']} if 'task' in request.query else {})))

async def episode(request):
    app_state = request.app[APP_STATE]
    path=app_state.manager.episode(request.match_info['id'])
    meta=server.episode_metadata(path)
    check=path/'integrity.json'
    return app_state.response(dict(id=request.match_info['id'],meta=meta,
        integrity=server.read_integrity(path),voided=(path/'discarded.json').exists()))

async def video(request):
    from dexstation.recording.video import video_path

    app_state = request.app[APP_STATE]
    episode_path = app_state.manager.episode(request.match_info['id'])
    manifest = server.read_episode_manifest(episode_path)
    name = request.match_info['camera']
    camera = next((camera for camera in manifest.get('camera_videos', []) if camera['name'] == name), None)
    if camera is None:
        raise server.ApiError(404, 'episode_video_missing', 'Episode camera video is unavailable.')
    path = video_path(episode_path, camera).resolve()
    if not path.is_relative_to(episode_path) or not path.is_file():
        raise server.ApiError(404, 'episode_video_missing', 'Episode camera video is unavailable.')
    return web.FileResponse(path, headers={'Content-Disposition': f'attachment; filename="{name}.mp4"'})


async def void(request):
    app_state = request.app[APP_STATE]
    path=app_state.manager.episode(request.match_info['id'])
    if server.json.loads((path/'episode.json').read_text())['status']=='recording':
        raise server.ApiError(409,'episode_recording','Episode is still recording. Stop and save it before marking it as void.')
    value=server.discard_episode(path,request['values'].get('reason',''))
    app_state.event('episodes/void',request['client'],dict(id=request.match_info['id']))
    return app_state.response(value)

async def export(request):
    app_state = request.app[APP_STATE]
    identifier=request.match_info['id']
    app_state.event('episodes/export',request['client'],dict(id=identifier))
    return app_state.response(await app_state.manager.export(identifier))
