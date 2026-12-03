"""Status routes and supporting operations."""
import os
from contextlib import suppress

from aiohttp import web, ClientSession, ClientTimeout, ClientError
from dexstation.server import app as server
from dexstation.config.defaults import CLOCK_OPTION
from dexstation.server.handlers.state import APP_STATE
from dexstation.server.handlers.tasks import camera_panes
from dexstation.profiles.workbenches import workbench_catalog, workbench_lineage
from dexstation.inputs.linkerta_reader import CanPreflightError
from dexstation.inputs.registry import SourceModeError, SourceWorkbenchError, source_entries
from dexstation.render.snapshots import SnapshotConflict

async def index(request):
    app_state = request.app[APP_STATE]
    page = (app_state.root/'index.html').read_text()
    presentation = server.json.dumps(app_state.services.web_presentation).replace('<', '\\u003c')
    page = page.replace('<!-- service-presentation -->', '<script type="application/json" id="service-presentation">'+presentation+'</script>')
    for marker, fragment in app_state.services.web_fragments.items():
        if marker == 'controls':
            page = page.replace('/* service-controls */\nfunction offerCan(error){throw error;}', fragment)
        else:
            page = page.replace('<!-- service-'+marker+' -->', fragment)
    result=web.Response(text=page, content_type='text/html')
    result.set_cookie('collection_web_session',app_state.cookie,httponly=True,samesite='Strict')
    return result

async def config(request):
    app_state = request.app[APP_STATE]
    from dexstation.model.mechanics import mechanics_snapshot
    discovery = server.plugin_status()
    files=server.site_value('collection.replay_files',[])
    default=dict(server.defaults(),**getattr(app_state.manager,"default_values",{}))
    if default['replay'] and default['replay'] not in files:files=[default['replay'],*files]
    profiles=['auto','station','legacy']
    if default['motion_profile'] not in profiles:profiles.append(default['motion_profile'])
    scene = app_state.current_scene(app_state.modes.status())
    requirements = {entry.name: dict(workbench=entry.required_workbenches)
                    for entry in source_entries(api=True) if entry.required_workbenches}
    lineage = workbench_lineage(scene.identity['workbench']['name']) if requirements else None
    from dexstation.contracts.task_recording import select_cameras
    declaration = scene.task.get('recording', {})
    real = app_state.modes.active.id == 'real_robot' and 'mode' in declaration
    recording_cameras = [camera['name'] for camera in select_cameras(scene.camera_catalog, declaration, real=real)]
    if real and declaration['mode'] == 'extend':
        recording_cameras.extend(camera['name'] for camera in scene.camera_catalog
                                 if camera['real'] and camera['record'] and camera['name'] not in recording_cameras)
    return app_state.response(dict(session_option_declarations=dict(clock=CLOCK_OPTION),
        source_defaults={entry.name: dict(clock=entry.capabilities.default_clock) for entry in source_entries(api=True)},
        managed=app_state.managed,defaults=default,replay_files=files,motion_profiles=profiles,
        **{key: app_state.modes.status()[key] for key in ('mode', 'modes', 'capabilities')},
        mechanics=mechanics_snapshot(app_state.scene.spec),
        retarget_methods=list(app_state.services.retarget_methods),
        signal_sources=list(app_state.services.signal_sources),
        workbench=dict(scene.identity['workbench'], cameras=[row for row in scene.camera_catalog if row['owner'] == 'workbench']),
        cameras=list(scene.camera_catalog),
        recording_cameras=recording_cameras,
        panes=camera_panes({}, scene.camera_catalog, app_state.pane_weights),
        pane_source_capabilities={name:dict(teleop_calibration=server.source_capabilities(name).teleop_calibration) for name in server.source_names(api=True)},
        tasks=server.task_catalog(),workbenches=workbench_catalog(),
        physical_workbench=server.site_value('real_robot.workbench', server.DEFAULT_WORKBENCH),
        backends=[dict(server.backend_availability(e.name), modes=e.modes) for e in server.backend_entries(online=True)],scene_variants=['full','free-space'],sources=list(server.source_names(api=True, mode=app_state.modes.active.id, lineage=lineage)),
        sources_by_mode={mode: list(server.source_names(api=True, mode=mode)) for mode in app_state.modes.modes},
        **({'source_requirements': requirements} if requirements else {}),
        autopilot_tasks=server.task_set_files(),
        glove_recording_defaults=dict(duration_s=sum(d for _, d in server.PROTOCOL),countdown_s=5),
        snapshot_defaults=dict(delay_s=app_state.snapshots.default_delay,width=app_state.snapshots.width,height=app_state.snapshots.height,max_bytes=app_state.snapshots.max_bytes),
        **discovery))

async def status(request):
    app_state = request.app[APP_STATE]
    return web.json_response(app_state.snapshot())

async def remote(request):
    app_state = request.app[APP_STATE]

    value=request['values'].get('enabled')
    if type(value) is not bool:raise server.ApiError(400,'invalid_request','enabled must be a boolean.')
    app_state.remote_enabled=value
    app_state.event('remote-control',request['client'],dict(enabled=value))
    return app_state.response()

async def events(request):
    app_state = request.app[APP_STATE]
    result=web.StreamResponse(headers={'Content-Type':'text/event-stream','Cache-Control':'no-cache','X-Accel-Buffering':'no'})
    await result.prepare(request)
    try:
        while True:
            data=server.json.dumps(app_state.snapshot(),ensure_ascii=False,separators=(',',':'))
            await server.asyncio.wait_for(result.write(('data: '+data+'\n\n').encode()),2)
            await server.asyncio.sleep(.05)
    except (ConnectionError,server.asyncio.TimeoutError,server.asyncio.CancelledError):pass
    return result

@web.middleware
async def revalidate_page_code(request, handler):
    app_state = request.app[APP_STATE]
    # Pages and modules change on every deploy; revalidate them so a
    # browser never runs a script from the previous release.
    result = await handler(request)
    path = request.path
    if (path == '/' or path.endswith(('.html', '.mjs', '.js', '.css'))) and 'Cache-Control' not in result.headers:
        result.headers['Cache-Control'] = 'no-cache'
    return result

@web.middleware
async def presence(request, handler):
    app_state = request.app[APP_STATE]
    browser = server.secrets.compare_digest(request.cookies.get('collection_web_session',''),app_state.cookie)
    connected = request.path in (server.API_PREFIX + '/events','/video','/aux-video') or (request.method in ('GET','HEAD') and (browser or request.path=='/'))
    if connected:
        app_state.idle.connections += 1
        app_state.idle.touch()
    try:
        return await handler(request)
    finally:
        if connected:
            app_state.idle.connections -= 1
            app_state.idle.touch()

@web.middleware
async def contract(request,handler):
    app_state = request.app[APP_STATE]
    is_api=request.path.startswith(server.API_PREFIX + '/')
    direct_stop=request.path in (server.API_PREFIX + '/real/halt', server.API_PREFIX + '/real/estop')
    if direct_stop:
        request['stop_received_ns'] = server.time.monotonic_ns()
    values=dict(request.query)
    who=request.headers.get('X-Dexstation-Client',request.headers.get('X-Gamepad-VLA-Client','')).strip()
    result=None
    try:
        if request.method=='POST':
            raw=await request.read()
            try:values=server.json.loads(raw) if raw else {}
            except ValueError:values={'raw_body':raw.decode(errors='replace')}
        origin=request.headers.get('Origin')
        if origin and origin!=f'{request.scheme}://{request.host}':
            raise server.ApiError(403,'cross_origin','Request origin does not match this page. Call the API locally on the station.')
        if request.method=='POST':
            if request.content_type!='application/json' or not who:
                raise server.ApiError(403,'client_header_required','Write requests require JSON and a client header. Use collection_ctl.py or the local web page.')
            try:values=await request.json()
            except (ValueError,TypeError):raise server.ApiError(400,'invalid_json','Invalid JSON. Correct the request and retry.')
            if not isinstance(values,dict):raise server.ApiError(400,'invalid_json','Request body must be a JSON object.')
            request['values']=values
            request['client']=who
            is_web=server.secrets.compare_digest(request.cookies.get('collection_web_session',''),app_state.cookie)
            request['is_web']=is_web
            if request.path==server.API_PREFIX + '/remote-control' and not is_web:
                raise server.ApiError(403,'web_session_required','Only the local web page can toggle remote control. Ask the station operator.')
            if not is_web and not app_state.remote_enabled:
                raise server.ApiError(403,'remote_control_disabled','Ask the station operator to enable remote control on the web page.')
        if request.method not in ('GET','HEAD','OPTIONS'):
            app_state.idle.touch()
        result=await handler(request)
    except CanPreflightError as exc:
        result=web.json_response(dict(error='linkerta_can_unavailable', can=exc.can),status=409)
    except server.ApiError as exc:
        result=web.json_response(dict(error_code=exc.code,message=exc.message,state=None if direct_stop else app_state.snapshot(),safety=app_state.safety),status=exc.status)
    except (SourceModeError, SourceWorkbenchError) as exc:
        result=web.json_response(dict(error_code=exc.code,message=str(exc),state=app_state.snapshot(),safety=app_state.safety),status=400)
    except (ValueError,KeyError,TypeError,server.queue.Full) as exc:
        result=web.json_response(dict(error_code='invalid_request',message=f'Invalid parameters or data. Check and retry: {exc}',state=app_state.snapshot(),safety=app_state.safety),status=400)
    except server.GloveRecordingConflict as exc:
        result=web.json_response(dict(error_code='glove_recording_busy',message=str(exc),state=app_state.snapshot(),safety=app_state.safety),status=409)
    except SnapshotConflict as exc:
        result=web.json_response(dict(error_code='snapshot_busy',message=str(exc),state=app_state.snapshot(),safety=app_state.safety),status=409)
    except server.CameraConflict as exc:
        result=web.json_response(dict(error_code='camera_busy',message=str(exc),state=app_state.snapshot(),safety=app_state.safety),status=409)
    except server.HardwareLockUnavailable as exc:
        result=web.json_response(dict(error=str(exc)),status=503)
    except server.HardwareConflict as exc:
        result=web.json_response(dict(error_code='hardware_busy',message=str(exc),owner=exc.owner,state=app_state.snapshot(),safety=app_state.safety),status=409)
    except server.ForeignPublisherError as exc:
        result=web.json_response(dict(error='foreign_linkerta_publisher', input=exc.input),status=409)
    except server.InputConflict as exc:
        result=web.json_response(dict(error_code='input_busy',message=str(exc),state=app_state.snapshot(),safety=app_state.safety),status=409)
    except RuntimeError as exc:
        result=web.json_response(dict(error_code='operation_failed',message=f'Operation failed. Check the service log before retrying: {exc}',state=app_state.snapshot(),safety=app_state.safety),status=503)
    except web.HTTPException as exc:
        result=web.json_response(dict(error_code='not_found' if exc.status==404 else 'http_error',message='Endpoint or method not found. Check the API v1 documentation.',state=app_state.snapshot(),safety=app_state.safety),status=exc.status)
    if (is_api and request.method in ('GET', 'HEAD') and result.status < 400
            and who and app_state.remote_enabled):
        app_state.idle.touch()
    if is_api and (request.method not in ('GET','HEAD','OPTIONS') or result.status>=400):
        body=server.json.loads(result.text) if isinstance(result,web.Response) and result.content_type=='application/json' else {}
        parameters = values
        if request.path == server.API_PREFIX + '/rollouts/preflight':
            parameters = {'preflight_id': body.get('preflight_id')}
        elif request.path == server.API_PREFIX + '/can/bring-up':
            parameters = {'role': 'linkerta'}
        app_state.audit.write(server.json.dumps(dict(wall_time_ns=server.time.time_ns(),endpoint=request.path,method=request.method,
            parameters=parameters,client=who or 'unspecified',result=dict(http_status=result.status,
                error_code=body.get('error_code') if isinstance(body,dict) else None,
                session_state=None if direct_stop else app_state.manager.refresh().get('session_state'),
                episode_id=None if direct_stop else app_state.snapshot()['episode_id'])),ensure_ascii=False)+'\n')
    return result

async def stop_idle(app_state):
    # Serialize with recording/start so an accepted start cannot race the stop.
    async with app_state.recording_lock:
        if app_state.managed and app_state.manager.worker and app_state.manager.worker.is_alive() and app_state.idle.expired(app_state.manager.refresh(), app_state.manager.pending_start):
            output = app_state.manager.output
            await app_state.glove_recorder.cancel()
            await app_state.manager.stop('idle-timeout')
            values=dict(idle_timeout_s=app_state.idle.timeout_s)
            app_state.event('session/idle-stop','service',values)
            # Idle expiry can stop a worker before Session creates its journal.
            if output:
                with suppress(FileNotFoundError):
                    descriptor = os.open(output/'events.jsonl', os.O_WRONLY | os.O_APPEND)
                    with os.fdopen(descriptor, 'w') as journal:
                        journal.write(server.json.dumps(dict(action='session/idle-stop', client='service',
                            wall_time_ns=server.time.time_ns(), **values))+'\n')

async def inspect(app_state):

    while True:
        app_state.safety=await server.asyncio.to_thread(app_state.services.safety_check or server.detect_safety)
        app_state.manager.refresh()
        await stop_idle(app_state)
        await server.asyncio.sleep(server.SAFETY_INTERVAL_S)

async def measure_stream(app_state):

    while True:
        app_state.manager.refresh()
        if app_state.manager.worker and app_state.manager.worker.is_alive() and app_state.manager.port:
            try:
                async with app_state.client.get(f'http://127.0.0.1:{app_state.manager.port}/state',timeout=ClientTimeout(total=2)) as r:
                    row=await r.json()
                    app_state.stream=row.get('stream');app_state.frame_row=row
            except (ClientError,OSError,server.asyncio.TimeoutError):app_state.stream=None
        else:app_state.stream=None;app_state.frame_row={}
        await server.asyncio.sleep(.05)

async def lifecycle(app):
    app_state = app[APP_STATE]

    app_state.client=ClientSession()
    tasks=[server.asyncio.create_task(inspect(app_state))]
    heartbeat = (server.asyncio.create_task(app_state.stop_control.heartbeat())
                 if app_state.stop_control is not None else None)
    if not app_state.frame_provider:tasks.append(server.asyncio.create_task(measure_stream(app_state)))
    yield
    for task in tasks:task.cancel()
    await server.asyncio.gather(*tasks,return_exceptions=True)
    try:
        await app_state.glove_recorder.cancel()
        await app_state.snapshots.close()
        await server.asyncio.to_thread(app_state.camera.stop)
    finally:
        try:
            if app_state.managed:await app_state.modes.active.stop()
            if app_state.manager.export_process and app_state.manager.export_process.returncode is None:
                await app_state.manager.export_process.wait()
        finally:
            if heartbeat is not None:
                heartbeat.cancel()
                await server.asyncio.gather(heartbeat, return_exceptions=True)
            await app_state.client.close();app_state.audit.close()
