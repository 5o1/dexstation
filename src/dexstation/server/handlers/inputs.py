"""Inputs routes and supporting operations."""
from dexstation.server import app as server
from dexstation.server.handlers.state import APP_STATE

async def retarget_switch(request):
    app_state = request.app[APP_STATE]
    async with app_state.recording_lock:
        state=app_state.running()
        if app_state.manager.pending_start or state.get('recording_status',{}).get('state') in ('recording','saving','checking'):
            raise server.ApiError(409,'recording_active','Stop recording before switching retarget.')
        method=request['values'].get('method')
        if method not in app_state.services.retarget_methods:
            raise server.ApiError(400,'invalid_request','Unknown retarget method.')
        if not app_state.manager.input_chain or app_state.manager.input_chain.manual:
            raise server.ApiError(409,'input_busy','Switch requires the session-owned ROS input chain.')
        result=await app_state.manager.command(dict(action='retarget',method=method,client=request['client']))
        if not result['accepted']:
            raise server.ApiError(409,'recording_active','Stop recording before switching retarget.')
        await server.asyncio.to_thread(app_state.manager.input_chain.switch_retarget,method)
        app_state.manager.input_state=dict(app_state.manager.input_state,retarget=method,state='starting',
            components=dict(app_state.manager.input_state.get('components',{}),retarget=dict(state='starting')))
        app_state.manager.active_options['retarget']=method
        if app_state.manager.session_options is not None:
            app_state.manager.session_options['retarget']=method
        app_state.event('retarget/switch',request['client'],dict(method=method))
        return app_state.response()

async def signal_source_switch(request):
    app_state = request.app[APP_STATE]
    async with app_state.recording_lock:
        state=app_state.running()
        if app_state.manager.pending_start or state.get('recording_status',{}).get('state') in ('recording','saving','checking'):
            raise server.ApiError(409,'recording_active','Stop recording before switching the signal source.')
        source=request['values'].get('source')
        if source not in ('teleop','real_robot'):
            raise server.ApiError(400,'invalid_request','Unknown signal source.')
        if not server.source_capabilities(app_state.manager.active_options.get('source')).real_robot_mirror:
            raise server.ApiError(409,'source_fixed','Signal source can only be switched in a ROS2 session.')
        result=await app_state.manager.command(dict(action='signal-source',source=source,client=request['client']))
        if not result['accepted']:
            code=result.get('error_code','source_failed')
            messages=dict(recording_active='Stop recording before switching the signal source.',
                          source_fixed='Signal source can only be switched in a ROS2 session.')
            raise server.ApiError(409,code,messages.get(code,'Could not switch the signal source: '+str(result.get('error'))))
        app_state.manager.active_options['signal_source']=source
        app_state.event('signal-source/switch',request['client'],dict(source=source))
        return app_state.response()

async def glove_overlay(request):
    app_state = request.app[APP_STATE]
    app_state.running()
    from dexstation.inputs.glove_overlay import DEFAULT_LAYERS
    layers = request['values'].get('layers')
    if isinstance(layers, dict):
        # Pages loaded before layer B was removed still send it; it has no effect.
        layers = {k: v for k, v in layers.items() if k != 'B'}
    if not isinstance(layers, dict) or set(layers) != set(DEFAULT_LAYERS) or any(type(v) is not bool for v in layers.values()):
        raise ValueError('expected enabled/A/C booleans')
    await app_state.manager.command(dict(action='glove-overlay', layers=layers, client=request['client']))
    return app_state.response()

async def view(request):
    app_state = request.app[APP_STATE]
    app_state.running()
    value=request['values'].get('view')
    if value != 'camera_3':raise server.ApiError(400,'invalid_request','Collection main view is fixed to camera_3. Use the positioning panes.')
    await app_state.manager.command(dict(action='view',view=value,client=request['client']))
    app_state.event('view',request['client'],dict(view=value))
    return app_state.response()
