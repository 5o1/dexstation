"""HTTP-to-MCP translation, with no platform implementation dependencies."""
import asyncio
import base64
from dataclasses import dataclass
import json
import time
from typing import Literal
from urllib.parse import quote

import httpx
from mcp.server import Server
from mcp import types

from dexstation.contracts.versions import API_PREFIX


BOTH = ('simulation', 'real_robot')
SIMULATION = ('simulation',)
REAL_ROBOT = ('real_robot',)
SUMMARY_FIELDS = ('mode', 'session_state', 'session_id', 'sim_time_s', 'error',
                  'service_code', 'recording_status', 'input_health', 'mode_status')


def text(value):
    return types.TextContent(type='text', text=json.dumps(value, ensure_ascii=False))


def result(value, *, error=False):
    return types.CallToolResult(content=[text(value)], isError=error)


class ResponseError(Exception):
    def __init__(self, payload):
        self.payload = payload
        super().__init__(str(payload))


@dataclass(frozen=True)
class ToolDeclaration:
    name: str
    modes: tuple[str, ...]
    effect: Literal['read', 'sim_write', 'hardware']
    purpose: str
    properties: dict
    required: tuple[str, ...] = ()

    def capability(self):
        return dict(name=self.name, modes=list(self.modes), effect=self.effect, purpose=self.purpose)

    def tool(self):
        return types.Tool(name=self.name,
            description=f'{self.purpose} Modes: {", ".join(self.modes)}. Effect: {self.effect}.',
            inputSchema=dict(type='object', properties=self.properties,
                             required=list(self.required), additionalProperties=False),
            annotations=types.ToolAnnotations(readOnlyHint=self.effect == 'read'))


STRINGS = dict(type='array', items=dict(type='string'))
TOOLS = (
    ToolDeclaration('list_capabilities', BOTH, 'read', 'List declared tools, modes and effects.', {}),
    ToolDeclaration('status', BOTH, 'read', 'Summarize platform status; fields selects raw top-level fields.',
                    dict(fields=STRINGS)),
    ToolDeclaration('config', BOTH, 'read', 'Read platform configuration, optionally one top-level section.',
                    dict(section=dict(type='string'))),
    ToolDeclaration('start_sim_session', SIMULATION, 'sim_write', 'Start a simulation session using platform validation.',
                    dict(task=dict(type='string'), source=dict(type='string'), seed=dict(type='integer'),
                         duration_s=dict(type='number'), replay=dict(type='string'),
                         autopilot_tasks=dict(type='string')), ('source',)),
    ToolDeclaration('stop_session', SIMULATION, 'sim_write', 'Stop the simulation session.', {}),
    ToolDeclaration('rollout_preflight', BOTH, 'sim_write', 'Compile and check an arm rollout offline.',
                    dict(rollout=dict(type='object'), start_pose_rad=dict(type='object'),
                         task=dict(type='string'), seed=dict(type='integer')), ('rollout', 'start_pose_rad')),
    ToolDeclaration('rollout_preview', SIMULATION, 'sim_write', 'Preview a certified arm rollout.',
                    dict(certificate_id=dict(type='string')), ('certificate_id',)),
    ToolDeclaration('rollout_execute', REAL_ROBOT, 'hardware', 'Execute and record a certified real arm rollout.',
                    dict(certificate_id=dict(type='string'), recording=dict(type='object')), ('certificate_id',)),
    ToolDeclaration('measured_arm_joints', REAL_ROBOT, 'read', 'Read cached measured arm joints.', {}),
    ToolDeclaration('stop_real_session', REAL_ROBOT, 'hardware', 'Stop the current real session.', {}),
    ToolDeclaration('list_topics', BOTH, 'read', 'List available topics, their last stamps and rates.', {}),
    ToolDeclaration('read_topic', BOTH, 'read', 'Read the latest value and stamp for a named topic.',
                    dict(name=dict(type='string', minLength=1)), ('name',)),
    ToolDeclaration('list_cameras', BOTH, 'read', 'Read the platform camera inventory and USB bindings.', {}),
    ToolDeclaration('camera_start', REAL_ROBOT, 'hardware',
                    'Starts a camera device at the specified bound USB port.',
                    dict(usb_port=dict(type='string')), ('usb_port',)),
    ToolDeclaration('camera_snapshot', REAL_ROBOT, 'hardware',
                    'Save an original PNG and matching camera metadata from a live bound camera.',
                    dict(camera_name=dict(type='string'), label=dict(type='string')), ('camera_name',)),
    ToolDeclaration('camera_frame', BOTH, 'read',
                    'Read camera preview JPEG or an existing original photo (real); never starts a camera.',
                    dict(source=dict(type='string', enum=['real', 'preview'], default='preview'),
                         photo=dict(type='string', description='Saved photo name without .png; defaults to first listed photo.'),
                         camera_name=dict(type='string'))),
    ToolDeclaration('sim_snapshot', SIMULATION, 'sim_write',
                    'Start a render job, poll its publication and return PNG images plus metadata; cameras filters returned files only.',
                    dict(cameras=STRINGS)),
    ToolDeclaration('list_snapshots', BOTH, 'read', 'List published simulation snapshots and metadata.', {}),
    ToolDeclaration('list_camera_photos', BOTH, 'read', 'List existing camera photos without starting a device.',
                    dict(camera_name=dict(type='string'))),
    ToolDeclaration('recent_events', BOTH, 'read', 'Read the last n recent_control_events from platform status.',
                    dict(n=dict(type='integer', minimum=0, default=20))),
)


class Adapter:
    def __init__(self, url, http, *, snapshot_timeout_s=210, poll_interval_s=.25):
        self.base = url.rstrip('/') + API_PREFIX
        self.http = http
        self.snapshot_timeout_s = snapshot_timeout_s
        self.poll_interval_s = poll_interval_s

    async def request(self, method, path, *, payload=None, params=None):
        # No retry or redirect can repeat a write. HTTP identity is only the
        # existing platform client header.
        response = await self.http.request(method, self.base + path, params=params, follow_redirects=False,
            headers={'X-Dexstation-Client': 'mcp'}, **(dict(json=payload) if method == 'POST' else {}))
        if not response.is_success:
            try:
                payload = response.json()
            except ValueError:
                payload = dict(http_status=response.status_code, message=response.text)
            raise ResponseError(payload)
        return response

    async def get(self, path, *, params=None):
        return (await self.request('GET', path, params=params)).json()

    async def post(self, path, payload, *, params=None):
        return (await self.request('POST', path, payload=payload, params=params)).json()

    async def image(self, path, *, params=None, allowed_types=('image/jpeg', 'image/png')):
        response = await self.request('GET', path, params=params)
        mime = response.headers.get('content-type', '').split(';')[0].strip().lower()
        if mime not in allowed_types:
            expected = '/'.join(value.split('/')[1].upper() for value in allowed_types)
            raise ResponseError(dict(error_code='adapter_image_type', message=f'Expected {expected}, received {mime}'))
        return types.ImageContent(type='image', data=base64.b64encode(response.content).decode('ascii'), mimeType=mime)

    async def status(self, arguments, state):
        fields = arguments.get('fields', SUMMARY_FIELDS)
        return result({key: state[key] for key in fields if key in state})

    async def config(self, arguments, state):
        value = await self.get('/config')
        if 'section' in arguments:
            # Configuration uses the platform response envelope; sections live
            # at its top level, not in its status field.
            section = arguments['section']
            if section not in value:
                raise ResponseError(dict(error_code='adapter_unknown_section', message=f'Unknown config section: {section}'))
            value = value[section]
        return result(value)

    async def start_sim_session(self, arguments, state):
        return result(await self.post('/session/start', arguments))

    async def stop_session(self, arguments, state):
        return result(await self.post('/session/stop', {}))

    async def rollout_preflight(self, arguments, state):
        job = await self.post('/rollouts/preflight', arguments)
        path = '/rollouts/preflight/' + quote(job['preflight_id'], safe='')
        deadline = time.monotonic() + self.snapshot_timeout_s
        while job['status'] in ('queued', 'running') and time.monotonic() < deadline:
            await asyncio.sleep(self.poll_interval_s)
            job = await self.get(path)
        return result(job, error=job['status'] == 'failed')

    async def rollout_preview(self, arguments, state):
        return result(await self.post('/rollouts/preview', arguments))

    async def rollout_execute(self, arguments, state):
        return result(await self.post('/rollouts/execute', arguments))

    async def measured_arm_joints(self, arguments, state):
        return result(await self.get('/real/arm-joints'))

    async def stop_real_session(self, arguments, state):
        return result(await self.post('/session/stop', {}))

    async def list_topics(self, arguments, state):
        return result(await self.get('/topics'))

    async def read_topic(self, arguments, state):
        return result(await self.get('/topics/' + quote(arguments['name'], safe='')))

    async def list_cameras(self, arguments, state):
        return result(await self.get('/cameras'))

    async def camera_start(self, arguments, state):
        return result(await self.post('/action', dict(action='camera.set',
            params=dict(usb_port=arguments['usb_port'], on=True))))

    async def camera_snapshot(self, arguments, state):
        params = dict(camera_name=arguments['camera_name'])
        payload = dict(label=arguments['label']) if 'label' in arguments else {}
        shot = await self.post('/camera/snapshot', payload, params=params)
        path = '/camera/photos/' + quote(shot['name'] + '.png', safe='')
        image = await self.image(path, params=params, allowed_types=('image/png',))
        return types.CallToolResult(content=[text(shot['metadata']), image])

    async def camera_frame(self, arguments, state):
        params = {key: arguments[key] for key in ('camera_name',) if key in arguments}
        metadata = dict(source=arguments.get('source', 'preview'), **params)
        if metadata['source'] == 'preview':
            path = '/camera/preview.jpg'
        else:
            name = arguments.get('photo')
            if name is None:
                photos = await self.get('/camera/photos', params=params)
                if not photos:
                    raise ResponseError(dict(error_code='adapter_no_camera_photos', message='No saved camera photos.', photos=photos))
                metadata['photo'] = photos[0]
                name = photos[0]['name']
            metadata['name'] = name
            path = '/camera/photos/' + quote(name + '.png', safe='')
        return types.CallToolResult(content=[text(metadata), await self.image(path, params=params)])

    async def list_snapshots(self, arguments, state):
        return result(await self.get('/snapshots'))

    async def list_camera_photos(self, arguments, state):
        return result(await self.get('/camera/photos', params=arguments))

    async def recent_events(self, arguments, state):
        n = arguments.get('n', 20)
        events = state.get('recent_control_events', [])
        return result(events[-n:] if n else [])

    async def sim_snapshot(self, arguments, state):
        started = await self.post('/snapshot', dict(delay_s=0))
        identifier = started['snapshot']['id']
        deadline = time.monotonic() + self.snapshot_timeout_s
        while True:
            entries = await self.get('/snapshots')
            entry = next((item for item in entries if item['meta'].get('id') == identifier), None)
            if entry is not None:
                break
            current = (await self.get('/status')).get('scene_snapshot', {})
            if current.get('state') in ('failed', 'cancelled'):
                return result(dict(snapshot=current, id=identifier), error=True)
            if time.monotonic() >= deadline:
                return result(dict(error_code='adapter_snapshot_timeout',
                    message='Timed out waiting for snapshot publication; the platform job may still be running.',
                    id=identifier), error=True)
            await asyncio.sleep(self.poll_interval_s)
        cameras = arguments.get('cameras')
        files = [name for name in entry['files'] if name.endswith('.png')
                 and (cameras is None or name.removesuffix('.png') in cameras)]
        if not files:
            return result(dict(error_code='adapter_no_snapshot_images',
                message='No published PNG files match the requested cameras.', snapshot=entry), error=True)
        content = [text(dict(snapshot=entry, image_files=files))]
        for name in files:
            path = '/snapshots/' + quote(entry['name'] + '/' + name, safe='/')
            content.append(await self.image(path))
        return types.CallToolResult(content=content)


def create_server(adapter, declarations=TOOLS):
    """All dispatch and mode checks derive from the same published registry."""
    server = Server('dexstation', instructions='HTTP adapter only. Platform validation and safety remain authoritative.')
    registry = {declaration.name: declaration for declaration in declarations}

    @server.list_tools()
    async def list_tools():
        return [declaration.tool() for declaration in registry.values()]

    @server.call_tool()
    async def call_tool(name, arguments):
        declaration = registry[name]
        try:
            state = await adapter.get('/status')
            if state.get('mode') not in declaration.modes:
                return result(dict(mode=state.get('mode'), modes=list(declaration.modes),
                                   tool=name, performed=False))
            if name == 'list_capabilities':
                return result([item.capability() for item in registry.values()])
            return await getattr(adapter, name)(arguments, state)
        except ResponseError as exc:
            return result(exc.payload, error=True)
        except httpx.HTTPError as exc:
            return result(dict(error_code='adapter_transport_error', message=str(exc)), error=True)

    return server
