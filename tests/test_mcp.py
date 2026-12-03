"""SDK clients against a loopback HTTP fixture; no station or hardware access."""
import asyncio
import base64
from contextlib import asynccontextmanager
from dataclasses import replace
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

pytest.importorskip('mcp')
httpx = pytest.importorskip('httpx')
from aiohttp import web
from aiohttp.test_utils import TestServer
from mcp import ClientSession, StdioServerParameters, types
from mcp.client.stdio import stdio_client
from mcp.shared.memory import create_connected_server_and_client_session

from dexstation.mcp.server import Adapter, BOTH, SUMMARY_FIELDS, TOOLS, create_server


ROOT = Path(__file__).resolve().parents[1]
PNG = base64.b64decode('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+jRZkAAAAASUVORK5CYII=')


def value(response):
    return json.loads(response.content[0].text)


class Platform:
    def __init__(self):
        self.state = dict(mode='simulation', session_state='running', session_id='session-7',
            sim_time_s=1.25, error=None, service_code=dict(git_commit='public', private=dict(git_commit='extension')),
            recording_status=dict(state='idle'), input_health=dict(left_arm=dict(state='ready')),
            mode_status={}, recent_control_events=[dict(operation=str(i)) for i in range(5)])
        self.config = dict(mechanics=dict(frame='tcp'), defaults=dict(source='replay'), state=self.state)
        self.requests = []
        self.errors = {}
        self.publish_after = 2
        self.polls = 0
        self.job = dict(name='2026-01-01/capture', meta=dict(id='new-job', cameras={}),
                        files=['camera_3.png', 'aux_table.png', 'meta.json', 'state.json'])
        self.photos = [dict(name='first photo', label='existing', captured_at_utc='2026-01-01T00:00:00Z')]
        self.topic = dict(name='task/height', stamp=dict(sim_time_s=1.25, monotonic_ns=42), value=.9)
        self.topics = dict(topics=[dict(name=self.topic['name'], last_stamp=self.topic['stamp'], rate_hz=60.)])
        self.cameras = dict(cameras=[dict(name='cam_2_1', usb_port='2-1')], disconnected=[])
        self.camera_snapshot_metadata = dict(name='cam_2_1', image_file='board photo.png',
            K=[8, 0, 4, 0, 8, 3, 0, 0, 1], D=[0]*5, width=8, height=6,
            frame_id='camera_color', image_stamp=dict(sec=12, nanosec=34))

    async def handle(self, request):
        path = request.path.removeprefix('/api/v1')
        payload = await request.json() if request.method == 'POST' else None
        self.requests.append(dict(method=request.method, path=path, payload=payload,
            client=request.headers.get('X-Dexstation-Client'), params=dict(request.query)))
        if (request.method, path) in self.errors:
            code, body = self.errors[(request.method, path)]
            return web.json_response(body, status=code)
        if request.method == 'GET':
            if path == '/status':
                return web.json_response(self.state)
            if path == '/rollouts/preflight/job':
                return web.json_response(dict(status='certified', certificate=dict(certificate_id='cert')))
            if path == '/real/arm-joints':
                return web.json_response(dict(arms={}))
            if path == '/config':
                return web.json_response(self.config)
            if path == '/topics':
                return web.json_response(self.topics)
            if path == '/topics/task/height':
                return web.json_response(self.topic)
            if path == '/cameras':
                return web.json_response(self.cameras)
            if path == '/camera/photos':
                return web.json_response(self.photos)
            if path == '/camera/preview.jpg':
                return web.Response(body=b'canned-jpeg', content_type='image/jpeg')
            if path in ('/camera/photos/first photo.png', '/camera/photos/board photo.png') or path.startswith('/snapshots/2026-01-01/capture/'):
                return web.Response(body=PNG, content_type='image/png')
            if path == '/snapshots':
                self.polls += 1
                # An older job must never satisfy the new snapshot request.
                entries = [dict(self.job, meta=dict(id='old-job'))]
                if self.polls >= self.publish_after:
                    entries.append(self.job)
                return web.json_response(entries)
        elif request.method == 'POST':
            if path == '/rollouts/preflight':
                return web.json_response(dict(preflight_id='job', status='queued'), status=202)
            if path in ('/rollouts/preview', '/rollouts/execute'):
                return web.json_response(dict(certificate_id=payload['certificate_id']), status=202)
            if path == '/action':
                return web.json_response(dict(accepted=True, on=True, state='starting'))
            if path == '/camera/snapshot':
                metadata = dict(self.camera_snapshot_metadata, label=payload.get('label', ''))
                return web.json_response(dict(name='board photo', metadata=metadata))
            if path in ('/session/start', '/session/stop'):
                return web.json_response(dict(state=self.state))
            if path == '/snapshot':
                return web.json_response(dict(snapshot=dict(id='new-job'), state=self.state))
        raise AssertionError(f'Unexpected HTTP request: {request.method} {path}')


@asynccontextmanager
async def connected(platform=None, *, stdio=False, declarations=TOOLS):
    platform = platform or Platform()
    app = web.Application()
    app.router.add_route('*', '/api/v1/{path:.*}', platform.handle)
    async with TestServer(app, host='127.0.0.1') as http_server:
        url = str(http_server.make_url('/')).rstrip('/')
        assert http_server.port != 8780
        if stdio:
            parameters = StdioServerParameters(command=sys.executable,
                args=['-m', 'dexstation.mcp', '--url', url],
                env=dict(PYTHONPATH=str(ROOT/'src')))
            async with stdio_client(parameters) as (reader, writer):
                async with ClientSession(reader, writer) as session:
                    await session.initialize()
                    yield platform, session
        else:
            async with httpx.AsyncClient(timeout=2, trust_env=False) as http:
                adapter = Adapter(url, http, snapshot_timeout_s=.05, poll_interval_s=.001)
                async with create_connected_server_and_client_session(create_server(adapter, declarations)) as session:
                    yield platform, session


def test_each_tool_mapping_and_headers_over_stdio():
    async def run():
        async with connected(stdio=True) as (platform, session):
            async def call(name, arguments=None):
                reply = await session.call_tool(name, arguments or {})
                assert not reply.isError, reply
                return reply
            summary = value(await call('status'))
            assert summary == {key: platform.state[key] for key in SUMMARY_FIELDS}
            assert value(await call('status', dict(fields=['recent_control_events', 'service_code']))) == {
                key: platform.state[key] for key in ('recent_control_events', 'service_code')}
            assert value(await call('status', dict(fields=[]))) == {}
            assert value(await call('list_topics')) == platform.topics
            assert value(await call('read_topic', dict(name='task/height'))) == platform.topic
            assert value(await call('config')) == platform.config
            assert value(await call('config', dict(section='mechanics'))) == platform.config['mechanics']
            start = dict(task='empty', source='replay', seed=7, duration_s=2.5,
                         replay='existing/states.npz', autopilot_tasks='existing/tasks.json')
            assert value(await call('start_sim_session', start)) == dict(state=platform.state)
            await call('start_sim_session', dict(source='autopilot'))
            await call('stop_session')
            frame = await call('camera_frame')
            assert isinstance(frame.content[1], types.ImageContent)
            assert frame.content[1].mimeType == 'image/jpeg'
            assert base64.b64decode(frame.content[1].data) == b'canned-jpeg'
            photo = await call('camera_frame', dict(source='real', camera_name='camera_3'))
            assert photo.content[1].mimeType == 'image/png'
            assert base64.b64decode(photo.content[1].data) == PNG
            await call('camera_frame', dict(source='real', photo='first photo'))
            snapshot = await call('sim_snapshot', dict(cameras=['aux_table']))
            assert value(snapshot) == dict(snapshot=platform.job, image_files=['aux_table.png'])
            assert len(snapshot.content) == 2 and snapshot.content[1].mimeType == 'image/png'
            assert base64.b64decode(snapshot.content[1].data) == PNG
            assert value(await call('list_snapshots'))[-1] == platform.job
            assert value(await call('list_camera_photos', dict(camera_name='camera_3'))) == platform.photos
            assert value(await call('recent_events', dict(n=2))) == platform.state['recent_control_events'][-2:]
            assert value(await call('recent_events', dict(n=0))) == []
            assert value(await call('recent_events')) == platform.state['recent_control_events']
            declarations = value(await call('list_capabilities'))
            assert {item['name'] for item in declarations} == {item.name for item in TOOLS}
            writes = [item for item in platform.requests if item['method'] == 'POST']
            assert [(item['path'], item['payload']) for item in writes] == [
                ('/session/start', start), ('/session/start', dict(source='autopilot')),
                ('/session/stop', {}), ('/snapshot', dict(delay_s=0))]
            assert all(item['client'] == 'mcp' for item in writes)
            assert all(item['client'] == 'mcp' for item in platform.requests if item['method'] == 'GET')
            photos = [item for item in platform.requests if item['path'] == '/camera/photos/first photo.png']
            assert photos[0]['params'] == dict(camera_name='camera_3')
            assert photos[1]['params'] == {}
            assert any(item['path'] == '/snapshots/2026-01-01/capture/aux_table.png' for item in platform.requests)
            assert not any(item['path'].endswith('/camera_3.png') for item in platform.requests)
    asyncio.run(run())


def test_real_camera_tools_declare_modes_and_effects():
    async def run():
        async with connected() as (platform, session):
            tools = {tool.name: tool for tool in (await session.list_tools()).tools}
            capabilities = {entry['name']: entry
                            for entry in value(await session.call_tool('list_capabilities', {}))}
            for name, modes, effect, required in (
                ('list_cameras', BOTH, 'read', []),
                ('camera_start', ('real_robot',), 'hardware', ['usb_port']),
                ('camera_snapshot', ('real_robot',), 'hardware', ['camera_name']),
            ):
                tool = tools[name]
                assert tool.inputSchema['required'] == required
                assert tool.annotations.readOnlyHint is (effect == 'read')
                assert 'Effect: ' + effect in tool.description
                assert 'Modes: ' + ', '.join(modes) in tool.description
                assert capabilities[name]['modes'] == list(modes)
                assert capabilities[name]['effect'] == effect
            assert 'starts a camera device' in tools['camera_start'].description.lower()

            for name, args in [('camera_start', dict(usb_port='2-1')),
                               ('camera_snapshot', dict(camera_name='cam_2_1'))]:
                platform.requests.clear()
                reply = await session.call_tool(name, args)
                assert not reply.isError and value(reply)['performed'] is False
                assert [request['path'] for request in platform.requests] == ['/status']
    asyncio.run(run())


def test_real_camera_tools_request_mapping_and_content():
    async def run():
        async with connected() as (platform, session):
            async def call(name, arguments=None):
                response = await session.call_tool(name, arguments or {})
                assert not response.isError, response
                return response

            assert value(await call('list_cameras')) == platform.cameras
            assert platform.requests[-1] == dict(method='GET', path='/cameras', payload=None,
                                                 client='mcp', params={})
            platform.state['mode'] = 'real_robot'
            assert value(await call('list_cameras')) == platform.cameras
            assert value(await call('camera_start', dict(usb_port='2-1')))['state'] == 'starting'
            assert platform.requests[-1] == dict(method='POST', path='/action', client='mcp', params={},
                payload=dict(action='camera.set', params=dict(usb_port='2-1', on=True)))

            target = dict(camera_name='cam_2_1')
            frame = await call('camera_frame', target)
            assert frame.content[1].mimeType == 'image/jpeg'
            assert platform.requests[-1]['path'] == '/camera/preview.jpg'
            assert platform.requests[-1]['params'] == target

            for label in ({}, dict(label='checkerboard')):
                shot = await call('camera_snapshot', dict(target, **label))
                assert value(shot) == dict(platform.camera_snapshot_metadata, label=label.get('label', ''))
                image = shot.content[1]
                assert isinstance(image, types.ImageContent) and image.mimeType == 'image/png'
                assert base64.b64decode(image.data) == PNG
                assert platform.requests[-2:] == [
                    dict(method='POST', path='/camera/snapshot', client='mcp', params=target, payload=label),
                    dict(method='GET', path='/camera/photos/board photo.png', client='mcp', params=target, payload=None),
                ]

            problem = dict(error_code='camera_busy', message='Start preview first.')
            platform.errors['POST', '/camera/snapshot'] = (409, problem)
            reply = await session.call_tool('camera_snapshot', target)
            assert reply.isError and value(reply) == problem
            assert platform.requests[-1]['path'] == '/camera/snapshot'
    asyncio.run(run())


def test_registry_descriptions_and_capabilities():
    async def run():
        async with connected() as (platform, session):
            listed = (await session.list_tools()).tools
            declarations = value(await session.call_tool('list_capabilities', {}))
            assert declarations == [item.capability() for item in TOOLS]
            assert len(listed) == len(TOOLS) == 20
            for tool, declaration in zip(listed, TOOLS):
                assert tool.name == declaration.name
                assert declaration.purpose in tool.description
                assert f'Effect: {declaration.effect}' in tool.description
                assert all(mode in tool.description for mode in declaration.modes)
                exceptions = {'rollout_preflight': BOTH, 'measured_arm_joints': ('real_robot',)}
                assert declaration.modes == exceptions.get(declaration.name, {
                    'read': BOTH, 'sim_write': ('simulation',), 'hardware': ('real_robot',),
                }[declaration.effect])
                assert tool.annotations.readOnlyHint == (declaration.effect == 'read')
    asyncio.run(run())


@pytest.mark.parametrize('tool,arguments', [
    ('start_sim_session', dict(source='replay')), ('stop_session', {}), ('sim_snapshot', {})])
def test_mode_mismatch_only_reads_status(tool, arguments):
    async def run():
        platform = Platform()
        platform.state['mode'] = 'real_robot'
        async with connected(platform) as (_, session):
            reply = await session.call_tool(tool, arguments)
            assert not reply.isError
            assert value(reply) == dict(mode='real_robot', modes=['simulation'], tool=tool, performed=False)
            assert [(item['method'], item['path']) for item in platform.requests] == [('GET', '/status')]
    asyncio.run(run())


def test_mode_gate_uses_declaration_and_refreshes_status():
    async def run():
        declarations = tuple(replace(item, modes=('real_robot',)) if item.name == 'config' else item for item in TOOLS)
        async with connected(declarations=declarations) as (platform, session):
            assert value(await session.call_tool('config', {}))['performed'] is False
            assert len(platform.requests) == 1
            platform.state['mode'] = 'real_robot'
            assert value(await session.call_tool('config', {})) == platform.config
            assert [item['path'] for item in platform.requests] == ['/status', '/status', '/config']
    asyncio.run(run())


def test_all_reads_work_in_real_robot_mode_without_starting_devices():
    async def run():
        platform = Platform()
        platform.state['mode'] = 'real_robot'
        async with connected(platform) as (_, session):
            for declaration in TOOLS:
                if declaration.effect == 'read':
                    args = {'name': platform.topic['name']} if declaration.name == 'read_topic' else {}
                    reply = await session.call_tool(declaration.name, args)
                    assert not reply.isError, reply
            assert all(item['method'] == 'GET' for item in platform.requests)
    asyncio.run(run())


@pytest.mark.parametrize('tool,arguments,method,path', [
    ('start_sim_session', dict(source='replay'), 'POST', '/session/start'),
    ('stop_session', {}, 'POST', '/session/stop'),
    ('sim_snapshot', {}, 'POST', '/snapshot'),
    ('camera_frame', {}, 'GET', '/camera/preview.jpg'),
    ('config', {}, 'GET', '/config'),
    ('list_snapshots', {}, 'GET', '/snapshots'),
    ('list_camera_photos', {}, 'GET', '/camera/photos'),
    ('status', {}, 'GET', '/status'),
])
def test_platform_errors_pass_through_without_retries(tool, arguments, method, path):
    async def run():
        platform = Platform()
        body = dict(error_code='platform_error', message='原始 message: camera not running.', extra=dict(detail='unchanged'))
        platform.errors[(method, path)] = (409, body)
        if tool == 'camera_frame':
            platform.state['mode'] = 'real_robot'
        async with connected(platform) as (_, session):
            reply = await session.call_tool(tool, arguments)
            assert reply.isError and value(reply) == body
            assert sum(item['method'] == method and item['path'] == path for item in platform.requests) == 1
            assert sum(item['method'] == 'POST' for item in platform.requests) <= 1
    asyncio.run(run())


@pytest.mark.parametrize('outcome', ['failed', 'cancelled', 'timeout'])
def test_snapshot_terminal_states_do_not_resubmit(outcome):
    async def run():
        platform = Platform()
        platform.publish_after = float('inf')
        platform.state['scene_snapshot'] = dict(state=outcome, error='render message')
        async with connected(platform) as (_, session):
            reply = await session.call_tool('sim_snapshot', {})
            assert reply.isError
            if outcome == 'timeout':
                assert value(reply)['error_code'] == 'adapter_snapshot_timeout'
            else:
                assert value(reply) == dict(snapshot=platform.state['scene_snapshot'], id='new-job')
            assert sum(item['method'] == 'POST' for item in platform.requests) == 1
            assert not any(item['path'].endswith('.png') for item in platform.requests)
    asyncio.run(run())


def test_snapshot_default_returns_all_images_with_metadata():
    async def run():
        async with connected() as (platform, session):
            reply = await session.call_tool('sim_snapshot', {})
            assert not reply.isError
            assert value(reply)['image_files'] == ['camera_3.png', 'aux_table.png']
            assert len(reply.content) == 3
            assert value(reply)['snapshot']['meta']['id'] == 'new-job'
    asyncio.run(run())


def test_invalid_arguments_never_reach_http():
    async def run():
        async with connected() as (platform, session):
            for tool, arguments in [('start_sim_session', {}), ('recent_events', dict(n=-1)),
                                    ('camera_frame', dict(source='start')), ('stop_session', dict(mode='real_robot'))]:
                assert (await session.call_tool(tool, arguments)).isError
            assert not platform.requests
    asyncio.run(run())


def test_missing_images_are_explicit_errors_without_device_writes():
    async def run():
        async with connected() as (platform, session):
            platform.photos = []
            reply = await session.call_tool('camera_frame', dict(source='real'))
            assert reply.isError and value(reply)['error_code'] == 'adapter_no_camera_photos'
            assert all(item['method'] == 'GET' for item in platform.requests)
            reply = await session.call_tool('sim_snapshot', dict(cameras=['unknown']))
            assert reply.isError and value(reply)['error_code'] == 'adapter_no_snapshot_images'
            assert value(reply)['snapshot']['meta']['id'] == 'new-job'
            assert sum(item['method'] == 'POST' for item in platform.requests) == 1
    asyncio.run(run())


def test_transport_timeout_never_retries_a_write():
    async def run():
        calls = []
        async def handler(request):
            calls.append(request)
            if request.method == 'GET':
                return httpx.Response(200, json=dict(mode='simulation'))
            raise httpx.ReadTimeout('write outcome unknown', request=request)
        async with httpx.AsyncClient(transport=httpx.MockTransport(handler)) as http:
            server = create_server(Adapter('http://fixture.invalid', http))
            async with create_connected_server_and_client_session(server) as session:
                reply = await session.call_tool('stop_session', {})
                assert reply.isError
                assert value(reply) == dict(error_code='adapter_transport_error', message='write outcome unknown')
        assert [request.method for request in calls] == ['GET', 'POST']
        assert calls[-1].headers['X-Dexstation-Client'] == 'mcp'
    asyncio.run(run())


def test_adapter_imports_only_contracts_from_platform():
    script = '''
import importlib.abc
import sys
class ContractOnly(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.startswith('dexstation.') and not fullname.startswith(('dexstation.mcp', 'dexstation.contracts')):
            raise AssertionError('Platform implementation import: ' + fullname)
sys.meta_path.insert(0, ContractOnly())
import dexstation.mcp.__main__
from dexstation.mcp.server import Adapter, create_server
'''
    process = subprocess.run([sys.executable, '-c', script], cwd=ROOT,
        env=dict(os.environ, PYTHONPATH=str(ROOT/'src')), capture_output=True, text=True, timeout=15)
    assert process.returncode == 0, process.stdout + process.stderr


def test_rollout_tools_use_platform_http_over_stdio():
    async def run():
        async with connected(stdio=True) as (platform, session):
            result = await session.call_tool('rollout_preflight', dict(rollout={}, start_pose_rad={}))
            assert value(result)['certificate']['certificate_id'] == 'cert'
            assert [(r['method'], r['path']) for r in platform.requests] == [
                ('GET', '/status'), ('POST', '/rollouts/preflight'), ('GET', '/rollouts/preflight/job')]
            assert value(await session.call_tool('rollout_preview', dict(certificate_id='cert'))) == dict(certificate_id='cert')
            platform.state['mode'] = 'real_robot'
            assert value(await session.call_tool('measured_arm_joints', {})) == dict(arms={})
            assert value(await session.call_tool('rollout_execute', dict(certificate_id='cert'))) == dict(certificate_id='cert')
            assert not (await session.call_tool('stop_real_session', {})).isError
            assert platform.requests[-1]['path'] == '/session/stop'
            assert all(entry['client'] == 'mcp' for entry in platform.requests)
    asyncio.run(run())
