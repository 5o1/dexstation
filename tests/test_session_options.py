"""Accepted settings survive worker packets and reach every HTTP client."""
import asyncio
import json
import queue
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest
from aiohttp.test_utils import TestClient, TestServer

from dexstation.server import app as server


def manager_with_fake_worker(tmp_path):
    manager = server.SessionManager(tmp_path, default_values={'backend':'sapien', 'source':'ros2', 'rate_hz':60})
    class Worker:
        exitcode = 0
        alive = False
        def start(self): self.alive = True
        def is_alive(self): return self.alive
        def join(self, timeout):
            self.alive = False;manager.latest['session_state'] = 'stopped'
    manager.ctx = SimpleNamespace(Queue=lambda **kw: queue.Queue(), Event=threading.Event,
                                  Process=lambda **kw: Worker())
    return manager


def test_external_start_and_new_page_share_accepted_session_options(tmp_path):
    async def scenario():
        from dexstation.runtime.plugins import activate_task
        activate_task('xbox_gamepad_v3_4')
        task_set = server.task_set_files('xbox_gamepad_v3_4', 'ik_autopilot')[0]
        manager = manager_with_fake_worker(tmp_path)
        app = server.make_app(manager, frame_provider=lambda: {})
        async with TestClient(TestServer(app)) as browser:
            assert (await (await browser.get('/api/v1/status')).json())['session_options'] is None
            response = await browser.post('/api/v1/session/start', headers={'X-Dexstation-Client':'other-client'},
                json={'source':'ik_autopilot', 'task':'xbox_gamepad_v3_4', 'autopilot_tasks':task_set,
                      'duration_s':125, 'seed':23, 'arm_startup':'none', 'diagnostics':True})
            assert response.status == 200, await response.text()
            options = (await response.json())['state']['session_options']
            assert options == dict(backend='sapien', source='ik_autopilot', task='xbox_gamepad_v3_4',
                workbench=manager.default_values.get('workbench', server.defaults()['workbench']),
                scene_variant='full', seed=23, rate_hz=60, replay=None, loop_replay=False,
                autopilot_tasks=task_set, motion_profile=server.defaults()['motion_profile'],
                retarget='manus_anatomical', duration=125., arm_startup='none', ros_topic_prefix='',
                diagnostics=True, episode=None, clock='lockstep')
            # A worker status packet has no options: the manager retains the authoritative snapshot.
            progress = {'opaque': ['unchanged', 17]}
            manager.latest = dict(session_state='running', autopilot=progress)
            manager.default_values['source'] = 'udp'
            state = await (await browser.get('/api/v1/status')).json()
            assert state['session_options'] == options and state['autopilot'] == progress
            # A page opened after the external start gets the same accepted configuration.
            config = await (await browser.get('/api/v1/config')).json()
            assert config['state']['session_options'] == options
            assert config['defaults']['source'] == 'udp'
            assert config['session_option_declarations']['clock'] == {
                'modes':['simulation'], 'values':['lockstep','realtime']}
            assert config['main_view_renderer'] == server.site_value('operator.main_view_renderer')
            assert config['source_defaults']['udp']['clock'] == 'realtime'
            assert config['source_defaults']['ik_autopilot']['clock'] == 'lockstep'
            manager.latest['session_state'] = 'stopping'
            assert manager.refresh()['session_options'] == options
            response = await browser.post('/api/v1/session/stop', json={}, headers={'X-Dexstation-Client':'other-client'})
            assert response.status == 200 and (await response.json())['state']['session_options'] is None
    asyncio.run(scenario())


def test_resolved_replay_options_and_failed_start_do_not_publish_requests(tmp_path):
    root = tmp_path/'episode';(root/'workbench').mkdir(parents=True)
    (root/'episode.json').write_text(json.dumps(dict(backend_name='sapien', scene_variant='full', fps=50,
        rows=100, identity={'task':{'id':'empty'}})))
    (root/'workbench/meta.json').write_text('{}')
    resolved = server.resolve_start_options({'episode':'saved', 'source':'udp', 'duration_s':999,
        'loop_replay':True}, episode=lambda identifier: root)
    assert resolved.source == 'replay' and resolved.replay == root
    assert resolved.clock == 'lockstep'
    assert resolved.duration == 2 and resolved.rate_hz == 50 and resolved.loop_replay is False
    manager = manager_with_fake_worker(tmp_path/'failed')
    manager.ctx.Process = lambda **kw: SimpleNamespace(start=lambda: (_ for _ in ()).throw(RuntimeError('spawn failed')),
                                                      is_alive=lambda:False, exitcode=1)
    with pytest.raises(RuntimeError, match='spawn failed'):
        asyncio.run(manager.start({'source':'udp', 'seed':1}))
    assert manager.refresh()['session_options'] is None


def test_http_schema_accepts_complete_options_and_rejects_bad_types():
    from helpers import ROOT, _minimal_validate, ContractValidationError
    schema = json.loads((ROOT/'src/dexstation/contracts/schemas/http.schema.json').read_text())
    model = {'$ref':'#/$defs/session_options'}
    options = server.describe_session_options(server.resolve_start_options({'source':'udp'}))
    _minimal_validate(None, model, root=schema)
    _minimal_validate(options, model, root=schema)
    with pytest.raises(ContractValidationError):
        _minimal_validate(dict(options, loop_replay='yes'), model, root=schema)


def test_legacy_realtime_request_selects_lockstep_and_reports_deprecation():
    resolved = server.resolve_start_options({'source':'udp', 'realtime':True})
    accepted = server.describe_session_options(resolved)
    assert accepted['clock'] == 'lockstep'
    assert 'deprecated' in accepted['clock_deprecation']
    assert server.resolve_start_options({'source':'udp', 'realtime':False}).clock == 'lockstep'
    assert server.resolve_start_options({'source':'udp', 'clock':'realtime', 'realtime':True}).clock == 'realtime'
    assert server.resolve_start_options({'source':'udp'}).clock == 'realtime'
    with pytest.raises(ValueError, match='lockstep or realtime'):
        server.resolve_start_options({'source':'udp', 'clock':'paced'})


def test_source_time_domain_and_session_clock_can_be_declared_independently():
    from dexstation.inputs.registry import SourceCapabilities, resolve_clock

    source = SourceCapabilities(clock='wall', default_clock='lockstep')
    assert resolve_clock(source, 'simulation') == ('lockstep', None)
    assert resolve_clock(source, 'real_robot') == ('realtime', None)
    with pytest.raises(ValueError, match='fixed to realtime'):
        resolve_clock(source, 'real_robot', 'lockstep')
