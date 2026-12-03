"""Accepted settings survive worker packets and reach every HTTP client."""
import asyncio
import json
import queue
import threading
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import pytest
from aiohttp.test_utils import TestClient, TestServer

from dexstation.server import app as server
from fixtures.task_options_fixture import DECLARATIONS, SOURCE, TASK, register_fixture
from helpers import ContractValidationError, _minimal_validate, load_schema, validate_instance
from test_session_compose import simulated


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
                diagnostics=True, episode=None, clock='lockstep', task_options={})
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


@pytest.fixture
def options_task(tmp_path, monkeypatch):
    from dexstation.inputs import registry
    from dexstation.runtime import plugins

    registry.source_names()
    monkeypatch.setattr(plugins, '_TASKS', dict(plugins._TASKS))
    monkeypatch.setattr(registry, '_ENTRIES', dict(registry._ENTRIES))
    directory = tmp_path / 'fixture'
    register_fixture(directory)
    return directory


def test_task_option_declaration_schema(options_task):
    profile = json.loads((options_task / 'task.json').read_text())
    schema = load_schema('task')
    validate_instance(profile, schema)
    for name, changes in [
        ('bad-name', {}),
        ('strategy', {'values': []}),
        ('strategy', {'modes': ['unknown']}),
        ('strategy', {'sources': []}),
        ('attempts', {'default': False}),
        ('gain', {'minimum': 'zero'}),
        ('enabled', {'values': [True, False]}),
    ]:
        option = dict(DECLARATIONS.get(name, DECLARATIONS['strategy']), **changes)
        with pytest.raises(ContractValidationError):
            validate_instance(dict(profile, session_options={name: option}), schema)
    for required in ['values', 'default', 'sources', 'modes', 'label']:
        option = dict(DECLARATIONS['strategy'])
        del option[required]
        with pytest.raises(ContractValidationError):
            validate_instance(dict(profile, session_options={'strategy': option}), schema)


@pytest.mark.parametrize('name,changes,message', [
    ('backend', {}, 'reserved by the session API'),
    ('strategy', {'sources': ['unknown_source']}, 'unknown source IDs'),
    ('strategy', {'default': 'unknown'}, 'invalid choice'),
    ('attempts', {'default': 9}, 'number outside range'),
    ('gain', {'minimum': 2, 'maximum': 1}, 'number outside range'),
])
def test_task_option_semantic_validation(name, changes, message):
    from dexstation.contracts.session_options import validate_task_options

    option = dict(DECLARATIONS.get(name, DECLARATIONS['strategy']), **changes)
    with pytest.raises(ValueError, match=message):
        validate_task_options({name: option}, sources={SOURCE, 'udp'})


def test_task_options_api_accepts_values_fills_defaults_and_rejects_invalid_requests(options_task, tmp_path):
    async def scenario():
        manager = manager_with_fake_worker(tmp_path)
        headers = {'X-Dexstation-Client': 'test'}
        async with TestClient(TestServer(server.make_app(manager, frame_provider=lambda: {}))) as browser:
            config = await (await browser.get('/api/v1/config')).json()
            assert next(task for task in config['tasks'] if task['id'] == TASK)['session_options'] == DECLARATIONS
            for submitted, message in [
                ([], 'task_options must be an object'),
                (None, 'task_options must be an object'),
                ({'unknown': 1}, "Unknown task option 'unknown'"),
                ({'strategy': 'unknown'}, 'invalid choice'),
                ({'attempts': True}, 'expected integer'),
                ({'attempts': 6}, 'number outside range'),
                ({'attempts': 10**400}, 'number outside range'),
                ({'gain': '0.2'}, 'expected number'),
                ({'enabled': 1}, 'expected boolean'),
                ({'annotation': 1}, 'expected string'),
                ({'alternate': False}, 'does not apply to source'),
                ({'physical': False}, "in mode 'simulation'"),
            ]:
                response = await browser.post('/api/v1/session/start', headers=headers,
                    json=dict(task=TASK, source=SOURCE, task_options=submitted))
                assert response.status == 400, await response.text()
                body = await response.json()
                assert message in body.get('error', body.get('message', '')), body
            submitted = dict(strategy='quick', gain=0, annotation='test', enabled=True)
            response = await browser.post('/api/v1/session/start', headers=headers,
                json=dict(task=TASK, source=SOURCE, task_options=submitted))
            assert response.status == 200, await response.text()
            expected = dict(submitted, attempts=2)
            assert (await response.json())['state']['session_options']['task_options'] == expected
            status = await (await browser.get('/api/v1/status')).json()
            assert status['session_options']['task_options'] == expected
            await browser.post('/api/v1/session/stop', headers=headers, json={})
            response = await browser.post('/api/v1/session/start', headers=headers,
                json=dict(task=TASK, source='udp'))
            assert response.status == 200, await response.text()
            assert (await response.json())['state']['session_options']['task_options'] == {'alternate': True}
    asyncio.run(scenario())


def test_task_options_reach_source_and_task_context_and_episode(options_task, simulated, tmp_path):
    from dexstation.runtime.controller import CollectionController

    output = tmp_path / 'session'
    options = server.resolve_start_options(dict(task=TASK, source=SOURCE, duration_s=0.06, rate_hz=50,
                                                task_options={'strategy': 'quick'}), output=output)
    options.view = False
    options.record = True
    expected = deepcopy(options.task_options)
    collection = CollectionController(options)
    assert collection.run()['ticks'] == 3
    assert collection.source.status_fields()['fixture_source_options'] == expected
    assert collection.task_runtime.action('echo_options', {}) == expected
    manifest = json.loads((output / 'episode-000000/episode.json').read_text())
    assert manifest['session']['task_options'] == expected
    schema = load_schema('episode')
    _minimal_validate(manifest['session'], schema['properties']['session'], root=schema)
