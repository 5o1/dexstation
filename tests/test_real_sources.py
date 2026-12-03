"""Mode admission is checked before creating a controller or input process."""
import asyncio
from dataclasses import replace
from types import SimpleNamespace

import pytest
from aiohttp.test_utils import TestClient, TestServer

from dexstation.inputs import registry as sources
from dexstation.server import app as server
from dexstation.server.modes import Mode


REAL_SOURCES = ['ros2', 'replay', 'udp', 'qte']


def test_real_catalog_uses_explicit_modes(monkeypatch):
    sources.source_entries()
    entry = sources.SourceEntry('sim_only', lambda ctx: None, modes=('simulation',))
    monkeypatch.setitem(sources._ENTRIES, entry.name, entry)
    assert list(sources.source_names(api=True, mode='real_robot')) == REAL_SOURCES
    assert 'sim_only' in sources.source_names(mode='simulation')
    assert 'ik_autopilot' not in sources.source_names(mode='real_robot')
    assert sources.get_source('ik_autopilot').modes == ('simulation',)
    assert sources.get_source('qte').modes == ('simulation', 'real_robot')


def test_source_modes_are_required():
    with pytest.raises(TypeError, match='modes'):
        sources.SourceEntry('example', lambda ctx: None)


def real_app(tmp_path, monkeypatch):
    from dexstation.backends import registry as backends
    from dexstation.config.service_defaults import configured_services
    monkeypatch.setitem(backends._ENTRIES, 'real', backends.BackendEntry('real', lambda *a: None, modes=('real_robot',)))
    spawned = []
    manager = server.SessionManager(tmp_path)
    def spawn(**kwargs):
        spawned.append(kwargs)
        raise AssertionError('Disallowed source reached controller creation')
    monkeypatch.setattr(manager.ctx, 'Process', spawn)
    def register(registry):
        async def start(params, client):
            return await manager.start(dict(params, backend='real'))
        registry.register(Mode('real_robot', 'Real robot', actions={'session.start': start}))
    services = replace(configured_services(), register_modes=register)
    app = server.make_app(manager, services=services)
    monkeypatch.setattr(server, 'compose_options', lambda options: SimpleNamespace(task={'id': options.task}))
    monkeypatch.setattr(server, 'TaskRuntime', lambda scene: None)
    monkeypatch.setattr('dexstation.runtime.controller.validate_initial_state', lambda scene: {'checked': False})
    return app, manager, spawned


def test_api_refuses_real_autopilot_before_spawning(tmp_path, monkeypatch):
    async def run():
        app, manager, spawned = real_app(tmp_path, monkeypatch)
        async with TestClient(TestServer(app), headers={'X-Dexstation-Client': 'real-sources-test'}) as client:
            response = await client.post('/api/v1/mode/switch', json={'mode': 'real_robot'})
            assert response.status == 200
            for endpoint, body in (
                ('session/start', {'source': 'ik_autopilot', 'task': 'xbox_gamepad_v3_4'}),
                ('action', {'action': 'session.start', 'params': {'source': 'ik_autopilot', 'task': 'xbox_gamepad_v3_4'}}),
            ):
                response = await client.post('/api/v1/' + endpoint, json=body)
                result = await response.json()
                assert response.status == 400, result
                assert result['error_code'] == 'source_mode_incompatible', result
                assert 'ik_autopilot' in result['message'] and 'real_robot' in result['message']
                assert spawned == [] and manager.worker is None
    asyncio.run(run())


@pytest.mark.parametrize('mode', ['real_robot', 'simulation'])
def test_api_catalog_by_mode(tmp_path, monkeypatch, mode):
    async def run():
        app, _, _ = real_app(tmp_path, monkeypatch)
        async with TestClient(TestServer(app), headers={'X-Dexstation-Client': 'real-sources-test'}) as client:
            await client.post('/api/v1/mode/switch', json={'mode': mode})
            result = await (await client.get('/api/v1/config')).json()
            assert result['sources_by_mode']['real_robot'] == REAL_SOURCES
            assert 'ik_autopilot' in result['sources_by_mode']['simulation']
            assert result['sources'] == result['sources_by_mode'][mode]
    asyncio.run(run())


def test_controller_refuses_source_before_construction(tmp_path, monkeypatch):
    from dexstation.backends import registry as backends
    from dexstation.runtime.controller import CollectionController, CollectionOptions
    monkeypatch.setitem(backends._ENTRIES, 'real', backends.BackendEntry('real', lambda *a: pytest.fail('backend constructed'), modes=('real_robot',)))
    with pytest.raises(sources.SourceModeError, match='ik_autopilot.*real_robot'):
        CollectionController(CollectionOptions('real', 'ik_autopilot', tmp_path, None))


def test_invalid_source_mode_declarations_are_rejected():
    entry = sources.SourceEntry('example', lambda ctx: None, modes=('simulation',))
    for modes in (None, (), 'real_robot', ('',), (1,)):
        with pytest.raises(ValueError, match='source modes'):
            sources.validate_source_entry(replace(entry, modes=modes))
