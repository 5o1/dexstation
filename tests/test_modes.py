"""Mode ownership, transition barriers and action capability boundaries."""
import asyncio
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from dexstation.server.modes import Mode, ModeRegistry, SimulationMode


def test_core_render_fixture_covers_production_panes():
    from dexstation.runtime.plugins import CORE_PANES
    assert json.loads((Path(__file__).parent/'fixtures/core_panes.json').read_text()) == list(CORE_PANES)


def test_registry_status_and_duplicate():
    mode = Mode('first', 'First', {'parts.sync': False}, lambda: {'session_state': 'idle'})
    registry = ModeRegistry(mode)
    registry.register(Mode('second', 'Second', enabled=False))
    assert registry.status() == dict(session_state='idle', mode='first',
        modes=[dict(id='first', label='First', enabled=True), dict(id='second', label='Second', enabled=False)],
        capabilities={'parts.sync': False}, cameras=[])
    with pytest.raises(ValueError, match='Duplicate'):
        registry.register(mode)
    with pytest.raises(ValueError, match='unavailable'):
        asyncio.run(registry.switch('second'))


def test_switch_waits_for_stop_and_keeps_old_mode_on_failure():
    async def scenario():
        calls, release, entered = [], asyncio.Event(), asyncio.Event()
        class First(Mode):
            async def stop(self):
                calls.append('stop-enter');entered.set()
                await release.wait()
                if self.fail:
                    raise RuntimeError('release failed')
                calls.append('stop-return')
        class Second(Mode):
            async def start(self):
                calls.append('start')
        old, new = First('old', 'Old'), Second('new', 'New')
        registry = ModeRegistry(old);registry.register(new)
        old.fail = True
        switching = asyncio.create_task(registry.switch('new'))
        await entered.wait();await asyncio.sleep(0)
        assert calls == ['stop-enter'] and registry.active is old
        release.set()
        with pytest.raises(RuntimeError, match='release failed'):
            await switching
        assert registry.active is old and calls == ['stop-enter']
        old.fail = False
        await registry.switch('new')
        assert calls[-3:] == ['stop-enter', 'stop-return', 'start']
        assert registry.active is new
    asyncio.run(scenario())


def test_start_failure_releases_candidate_and_restores_old_activation():
    async def scenario():
        calls = []
        class Entry(Mode):
            async def start(self):
                calls.append(self.id+'.start')
                if self.id == 'new':
                    raise RuntimeError('start failed')
            async def stop(self):
                calls.append(self.id+'.stop')
        old, new = Entry('old', 'Old'), Entry('new', 'New')
        registry = ModeRegistry(old);registry.register(new)
        with pytest.raises(RuntimeError, match='start failed'):
            await registry.switch('new')
        assert registry.active is old
        assert calls == ['old.stop', 'new.start', 'new.stop', 'old.start']
    asyncio.run(scenario())


def test_capability_gated_actions_and_simulation_session_wrapper():
    async def scenario():
        calls = []
        async def start(values): calls.append(('start', values));return {'started': True}
        async def stop(client): calls.append(('stop', client));return {'stopped': True}
        async def command(event): calls.append(event);return {'accepted': True}
        session = SimpleNamespace(refresh=lambda: {'session_state': 'running', 'source': 'ros2'},
            active_options={}, start=start, stop=stop, command=command)
        sim = SimulationMode(session, ['camera_3']);registry = ModeRegistry(sim)
        for action in ('part.set', 'twin.set'):
            with pytest.raises(ValueError, match='Capability unavailable'):
                await registry.action(action, {'on': True})
        assert calls == []
        assert await registry.action('session.start', {'task': 'empty'}) == {'started': True}
        await registry.action('reset', {}, 'test')
        assert calls[-1] == dict(action='task-action', name='reset', params={}, client='test')
        await registry.action('session.stop', {}, 'test')
        assert calls[-1] == ('stop', 'test')
        state = registry.status()
        assert state['cameras'] == ['camera_3'] and state['capabilities']['recording']
        assert set(state['parts']) == {'left_arm', 'right_arm', 'left_hand', 'right_hand'}
        session.refresh = lambda: dict(session_state='running', signal_source='real_robot')
        assert not registry.status()['capabilities']['recording']
        assert registry.status()['capabilities']['input.feedback']
    asyncio.run(scenario())


def test_real_console_waits_for_live_input_and_preserves_device_faults():
    parts = dict(left_arm=dict(state='matching', reason='awaiting_input'),
                 right_arm=dict(state='error', reason='writer lost'),
                 left_hand=dict(state='following', reason='accepted_input'),
                 right_hand=dict(state='disconnected', reason='watchdog_stop'))
    state = dict(session_state='running', source='ros2', parts=parts,
                 input_health={'left_hand': {'age_s': .01}},
                 arm_following={'left': 'matching', 'right': 'error'})
    registry = ModeRegistry(Mode('simulation', 'Simulation'))
    registry.register(Mode('real_robot', 'Real robot', status_provider=lambda: state))
    asyncio.run(registry.switch('real_robot'))
    reported = registry.status()
    assert reported['parts'] == dict(parts, left_arm=dict(state='waiting', reason='awaiting_input'))
    assert reported['arm_following'] == dict(left='waiting', right='error')

    state['input_health']['left_hand'] = {'age_s': .3, 'warning': True}
    reported = registry.status()
    assert reported['parts'] == dict(parts, left_arm=dict(state='waiting', reason='awaiting_input'),
                                     left_hand=dict(state='waiting', reason='stale_input'))
    assert parts['left_hand']['state'] == 'following'
    state['source'] = 'replay'
    assert registry.status()['parts'] == parts


def test_http_mode_contract_switch_errors_and_actions(tmp_path):
    from dataclasses import replace
    from aiohttp.test_utils import TestClient, TestServer
    from dexstation.server.app import make_app, SessionManager

    async def scenario():
        calls = []
        class Other(Mode):
            async def start(self): calls.append('other.start')
        async def part(params, client):
            calls.append(('part', params, client));return dict(accepted=True)
        def register(registry):
            registry.register(Other('other', 'Other', {'parts.sync': True, 'recording': False},
                lambda: dict(session_state='running', recording_status=dict(state='idle')),
                {'part.set': part}))
        manager = SessionManager(tmp_path)
        app = make_app(manager, services=replace(manager.services, register_modes=register), frame_provider=lambda: {})
        fail = True
        async def stop(client='service'):
            calls.append('sim.stop')
            if fail: raise RuntimeError('release failed')
        manager.stop = stop
        async with TestClient(TestServer(app)) as client:
            headers = {'X-Dexstation-Client': 'mode-test'}
            response = await client.get('/api/v1/config');config = await response.json()
            assert config['mode'] == config['state']['mode'] == 'simulation'
            assert [mode['id'] for mode in config['modes']] == ['simulation', 'other']
            assert config['capabilities']['parts.sync'] is False
            response = await client.get('/api/v1/tasks/empty/cells')
            pane = next(p for p in (await response.json())['panes'] if p['id'] == 'sim_twin')
            assert pane['module'] == '/twin-panel.mjs' and pane['weight'] == 80
            response = await client.get(pane['module'])
            assert response.status == 200 and 'export function mount' in await response.text()
            response = await client.post('/api/v1/mode/switch', json={'mode': 'other'})
            assert response.status == 403 and calls == []
            response = await client.post('/api/v1/mode/switch', json={'mode': 'other'}, headers=headers)
            body = await response.json()
            assert response.status == 503 and body['state']['mode'] == 'simulation'
            assert calls == ['sim.stop']
            response = await client.post('/api/v1/action', json={'action': 'part.set', 'params': {'on': True}}, headers=headers)
            assert response.status == 400 and calls == ['sim.stop']
            fail = False
            response = await client.post('/api/v1/mode/switch', json={'mode': 'other'}, headers=headers)
            assert response.status == 200 and (await response.json())['state']['mode'] == 'other'
            assert calls[-2:] == ['sim.stop', 'other.start']
            response = await client.post('/api/v1/action', json={'action': 'part.set', 'params': {'on': True}}, headers=headers)
            assert response.status == 200 and (await response.json())['accepted']
            assert calls[-1] == ('part', {'on': True}, 'mode-test')
            response = await client.post('/api/v1/recording/start', json={}, headers=headers)
            assert response.status == 409 and (await response.json())['error_code'] == 'capability_unavailable'
    asyncio.run(scenario())


def test_config_and_camera_listings_use_declarations(tmp_path):
    from aiohttp.test_utils import TestClient, TestServer
    from dexstation.server.app import SessionManager, make_app

    from dexstation.server.handlers.state import APP_STATE

    async def scenario():
        manager = SessionManager(tmp_path, default_values={'task': 'xbox_gamepad_v3_4'})
        async with TestClient(TestServer(make_app(manager, frame_provider=lambda: {}))) as client:
            config = await (await client.get('/api/v1/config')).json()
            station = next(row for row in config['workbenches'] if row['id'] == 'ar5_08_g20_bench_bimanual')
            assert station == dict(id='ar5_08_g20_bench_bimanual', title='AR5 / G20 bimanual bench',
                version='2026-11-15', modes=['simulation', 'real_robot'], extends='ar5_08_l25_bench_bimanual',
                ancestors=['ar5_08_l25_bench_bimanual'])
            assert next(backend for backend in config['backends'] if backend['name'] == 'sapien')['modes'] == ['simulation']
            declarations = config['cameras']
            assert {row['name']: row['owner'] for row in declarations} == {
                'camera_3': 'workbench', 'cam_2_1': 'workbench', **dict.fromkeys(('face', 'back', 'left', 'right', 'table'), 'task')}
            assert config['state']['camera_declarations'] == declarations
            assert config['recording_cameras'] == ['camera_3']
            for path in ('/api/v1/cameras', '/api/v1/camera/status'):
                response = await client.get(path)
                assert response.status == 200
                assert (await response.json())['declared'] == declarations
            response = await client.get('/api/v1/tasks/xbox_gamepad_v3_4/cells')
            panes = (await response.json())['panes']
            assert {pane['camera']: pane['owner_id'] for pane in panes if pane.get('owner') == 'task'} == (
                dict.fromkeys(('face', 'back', 'left', 'right', 'table'), 'xbox_gamepad_v3_4'))
            from dexstation.profiles.task_objects import render_payload
            from dexstation.render.auxiliary_views import available_views
            scene = client.server.app[APP_STATE].scene
            assert {row['name'] for row in scene.camera_catalog} == {row['name'] for row in declarations}
            assert available_views(cfg={'runtime_scene': render_payload(scene)}) == ('face', 'back', 'left', 'right', 'table', 'cam_2_1')
    asyncio.run(scenario())
