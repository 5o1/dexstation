import asyncio
import json

import numpy as np
import pytest
from aiohttp.test_utils import TestClient, TestServer

from dexstation.control.arm_init import solve_arm_init
from dexstation.runtime.controller import CollectionController, CollectionOptions
from dexstation.server import app as server
from helpers import bench_directory
from test_session_options import manager_with_fake_worker


@pytest.mark.parametrize('running', [False, True])
def test_two_init_clicks_use_one_session_with_the_selected_task(tmp_path, running):
    async def scenario():
        manager = manager_with_fake_worker(tmp_path)
        settings = dict(source='udp', task='xbox_gamepad_v3_4',
                        workbench=server.DEFAULT_WORKBENCH)
        async with TestClient(TestServer(server.make_app(manager, frame_provider=lambda: {})),
                              headers={'X-Dexstation-Client': 'test'}) as client:
            if running:
                response = await client.post('/api/v1/session/start', json=settings)
                assert response.status == 200, await response.text()
            worker = manager.worker
            first, second = await asyncio.gather(
                client.post('/api/v1/arms/init', json={'side': 'left', 'session': settings}),
                client.post('/api/v1/hands/init', json={'side': 'right', 'session': settings}))
            assert first.status == second.status == 202, (await first.text(), await second.text())
            a, b = await first.json(), await second.json()
            assert a['session_id'] == b['session_id'] == manager.output.name
            if running:
                assert manager.worker is worker
            for reply in (a, b):
                state = reply['state']
                assert state['task']['id'] == settings['task']
                assert state['workbench']['name'] == settings['workbench']
                assert state['session_options']['source'] == 'udp'
                assert state['session_options']['duration'] is None
                assert state['recording_status']['state'] == 'idle'
            events = [manager.controls.get_nowait(), manager.controls.get_nowait()]
            assert {tuple(event['parts']) for event in events} == {('left_arm',), ('right_hand',)}
            assert all(event['action'] == 'init' for event in events)
            assert manager.controls.empty()

    asyncio.run(scenario())


def test_simulation_initializes_two_parts_in_one_recorded_session(tmp_path):
    pytest.importorskip('sapien')
    output = tmp_path / 'in-session-init'
    options = CollectionOptions('sapien', 'udp', output, 10.5, workbench=str(bench_directory()),
                                task='empty', rate_hz=20, udp_port=0, clock='lockstep', record=True)
    snapshots = []
    controller = CollectionController(options, publish=snapshots.append)
    controller.controls.put(dict(action='init', parts=['left_arm', 'right_hand']))
    controller.run()

    row = controller.last_row
    assert row['sim_time_s'] == pytest.approx(10.5)
    counts = row['commands']['right_hand']['motor_positions']
    assert (counts[0], counts[5], counts[10], counts[15]) == (162, 113, 255, 194)
    assert row['commands']['left_hand'] is None
    goal = solve_arm_init(controller.scene.spec.left_arm, 'left')
    np.testing.assert_allclose(controller.backend.applied_reference['left_arm'], goal, atol=1e-9)
    assert any(set(state['initializing']) == {'left_arm', 'right_hand'} for state in snapshots)
    assert all(not state['init_error'] for state in snapshots)
    assert snapshots[-1]['initializing'] == []
    episode, = output.glob('episode-*')
    events = [json.loads(line) for line in (episode / 'workbench/events.jsonl').read_text().splitlines()]
    init_events = [event['payload'] for event in events if event['kind'] == 'init']
    assert {(event['part'], event['phase']) for event in init_events} == {
        ('left_arm', 'start'), ('left_arm', 'end'), ('right_hand', 'start'), ('right_hand', 'end')}
    assert all(event['outcome'] == 'complete' for event in init_events if event['phase'] == 'end')
