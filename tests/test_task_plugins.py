"""Task discovery, controller integration and isolation without native physics."""
import asyncio
from dataclasses import replace
import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

from dexstation.runtime import plugins
from dexstation.runtime.plugins import TaskPlugin
from test_registries import entry_points, endpoint
from test_session_compose import simulated, SceneBackend, ComposedDesk


@pytest.fixture
def task_entries(entry_points, monkeypatch):
    plugins.task_plugins()
    monkeypatch.setattr(plugins, '_TASKS', dict(plugins._TASKS))
    monkeypatch.setattr(plugins, '_active_tasks', set(plugins._active_tasks))
    monkeypatch.setattr(plugins, '_discovered', plugins._discovered - {'dexstation.tasks'})
    return entry_points


def test_gamepad_registry_source_drives_controller_on_simulation_clock(simulated, monkeypatch, tmp_path):
    """Keep the actual source constructor, poll, event stream and observation loop.

    Only URDF numerical models/precomputed mode preparation use small stand-ins.
    This checks integration and scheduling, not IK accuracy or native dynamics.
    """
    from dexstation.runtime import controller
    from dexstation.task_plugins.xbox_gamepad_v3_4 import autopilot_source as source
    from dexstation.inputs.registry import get_source
    polls, batches = [], []
    monkeypatch.setattr(source, 'ArmModel', lambda spec, side: NS(
        home=np.array(getattr(spec, side+'_arm').home_q), hand_pose=lambda q: np.eye(4)))
    monkeypatch.setattr(source, 'HandModel', lambda spec, side: NS(fingers={}))
    def prepare(self, side, index, mode):
        target = self.arms[side].home + .2
        return dict(name=mode['name'], controls=set(self.controls), away={},
            descent=[target], retreat=[target], fingers=(), micro={}, play_q=target)
    monkeypatch.setattr(source.IkAutopilotSource, '_prepare_mode', prepare)
    original = source.IkAutopilotSource.poll
    def poll(self, now):
        polls.append(now)
        commands = original(self, now)
        batches.append(commands)
        return commands
    monkeypatch.setattr(source.IkAutopilotSource, 'poll', poll)
    tasks = plugins.task_plugin('xbox_gamepad_v3_4').task_sets('ik_autopilot')[0]
    options = controller.CollectionOptions('sapien', 'ik_autopilot', tmp_path/'run', .2,
        task='xbox_gamepad_v3_4', autopilot_tasks=Path(tasks), rate_hz=30, motion_profile='legacy', record=True)
    c = controller.CollectionController(options)
    assert c.run()['ticks'] == 6
    assert type(c.source) is source.IkAutopilotSource
    assert polls == pytest.approx([i/30 for i in range(6)])
    assert all(len(commands) == 4 for commands in batches)
    assert all(command.stamp == pytest.approx(t) for commands, t in zip(batches, polls) for command in commands)
    assert batches[-1][0].positions != batches[0][0].positions
    assert c.source.received_packets == 24
    assert c.backend.commands == batches[-1]
    assert c.status()['autopilot'] == c.source.autopilot_status()
    episode = tmp_path/'run/episode-000000'
    assert (episode/'task/xbox_gamepad_v3_4/meta.json').is_file()
    summary, results, false_events = plugins.task_plugin('xbox_gamepad_v3_4').evaluate(episode, tasks_path=tasks)
    assert results == false_events == []  # Short approach has no completed task to score.
    assert summary['tasks'] == 0


def external_profile(tmp_path, task_id):
    from dexstation.contracts.profiles import EMPTY_TASK
    data = json.loads(json.dumps(EMPTY_TASK))
    data.update(id=task_id, title='Lab task', cells=[dict(id='lab',title='Lab',module='web/lab.mjs')])
    root = tmp_path/task_id;root.mkdir()
    (root/'task.json').write_text(json.dumps(data))
    web = root/'web';web.mkdir()
    (web/'lab.mjs').write_text('export function mount(root, api) { root.textContent = "Lab cell"; }')
    return root, web


@pytest.mark.parametrize('declare_default', [True, False])
def test_autopilot_start_uses_task_declaration_or_sorted_fallback(
        task_entries, monkeypatch, tmp_path, declare_default):
    from dexstation.server.app import defaults, resolve_start_options

    task_id = 'xbox_gamepad_v3_4'
    entry = plugins.task_plugin(task_id)
    site = tmp_path / 'site.json'
    site.write_text(json.dumps({'collection': {'task': task_id, 'source': 'udp'}}))
    monkeypatch.setenv('DEXSTATION_SITE_CONFIG', str(site))
    directory = entry.data_directory
    expected = 'game_combos_v2.json'
    if not declare_default:
        profile = json.loads((entry.data_directory / 'task.json').read_text())
        profile['sources'][0].pop('default_task_set')
        (tmp_path / 'task.json').write_text(json.dumps(profile))
        (tmp_path / 'autopilot').mkdir()
        for task_set in entry.task_sets('ik_autopilot'):
            (tmp_path / 'autopilot' / Path(task_set).name).touch()
        plugins._TASKS[task_id] = replace(entry, data_directory=tmp_path)
        directory = tmp_path
        expected = 'game_combos_v1.json'
    result = defaults()
    assert result['task'] == task_id and result['source'] == 'udp'
    assert result['autopilot_tasks'] is None
    options = resolve_start_options({'task': task_id, 'source': 'ik_autopilot'})
    assert options.autopilot_tasks == directory / 'autopilot' / expected


@pytest.mark.parametrize('default_file, exists', [('unlisted.json', True), ('combo_missing.json', False)])
def test_task_registration_rejects_invalid_default_task_set(tmp_path, default_file, exists):
    root, web = external_profile(tmp_path, 'lab_task')
    profile_path = root / 'task.json'
    profile = json.loads(profile_path.read_text())
    profile['sources'] = [dict(id='lab_source', module='lab_task.source',
                               task_sets='combo_*.json', default_task_set=default_file)]
    profile_path.write_text(json.dumps(profile))
    (root / 'combo_valid.json').touch()
    if exists:
        (root / default_file).touch()
    with pytest.raises(ValueError, match='Task lab_task, source lab_source: default_task_set'):
        plugins.register_task(TaskPlugin('lab_task', NS(API_VERSION=1), root, web))


def test_external_task_entry_point_lists_profile_and_serves_cell(task_entries, tmp_path, caplog):
    from aiohttp.test_utils import TestClient, TestServer
    from dexstation.server.app import make_app, SessionManager
    root, web = external_profile(tmp_path, 'lab_task')
    loads = []
    entry = TaskPlugin('lab_task', NS(API_VERSION=1, ACTIONS={}, cell_state=lambda task:{}),root,web)
    task_entries['dexstation.tasks'] = [endpoint('lab_task',entry,loads=loads)]
    caplog.set_level('INFO', logger=plugins.__name__)
    async def scenario():
        async with TestClient(TestServer(make_app(SessionManager(tmp_path/'sessions'),frame_provider=lambda:{}))) as client:
            result = await (await client.get('/api/v1/config')).json()
            assert dict(id='lab_task',title='Lab task',version='1.0',workbenches=[],task_sets={}) in result['tasks']
            cells = await (await client.get('/api/v1/tasks/lab_task/cells')).json()
            url = cells['cells'][0]['module']
            assert url == '/tasks/lab_task/web/lab.mjs'
            response = await client.get(url)
            assert response.status == 200 and 'Lab cell' in await response.text()
            assert (await client.get('/tasks/lab_task/web/%2e%2e%2ftask.json')).status == 404
    asyncio.run(scenario())
    assert loads == ['lab_task']
    assert 'Loaded plugin dexstation.tasks:lab_task' in caplog.text


def test_broken_task_is_reported_and_only_its_session_fails(task_entries, simulated, tmp_path):
    from aiohttp.test_utils import TestClient, TestServer
    from dexstation.server.app import make_app
    task_entries['dexstation.tasks'] = [endpoint('broken_task',error=ImportError('missing lab dependency'))]
    async def scenario():
        manager = ComposedDesk(tmp_path/'sessions')
        async with TestClient(TestServer(make_app(manager,enable_remote_control=True,frame_provider=lambda:{}))) as client:
            result = await client.get('/api/v1/config')
            assert result.status == 200
            body = await result.json()
            assert body['plugin_status']['errors'] == [dict(group='dexstation.tasks',name='broken_task',reason='missing lab dependency')]
            headers = {'X-Gamepad-VLA-Client':'test'}
            failed = await client.post('/api/v1/session/start',json={'task':'broken_task','source':'udp'},headers=headers)
            assert failed.status >= 400
            assert 'missing lab dependency' in await failed.text()
            assert not manager.worker.is_alive()
            good = await client.post('/api/v1/session/start',json={'task':'empty','source':'udp'},headers=headers)
            assert good.status == 200
            assert (await client.get('/api/v1/config')).status == 200
            await manager.stop()
    asyncio.run(scenario())


@pytest.mark.parametrize('task_id', ['empty','tabletop_cube_grasp'])
def test_empty_and_cube_run_without_importing_gamepad_plugin(tmp_path, task_id):
    """Fresh processes prevent earlier tests from concealing eager imports."""
    code = r'''
import importlib.abc, sys
class Block(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, *args):
        if fullname.startswith(('dexstation.task_plugins.xbox_gamepad_v3_4', 'xbox_gamepad_physics')):
            raise AssertionError('unexpected task import: ' + fullname)
sys.meta_path.insert(0, Block())
from pathlib import Path
from unittest.mock import patch
from dexstation.runtime.controller import CollectionOptions, CollectionController
from dexstation.contracts.backend import FakeBackend
from dexstation.inputs.replay import CollectionReplay
import numpy as np
root=Path(sys.argv[1]); replay=root/'input.npz'
np.savez(replay,action=np.zeros((2,54)),timestamp=[0.,.02],names=[],units=[],episode_index=[0,0])
# A deterministic source and in-memory backend; no ROS, native renderer or assets.
from dexstation.inputs.registry import SourceEntry, register_source
from dexstation.runtime.health import InputHealth
class Source:
    health=InputHealth(); decode_errors=received_packets=0
    def poll(self,t): return []
    def drain_events(self): return []
    def boundary(self): return [],0
    def close(self): pass
register_source(SourceEntry('inert',lambda context:Source(), modes=('simulation',)))
from helpers import permissive_limits_builder
with patch('dexstation.control.workspace_limits.WorkspaceLimits',permissive_limits_builder), patch('dexstation.runtime.controller.configure_runtime'), patch('dexstation.runtime.controller.create_backend',lambda *a,**k:FakeBackend()), patch('dexstation.recording.session.fingertip_offsets',lambda spec:{}):
    c=CollectionController(CollectionOptions('sapien','inert',root/'run',.1,rate_hz=30,task=sys.argv[2],motion_profile='legacy'))
    assert c.run()['ticks']==3
assert not any(n.startswith(('dexstation.task_plugins.xbox_gamepad_v3_4','xbox_gamepad_physics')) for n in sys.modules)
'''
    root = Path(__file__).resolve().parents[1]
    result = subprocess.run([sys.executable,'-c',code,str(tmp_path),task_id],env=dict(os.environ,PYTHONPATH=os.pathsep.join((str(root/'src'),str(root/'tests'),os.environ.get('PYTHONPATH','')))),text=True,capture_output=True)
    assert result.returncode == 0, result.stdout+result.stderr


def test_declared_modules_and_offline_evaluation_resolve_through_entry(monkeypatch):
    entry = plugins.task_plugin('xbox_gamepad_v3_4')
    provider = entry.resolve('dexstation.task_plugins.xbox_gamepad_v3_4.autopilot')
    assert callable(provider.make_source)
    module = entry.resolve('dexstation.task_plugins.xbox_gamepad_v3_4.evaluate')
    calls = []
    monkeypatch.setattr(module,'evaluate_episode',lambda episode,**kwargs:calls.append((episode,kwargs)) or ('summary',[],[]))
    assert entry.evaluate(Path('/fixture/episode'), tasks_path='/fixture/tasks.json') == ('summary',[],[])
    assert calls == [(Path('/fixture/episode'),{'tasks_path':'/fixture/tasks.json'})]
    with pytest.raises(ValueError,match='does not provide module'):
        entry.resolve('unrelated_lab.module')


def test_offline_gamepad_evaluation_accepts_composed_and_flat_rows(monkeypatch, tmp_path):
    from dexstation.contracts.recording import EpisodeLayer
    from dexstation.contracts.versions import GAMEPAD_RECORDING_FORMAT, SDL3_LAYOUT_V2_ID, WORKBENCH_FORMAT
    from dexstation.recording import episode as recording
    from dexstation.task_plugins.xbox_gamepad_v3_4.signals import SDL3_NAMES

    rows = []
    for tick in range(471):
        values = [0] * 32
        values[SDL3_NAMES.index('south')] = int(150 <= tick < 162)
        rows.append(dict(sim_time_s=tick / 100, gamepad_signal=values))
    layer = EpisodeLayer(GAMEPAD_RECORDING_FORMAT, rows=rows, meta={
        'gamepad_signals': {'gamepad': {'layout_id': SDL3_LAYOUT_V2_ID}},
    })
    disk_episode = recording.DiskEpisode(
        EpisodeLayer(WORKBENCH_FORMAT, meta={'input_messages': 1}), layer, {},
    )
    monkeypatch.setattr(recording, 'read_episode', lambda path: disk_episode)
    monkeypatch.setattr(recording, 'read_input_events', lambda path, meta: [
        {'source': 'ik_autopilot', 'header': {
            'frame_id': 'fixture;cycle=0;task=single_taps;task_start=1.0',
        }},
    ])
    entry = plugins.task_plugin('xbox_gamepad_v3_4')
    tasks_path = (Path(__file__).resolve().parents[1] /
                  'src/dexstation/task_plugins/xbox_gamepad_v3_4/data/autopilot/game_combos_v1.json')
    flat = entry.evaluate(tmp_path, tasks_path=tasks_path)
    layer.rows = [dict(sim_time_s=row['sim_time_s'], gamepad={'values': row['gamepad_signal']})
                  for row in rows]
    composed = entry.evaluate(tmp_path, tasks_path=tasks_path)
    assert composed == flat
    summary, steps, _ = composed
    assert summary['layout_id'] == SDL3_LAYOUT_V2_ID
    assert len(steps) == 4 and steps[0]['success']


@pytest.mark.parametrize('fault', ['version','hook','source'])
def test_invalid_task_hooks_are_reported_without_mutating_registries(task_entries, tmp_path, fault):
    from dexstation.server.app import SessionManager
    from dexstation.inputs.registry import SourceEntry, source_names
    from test_registries import config
    root, web = external_profile(tmp_path,'invalid_task')
    provider = NS(API_VERSION=2 if fault=='version' else 1,ACTIONS={})
    if fault=='hook':provider.cell_state=42
    sources = (SourceEntry('invalid_input',None, modes=('simulation',)),) if fault=='source' else ()
    task_entries['dexstation.tasks'] = [endpoint('invalid_task',TaskPlugin('invalid_task',provider,root,web,sources=sources))]
    result=asyncio.run(config(SessionManager(tmp_path/'sessions')))
    assert result['plugin_status']['errors'][0]['name']=='invalid_task'
    assert 'invalid_task' not in plugins.task_plugins()
    assert 'invalid_input' not in source_names()


def test_cold_process_resolves_task_types_for_render_and_replay():
    code = '''
import sys
from dexstation.backends.object_types import object_type
from dexstation.backends.channel_types import channel_type
assert object_type('xbox_gamepad_physics').legacy_gamepad
assert channel_type('gamepad_sdl3_core_v1').describe({}) == ((32,), 'float32', 'normalized')
assert 'xbox_gamepad_physics' not in sys.modules
'''
    result=subprocess.run([sys.executable,'-c',code],env=dict(os.environ,PYTHONPATH=str(Path(__file__).resolve().parents[1]/'src')+os.pathsep+os.environ.get('PYTHONPATH','')),text=True,capture_output=True)
    assert result.returncode==0,result.stdout+result.stderr


def test_task_activation_failure_is_reported_after_start(task_entries, simulated, tmp_path):
    from aiohttp.test_utils import TestClient, TestServer
    from dexstation.server.app import make_app
    root, web = external_profile(tmp_path,'activation_failure')
    def activate():raise ImportError('missing task type dependency')
    task_entries['dexstation.tasks']=[endpoint('activation_failure',TaskPlugin(
        'activation_failure',NS(API_VERSION=1,ACTIONS={}),root,web,activate=activate))]
    async def scenario():
        manager=ComposedDesk(tmp_path/'sessions')
        async with TestClient(TestServer(make_app(manager,enable_remote_control=True,frame_provider=lambda:{}))) as client:
            assert (await client.get('/api/v1/config')).status==200
            response=await client.post('/api/v1/session/start',json={'task':'activation_failure'},headers={'X-Gamepad-VLA-Client':'test'})
            assert response.status>=400 and 'missing task type dependency' in await response.text()
            body=await (await client.get('/api/v1/config')).json()
            assert body['plugin_status']['errors']==[dict(group='dexstation.tasks',name='activation_failure',reason='missing task type dependency')]
            assert (await client.post('/api/v1/session/start',json={'task':'empty'},headers={'X-Gamepad-VLA-Client':'test'})).status==200
            await manager.stop()
    asyncio.run(scenario())
