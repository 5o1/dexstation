import asyncio
from copy import deepcopy
import json

import pytest

from dexstation.profiles.compose import compose, load_task, load_workbench
from dexstation.profiles.workbenches import DATA, VENDOR, task_supports_workbench, workbench_catalog

STATION = 'ar5_08_g20_bench_bimanual'


def test_resolved_station_bytes_and_vendor_baseline():
    from dexstation.profiles.compose import _json_text
    original = (DATA/'workbench.json').read_bytes()
    station = load_workbench(STATION)
    assert _json_text(station).encode() == _json_text(json.loads(original)).encode()
    assert (json.dumps(station, indent=2, ensure_ascii=False) + '\n').encode() == original
    baseline = json.loads((DATA/'sources/baseline.json').read_bytes())
    vendor = load_workbench(VENDOR)
    assert vendor['geometry']['table']['pose'][:3] == baseline['tabletop']['center']
    assert vendor['robots']['left_hand']['mount'] == baseline['hands']['left']['mount']
    assert vendor['robots']['right_arm']['base_position'] == baseline['arms']['right']['base_pose'][:3]
    assert compose(vendor, load_task('xbox_gamepad_v3_4'), 'sapien').identity['workbench']['name'] == VENDOR


@pytest.fixture
def presets(tmp_path, monkeypatch):
    root = tmp_path/'presets'
    root.mkdir()
    site = tmp_path/'site.json'
    site.write_text(json.dumps(dict(workbenches=dict(extra_root=str(root)))))
    monkeypatch.setenv('DEXSTATION_SITE_CONFIG', str(site))

    def declare(identifier, extends, profile=None, **kwargs):
        attributes = dict(id=identifier, extends=extends, title=identifier, version='1', **kwargs)
        if profile is not None:
            attributes['profile'] = profile
        path = root/f'{identifier}.workbench.json'
        path.write_text(json.dumps(attributes))
        return path
    return root, declare


def test_presets_merge_and_resolve_relative_calibration(presets):
    root, declare = presets
    bench = load_workbench(STATION)
    camera = dict(name='tool_camera', real=None, sim=deepcopy(bench['cameras'][0]['sim']))
    calibration = root/'alt-calibration.json'
    calibration.write_bytes((DATA/'calibration/teleop.json').read_bytes())
    declare('camera_preset', STATION, dict(cameras=dict(entries=[camera], remove=['cam_2_1']),
        devices=[dict(name='tool', protocol='usb')], calibration=dict(teleop=calibration.name)))
    declare('device_preset', 'camera_preset', dict(devices=[dict(name='tool', protocol='local'),
                                                           dict(name='sensor', protocol='usb')]))
    wb = load_workbench('device_preset')
    assert [camera['name'] for camera in wb['cameras']] == ['tool_camera', 'camera_3']
    assert wb['devices'] == [dict(name='tool', protocol='local'), dict(name='sensor', protocol='usb')]
    assert wb['calibration'] == dict(teleop=str(calibration), real_robot=bench['calibration']['real_robot'])
    entry = next(entry for entry in workbench_catalog() if entry['id'] == 'device_preset')
    assert entry['ancestors'] == ['camera_preset', STATION, VENDOR]
    assert entry['modes'] == ['simulation', 'real_robot']
    assert task_supports_workbench(load_task('tabletop_cube_grasp'), [entry['id'], *entry['ancestors']])
    scene = compose(wb, load_task('tabletop_cube_grasp'), 'sapien', seed=1)
    assert {camera['name']: camera['owner_id'] for camera in scene.camera_catalog} == {
        'tool_camera': 'camera_preset', 'camera_3': STATION}
    assert scene.calibration['sha256']['teleop'] == compose(bench, load_task('empty'), 'sapien').calibration['sha256']['teleop']


def test_workbench_cycle_is_reported(presets):
    _, declare = presets
    declare('a', 'b')
    declare('b', 'a')
    with pytest.raises(ValueError, match='inheritance cycle: a -> b -> a'):
        load_workbench('a')


def test_incompatible_pair_is_rejected_before_start(presets, tmp_path):
    _, declare = presets
    declare('unrelated', None, str(DATA/'workbench.json'), modes=['simulation'])
    from aiohttp.test_utils import TestClient, TestServer
    from dexstation.server.app import SessionManager, make_app

    async def scenario():
        manager = SessionManager(tmp_path/'sessions')
        async with TestClient(TestServer(make_app(manager, frame_provider=lambda: {}))) as client:
            result = await client.post('/api/v1/session/start', json=dict(
                task='tabletop_cube_grasp', workbench='unrelated'), headers={'X-Dexstation-Client': 'test'})
            assert result.status == 400
            assert 'Task tabletop_cube_grasp does not support workbench unrelated' in (await result.json())['message']
            assert manager.worker is None
    asyncio.run(scenario())


def test_physical_and_virtual_task_camera_frames_go_to_task_layer(tmp_path):
    from dexstation.contracts.backend import FakeBackend
    from dexstation.recording.episode import EpisodeWriter
    from dexstation.recording.real import RealEpisodeWriter
    from dexstation.profiles.task_objects import render_payload
    from dexstation.render.auxiliary_views import available_views

    bench = load_workbench(STATION)
    task = load_task('tabletop_cube_grasp')
    task['cameras'] = [
        dict(name='task_usb', real=dict(port_key='camera.usb_ports.task_usb',
                                       model='RGB-D', start_by_default=False), sim=None),
        dict(name='task_virtual', real=None, sim=deepcopy(bench['cameras'][0]['sim'])),
    ]
    scene = compose(bench, task, 'sapien', seed=2)
    declared = {camera['name']: camera for camera in scene.camera_catalog}
    assert declared['task_usb']['owner'] == declared['task_virtual']['owner'] == 'task'
    assert 'task_virtual' in available_views(cfg={'runtime_scene': render_payload(scene)})
    assert 'task_usb' not in available_views(cfg={'runtime_scene': render_payload(scene)})

    fake = FakeBackend()
    fake.step(.02)
    sim = EpisodeWriter(tmp_path/'sim', {}, scene=scene, task_format=task['recording']['format'])
    sim.append(fake.observe(), {}, camera_frames={
        'camera_3': (b'workbench PNG', {}), 'task_virtual': (b'task PNG', {})})
    sim.close()
    sim_task = sim.path/'task'/task['id']
    assert json.loads((sim.path/'workbench/cameras.jsonl').read_text())['cameras'].keys() == {'camera_3'}
    assert json.loads((sim_task/'steps.jsonl').read_text())['cameras'].keys() == {'task_virtual'}
    assert (sim_task/'images/task_virtual/000000.png').read_bytes() == b'task PNG'

    real = RealEpisodeWriter(tmp_path/'real', {}, [declared['task_usb'], declared['task_virtual']])
    real.append(dict(sim_time_s=.02, wall_time_ns=1),
                {'camera_3': lambda: (b'workbench PNG', {}), 'task_usb': lambda: (b'task USB PNG', {})},
                {'task_virtual': (b'task PNG', {})})
    real.close()
    real_task = real.path/'task'/task['id']
    assert json.loads((real.path/'workbench/steps.jsonl').read_text())['cameras'].keys() == {'camera_3'}
    assert json.loads((real_task/'steps.jsonl').read_text())['cameras'].keys() == {'task_usb', 'task_virtual'}
    assert (real_task/'images/task_usb/000000.png').read_bytes() == b'task USB PNG'
    assert (real.path/'images/camera_3/000000.png').read_bytes() == b'workbench PNG'


def test_camera_preset_can_remove_the_standard_main_view(presets):
    _, declare = presets
    declare('alternate_main', STATION, dict(cameras=dict(remove=['camera_3'])))
    scene = compose(load_workbench('alternate_main'), load_task('empty'), 'sapien')
    from dexstation.contracts.profiles import primary_camera_name
    assert primary_camera_name(camera.name for camera in scene.spec.cameras) == 'cam_2_1'
    assert primary_camera_name(()) == 'table'



def test_source_workbench_requirements_filter_config_and_reject_api_starts(presets, tmp_path, monkeypatch):
    from aiohttp.test_utils import TestClient, TestServer
    from dexstation.inputs import registry as sources
    from dexstation.server.app import SessionManager, make_app, resolve_start_options

    _, declare = presets
    path = declare('station_preset', STATION)
    original_sources = set(sources.source_names(api=True, mode='simulation'))
    entry = sources.SourceEntry('bench_input', lambda _: pytest.fail('source factory called'),
                                requires={'workbench': [STATION]})
    sources.validate_source_entry(entry)
    monkeypatch.setitem(sources._ENTRIES, entry.name, entry)

    async def scenario():
        manager = SessionManager(tmp_path/'sessions', default_values={'workbench': VENDOR})
        async with TestClient(TestServer(make_app(manager, frame_provider=lambda: {}))) as client:
            config = await (await client.get('/api/v1/config')).json()
            # Built-in sources may declare requirements too (e.g. ik_autopilot); derive expectations from the registry.
            declared = {name: dict(sources._ENTRIES[name].requires) for name in sources._ENTRIES
                        if getattr(sources._ENTRIES[name], 'requires', None)}
            assert config['source_requirements']['bench_input'] == {'workbench': [STATION]}
            assert config['source_requirements'] == {name: declared[name] for name in config['source_requirements']}
            compatible = {name for name in original_sources
                          if not declared.get(name, {}).get('workbench') or VENDOR in declared[name]['workbench']}
            assert set(config['sources']) == compatible
            assert set(config['sources_by_mode']['simulation']) == original_sources | {'bench_input'}
            response = await client.post('/api/v1/session/start', json={'source': 'bench_input'},
                                         headers={'X-Dexstation-Client': 'test'})
            assert response.status == 400
            result = await response.json()
            assert result['error_code'] == 'source_workbench_incompatible'
            assert all(token in result['message'] for token in (STATION, VENDOR, 'requires.workbench'))
            assert manager.worker is None

    asyncio.run(scenario())
    for workbench in (STATION, 'station_preset', str(path)):
        assert resolve_start_options({'workbench': workbench, 'source': 'bench_input'}).source == 'bench_input'
    assert resolve_start_options({'workbench': VENDOR, 'source': 'udp'}).source == 'udp'


@pytest.mark.parametrize('requires,error', [
    ({'hand_model': 'redundant'}, 'only the workbench'),
    ({'workbench': 'bench'}, 'list of workbench IDs'),
    ({'workbench': ['bad bench']}, 'list of workbench IDs'),
])
def test_invalid_source_workbench_requirements_are_rejected(requires, error):
    from dexstation.inputs.registry import SourceEntry, validate_source_entry
    with pytest.raises(ValueError, match=error):
        validate_source_entry(SourceEntry('invalid', lambda _: None, requires=requires))
