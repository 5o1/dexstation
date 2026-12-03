import json

import pytest

from dexstation.backends import registry as backends
from dexstation.config import site
from dexstation.contracts.backend import FakeBackend
from dexstation.inputs import registry as sources
from dexstation.profiles.compose import compose, load_task, load_workbench
from dexstation.runtime.controller import CollectionController, CollectionOptions, flatten_observation
from dexstation.runtime.health import InputHealth
from helpers import bench_directory
from test_session_compose import simulated


class Source:
    decode_errors = 0

    def __init__(self):
        self.health = InputHealth()
        self.polls = 0
        self.complete = False

    def poll(self, now):
        self.polls += 1
        return []

    def drain_events(self):
        return []

    def boundary(self):
        return [], 0

    def close(self):
        pass


def run_simulation(tmp_path, monkeypatch, source, *, clock='lockstep'):
    entry = sources.SourceEntry('platform_fixture', lambda context: source, modes=('simulation',))
    monkeypatch.setitem(sources._ENTRIES, entry.name, entry)
    output = tmp_path / 'session'
    result = CollectionController(CollectionOptions(
        'sapien', entry.name, output, .15, task='tabletop_cube_grasp', record=True,
        clock=clock, rate_hz=50)).run()
    return result, output / 'episode-000000'


@pytest.mark.parametrize('clock', ['lockstep', 'realtime'])
def test_source_complete_stops_simulation(simulated, tmp_path, monkeypatch, clock):
    class CompletingSource(Source):
        def observe(self, observation):
            self.complete = self.polls == 2

    source = CompletingSource()
    result, episode = run_simulation(tmp_path, monkeypatch, source, clock=clock)
    assert result['ticks'] == source.polls == 2
    assert result['stopped_by'] == 'source_complete'
    assert json.loads((episode / 'episode.json').read_text())['session']['stopped_by'] == 'source_complete'


def test_sim_source_session_hook_can_emit_task_events(simulated, tmp_path, monkeypatch):
    class AttachedSource(Source):
        def attach_session(self, session):
            self.session = session
            assert self.polls == 0
            session.writer.event('task', 'source_attached', {'ready': True})

    source = AttachedSource()
    _, episode = run_simulation(tmp_path, monkeypatch, source)
    assert source.session.output == episode.parent
    path = episode / 'task/tabletop_cube_grasp/events.jsonl'
    assert {'kind': 'source_attached', 'payload': {'ready': True}} in [
        json.loads(line) for line in path.read_text().splitlines()]


def test_flatten_observation_includes_only_present_control():
    observation = FakeBackend().observe()
    flat = flatten_observation(observation)
    assert not hasattr(flat, 'control')
    observation.control = {'right_arm': {'state': 'halted', 'reason': 'fixture'}}
    assert flatten_observation(observation).control == observation.control


@pytest.fixture
def measured_task(monkeypatch, tmp_path):
    workbench = load_workbench(bench_directory())
    task = load_task('tabletop_cube_grasp')
    task['real_robot']['twin_objects'] = 'measured'
    # A static object exercises both RuntimeScene.objects and the workcell spec.
    fixture = dict(task['objects'][0], name='measured_fixture', type='static')
    fixture.pop('inertial')
    task['objects'].append(fixture)
    backend = backends.BackendEntry('real', lambda *_: pytest.fail('backend constructed'),
                                    modes=('real_robot',), profile_backend='sapien')
    monkeypatch.setitem(backends._ENTRIES, 'real', backend)
    config = tmp_path / 'site.json'
    monkeypatch.setenv('DEXSTATION_SITE_CONFIG', str(config))
    return workbench, task, config


@pytest.mark.parametrize('file_record', [False, True])
def test_measured_task_composition_uses_station_poses(measured_task, file_record):
    workbench, task, config = measured_task
    pose = [.42, .36, .91, 1, 0, 0, 0]
    record = dict(pose_world=pose, uncertainty={'position_m': .01}, method='fixture',
                  sessions=['calibration-1'], commit='abc1234')
    path = config.with_name('pose.json')
    path.write_text(json.dumps(record))
    config.write_text(json.dumps({'real_robot': {'task_objects': {task['id']: {
        'cube': record, 'measured_fixture': path.name if file_record else record}}}}))
    real = compose(workbench, task, 'real')
    assert all(obj.initial_pose_world == tuple(pose) and obj.extra['measured_pose'] == record
               and obj.randomize is None for obj in real.objects)
    assert next(obj.pose for obj in real.spec.fixtures if obj.name == 'measured_fixture') == tuple(pose)
    assert compose(workbench, task, 'sapien').objects[0].initial_pose_world != tuple(pose)
    assert compose(workbench, task, 'sapien', mode='real_robot').objects == real.objects
    task['real_robot']['twin_objects'] = 'nominal'
    assert compose(workbench, task, 'real', seed=2).objects == compose(workbench, task, 'sapien', seed=2).objects


@pytest.mark.parametrize('invalid', [None, 'missing.json', {'pose_world': [0] * 7}, {
    'pose_world': [0] * 7, 'uncertainty': {}, 'method': 'fixture', 'sessions': ['calibration-1'], 'commit': 'abc1234',
}])
def test_bad_measured_record_prevents_real_start(measured_task, monkeypatch, tmp_path, invalid):
    workbench, task, config = measured_task
    objects = {} if invalid is None else {'cube': invalid}
    config.write_text(json.dumps({'real_robot': {'task_objects': {task['id']: objects}}}))
    monkeypatch.setattr('dexstation.profiles.compose.load_workbench', lambda _: workbench)
    monkeypatch.setattr('dexstation.profiles.compose.load_task', lambda _: task)
    monkeypatch.setattr('dexstation.runtime.controller.configure_runtime', lambda: None)
    options = CollectionOptions('real', 'udp', tmp_path / 'run', None, task=task['id'], clock='realtime')
    with pytest.raises(ValueError, match=r'real_robot\.task_objects\.tabletop_cube_grasp\.cube'):
        CollectionController(options).run()
