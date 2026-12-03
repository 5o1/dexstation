"""Task recording through the platform bus, episode writer, and API."""
import asyncio
from concurrent.futures import ThreadPoolExecutor
import json
import threading
from types import SimpleNamespace

from aiohttp.test_utils import TestClient, TestServer
import numpy as np
import pytest

from dexstation.contracts.backend import FakeBackend
from dexstation.control.commands import ArmCommand
from dexstation.inputs.replay import command_event
from dexstation.recording import session as collection
from dexstation.recording.episode import read_episode
from dexstation.recording.task_streams import EncoderRegistry, JsonlEncoder, TaskStreams
from dexstation.render import episode_video
from dexstation.render.operator_view import episode_camera_settings
from dexstation.runtime.controller import CollectionController, CollectionOptions
from dexstation.server.app import SessionManager, make_app
from dexstation.topics import TopicBus, TopicSample, TopicStamp
from helpers import ROOT, golden_scene


def json_lines(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def test_publish_and_subscribe():
    bus = TopicBus()
    exact, wildcard = [], []
    bus.subscribe('arm/q', exact.append)
    cancel = bus.subscribe('arm/*', wildcard.append)
    bus.set_sim_time(.5)
    value = np.array([1, 2])
    first = bus.publish('arm/q', value)
    value[0] = 99
    assert first.stamp.sim_time_s == .5
    assert first.stamp.monotonic_ns > 0
    assert first.value.tolist() == [1, 2]
    stamp = TopicStamp(1., 42)
    bus.publish('arm/q', value, stamp=stamp)
    cancel()
    cancel()
    bus.publish('arm/torque', [])
    assert len(exact) == len(wildcard) == 2
    assert bus.latest('arm/q').stamp is stamp
    inventory = {row['name']: row for row in bus.list()}
    assert inventory['arm/q']['last_stamp'] == dict(sim_time_s=1., monotonic_ns=42)
    assert inventory['arm/q']['rate_hz'] > 0


def test_custom_recording_fields_require_an_explicit_mode():
    from dexstation.profiles.compose import _schema, load_task

    task = load_task('tabletop_cube_grasp')
    declaration = task['recording']
    _schema(task, 'task')
    task['recording'] = {'format': declaration['format']}
    _schema(task, 'task')
    for key in ('topics', 'cameras', 'ros2'):
        with pytest.raises(ValueError, match='recording'):
            _schema(dict(task, recording=dict(task['recording'], **{key: []})), 'task')


@pytest.mark.parametrize('mode', ['extend', 'replace'])
def test_task_episode_modes_and_encoders(mode, tmp_path, monkeypatch):
    scene = golden_scene(ROOT / 'src/dexstation/task_plugins/tabletop_cube_grasp/data/task.json',
                         tmp_path, monkeypatch)
    declaration = scene.task['recording']
    declaration['mode'] = mode
    declaration['topics'] += [
        dict(topic='numeric', encoder='npz', options=dict(chunk_size=2)),
        dict(topic='dict', encoder='jsonl'),
        dict(topic='dict', encoder='registered'),
    ]
    backend = FakeBackend()
    backend._initial.task = dict(cube_contact=[False, True])
    backend.reset()
    monkeypatch.setattr(collection, 'fingertip_offsets', lambda _spec: {})
    monkeypatch.setattr(collection, 'ProcessPoolExecutor', lambda **_: ThreadPoolExecutor(max_workers=1))
    topics, recording = TopicBus(), EncoderRegistry()
    recording.register_encoder('registered', lambda: JsonlEncoder())
    session = collection.Session(tmp_path / 'run', scene, backend, dict(kind='replay'),
                                 fps=50, topics=topics, recording=recording)
    try:
        session.control(dict(action='start'))
        session.writer.event('task', 'example', {'global': True})
        for index in range(3):
            backend.step(.02)
            obs = backend.observe()
            topics.set_sim_time(obs.robot.sim_time_s)
            topics.publish('tabletop/cube_height_m', .9 + index)
            topics.publish('numeric', np.array([index, 3], dtype=np.int16))
            topics.publish('dict', {'index': index})
            arm = ArmCommand('left', (.1,) * 7, obs.robot.sim_time_s)
            session.record_inputs([command_event(arm, index)])
            session.record(obs, [arm])
        session.writer.meta.update(received_input_messages=3, receive_start_sequence=0, receive_end_sequence=3)
        session.control(dict(action='stop'))
        session.wait_saved()
        integrity = session.current_integrity
        assert integrity['passed'], integrity
    finally:
        session.close()
    path = session.output / 'episode-000000'
    episode = read_episode(path)
    assert episode.meta['task_recording']['mode'] == mode
    assert ('arm_q' in episode.workbench.rows[0]) == (mode == 'extend')
    assert ('cube_contact' in episode.task.rows[0]) == (mode == 'extend')
    assert bool(episode.task.events) == (mode == 'extend')
    assert len(episode.inputs) == (3 if mode == 'extend' else 0)
    streams = integrity['task_streams']['streams']
    assert [item['written'] for item in streams] == [3, 3, 3, 3], streams
    csv = (path/'streams/000/cube_height.csv').read_text().splitlines()
    assert csv[0] == 'sim_time_s,monotonic_ns,height_m'
    assert [float(line.rsplit(',', 1)[1]) for line in csv[1:]] == [.9, 1.9, 2.9]
    with np.load(path/'streams/001/000000.npz') as chunk:
        assert chunk['values'].tolist() == [[0, 3], [1, 3]]
        assert chunk['values'].dtype == np.int16
        assert chunk['sim_time_s'].tolist() == [.02, .04]
        assert list(chunk['topic']) == ['numeric', 'numeric']
        assert (chunk['monotonic_ns'] > 0).all()
    with np.load(path/'streams/001/000001.npz') as chunk:
        assert chunk['values'].tolist() == [[2, 3]]
    builtin = json_lines(path/'streams/002/samples.jsonl')
    assert builtin == json_lines(path/'streams/003/samples.jsonl')
    assert builtin[0]['value'] == {'index': 0}
    assert builtin[0]['stamp']['sim_time_s'] == .02


def test_bounded_recorder_and_optional_ros2(tmp_path):
    topics, registration = TopicBus(), EncoderRegistry()
    opened, release = threading.Event(), threading.Event()
    writer_threads, closed = [], []

    class Blocking:
        def open(self, episode, spec):
            writer_threads.append(threading.current_thread().name)
            opened.set()
            assert release.wait(5)
            return JsonlEncoder.open(episode, spec)

    class RosDouble:
        def __init__(self, specs, bus, enqueue):
            index, spec = specs[0]
            assert (spec.topic, spec.type) == ('/external', 'std_msgs/msg/String')
            enqueue(index, TopicSample(spec.topic, {'data': 'ROS'}, bus.stamp()))

        def close(self):
            closed.append(True)

    registration.register_encoder('blocking', Blocking())
    recording = TaskStreams(tmp_path, dict(
        topics=[dict(topic='busy', encoder='blocking')],
        ros2=[dict(topic='/external', type='std_msgs/msg/String', encoder='jsonl')]),
        topics, registration, queue_size=2, ros_factory=RosDouble)
    try:
        assert opened.wait(5)
        for i in range(5):
            topics.publish('busy', i)
    finally:
        release.set()
        stats = recording.close()
    assert writer_threads == ['task-encoders']
    assert closed == [True]
    assert stats['streams'][0]['dropped'] == 4 and stats['streams'][0]['written'] == 1
    assert json_lines(tmp_path/'streams/001/samples.jsonl')[0]['value'] == {'data': 'ROS'}
    assert topics.latest('/external') is None


def test_camera_selection_uses_archive_without_publishing_frames(monkeypatch, tmp_path):
    catalog = [
        dict(name='camera_3', record=True, sim={'intrinsics': {'width': 16, 'height': 16}}, owner='workbench'),
        dict(name='table', record=False, sim=None, auxiliary={}, owner='task'),
    ]
    # Auxiliary views carry a declaration, even when a fixture omits its fields.
    catalog[1]['auxiliary'] = {'id': 'table'}
    cfg = dict(view='camera_3', cap_letters=False, main_view_renderer={'renderer': 'raster'})
    custom = dict(mode='replace', cameras=[dict(name='table', fps=24)])
    selected = episode_camera_settings(catalog, cfg, custom)
    assert list(selected) == ['auxiliary']
    descriptor, = selected['auxiliary']
    assert (descriptor['name'], descriptor['recording_fps']) == ('table', 24)
    custom['mode'] = 'extend'
    assert set(episode_camera_settings(catalog, cfg, custom)) == {'render', 'auxiliary'}

    frames, commands = [], []
    class Pipe:
        class Input:
            def __enter__(self):
                return self

            def __exit__(self, *args):
                pass

            def write(self, payload):
                frames.append(bytes(payload))
                return len(payload)

        stdin = Input()
        def wait(self, timeout):
            return 0

    def popen(command, **kwargs):
        commands.append(command)
        return Pipe()

    monkeypatch.setattr(episode_video.subprocess, 'Popen', popen)
    encoder = episode_video.VideoEncoder(tmp_path, descriptor)
    for step in range(8):
        encoder.append(step, bytes([step]))
    archived = encoder.finish()
    assert commands[0][commands[0].index('-c:v') + 1] == 'hevc_nvenc'
    assert archived['frame_count'] == 4
    assert archived['mapping'] == dict(first_frame=0, first_step=0, control_hz=60, frame_hz=24)
    assert frames == [b'\x00', b'\x02', b'\x05', b'\x07']


def test_http_topic_routes_and_config(tmp_path):
    async def run():
        manager = SessionManager(tmp_path)
        controller = CollectionController(CollectionOptions('sapien', 'udp', tmp_path/'run', .1))
        controller.topics.publish('/lab/measured angle', np.array([1, 2]), stamp=TopicStamp(.2, 42))
        manager.latest.update(session_state='running', topics=controller.topics.list())
        manager.worker = SimpleNamespace(is_alive=lambda: True)
        manager.controls = SimpleNamespace(put_nowait=controller.control)
        service = make_app(manager, managed=False, frame_provider=lambda: {})
        async with TestClient(TestServer(service)) as client:
            async with client.get('/api/v1/topics') as response:
                assert response.status == 200
                assert (await response.json())['topics'] == controller.topics.list()
            async with client.get('/api/v1/topics/%2Flab%2Fmeasured%20angle') as response:
                assert response.status == 200
                assert await response.json() == dict(name='/lab/measured angle', value=[1, 2],
                                                      stamp=dict(sim_time_s=.2, monotonic_ns=42))
            async with client.get('/api/v1/topics/missing') as response:
                assert response.status == 404
            async with client.get('/api/v1/config') as response:
                tasks = (await response.json())['tasks']
                assert next(t['recording']['mode'] for t in tasks if t['id'] == 'tabletop_cube_grasp') == 'extend'
    asyncio.run(run())
