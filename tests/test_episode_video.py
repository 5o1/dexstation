"""REC-60 declaration, tick transport and video reader contracts."""
from dataclasses import asdict
import json
import shutil
from types import SimpleNamespace

import pytest

from dexstation.contracts.session_clock import ClockStats
from dexstation.control.commands import ArmCommand, HandCommand
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from dexstation.profiles.compose import _schema, load_task, load_workbench
from dexstation.recording.episode import read_episode
from dexstation.recording.integrity import check_integrity
from dexstation.recording.lerobot_export import export_episode
from dexstation.recording.video import CODEC
from dexstation.render import episode_video
from dexstation.render.operator_view import OperatorView, episode_camera_settings
from dexstation.render.snapshot_ipc import pack_snapshot, unpack_snapshot
from dexstation.contracts.profiles import camera_catalog
from helpers import append, load_schema, observations, validate_instance, writer_for


def test_record_and_fps_required_in_all_profile_camera_lists():
    workbench = load_workbench('ar5_08_g20_bench_bimanual')
    task = load_task('xbox_gamepad_v3_4')
    task['cameras'] = [dict(workbench['cameras'][0], name='calibrated_task')]
    for profile, kind, field in [(workbench, 'workbench', 'cameras'),
                                 (task, 'task', 'cameras'), (task, 'task', 'auxiliary_cameras')]:
        original = profile[field][0].pop('record')
        with pytest.raises(ValueError, match='missing.*record'):
            _schema(profile, kind)
        profile[field][0]['record'] = 1
        with pytest.raises(ValueError, match='record.*boolean'):
            _schema(profile, kind)
        profile[field][0]['record'] = original
        fps = profile[field][0].pop('fps')
        with pytest.raises(ValueError, match='missing.*fps'):
            _schema(profile, kind)
        for invalid in (0, 61, 12.5, False):
            profile[field][0]['fps'] = invalid
            with pytest.raises(ValueError, match='fps'):
                _schema(profile, kind)
        profile[field][0]['fps'] = fps


def test_camera_routing_and_native_resolution_follow_declarations():
    workbench = load_workbench('ar5_08_g20_bench_bimanual')
    task = load_task('xbox_gamepad_v3_4')
    cfg = dict(view='camera_3', cap_letters=True, main_view_renderer=dict(
        renderer='rt', samples_per_pixel=1, denoiser='oidn', path_depth=8))
    initial = episode_camera_settings(camera_catalog(workbench, task), cfg)
    assert list(initial) == ['render']
    assert [camera['name'] for camera in initial['render']] == ['camera_3']
    workbench['cameras'][0]['record'] = False
    workbench['cameras'][1]['record'] = True
    task['auxiliary_cameras'][-1]['record'] = True
    enabled = episode_camera_settings(camera_catalog(workbench, task), cfg)
    assert list(enabled) == ['auxiliary']
    assert {c['name']: c['resolution'] for c in enabled['auxiliary']} == {
        'cam_2_1': [1280, 720], 'table': [960, 540]}
    assert all(camera['renderer']['renderer'] == 'raster' for camera in enabled['auxiliary'])


def test_legacy_replay_keeps_explicitly_migrated_camera_flags(tmp_path, monkeypatch):
    from dexstation.contracts.versions import EPISODE_FORMAT, PNG_EPISODE_FORMAT
    from dexstation.profiles.task_objects import render_payload
    from dexstation.runtime.controller import scene_from_episode
    from helpers import ROOT, golden_scene

    source = golden_scene(ROOT / 'src/dexstation/task_plugins/empty/data/task.json', tmp_path, monkeypatch)
    payload = render_payload(source)
    workbench = json.loads(source.frozen['workbench_text'])
    for camera in [*payload['cameras'], *workbench['cameras']]:
        del camera['record']
        del camera['fps']
    workbench_meta = dict(geometry=payload['spec'], cameras=payload['cameras'],
                          workbench_profile_text=json.dumps(workbench), calibration=source.calibration)
    episode = SimpleNamespace(workbench=SimpleNamespace(meta=workbench_meta), task=None,
                              meta=dict(format=PNG_EPISODE_FORMAT, identity=source.identity))
    replay = scene_from_episode(episode)
    assert all(not camera['record'] and camera['fps'] == 60 for camera in replay.camera_catalog)
    episode.meta['format'] = EPISODE_FORMAT
    workbench_meta['cameras'] = [asdict(camera) for camera in replay.cameras]
    assert scene_from_episode(episode).camera_catalog == replay.camera_catalog


class FakeTransport:
    def __init__(self):
        self.requests = []
        self.ack = {}

    def send(self, request):
        self.requests.append(request)
        sequence = len(self.requests)
        if request['kind'] == 'finish':
            self.ack[sequence] = [dict(cameras=[])]
        return sequence

    def send_frame(self, state, step):
        return self.send(dict(kind='frame', step=step, state=state))

    def replies(self, sequence):
        return self.ack.get(sequence)

    def complete(self, sequence, ready_ns, enqueued_ns=None):
        self.ack[sequence] = [dict(step=self.requests[sequence-1]['step'], ready_ns=ready_ns,
                                   enqueued_ns=enqueued_ns or ready_ns, timing_ns={'render_enqueue_ns': 1})]


def sample(step, *, realtime=False, occupancy=0, wait_s=0.):
    return dict(step=step, tick=step+1, start_sim_time_s=step/60, end_sim_time_s=(step+1)/60,
                realtime=realtime, queue_occupancy=occupancy, queue_wait_s=wait_s)


def test_tick_slots_block_physics_and_flush_the_last_render():
    ring = FakeTransport()
    receipts, waits = [], []
    now = [100]

    def sleep(_):
        waits.append(True)
        now[0] += 10
        ring.complete(len(waits), now[0])

    video = episode_video.EpisodeTicks(ring, lambda: None, clock=lambda: now[0], sleep=sleep)
    video.on_receipt = receipts.append
    for step in range(2):
        occupancy, wait_s = video.await_slot()
        assert occupancy == step and wait_s == 0.
        video.submit(b'state', sample(step, occupancy=occupancy), applied_ns=90)
    assert waits == []
    occupancy, wait_s = video.await_slot()
    assert occupancy == 2 and wait_s == 10 / 1e9
    video.submit(b'state', sample(2, occupancy=occupancy, wait_s=wait_s), applied_ns=90)
    video.finish()
    assert len(waits) == 3
    assert [r['step'] for r in receipts] == [0, 1, 2]
    assert [r['queue_occupancy'] for r in receipts] == [0, 1, 2]
    assert [r['kind'] for r in ring.requests] == ['frame', 'frame', 'frame', 'finish']


def test_realtime_backpressure_wait_is_measured_without_invalidating_frames():
    now = [12_000_000]
    ring = FakeTransport()
    waits = []

    def sleep(_):
        sequence = 2 + len(waits)
        now[0] += 2_000_000
        ring.complete(sequence, now[0] - 1_000_000, now[0])
        waits.append(sequence)

    video = episode_video.EpisodeTicks(ring, lambda: None, clock=lambda: now[0], sleep=sleep)
    stats = ClockStats('episode')
    video.on_receipt = stats.add_recording

    def tick(step, applied_ms):
        occupancy, wait_s = video.await_slot()
        video.submit(b'state', sample(step, realtime=True, occupancy=occupancy, wait_s=wait_s),
                     applied_ns=applied_ms*1_000_000)
        stats.add(dict(sample(step), tick_compute_s=0, command_age_s={},
                       wall_duration_s=1/60 + wait_s, sim_duration_s=1/60))

    tick(0, 0)
    # This frame takes 29 ms but releases its slot before the next submission.
    ring.complete(1, 28_000_000, 29_000_000)
    now[0] = 31_000_000
    tick(1, 16)
    now[0] = 47_000_000
    tick(2, 33)
    now[0] = 63_000_000
    tick(3, 50)
    now[0] = 79_000_000
    tick(4, 66)
    ring.complete(4, 95_000_000, 96_000_000)
    ring.complete(5, 99_000_000, 100_000_000)
    video.finish()

    assert waits == [2, 3]
    assert stats.validity() == dict(run_id='episode', status='valid', ticks=5, invalid_intervals=[])
    assert stats.time_scale()['mean'] == pytest.approx((5/60) / (5/60 + .004))
    pipeline = stats.recording_pipeline()
    assert pipeline['queue_occupancy_counts'] == {'0': 2, '1': 1, '2': 2}
    assert pipeline['queue_wait_s'] == pytest.approx(dict(p50=0., p95=.002, max=.002))
    assert pipeline['apply_to_frame_ready_s'] == pytest.approx(dict(p50=.045, p95=.0478, max=.048))
    assert pipeline['apply_to_encode_queue_s'] == pytest.approx(dict(p50=.046, p95=.0488, max=.049))
    assert [r['step'] for r in ring.requests if r['kind'] == 'frame'] == list(range(5))


def test_republished_final_state_does_not_submit_a_recorded_tick():
    view = OperatorView.__new__(OperatorView)
    view.step_id = 0
    view.worker_error = lambda: None
    live, captured = [], []
    view.snapshot = SimpleNamespace(write=live.append)
    view.episode_ticks = SimpleNamespace(submit=lambda state, tick, applied_ns: captured.append((state, tick, applied_ns)))
    state = dict(applied_monotonic_ns=1, sim_time_s=1/60)
    view.publish(state, recording_tick=sample(0))
    view.publish(state)
    assert len(live) == 2 and len(captured) == 1
    assert captured[0][0] is live[0]
    assert captured[0][1]['step'] == 0 and captured[0][2] == unpack_snapshot(live[0])['applied_ns']


def test_render_target_rgb8_matches_existing_quantization():
    import numpy as np
    from dexstation.cameras.image import color_to_rgb8, render_target_rgb8

    halves = (np.arange(255, dtype=np.float32) + .5) / 255
    pixels = np.resize(np.r_[np.nextafter(halves, 0), halves,
                             np.nextafter(halves, 1), [-1, 0, 1, 1000]], (32, 32, 4)).astype(np.float32)
    assert np.array_equal(render_target_rgb8(pixels), color_to_rgb8(pixels))


def test_episode_video_reader_integrity_and_lerobot_round_trip(tmp_path, monkeypatch):
    pytest.importorskip('pyarrow')
    if not shutil.which('ffmpeg') or not shutil.which('ffprobe'):
        pytest.skip('video fixture requires FFmpeg and ffprobe')

    # Exercise the product writer's pipe and frame ordering with a CPU test codec.
    def fixture_command(path, width, height):
        return ['ffmpeg', '-v', 'error', '-filter_threads', '1', '-f', 'rawvideo',
                '-pixel_format', 'rgb24', '-video_size', f'{width}x{height}', '-framerate', '60',
                '-i', 'pipe:0', '-c:v', 'libx264rgb', '-threads', '1', '-crf', '0',
                '-bf', '0', '-video_track_timescale', '60000', str(path)]

    monkeypatch.setattr(episode_video, 'encode_command', fixture_command)
    writer = writer_for(tmp_path/'episode')
    writer.meta.update(fps=60, recording_cameras=['sample'], receive_start_sequence=0,
                       receive_end_sequence=0, received_input_messages=0,
                       recording_start_sim_time_s=0., recording_end_sim_time_s=2/60)
    commands = {}
    for side in ('left', 'right'):
        commands[side+'_arm'] = asdict(ArmCommand(side, (.2,)*7, 0.))
        commands[side+'_hand'] = asdict(HandCommand(side, dict.fromkeys(G20_JOINT_NAMES, .1), 0., (127.,)*20))
    camera = dict(name='sample', resolution=[16, 16], owner='workbench',
                  renderer=dict(renderer='raster', samples_per_pixel=1, denoiser='none',
                                path_depth=None, cap_letters=False))
    encoder = episode_video.VideoEncoder(writer.path, camera)
    colors = [bytes([241, 27, 17])*256, bytes([17, 27, 241])*256]
    for step, obs in enumerate(observations()):
        obs.robot.sim_time_s = (step+1)/60
        append(writer, obs, commands=commands)
        encoder.append(step, colors[step])
    descriptor = encoder.finish()
    descriptor['codec'] = dict(CODEC, encoder='libx264rgb', qp=0)
    writer.meta['camera_videos'] = [descriptor]
    writer.close()

    assert check_integrity(writer.path)['checks']['camera_video_timeline']
    episode = read_episode(writer.path)
    validate_instance(json.loads((writer.path/'episode.json').read_text()), load_schema('episode'))
    assert list(episode.camera_frames('sample')) == list(enumerate(colors))
    destination = tmp_path/'lerobot'
    exported = export_episode(writer.path, destination)
    assert exported['features']['observation.images.sample'] == [16, 16, 3]
    copied = destination/'videos/observation.images.sample/chunk-000/file-000.mp4'
    assert copied.read_bytes() == (writer.path/descriptor['file']).read_bytes()

    manifest = writer.path/'episode.json'
    meta = json.loads(manifest.read_text())
    meta['camera_videos'] = []
    manifest.write_text(json.dumps(meta))
    with pytest.raises(ValueError, match='video set differs'):
        read_episode(writer.path)


@pytest.mark.parametrize('failure', [None, 'nonzero', 'count', 'pts'])
def test_episode_video_probe_stderr_is_a_warning(tmp_path, monkeypatch, failure):
    import subprocess
    from dexstation.recording import video

    writer = writer_for(tmp_path/'episode')
    writer.meta.update(fps=60, recording_cameras=['sample'])
    for obs in observations():
        append(writer, obs)
    camera = dict(name='sample', file='videos/sample.mp4', frame_count=2,
                  mapping=dict(first_frame=0, first_step=0, step_stride=1))
    path = writer.path/camera['file']
    path.parent.mkdir()
    path.touch()
    writer.meta['camera_videos'] = [camera]
    writer.close()

    def ffprobe(command, *, check, **kwargs):
        assert check
        if failure == 'nonzero':
            raise subprocess.CalledProcessError(1, command)
        frames = {'count': [0], 'pts': [0, 1010]}.get(failure, [0, 1000])
        probe = dict(streams=[dict(time_base='1/60000')], frames=[dict(pts=pts) for pts in frames])
        return subprocess.CompletedProcess(command, 0, json.dumps(probe), 'decoder warning\n')

    monkeypatch.setattr(video.subprocess, 'run', ffprobe)
    if failure:
        with pytest.raises(ValueError, match='Could not decode|Invalid frame count or PTS'):
            read_episode(writer.path)
    else:
        episode = read_episode(writer.path)
        assert episode.warnings == {'sample': 'decoder warning'}
        assert episode.video_streams['sample'][0] == path


@pytest.mark.parametrize('fault, reason', [
    ('worker', 'operator view render worker failed'),
    ('timeout', 'Timed out waiting'),
    ('row', 'unexpected control row'),
    ('full', 'transport is full'),
])
def test_recorder_transport_faults_are_typed(fault, reason):
    ring = FakeTransport()
    worker = lambda: 'operator view render worker failed' if fault == 'worker' else None
    now = [0]
    video = episode_video.EpisodeTicks(ring, worker, clock=lambda: now[0],
        sleep=lambda _: now.__setitem__(0, episode_video.WORKER_TIMEOUT_S*10**9))
    for step in range(2):
        video.submit(b'state', sample(step), applied_ns=1)
    if fault == 'row':
        ring.complete(1, 2)
        ring.ack[1][0]['step'] = 4
    with pytest.raises(episode_video.EpisodeVideoError, match=reason):
        if fault == 'full':
            video.submit(b'state', sample(2), applied_ns=1)
        else:
            video.await_slot()


def test_recovery_intersects_rows_and_each_camera_pts(tmp_path, monkeypatch):
    from dexstation.recording import integrity, video

    writer = writer_for(tmp_path/'episode')
    writer.meta.update(fps=60, recording_cameras=['short', 'drift'])
    for step in range(5):
        obs = next(observations())
        obs.robot.sim_time_s = (step+1)/60
        append(writer, obs)
    writer.close('interrupted')
    timeline = {'short': [0, 1000, 2000, 3000], 'drift': [0, 1000, 2000, 3100, 4000]}
    for name in timeline:
        file = writer.path/'videos'/f'{name}.mp4'
        file.parent.mkdir(exist_ok=True)
        file.write_text(json.dumps(timeline[name]))

    def probe(path, **kwargs):
        return (dict(time_base='1/60000', has_b_frames=0, width=16, height=16),
                json.loads(path.read_text()), '')
    def trim(source, target, count):
        target.write_text(json.dumps(json.loads(source.read_text())[:count]))
    for module in (integrity, video):
        monkeypatch.setattr(module, 'probe_timeline', probe)
    monkeypatch.setattr(integrity, 'trim_video', trim)
    recovered = integrity.recover_episode(writer.path)
    assert recovered.meta['status'] == 'partial'
    assert len(recovered.workbench.rows) == 3
    assert all(camera['frame_count'] == 3 for camera in recovered.camera_videos.values())
    for path, _ in recovered.video_streams.values():
        assert json.loads(path.read_text()) == [0, 1000, 2000]
    validate_instance(json.loads((writer.path/'episode.json').read_text()), load_schema('episode'))


def test_recovery_rolls_back_a_truncated_mp4_fragment(tmp_path):
    import subprocess
    from dexstation.recording.integrity import recover_episode
    from dexstation.recording.video import ffmpeg_tool

    if not shutil.which(ffmpeg_tool('ffmpeg')) or not shutil.which(ffmpeg_tool('ffprobe')):
        pytest.skip('video fixture requires FFmpeg and ffprobe')
    writer = writer_for(tmp_path/'episode')
    writer.meta.update(fps=60, recording_cameras=['sample'])
    path = writer.path/'videos/sample.mp4'
    path.parent.mkdir()
    for step in range(6):
        obs = next(observations())
        obs.robot.sim_time_s = (step+1)/60
        append(writer, obs)
    writer.close('interrupted')
    subprocess.run([ffmpeg_tool('ffmpeg'), '-v', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
        '-video_size', '16x16', '-framerate', '60', '-i', 'pipe:0',
        '-c:v', 'libx264rgb', '-threads', '1', '-g', '2', '-bf', '0',
        '-movflags', '+empty_moov+frag_keyframe+default_base_moof',
        '-video_track_timescale', '60000', str(path)], input=bytes(16*16*3*6), check=True)
    content = path.read_bytes()
    fragments, offset = [], 0
    while offset < len(content):
        length = int.from_bytes(content[offset:offset+4], 'big')
        assert length >= 8
        if content[offset+4:offset+8] == b'moof':
            fragments.append(offset)
        offset += length
    assert len(fragments) == 3
    path.write_bytes(content[:fragments[-1]+8])
    episode = recover_episode(writer.path)
    assert episode.meta['status'] == 'partial'
    assert episode.meta['rows'] == episode.camera_videos['sample']['frame_count'] == 4
    assert [step for step, _ in episode.camera_frames('sample')] == [0, 1, 2, 3]


def test_operator_worker_exit_fails_finalize_even_with_all_video_receipts():
    ring = FakeTransport()
    video = episode_video.EpisodeTicks(ring, lambda: 'operator view gateway worker failed')
    with pytest.raises(episode_video.EpisodeVideoError, match='gateway worker failed'):
        video.finish()
    assert video.needs_restart


def test_binary_tick_ring_reads_ordered_frames_and_json_control_packets():
    class Slot:
        def write(self, payload):
            self.latest = (1, payload)

        def read(self):
            return getattr(self, 'latest', None)

    writer = episode_video.TickRing.__new__(episode_video.TickRing)
    reader = episode_video.TickRing.__new__(episode_video.TickRing)
    writer.requests = reader.requests = [Slot() for _ in range(episode_video.TICK_SLOTS)]
    writer.sequence = reader.sequence = 0
    writer.send(dict(kind='start', episode='clip'))
    assert reader.receive() == dict(kind='start', sequence=1, episode='clip')
    state = dict(applied_ns=1, arm_q=[[0.] * 7] * 2, step=101)
    writer.send_frame(pack_snapshot(state), 0)
    assert reader.receive() == dict(kind='frame', sequence=2, step=0,
                                    state=dict(state, episode_step=0))
    assert reader.receive() is None
    writer.send_frame(pack_snapshot(state), 1)
    writer.send(dict(kind='finish'))
    assert reader.receive()['state']['episode_step'] == 1
    assert reader.receive() == dict(kind='finish', sequence=4)
