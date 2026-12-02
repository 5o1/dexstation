"""Collection phase extraction preserves interruption and nested cleanup order."""
import asyncio
from types import SimpleNamespace

import pytest

from dexstation.runtime.controller import CollectionController, CollectionOptions
from test_session_compose import simulated


@pytest.mark.parametrize('failure', [None, KeyboardInterrupt, RuntimeError, asyncio.CancelledError])
def test_run_phases_preserve_interruptions_and_partial_progress(tmp_path, failure):
    controller = CollectionController(CollectionOptions('sapien', 'udp', tmp_path, None))
    events = []
    controller.source = SimpleNamespace(close=lambda: events.append('source'), decode_errors=0)
    controller.session = SimpleNamespace(writer=None, close=lambda status: events.append(('session', status)))
    controller.view = SimpleNamespace(close=lambda **kwargs: events.append(('view', kwargs)))
    controller.backend = SimpleNamespace(close=lambda: events.append('backend'))
    controller.hardware = SimpleNamespace(close=lambda: events.append('hardware'))
    controller.boundary = lambda: events.append('boundary') or 0
    controller.emit = lambda force=False: events.append(('emit', controller.state))

    def setup(entry, capabilities, progress):
        events.append('setup')
        return ()

    def steps(capabilities, progress):
        events.append('steps')
        progress.ticks = 2
        if failure:
            raise failure('interrupted')

    controller._setup_run = setup
    controller._run_steps = steps
    if failure in (RuntimeError, asyncio.CancelledError):
        with pytest.raises(failure, match='interrupted'):
            controller.run()
        assert not (tmp_path / 'result.json').exists()
    else:
        assert controller.run()['ticks'] == 2
    assert events == [
        'setup', 'steps', 'source', 'boundary',
        ('session', 'complete' if failure is None else 'interrupted'),
        ('view', {'cancelled': False}), 'backend', 'hardware',
        ('emit', 'failed' if failure is RuntimeError else 'stopped'),
    ]
    assert controller.error == ('interrupted' if failure is RuntimeError else None)
    assert controller.view is None


@pytest.mark.parametrize('failed_resource', ['source', 'session', 'view', 'backend', 'hardware'])
def test_finalization_keeps_nested_cleanup_on_close_failure(tmp_path, failed_resource):
    controller = CollectionController(CollectionOptions('sapien', 'udp', tmp_path, None))
    events = []

    def close(name):
        events.append(name)
        if name == failed_resource:
            raise RuntimeError(name)

    controller.source = SimpleNamespace(close=lambda: close('source'))
    controller.session = SimpleNamespace(writer=None, close=lambda status: close('session'))
    controller.view = SimpleNamespace(close=lambda **kwargs: close('view'))
    controller.backend = SimpleNamespace(close=lambda: close('backend'))
    controller.hardware = SimpleNamespace(close=lambda: close('hardware'))
    controller.boundary = lambda: events.append('boundary') or 0
    controller.emit = lambda force=False: events.append('emit')
    with pytest.raises(RuntimeError, match=failed_resource):
        controller._finalize_run(False)
    expected = ['source']
    if failed_resource != 'source':
        expected += ['boundary', 'session']
    expected += ['view', 'backend', 'hardware']
    if failed_resource not in ('backend', 'hardware'):
        expected += ['emit']
    assert events == expected
    assert controller.view is None


def test_setup_failure_still_finalizes_owned_resources(tmp_path):
    controller = CollectionController(CollectionOptions('sapien', 'udp', tmp_path, None))
    events = []
    controller.source = SimpleNamespace(close=lambda: events.append('source'))
    controller.backend = SimpleNamespace(close=lambda: events.append('backend'))
    controller.hardware = SimpleNamespace(close=lambda: events.append('hardware'))
    controller.emit = lambda force=False: events.append(('emit', controller.state))

    def setup(*args):
        raise RuntimeError('setup failed')

    controller._setup_run = setup
    with pytest.raises(RuntimeError, match='setup failed'):
        controller.run()
    assert events == ['source', 'backend', 'hardware', ('emit', 'failed')]
    assert not (tmp_path / 'result.json').exists()


@pytest.mark.parametrize(('clock', 'failure'), [('lockstep', KeyboardInterrupt), ('lockstep', RuntimeError),
                                                  ('lockstep', FloatingPointError),
                                                  ('lockstep', asyncio.CancelledError), ('realtime', RuntimeError)])
def test_actual_step_loop_failure_finalizes_recording(simulated, tmp_path, monkeypatch, clock, failure):
    import json
    from dexstation.runtime import controller as module
    from test_session_compose import SceneBackend, replay_npz

    class InterruptedBackend(SceneBackend):
        steps = 0

        def step(self, dt):
            self.steps += 1
            if self.steps == 2:
                raise failure('second step')
            super().step(dt)

    monkeypatch.setattr(module, 'create_backend', lambda name, scene, **kwargs: InterruptedBackend(scene))
    output = tmp_path / 'collection'
    controller = CollectionController(CollectionOptions(
        'sapien', 'replay', output, .06, replay=replay_npz(tmp_path / 'replay.npz'),
        motion_profile='legacy', record=True, rate_hz=50, clock=clock))
    if failure is KeyboardInterrupt:
        assert controller.run()['ticks'] == 1
    else:
        with pytest.raises(failure, match='second step'):
            controller.run()
        assert not (output / 'result.json').exists()
    assert controller.backend.steps == 2
    assert controller.backend.closed
    assert controller.session.control_log.closed
    assert controller.session.writer is None
    assert controller.state == ('failed' if failure in (RuntimeError, FloatingPointError) else 'stopped')
    episode = json.loads((output / 'episode-000000/episode.json').read_text())
    assert episode['status'] == 'interrupted'
    assert episode['rows'] == 1
    if clock == 'realtime':
        validity = episode['platform_validity']
        assert validity['status'] == 'invalid'
        assert validity['ticks'] == 1
        interval, = validity['invalid_intervals']
        assert interval['reason'] == 'session_failure'
        assert interval['first_tick'] == interval['last_tick'] == 2
        assert interval['detail'] == 'second step'


@pytest.mark.parametrize('stop_recording_first', [False, True])
def test_duration_limit_names_the_recording_stop(tmp_path, monkeypatch, stop_recording_first, permissive_workspace_limits):
    import json
    from dexstation.recording import session as recording_session
    from dexstation.recording.episode import FINGERS, SIDES
    # Fingertip offsets come from hand meshes that are not part of this checkout; they do not affect stop reasons.
    monkeypatch.setattr(recording_session, 'fingertip_offsets', lambda spec: {s: {f: [0., 0., 0.] for f in FINGERS} for s in SIDES})
    from dexstation.runtime import controller as module
    from test_session_compose import SceneBackend, replay_npz

    monkeypatch.setattr(module, 'create_backend', lambda name, scene, **kwargs: SceneBackend(scene))
    output = tmp_path / 'collection'
    controller = CollectionController(CollectionOptions(
        'sapien', 'replay', output, .06, replay=replay_npz(tmp_path / 'replay.npz'),
        motion_profile='legacy', record=True, rate_hz=50))
    if stop_recording_first:
        original = controller._run_steps

        def stop_then_run(*args):
            controller.control(dict(action='stop', client='operator'))
            return original(*args)
        monkeypatch.setattr(controller, '_run_steps', stop_then_run)
    controller.run()
    episode = json.loads((output / 'episode-000000/episode.json').read_text())
    # status still describes the files (complete and checkable); stopped_by says why the recording ended.
    assert episode['status'] == 'complete'
    assert episode['session']['stopped_by'] == ('operator' if stop_recording_first else 'duration_limit')



@pytest.mark.parametrize('reason', [
    'hand motors outside 0..255',
    'invalid or backwards motion clock',
    'takeover timestamps must be finite and monotonic per side',
])
def test_rejected_control_tick_keeps_collection_running(simulated, tmp_path, monkeypatch, reason):
    import json
    from dexstation.contracts.backend import ControlTickError
    from dexstation.runtime import controller as module
    from test_session_compose import SceneBackend, replay_npz

    class Backend(SceneBackend):
        steps = 0

        def step(self, dt):
            self.steps += 1
            if self.steps == 2:
                raise ControlTickError(reason)
            super().step(dt)

    monkeypatch.setattr(module, 'create_backend', lambda name, scene, **kwargs: Backend(scene))
    output = tmp_path/'collection'
    controller = CollectionController(CollectionOptions(
        'sapien', 'replay', output, .08, replay=replay_npz(tmp_path/'input.npz'),
        motion_profile='legacy', record=True, rate_hz=50))
    captured = []
    def publish(status):
        recording = status['recording_status']
        if recording.get('last_failure') and not captured:
            captured.append(status)
            controller.controls.put(dict(action='start'))
    controller.publish = publish
    assert controller.run()['ticks'] == 4
    assert captured[0]['session_state'] == 'running'
    assert captured[0]['recording_status']['last_failure']['reason'] == f'Control tick: {reason}'
    first, second = sorted(output.glob('episode-*/episode.json'))
    assert json.loads(first.read_text())['status'] == 'failed'
    assert json.loads(second.read_text())['status'] == 'complete'
    assert json.loads(second.read_text())['rows'] == 2
