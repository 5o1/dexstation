"""Ordered tick transport and bounded NVENC writers for the operator workers."""

from collections import deque
import json
import queue
from struct import Struct
import subprocess
import threading
import time

from dexstation.recording.video import CODEC, FPS, encode_command, frame_mapping, frame_step, video_fps, video_path
from dexstation.render.snapshot_ipc import unpack_snapshot

# Two outstanding ticks let one render while physics computes the next.
TICK_SLOTS = 2
ENCODER_QUEUE = 2
RECEIPT_BYTES = 65536
_FRAME_MAGIC = b'DXF\x01'
_FRAME_HEADER = Struct('<4sQQ')
POLL_S = .0005
WORKER_TIMEOUT_S = 60


class EpisodeVideoError(RuntimeError):
    pass


def _json(value):
    return json.dumps(value, separators=(',', ':')).encode()


class TickRing:
    """One producer, ordered broadcast to the workers that own recorded cameras."""

    def __init__(self, run, roles, *, reading=None):
        from xbox_gamepad_physics.teleop.stream.ipc import Latest, SNAPSHOT_CAPACITY
        self.requests = [Latest(run / f'episode-tick-{slot}.mmap', SNAPSHOT_CAPACITY, reading is None)
                         for slot in range(TICK_SLOTS)]
        self.responses = {
            role: [Latest(run / f'episode-{role}-{slot}.mmap', RECEIPT_BYTES, reading is None)
                   for slot in range(TICK_SLOTS)]
            for role in roles if reading is None or role == reading
        }
        self.sequence = 0

    def send(self, request):
        self.sequence += 1
        self.requests[self.sequence % TICK_SLOTS].write(_json(dict(request, sequence=self.sequence)))
        return self.sequence

    def send_frame(self, state, step):
        self.sequence += 1
        payload = _FRAME_HEADER.pack(_FRAME_MAGIC, self.sequence, step) + state
        self.requests[self.sequence % TICK_SLOTS].write(payload)
        return self.sequence

    def receive(self):
        expected = self.sequence + 1
        result = self._read(self.requests, expected, self._read_request)
        if result is not None:
            self.sequence = expected
        return result

    def reply(self, role, response):
        self.responses[role][self.sequence % TICK_SLOTS].write(
            _json(dict(response, sequence=self.sequence)))

    @staticmethod
    def _read_request(payload, expected):
        if payload.startswith(_FRAME_MAGIC):
            _, sequence, step = _FRAME_HEADER.unpack_from(payload)
            if sequence == expected:
                state = unpack_snapshot(payload[_FRAME_HEADER.size:])
                state['episode_step'] = step
                return dict(kind='frame', sequence=sequence, step=step, state=state)
        else:
            return TickRing._read_json(payload, expected)

    @staticmethod
    def _read_json(payload, expected):
        value = json.loads(payload)
        if value['sequence'] == expected:
            return value

    @staticmethod
    def _read(slots, sequence, decode):
        data = slots[sequence % TICK_SLOTS].read()
        if data:
            return decode(data[1], sequence)

    def replies(self, sequence):
        replies = [self._read(slots, sequence, self._read_json) for slots in self.responses.values()]
        return replies if all(reply is not None for reply in replies) else None

    def close(self):
        for slot in [*self.requests, *(slot for slots in self.responses.values() for slot in slots)]:
            slot.close()


class EpisodeTicks:
    """Control-side backpressure and pipeline measurements for completed rows."""

    def __init__(self, ring, worker_error, *, clock=time.monotonic_ns, sleep=time.sleep):
        self.ring = ring
        self.worker_error = worker_error
        self.clock = clock
        self.sleep = sleep
        self.pending = deque()
        self.on_receipt = None
        self.needs_restart = False

    def _ready(self, sequence, *, wait):
        expires = self.clock() + WORKER_TIMEOUT_S * 10**9
        while (replies := self.ring.replies(sequence)) is None:
            if not wait:
                return
            if error := self.worker_error():
                raise EpisodeVideoError(error)
            if self.clock() >= expires:
                raise EpisodeVideoError('Timed out waiting for episode video worker')
            self.sleep(POLL_S)
        return replies

    def _reap(self, *, wait):
        sequence, sample = self.pending[0]
        replies = self._ready(sequence, wait=wait)
        if replies is None:
            return False
        self.pending.popleft()
        for reply in replies:
            if reply['step'] != sample['step']:
                raise EpisodeVideoError('Episode render returned an unexpected control row')
        timings = {name.removesuffix('_ns') + '_s': duration / 1e9
                   for reply in replies for name, duration in reply['timing_ns'].items()}
        if self.on_receipt is not None:
            applied_ns = sample['applied_ns']
            self.on_receipt(dict(sample, timings=timings,
                apply_to_frame_ready_s=(max(r['ready_ns'] for r in replies) - applied_ns) / 1e9,
                apply_to_encode_queue_s=(max(r['enqueued_ns'] for r in replies) - applied_ns) / 1e9))
        return True

    def await_slot(self):
        while self.pending and self._reap(wait=False):
            pass
        occupancy = len(self.pending)
        wait_s = 0.
        if occupancy == TICK_SLOTS:
            started_ns = self.clock()
            self._reap(wait=True)
            wait_s = (self.clock() - started_ns) / 1e9
        return occupancy, wait_s

    def submit(self, state, sample, *, applied_ns):
        if len(self.pending) >= TICK_SLOTS:
            raise EpisodeVideoError('Episode tick transport is full')
        sample = dict(sample, applied_ns=applied_ns, queue_capacity=TICK_SLOTS)
        self.pending.append((self.ring.send_frame(state, sample['step']), sample))

    def warm(self, state):
        reply = self._ready(self.ring.send(dict(kind='warm', state=state)), wait=True)
        return {key: value / 1e9 for response in reply for key, value in response['timing_ns'].items()}

    def start(self, episode, on_receipt):
        self.on_receipt = on_receipt
        self._ready(self.ring.send(dict(kind='start', episode=episode)), wait=True)

    def finish(self):
        try:
            while self.pending:
                self._reap(wait=True)
            replies = self._ready(self.ring.send(dict(kind='finish')), wait=True)
            if error := self.worker_error():
                raise EpisodeVideoError(error)
            return [camera for reply in replies for camera in reply['cameras']]
        except EpisodeVideoError:
            self.needs_restart = True
            raise
        finally:
            self.on_receipt = None


class VideoEncoder:
    """FFmpeg raw RGB pipe owned by a background thread."""

    def __init__(self, episode, camera):
        self.camera = {key: value for key, value in camera.items() if key != "recording_fps"}
        self.fps = video_fps(camera)
        self.path = video_path(episode, camera)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.frames = queue.Queue(maxsize=ENCODER_QUEUE)
        self.error = None
        self.count = 0
        command = (encode_command(self.path, *camera['resolution']) if self.fps == FPS else
                   encode_command(self.path, *camera['resolution'], self.fps))
        self.pipe = subprocess.Popen(command, stdin=subprocess.PIPE,
                                     bufsize=0)
        self.thread = threading.Thread(target=self._write, name=f'nvenc-{camera["name"]}', daemon=True)
        self.thread.start()

    def _write(self):
        try:
            with self.pipe.stdin as stream:
                while (frame := self.frames.get()) is not None:
                    remaining = memoryview(frame)
                    while remaining:
                        remaining = remaining[stream.write(remaining):]
            if self.pipe.wait(timeout=WORKER_TIMEOUT_S):
                raise RuntimeError(f'FFmpeg NVENC encoding failed for {self.path}')
        except Exception as exc:
            self.error = exc
            if self.pipe.poll() is None:
                self.pipe.kill()
                self.pipe.wait()

    def _put(self, frame):
        while self.error is None:
            try:
                self.frames.put(frame, timeout=.1)
                return
            except queue.Full:
                pass
        raise RuntimeError(f'Episode video failed: {self.path}') from self.error

    def append(self, step, pixels):
        expected = frame_step(self.count, self.fps)
        if step < expected:
            return
        if step != expected:
            raise RuntimeError(f'Unexpected step {step} for {self.path}, expected {expected}')
        self._put(pixels)
        self.count += 1

    def finish(self):
        self._put(None)
        self.thread.join(timeout=WORKER_TIMEOUT_S)
        if self.thread.is_alive():
            self.abort()
            raise RuntimeError(f'FFmpeg NVENC finalization timed out for {self.path}')
        if self.error is not None:
            raise RuntimeError(f'Episode video failed: {self.path}') from self.error
        if self.count == 0:
            self.path.unlink(missing_ok=True)
            return None
        return dict(self.camera, file='videos/' + self.path.name, codec=dict(CODEC, fps=self.fps), frame_count=self.count,
                    mapping=frame_mapping(self.fps))

    def abort(self):
        if self.pipe.poll() is None:
            self.pipe.kill()
        while self.thread.is_alive():
            try:
                self.frames.put(None, timeout=.1)
                break
            except queue.Full:
                continue
        self.thread.join(timeout=1)
        self.pipe.wait(timeout=1)


class RenderRecording:
    """Worker side of the tick transport. A successful capture is acknowledged once."""

    def __init__(self, run, cfg, role):
        self.run = run
        self.role = role
        self.cameras = cfg.get('episode_cameras', {}).get(role, [])
        self.ring = TickRing(run, cfg['episode_cameras'], reading=role) if self.cameras else None
        self.encoders = {}

    @property
    def active(self):
        return bool(self.encoders)

    def request(self, *, prepare=lambda: None):
        if self.ring is None or (request := self.ring.receive()) is None:
            return None
        kind = request['kind']
        if kind == 'start':
            prepare()
            for camera in self.cameras:
                self.encoders[camera['name']] = VideoEncoder(self.run.parent / request['episode'], camera)
            self.ring.reply(self.role, {})
        elif kind == 'finish':
            cameras = [encoder.finish() for encoder in self.encoders.values()]
            self.encoders.clear()
            self.ring.reply(self.role, dict(cameras=[camera for camera in cameras if camera]))
        else:
            return request

    def captured(self, request, frames, timing_ns):
        if request['kind'] == 'warm':
            self.ring.reply(self.role, dict(timing_ns={
                f'{self.role}_{key}': duration for key, duration in timing_ns.items()}))
            return
        ready = time.monotonic_ns()
        for name, encoder in self.encoders.items():
            encoder.append(request['step'], frames[name])
        enqueued = time.monotonic_ns()
        self.ring.reply(self.role, dict(step=request['step'], ready_ns=ready, enqueued_ns=enqueued,
            timing_ns={f'{self.role}_{name}': duration for name, duration in
                       dict(timing_ns, enqueue_ns=enqueued-ready).items()}))

    def close(self):
        for encoder in self.encoders.values():
            encoder.abort()
        if self.ring is not None:
            self.ring.close()
