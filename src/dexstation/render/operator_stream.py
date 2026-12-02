"""One teleop mmap -> NVENC -> WebSocket channel; used for both live streams."""
import asyncio
from collections import deque
import json
import math
from struct import unpack_from
import time

from dexstation.config.environment import native_subprocess_environment
from dexstation.runtime.logs import diagnostic_file, CappedProcessLog


class OperatorStream:
    def __init__(self, run, cfg, *, auxiliary=False):
        from xbox_gamepad_physics.teleop.stream.ipc import Latest
        from dexstation.render.auxiliary_views import auxiliary_options, auxiliary_frame_capacity, frame_capacity
        options = auxiliary_options(cfg)
        self.run, self.cfg, self.auxiliary = run, cfg, auxiliary
        self.name = 'aux' if auxiliary else 'main'
        self.width = options['width'] if auxiliary else cfg['width']
        self.height = options['height'] if auxiliary else cfg['height']
        self.fps = (max((cfg['camera_fps'][name] for name in cfg['auxiliary_views']), default=cfg['fps'])
                    if auxiliary else cfg['fps'])
        capacity = auxiliary_frame_capacity(cfg) if auxiliary else frame_capacity(self.width, self.height)
        self.frames = Latest(run/('aux-frame.mmap' if auxiliary else 'frame.mmap'), capacity)
        self.demand = Latest(run/'aux-demand.mmap', 4096) if auxiliary else None
        self.peers = {}
        self.closing = False
        self.fifo = asyncio.Queue(maxsize=3)
        self.encoded_count = 0
        self.codec = None
        self.recent = deque(maxlen=600)
        self.latest = {}
        self.encoder = None
        self.reader = None
        self.encoder_subscription = None
        self.requested_views = []
        self.requested_sizes = None
        self.subscription_revision = 0
        self.encoder_log = CappedProcessLog(run/('aux-encoder.log' if auxiliary else 'encoder.log'))
        self.timing = diagnostic_file(run, 'aux_stream_timing.jsonl' if auxiliary else 'stream_timing.jsonl', cfg)
        self.recording = diagnostic_file(run, 'auxiliary.h264' if auxiliary else 'operator.h264', cfg)
        self.tasks = []
        if self.demand:
            self._update_demand()

    def _update_demand(self):
        from dexstation.render.auxiliary_views import selected_views, tile_size
        cfg = getattr(self, 'cfg', None) or {}
        peers = list(self.peers.values())
        held = getattr(self, 'disconnect_holds', {})
        if held:
            peers.append(dict(views=list(held), sizes={n: size for n, (_, size) in held.items() if size}))
        names = selected_views(list({v for p in peers for v in p['views']}),
            cfg.get('auxiliary_views', ('table',)))
        sizes = None
        if any(p.get('sizes') for p in peers):
            sizes = {}
            for name in names:
                requests = [p.get('sizes', {}).get(name, [960, 540])
                            for p in peers if name in p['views']]
                largest = max(requests, key=lambda size: math.prod(tile_size(cfg, size)))
                sizes[name] = [min(n, cap) for n, cap in zip(largest, (960, 540))]
        if names != getattr(self, 'requested_views', []) or sizes != getattr(self, 'requested_sizes', None):
            self.subscription_revision = getattr(self, 'subscription_revision', 0) + 1
        self.requested_views = names
        self.requested_sizes = sizes
        self.demand.write(json.dumps(names if sizes is None else dict(views=names, sizes=sizes)).encode())

    def encoder_args(self):
        size = self.cfg.get('auxiliary' if self.auxiliary else 'collection_main', {})
        # Keep the main stream's bits per pixel/frame and 50 ms buffer duration.
        def rate_arg(value):
            value = max(1, round(value))
            return (f'{value//1_000_000}M' if value % 1_000_000 == 0 else
                    f'{value//1_000}k' if value % 1_000 == 0 else str(value))

        bitrate = size.get('bitrate', rate_arg(
            6_000_000 * self.width * self.height * self.fps / (1280 * 720 * 60)))
        # FFmpeg rate suffixes are decimal unless followed by i; B means bytes.
        import re
        match = re.fullmatch(r'([\d.eE+-]+)([kKMGTP]?)(i?)(B?)', str(bitrate))
        number, suffix, binary, byte = match.groups()
        rate = float(number) * (1024 if binary else 1000) ** ('kKMGTP'.index(suffix.upper()) if suffix else 0)
        rate *= 8 if byte else 1
        bufsize = rate_arg(rate * 300_000 / 6_000_000)
        # H.264 Table A-1, Main profile: level, MaxMBPS, MaxFS, MaxBR (kbit/s).
        # No B frames/lookahead; also enforce the per-axis sqrt(8 * MaxFS) limit.
        levels = (
            ('1', 1485, 99, 64), ('1b', 1485, 99, 128),
            ('1.1', 3000, 396, 192), ('1.2', 6000, 396, 384),
            ('1.3', 11880, 396, 768), ('2', 11880, 396, 2000),
            ('2.1', 19800, 792, 4000), ('2.2', 20250, 1620, 4000),
            ('3', 40500, 1620, 10000), ('3.1', 108000, 3600, 14000),
            ('3.2', 216000, 5120, 20000), ('4', 245760, 8192, 20000),
            ('4.1', 245760, 8192, 50000), ('4.2', 522240, 8704, 50000),
            ('5', 589824, 22080, 135000), ('5.1', 983040, 36864, 240000),
            ('5.2', 2073600, 36864, 240000), ('6', 4177920, 139264, 240000),
            ('6.1', 8355840, 139264, 480000), ('6.2', 16711680, 139264, 800000))
        mb_width, mb_height = (self.width + 15) // 16, (self.height + 15) // 16
        level = next(name for name, mbps, fs, br in levels
                     if mb_width * mb_height <= fs and
                     mb_width * mb_height * self.fps <= mbps and
                     max(mb_width, mb_height) ** 2 <= 8 * fs and rate <= br * 1000)
        # Prefix each main packet with its size on the same pipe. Raw Annex-B
        # alone requires the next frame's AUD to delimit the current frame.
        output = (['-f','h264','pipe:1'] if self.auxiliary else
                  ['-map','0:v:0','-f','tee',
                   '[f=framecrc:flush_packets=1]pipe:1|[f=h264:flush_packets=1]pipe:1'])
        return ['ffmpeg','-hide_banner','-loglevel','warning','-threads','2','-filter_threads','2',
            '-f','rawvideo','-pixel_format','rgb24','-video_size',f'{self.width}x{self.height}',
            '-framerate',str(self.fps),'-i','pipe:0','-an','-c:v','h264_nvenc','-preset','p1',
            '-tune','ull','-profile:v','main','-level:v',level,'-gpu','0','-bf','0','-rc-lookahead','0',
            '-zerolatency','1','-delay','0','-g',str(max(1,self.fps//2)),'-b:v',bitrate,'-maxrate',bitrate,
            '-bufsize',bufsize,'-aud','1','-vsync','0','-flush_packets','1',*output]

    async def video(self, request):
        from aiohttp import web, WSMsgType
        from dexstation.render.auxiliary_views import selected_views
        if self.closing:
            return web.Response(status=503,text='stream stopped')
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        if self.closing:
            await ws.close()
            return ws
        self.peers[ws] = dict(key=True, views=[])
        try:
            async for message in ws:
                if self.auxiliary and message.type == WSMsgType.TEXT:
                    try:
                        value = json.loads(message.data)
                        requested = value['views']
                        if not isinstance(requested, list) or not all(isinstance(v, str) for v in requested):
                            raise TypeError('views must be a list of names')
                        # A page cached from an older release may still ask for
                        # a removed camera; serve the views that exist.
                        from dexstation.render.auxiliary_views import AUXILIARY_VIEWS
                        cfg = getattr(self, 'cfg', None) or {}
                        available = cfg.get('auxiliary_views', AUXILIARY_VIEWS)
                        names = selected_views([v for v in requested if v in available], available)
                        sizes = value.get('sizes', {})
                        if not isinstance(sizes, dict) or any(
                                not isinstance(size, list) or len(size) != 2 or
                                any(type(n) is not int or n < 2 for n in size)
                                for name, size in sizes.items() if name in names):
                            raise ValueError('sizes must contain positive pixel pairs')
                    except (ValueError, TypeError, KeyError):
                        await ws.close(code=1008, message=b'invalid auxiliary views')
                        break
                    self.peers[ws]['views'] = names
                    self.peers[ws]['sizes'] = {name: sizes[name] for name in names if name in sizes}
                    self.peers[ws]['key'] = True
                    self._update_demand()
                    if hasattr(self, '_diagnostic'):
                        self._diagnostic(dict(event='subscription', page=id(ws), views=names, sizes=sizes))
        finally:
            self.peers.pop(ws, None)
            if self.demand and not self.closing:
                self._update_demand()
        return ws

    async def raw_writer(self):
        from xbox_gamepad_physics.teleop.stream.ipc import unpack
        generation = 0
        while True:
            if self.auxiliary and not any(p['views'] for p in self.peers.values()):
                await asyncio.sleep(.05)
                continue
            data = self.read_frame(generation)
            if data and data[0] != generation:
                generation = data[0]
                metadata, rgb = unpack(data[1])
                if self.auxiliary and metadata['views'] != self.requested_views:
                    # The mmap can still contain an atlas from the old demand.
                    continue
                if self.auxiliary and getattr(self, 'requested_sizes', None) is not None:
                    from dexstation.render.auxiliary_views import atlas_tiles
                    # A same-size atlas can still contain stale tile rectangles.
                    if metadata['tiles'] != atlas_tiles(self.cfg, names=self.requested_views, sizes=self.requested_sizes):
                        continue
                subscription = self.subscription_revision if self.auxiliary else None
                if self.encoder is not None and self.auxiliary and (
                        self.encoder_subscription != subscription or
                        (self.width, self.height) != (metadata['width'], metadata['height'])):
                    await self._stop_encoder()
                if self.encoder is None:
                    if self.auxiliary:
                        self.width, self.height = metadata['width'], metadata['height']
                    self.codec = None
                    self.encoder_subscription = subscription
                    self.encoder = await asyncio.create_subprocess_exec(*self.encoder_args(),
                        stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=self.encoder_log,
                        env=native_subprocess_environment())
                    for peer in self.peers.values():
                        peer['key'] = True
                    self.reader = asyncio.create_task(self.encoded_reader())
                    self.tasks.append(self.reader)
                metadata['encoder_input_ns'] = time.monotonic_ns()
                await self.fifo.put(metadata)
                self.encoder.stdin.write(rgb)
                await self.encoder.stdin.drain()
            else:
                await asyncio.sleep(.001)

    def read_frame(self, previous):
        # Latest puts its seqlock counter in the first eight bytes. Avoid
        # copying unchanged pixels while polling. Latest.read validates the
        # generation again around the full payload copy.
        memory = getattr(self.frames, 'memory', None)
        if memory is not None:
            generation, = unpack_from('<Q', memory)
            if generation == previous or generation % 2:
                return None
        return self.frames.read()

    async def encoded_units(self, stdout):
        if self.auxiliary:
            from xbox_gamepad_physics.teleop.stream.h264 import AccessUnits
            parser = AccessUnits()
            while data := await stdout.read(65536):
                for unit in parser.feed(data):
                    yield unit
            return
        while line := await stdout.readline():
            if line.startswith(b'#'):
                continue  # framecrc stream header
            fields = line.split(b',', 5)
            size = int(fields[4]) if len(fields) == 6 else 0
            if size <= 0:
                raise RuntimeError('Invalid main encoder packet header')
            yield await stdout.readexactly(size)

    async def encoded_reader(self):
        from xbox_gamepad_physics.teleop.stream.gateway import client_operation
        from xbox_gamepad_physics.teleop.stream.h264 import info
        from xbox_gamepad_physics.teleop.stream.ipc import packet
        encoder = self.encoder
        subscription = self.encoder_subscription
        async for unit in self.encoded_units(encoder.stdout):
            metadata = await self.fifo.get()
            if self.auxiliary and subscription != self.subscription_revision:
                continue
            key, new_codec = info(unit)
            self.codec = new_codec or self.codec
            end = time.monotonic_ns()
            metadata.update(key=key, codec=self.codec, encoded_ns=end,
                            encode_ns=end-metadata['encoder_input_ns'])
            self.recording.write(unit)
            message = packet(metadata, unit)
            for ws, peer in list(self.peers.items()):
                if peer['key'] and not key:
                    continue
                peer['key'] = False
                try:
                    await client_operation(ws.send_bytes(message), .05)
                except Exception:
                    self.peers.pop(ws, None)
                    if self.demand:
                        self._update_demand()
                    if ws._req and ws._req.transport:
                        ws._req.transport.abort()
            metadata['sent_ns'] = time.monotonic_ns()
            metadata['clients'] = len(self.peers)
            self.timing.json({k:v for k,v in metadata.items() if k not in (
                'overlay','signals','gamepad_signal','sim_time_s','arm_clamps','candidate_side')})
            self.encoded_count += 1
            self.recent.append((end, (end-metadata['applied_ns'])/1e6))
            self.frame_encoded(metadata, end)
            self.latest = metadata
            if self.encoded_count == 1 and not self.auxiliary:
                (self.run/'first_frame').write_text(str(end / 1e9))
        raise RuntimeError(f'{self.name} encoder stopped; see {self.run / ("aux-encoder.log" if self.auxiliary else "encoder.log")}')

    def frame_encoded(self, metadata, end):
        pass

    async def _stop_encoder(self):
        if self.reader:
            reader = self.reader
            self.reader = None
            self.tasks.remove(reader)
            reader.cancel()
            await asyncio.gather(reader, return_exceptions=True)
        if self.encoder:
            self.encoder.stdin.close()
            try:
                # Discard the old encoder's buffered output at the boundary.
                await asyncio.wait_for(self.encoder.communicate(), 3)
            except asyncio.TimeoutError:
                if self.encoder.returncode is None:
                    self.encoder.kill()
                await asyncio.wait_for(self.encoder.communicate(), 3)
            self.encoder = None
        while not self.fifo.empty():
            self.fifo.get_nowait()

    def state(self):
        import numpy as np
        now = time.monotonic_ns()
        samples = [v for v in self.recent if now-v[0] <= 10e9]
        fps = (len(samples)-1)/((now-samples[0][0])/1e9) if len(samples)>1 else 0.
        p50,p95 = map(float,np.percentile([v[1] for v in samples],[50,95])) if samples else (None,None)
        return dict(self.latest, stream=dict(frames=self.encoded_count, fps=fps, target_fps=self.fps,
            apply_to_encode_p50_ms=p50, apply_to_encode_p95_ms=p95,
            warning=fps < .9 * self.fps or p95 is None or p95>50))

    def start(self):
        self.tasks = [asyncio.create_task(self.raw_writer())]

    async def close(self):
        # Browser clients reconnect automatically; reject new peers before
        # closing existing sockets and draining the encoder.
        self.closing = True
        for task in self.tasks:
            task.cancel()
        await asyncio.gather(*self.tasks, return_exceptions=True)
        for ws in list(self.peers):
            await ws.close()
        await self._stop_encoder()
        if self.demand:
            self.demand.write(b'[]')
            self.demand.close()
        self.frames.close()
        self.encoder_log.close(); self.timing.close(); self.recording.close()


class EncoderSessionExhausted(RuntimeError):
    """An NVENC open failed specifically because its session table is full."""


def nvenc_session_exhausted(stderr):
    # 'No capable devices found' alone also describes unrelated driver faults.
    return ('OpenEncodeSessionEx failed: incompatible client key (21)' in stderr)


async def encoder_session_count():
    """Read current use, never infer the unqueryable hardware maximum."""
    try:
        process = await asyncio.create_subprocess_exec('nvidia-smi',
            '--query-gpu=encoder.stats.sessionCount', '--format=csv,noheader,nounits',
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL, env=native_subprocess_environment())
        stdout, _ = await asyncio.wait_for(process.communicate(), 1)
        return int(stdout.decode().splitlines()[0]) if process.returncode == 0 else None
    except asyncio.TimeoutError:
        process.kill()
        await process.communicate()
        return None
    except (OSError, ValueError, IndexError):
        return None


class AuxiliaryAllocation:
    """Failure-driven allocation of aux sessions; never owns the main encoder."""
    promotion_period = 5.
    reprobe_period = 60.

    def __init__(self, factory, count=encoder_session_count, clock=time.monotonic, diagnostic=lambda value: None):
        self.factory, self.count, self.clock = factory, count, clock
        self.diagnostic = diagnostic
        self.separate = []
        self.atlas = None
        self.sizes = {}
        self.ceiling = None
        self.next_probe = 0.
        self.next_reprobe = self.clock() + self.reprobe_period

    @property
    def channels(self):
        return self.separate + ([self.atlas] if self.atlas else [])

    def event(self, event, **fields):
        self.diagnostic(dict(event=event, at=self.clock(), ceiling=self.ceiling,
            next_probe=self.next_probe, next_reprobe=self.next_reprobe, separate=[c.names for c in self.separate],
            atlas=self.atlas.names if self.atlas else [], **fields))

    async def _open(self, names, atlas=False):
        try:
            return await self.factory(names, atlas)
        except EncoderSessionExhausted:
            self.ceiling = await self.count()
            self.next_probe = self.clock() + self.promotion_period
            self.next_reprobe = self.clock() + self.reprobe_period
            self.event('session_exhausted', names=names)
            raise

    async def allocate(self, names, sizes=None):
        # Compare actual encoded tile sizes, not page boxes or atlas positions.
        sizes = sizes or {}
        self.event('allocate_start', names=names)
        def unchanged(channel):
            return all(n in names and self.sizes.get(n) == sizes.get(n) for n in channel.names)
        for channel in self.channels:
            if not unchanged(channel):
                await channel.close()
        self.separate = [c for c in self.separate if unchanged(c)]
        if self.atlas and not unchanged(self.atlas):
            self.atlas = None
        covered = {n for c in self.channels for n in c.names}
        missing = [n for n in names if n not in covered]
        for index, name in enumerate(missing):
            try:
                self.separate.append(await self._open([name]))
            except EncoderSessionExhausted:
                overflow = missing[index:]
                if self.atlas:
                    overflow += self.atlas.names
                    await self.atlas.close()
                    self.atlas = None
                overflow.sort(key=names.index)
                try:
                    self.atlas = await self._open(overflow, True)
                except EncoderSessionExhausted:
                    if not self.separate:
                        raise
                    self.separate.sort(key=lambda c: names.index(c.names[0]))
                    last = self.separate.pop()
                    overflow = last.names + overflow
                    await last.close()
                    self.atlas = await self._open(overflow, True)
                break
        self.separate.sort(key=lambda c: names.index(c.names[0]))
        self.sizes = {n: sizes.get(n) for n in names}

    async def promote(self):
        now = self.clock()
        if not self.atlas or (now < self.next_probe and now < self.next_reprobe):
            return False
        self.next_probe = now + self.promotion_period
        count = await self.count()
        forced = now >= self.next_reprobe
        self.event('promotion_check', session_count=count, forced=forced)
        old = self.atlas
        # A singleton already has a full-frame path; release its atlas identity
        # before replacing it so conversion to a direct stream needs no extra slot.
        if len(old.names) == 1:
            self.next_reprobe = now + self.reprobe_period
            await old.close()
            self.atlas = None
            self.separate.append(await self._open(old.names))
            if self.ceiling is not None and count is not None and count > self.ceiling:
                self.ceiling = None
            self.event('promotion_success', view=old.names[0])
            return True
        if self.ceiling is not None and count is not None and count >= self.ceiling and not forced:
            self.event('promotion_full', session_count=count)
            return False
        self.next_reprobe = now + self.reprobe_period
        try:
            channel = await self._open(old.names[:1])
        except EncoderSessionExhausted:
            self.event('promotion_exhausted')
            return False
        self.separate.append(channel)
        await old.close()
        self.atlas = None
        self.atlas = await self._open(old.names[1:], True)
        # This promotion adds one live session to the sampled count. A success
        # at or above the old ceiling disproves that ceiling, even if NVML lags.
        if self.ceiling is not None and count is not None and count >= self.ceiling:
            self.ceiling = None
        self.event('promotion_success', view=old.names[0])
        return True

    async def close(self):
        for channel in self.channels:
            await channel.close()
        self.separate = []
        self.atlas = None


class AuxiliaryChannel(OperatorStream):
    """One encoder/socket path using the main stream's packet and reader code."""
    def __init__(self, owner, names, atlas, identifier):
        self.__dict__.update(run=owner.run, cfg=owner.cfg, auxiliary=True,
            name=identifier, names=list(names), atlas=atlas, peers={}, closing=False,
            fps=max(owner.cfg['camera_fps'][name] for name in names),
            encoder=None, reader=None, codec=None, tasks=[],
            demand=None, encoder_subscription=0, subscription_revision=0,
            fifo=asyncio.Queue(maxsize=3), encoded_count=0, recent=deque(maxlen=600), latest={})
        self.encoder_log = CappedProcessLog(self.run / f'{identifier}-encoder.log')
        self.timing = diagnostic_file(self.run, f'{identifier}_timing.jsonl', self.cfg)
        self.recording = diagnostic_file(self.run, f'{identifier}.h264', self.cfg)
        self.stderr = ''
        self.stderr_task = None
        self.close_task = None
        self.last_capture = {}
        self.view_samples = {name: deque(maxlen=600) for name in names}

    def frame_encoded(self, metadata, end):
        for name, capture in metadata.get('view_frames', {}).items():
            if self.last_capture.get(name) != capture:
                self.view_samples[name].append(end)
                self.last_capture[name] = capture

    def view_fps(self, now):
        for name, window in self.view_samples.items():
            samples = [value for value in window if now - value <= 10_000_000_000]
            fps = (len(samples)-1) * 1e9 / (now-samples[0]) if len(samples) > 1 else 0.
            yield name, fps

    async def open(self, meta, rgb):
        import os
        self.width, self.height = meta['width'], meta['height']
        try:
            self.encoder = await asyncio.create_subprocess_exec(*self.encoder_args(),
                stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE,
                env=native_subprocess_environment())
            async def errors():
                while chunk := await self.encoder.stderr.read(4096):
                    self.stderr = (self.stderr + chunk.decode(errors='replace'))[-16384:]
                    os.write(self.encoder_log.fileno(), chunk)
            self.stderr_task = asyncio.create_task(errors())
            self.reader = asyncio.create_task(self.encoded_reader())
            self.tasks = [self.reader]
            # AccessUnits emits an AU at the next AUD boundary.
            await self.feed(meta, rgb)
            await self.feed(meta, rgb)
            async def ready():
                while not self.encoded_count:
                    if self.reader.done():
                        self.reader.result()
                    await asyncio.sleep(.002)
            await asyncio.wait_for(ready(), 3)
        except BaseException as error:
            await self.close()
            if isinstance(error, Exception) and nvenc_session_exhausted(self.stderr):
                raise EncoderSessionExhausted(self.stderr) from error
            raise

    async def feed(self, meta, rgb):
        for task in self.tasks:
            if task.done():
                task.result()
        metadata = dict(meta, encoder_input_ns=time.monotonic_ns())
        await self.fifo.put(metadata)
        self.encoder.stdin.write(rgb)
        await self.encoder.stdin.drain()

    async def close(self):
        self.closing = True
        if self.close_task is None:
            self.close_task = asyncio.create_task(self._close())
        await asyncio.shield(self.close_task)

    async def _close(self):
        self.closing = True
        for ws in list(self.peers):
            await ws.close()
        if self.reader:
            self.reader.cancel()
            await asyncio.gather(self.reader, return_exceptions=True)
            self.tasks = []
            self.reader = None
        if self.encoder:
            self.encoder.stdin.close()
            drain = asyncio.create_task(self.encoder.stdout.read())
            try:
                await asyncio.wait_for(self.encoder.wait(), 3)
            except asyncio.TimeoutError:
                self.encoder.kill()
                await self.encoder.wait()
            await drain
            try:
                await self.encoder.stdin.wait_closed()
            except (BrokenPipeError, ConnectionResetError):
                pass
            if self.stderr_task:
                await self.stderr_task
            self.encoder = None
        self.encoder_log.close()
        self.timing.close()
        self.recording.close()

    async def video(self, request):
        # Stream sockets carry binary video only; control sockets own demand.
        from aiohttp import web
        if self.closing:
            return web.Response(status=404, text='allocation expired')
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        if self.closing:
            await ws.close()
            return ws
        self.peers[ws] = dict(key=True, views=[])
        try:
            async for _ in ws:
                pass
        finally:
            self.peers.pop(ws, None)
        return ws


class AuxiliaryStreams(OperatorStream):
    """One shared allocation for the union of every page's subscriptions."""
    # Match the client's AUX_HIDDEN_GRACE_MS = 600000.
    AUX_DISCONNECT_HOLD_S = 600

    def __init__(self, run, cfg, *, main_ready=lambda: True):
        super().__init__(run, cfg, auxiliary=True)
        self.main_ready = main_ready
        self.allocation_log = diagnostic_file(run, 'aux_allocation.jsonl', cfg)
        self.allocation_serial = 0
        self.allocation = AuxiliaryAllocation(self._open_channel, diagnostic=self._diagnostic)
        self.sequence = 0
        self.allocation_revision = -1
        self.source = None
        self.announcement = dict(type='allocation', streams=[])

    def _update_demand(self):
        from dexstation.render.auxiliary_views import tile_size
        now = getattr(self, 'disconnect_clock', time.monotonic)()
        previous = getattr(self, 'control_subscriptions', {})
        holds = getattr(self, 'disconnect_holds', {})
        active = {n for peer in self.peers.values() for n in peer['views']}
        for ws, peer in previous.items():
            if ws in self.peers:
                continue
            for name in peer['views']:
                if name in active:
                    continue
                size = peer['sizes'].get(name)
                if name in holds:
                    old_size = holds[name][1]
                    size = max((size, old_size), key=lambda s: math.prod(tile_size(self.cfg, s or [960, 540])))
                holds[name] = (now + self.AUX_DISCONNECT_HOLD_S, size)
        self.disconnect_holds = {n: value for n, value in holds.items()
                                 if n not in active and value[0] > now}
        # Snapshot values: live peer dictionaries are mutated before this call.
        self.control_subscriptions = {ws: dict(views=list(p['views']),
            sizes={n: list(size) for n, size in p.get('sizes', {}).items()})
            for ws, p in self.peers.items()}
        super()._update_demand()

    def _frame(self, names):
        import numpy as np
        from dexstation.render.auxiliary_views import pack_tiles
        meta, rgb = self.source
        source = np.frombuffer(rgb, dtype=np.uint8).reshape(meta['height'], meta['width'], 3)
        sizes = {n: [meta['tiles'][n]['width'], meta['tiles'][n]['height']] for n in names}
        tiles = pack_tiles({n: tuple(sizes[n]) for n in names})
        width = max(t['x'] + t['width'] for t in tiles.values())
        height = max(t['y'] + t['height'] for t in tiles.values())
        output = np.zeros((height, width, 3), dtype=np.uint8)
        for name, tile in tiles.items():
            old = meta['tiles'][name]
            output[tile['y']:tile['y']+tile['height'], tile['x']:tile['x']+tile['width']] = source[
                old['y']:old['y']+old['height'], old['x']:old['x']+old['width']]
        frame = dict(meta, width=width, height=height, views=names, tiles=tiles)
        if 'view_frames' in meta:
            frame['view_frames'] = {name: meta['view_frames'][name] for name in names
                                    if name in meta['view_frames']}
        return frame, output.tobytes()

    async def _open_channel(self, names, atlas):
        self.sequence += 1
        channel = AuxiliaryChannel(self, names, atlas, f'aux-{self.sequence}')
        await channel.open(*self._frame(names))
        return channel

    def _diagnostic(self, value):
        self.allocation_log.json(dict(monotonic_ns=time.monotonic_ns(),
            subscription_revision=self.subscription_revision, allocation_revision=self.allocation_serial, **value))

    async def _send_allocation(self, ws):
        await ws.send_json(self.announcement)
        self._diagnostic(dict(event='allocation_sent', page=id(ws), revision=self.announcement['revision']))

    async def announce(self):
        self.allocation_serial += 1
        self.announcement = dict(type='allocation', revision=self.allocation_serial, streams=[dict(id=c.name,
            path='/aux-video?stream='+c.name, views=c.names, atlas=c.atlas,
            tiles=c.latest['tiles']) for c in self.allocation.channels])
        self._diagnostic(dict(event='allocation', **self.announcement))
        for ws in list(self.peers):
            try:
                await asyncio.wait_for(self._send_allocation(ws), .05)
            except (OSError, asyncio.TimeoutError):
                await ws.close()

    async def video(self, request):
        if identifier := request.query.get('stream'):
            from aiohttp import web
            channel = next((c for c in self.allocation.channels if c.name == identifier), None)
            return await channel.video(request) if channel else web.Response(status=404, text='allocation expired')
        return await super().video(request)

    async def raw_writer(self):
        from xbox_gamepad_physics.teleop.stream.ipc import unpack
        from dexstation.render.auxiliary_views import atlas_tiles
        generation = 0
        published = {}
        while True:
            if any(deadline <= getattr(self, 'disconnect_clock', time.monotonic)()
                   for deadline, _ in getattr(self, 'disconnect_holds', {}).values()):
                self._update_demand()
            if not self.requested_views:
                if self.allocation.channels:
                    await self.allocation.close()
                    await self.announce()
                self.allocation_revision = -1
                await asyncio.sleep(.05)
                continue
            if not self.main_ready():
                await asyncio.sleep(.05)
                continue
            # Rejoins receive the current allocation even without a fresh frame.
            if self.allocation_revision == self.subscription_revision:
                for ws, peer in list(self.peers.items()):
                    if peer['key']:
                        await self._send_allocation(ws)
                        peer['key'] = False
            data = self.read_frame(generation)
            if not data or data[0] == generation:
                await asyncio.sleep(.002)
                continue
            generation = data[0]
            meta, rgb = unpack(data[1])
            if meta['views'] != self.requested_views or meta['tiles'] != atlas_tiles(
                    self.cfg, names=self.requested_views, sizes=self.requested_sizes):
                continue
            self.source = meta, rgb
            revision = self.subscription_revision
            changed = self.allocation_revision != revision
            if changed:
                sizes = {n: (t['width'], t['height']) for n, t in meta['tiles'].items()}
                await self.allocation.allocate(list(meta['views']), sizes)
                self.allocation_revision = revision
                # Demand can change while encoder readiness yields to control sockets.
                # Reconcile the latest frame before publishing any transient IDs.
                if self.subscription_revision != revision:
                    continue
            else:
                changed = await self.allocation.promote()
            if changed:
                await self.announce()
            # A newly connected page needs the current shared allocation too.
            for ws, peer in list(self.peers.items()):
                if peer['key']:
                    await self._send_allocation(ws)
                    peer['key'] = False
            captures = meta.get('view_frames')
            for channel in self.allocation.channels:
                if captures is None or any(captures.get(name) != published.get(name) for name in channel.names):
                    await channel.feed(*self._frame(channel.names))
            if captures is not None:
                published = captures
            self.encoded_count = sum(c.encoded_count for c in self.allocation.channels)
            self.latest = dict(meta)

    def state(self):
        result = super().state()
        channels = [c.state()['stream'] for c in self.allocation.channels]
        now = time.monotonic_ns()
        rates = {name: fps for channel in self.allocation.channels for name, fps in channel.view_fps(now)}
        minimum = self.cfg['aux_min_fps']
        declared = self.cfg['camera_fps']
        views = {name: dict(target_fps=declared[name], minimum_fps=min(declared[name], minimum),
                            fps=rates.get(name, 0.)) for name in self.requested_views}
        result['stream'].pop('target_fps')
        result['stream']['views'] = views
        result['stream']['fps'] = min((view['fps'] for view in views.values()), default=0.)
        for field in ('apply_to_encode_p50_ms', 'apply_to_encode_p95_ms'):
            result['stream'][field] = max((s[field] for s in channels if s[field] is not None), default=None)
        result['stream']['warning'] = not views or any(
            view['fps'] < .9 * view['target_fps'] for view in views.values())
        result['stream']['allocation'] = self.announcement['streams']
        return result

    async def close(self):
        await super().close()
        self.disconnect_holds = {}
        self.control_subscriptions = {}
        await self.allocation.close()
        self.allocation_log.close()
