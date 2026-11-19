#!/usr/bin/env python3
"""Opt-in stage probes and a WebSocket packet counter; never decode video.

Run ``serve -- <collection server arguments>`` on the station to instrument
the existing pipeline without changing it. Run ``stages --run VIEW_DIR`` on
the station and ``client --url http://localhost:PORT`` through the tunnel.
Use the same --start-at (Unix seconds) and --seconds for both counters.
"""
import argparse
import asyncio
import json
import mmap
import os
from pathlib import Path
import signal
import statistics
import struct
import subprocess
import sys
import tempfile
import time


def emit(value):
    print(json.dumps(value, sort_keys=True), flush=True)


def install_probes():
    """Loaded only by this script's temporary sitecustomize in serve mode."""
    from dexstation.render.operator_stream import OperatorStream
    original_init = OperatorStream.__init__
    original_spawn = asyncio.create_subprocess_exec

    def journal(run, name):
        target = (Path(run) / f'fps-{name}.jsonl').open('a', buffering=1)
        def record(stage, **fields):
            target.write(json.dumps(dict(wall_ns=time.time_ns(), mono_ns=time.monotonic_ns(),
                                         stage=stage, **fields)) + '\n')
        return record

    def init(self, *args, **kwargs):
        original_init(self, *args, **kwargs)
        record = journal(self.run, self.name)
        original_json = self.timing.json
        def sent(meta):
            record('encoded', clients=meta['clients'], frame_id=meta['frame_id'],
                   encode_ns=meta['encode_ns'], send_ns=meta['sent_ns']-meta['encoded_ns'])
            original_json(meta)
        self.timing.json = sent

    class Writer:
        def __init__(self, writer, record):
            self.writer, self.record = writer, record

        def __getattr__(self, name):
            return getattr(self.writer, name)

        def write(self, data):
            self.writer.write(data)
            self.record('input', bytes=len(data))

        async def drain(self):
            start = time.monotonic_ns()
            await self.writer.drain()
            self.record('drain', duration_ns=time.monotonic_ns()-start)

    async def spawn(*args, **kwargs):
        process = await original_spawn(*args, **kwargs)
        if args and args[0] == 'ffmpeg' and '-video_size' in args:
            width, height = map(int, args[args.index('-video_size')+1].split('x'))
            name = 'aux' if width*27 == height*32 else 'main'
            process.stdin = Writer(process.stdin, journal(Path.cwd(), name))
        return process

    OperatorStream.__init__ = init
    asyncio.create_subprocess_exec = spawn
    from aiohttp import web
    original_send = web.WebSocketResponse.send_bytes
    sends = {}
    async def send(ws, data, *args, **kwargs):
        result = await original_send(ws, data, *args, **kwargs)
        # Count only the gateway, not the collection service's proxy hop.
        if (Path.cwd()/'config.json').is_file() and ws._req.path in ('/video', '/aux-video'):
            name = 'aux' if ws._req.path == '/aux-video' else 'main'
            if name not in sends:
                sends[name] = journal(Path.cwd(), name)
            sends[name]('sent', bytes=len(data))
        return result
    web.WebSocketResponse.send_bytes = send


def serve(args):
    root = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix='.fps-probes-', dir=root) as folder:
        Path(folder, 'sitecustomize.py').write_text(
            'from measure_stream_fps import install_probes\ninstall_probes()\n')
        env = dict(os.environ, PYTHONPATH=os.pathsep.join(
            [folder, str(root/'scripts'), str(root/'src')]))
        process = subprocess.Popen([sys.executable, '-m', 'dexstation.cli.server', *args], env=env)
        def stop(signum, frame):
            process.send_signal(signum)
        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGINT, stop)
        try:
            return process.wait()
        finally:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=30)


def summary(values):
    if not values:
        return None
    values = sorted(values)
    return dict(median=statistics.median(values), p95=values[int((len(values)-1)*.95)],
                max=values[-1])


def frame_metadata(memory, generation):
    length = struct.unpack_from('!I', memory, 16)[0]
    header = memory[20:20+length]
    # A writer may replace the header during the copy. Validate the generation
    # before parsing, just as Latest.read() does for the complete payload.
    if struct.unpack_from('<Q', memory)[0] != generation:
        return None
    return json.loads(header)


async def client(args):
    import aiohttp
    start = args.start_at or time.time()+args.warmup
    start_mono = time.monotonic()+start-time.time()
    stop = start_mono+args.seconds
    counts = {name: [dict(packets=0, bytes=0) for _ in range(int(args.seconds)+1)]
              for name in ('main', 'aux')}
    async with aiohttp.ClientSession() as session:
        async def consume(name, path):
            async with session.ws_connect(args.url.rstrip('/')+path, max_msg_size=0) as ws:
                if name == 'aux':
                    await ws.send_json(dict(views=args.views.split(',')))
                async for message in ws:
                    now = time.monotonic()
                    if now >= stop:
                        break
                    if message.type == aiohttp.WSMsgType.BINARY and now >= start_mono:
                        bucket = counts[name][int(now-start_mono)]
                        bucket['packets'] += 1
                        bucket['bytes'] += len(message.data)
                    elif message.type == aiohttp.WSMsgType.ERROR:
                        raise RuntimeError(f'{name}: {ws.exception()}')
        tasks = [asyncio.create_task(consume('main', '/video')),
                 asyncio.create_task(consume('aux', '/aux-video'))]
        try:
            # Detect a failed/closed stream instead of silently timing it as zero.
            done, _ = await asyncio.wait(tasks, timeout=max(0, stop-time.monotonic()),
                                         return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                task.result()
                if time.monotonic() < stop-.1:
                    raise RuntimeError('WebSocket closed before the measurement ended')
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
    emit(dict(start_at=start, end_wall=time.time(), seconds=args.seconds, streams={name: dict(
        fps=sum(b['packets'] for b in buckets)/args.seconds,
        mbps=sum(b['bytes'] for b in buckets)*8/args.seconds/1e6,
        buckets=buckets) for name, buckets in counts.items()}))


async def stages(args):
    start = args.start_at or time.time()+args.warmup
    start_mono = time.monotonic()+start-time.time()
    stop = start_mono+args.seconds
    maps, files, previous, produced, render = {}, {}, {}, {}, {}
    try:
        for name, filename in (('main', 'frame.mmap'), ('aux', 'aux-frame.mmap')):
            files[name] = (args.run/filename).open('rb')
            maps[name] = mmap.mmap(files[name].fileno(), 0, access=mmap.ACCESS_READ)
            produced[name], render[name] = 0, []
        while time.monotonic() < stop:
            for name, memory in maps.items():
                seq = struct.unpack_from('<Q', memory)[0]
                if seq % 2:
                    continue
                old = previous.get(name, seq)
                previous[name] = seq
                if time.monotonic() < start_mono:
                    continue
                produced[name] += (seq-old)//2
                if seq != old:
                    meta = frame_metadata(memory, seq)
                    if meta is not None:
                        render[name].append(meta['render_ns']/1e6)
            await asyncio.sleep(.005)
        result = {}
        for name in maps:
            events = [json.loads(line) for line in (args.run/f'fps-{name}.jsonl').read_text().splitlines()]
            events = [e for e in events if start_mono*1e9 <= e['mono_ns'] < stop*1e9]
            encoded = [e for e in events if e['stage'] == 'encoded']
            result[name] = dict(render_fps=produced[name]/args.seconds,
                input_fps=sum(e['stage']=='input' for e in events)/args.seconds,
                encoded_fps=len(encoded)/args.seconds,
                sent_fps=sum(e['stage']=='sent' for e in events)/args.seconds,
                render_ms=summary(render[name]),
                drain_ms=summary([e['duration_ns']/1e6 for e in events if e['stage']=='drain']),
                encode_ms=summary([e['encode_ns']/1e6 for e in encoded]),
                send_ms=summary([e['send_ns']/1e6 for e in encoded]))
        emit(dict(start_at=start, seconds=args.seconds, run=str(args.run), streams=result))
    finally:
        for memory in maps.values():
            memory.close()
        for file in files.values():
            file.close()


def main():
    if len(sys.argv) > 1 and sys.argv[1] == 'serve':
        rest = sys.argv[2:]
        return serve(rest[1:] if rest[:1] == ['--'] else rest)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('client', 'stages'))
    parser.add_argument('--url', default='http://127.0.0.1:18880')
    parser.add_argument('--run', type=Path)
    parser.add_argument('--seconds', type=float, default=30)
    parser.add_argument('--warmup', type=float, default=20)
    parser.add_argument('--start-at', type=float)
    parser.add_argument('--views', default='face,back,left,right,table')
    args = parser.parse_args()
    if args.seconds <= 0 or args.warmup < 0:
        parser.error('seconds must be positive and warmup nonnegative')
    if args.mode == 'stages' and args.run is None:
        parser.error('stages requires --run')
    asyncio.run(client(args) if args.mode == 'client' else stages(args))


if __name__ == '__main__':
    raise SystemExit(main())
