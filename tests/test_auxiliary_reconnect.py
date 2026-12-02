"""Control-socket disconnect holds exercise the real demand and writer lifecycle."""
import asyncio
import json
import sys
from types import SimpleNamespace

import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from dexstation.render import operator_stream as streams
from dexstation.render.auxiliary_views import atlas_tiles


@pytest.mark.parametrize('ending', ['reconnect', 'expire', 'unsubscribe', 'stop'])
def test_control_disconnect_holds_channels_until_rejoin_expiry_or_stop(monkeypatch, ending):
    async def run():
        stream = streams.AuxiliaryStreams.__new__(streams.AuxiliaryStreams)
        names = ['face', 'back', 'left', 'right', 'table']
        stream.cfg = {'auxiliary_views': names, 'runtime_scene': {'task': {'auxiliary_cameras': [
            {'id': n, 'atlas_slot': i, 'fps': 30} for i, n in enumerate(names)]}}}
        stream.auxiliary = True
        stream.closing = False
        stream.peers = {}
        stream.requested_views, stream.requested_sizes = [], None
        stream.subscription_revision = 0
        stream.allocation_serial = 0
        stream.allocation_revision = -1
        stream.announcement = dict(type='allocation', revision=0, streams=[])
        stream.main_ready = lambda: True
        stream.encoder = stream.reader = None
        stream.fifo = asyncio.Queue()
        stream.tasks = []
        stream.encoded_count = 0
        stream.latest = {}
        now = [0.]
        stream.disconnect_clock = lambda: now[0]
        writes, opened, closed, diagnostics = [], [], [], []
        resource = SimpleNamespace(close=lambda: None, write=lambda v: None, json=diagnostics.append)
        stream.encoder_log = stream.recording = stream.timing = stream.allocation_log = resource
        stream.demand = SimpleNamespace(write=writes.append, close=lambda: None)
        generation = [0]
        paused = [False]
        def read():
            if paused[0]:
                return None
            generation[0] += 1
            return generation[0], (dict(views=stream.requested_views,
                tiles=atlas_tiles(stream.cfg, names=stream.requested_views, sizes=stream.requested_sizes)), b'')
        stream.frames = SimpleNamespace(read=read, close=lambda: None)
        monkeypatch.setitem(sys.modules, 'xbox_gamepad_physics.teleop.stream.ipc', SimpleNamespace(unpack=lambda v: v))
        stream._frame = lambda names: (dict(tiles={n: {} for n in names}), b'')
        async def factory(names, atlas):
            channel = SimpleNamespace(name=f'aux-{len(opened)+1}', names=names, atlas=atlas,
                encoder=object(), encoded_count=1, latest=dict(tiles={n: {} for n in names}))
            async def feed(*args):
                channel.encoded_count += 1
                await asyncio.sleep(.001)
            async def close():
                closed.append(channel)
            channel.feed, channel.close = feed, close
            opened.append(channel)
            return channel
        async def count(): return len(opened) - len(closed) + 1
        stream.allocation = streams.AuxiliaryAllocation(factory, count, lambda: now[0])
        stream._update_demand()
        app = web.Application()
        app.router.add_get('/aux-video', stream.video)
        async def until(predicate):
            async def wait():
                while not predicate():
                    for task in stream.tasks:
                        if task.done(): task.result()
                    await asyncio.sleep(.002)
            await asyncio.wait_for(wait(), 1)
        async with TestClient(TestServer(app)) as client:
            stream.start()
            try:
                ws = await client.ws_connect('/aux-video')
                request = dict(views=names, sizes={n: [360, 202] for n in names})
                await ws.send_json(request)
                await until(lambda: len(stream.allocation.channels) == 5)
                first = await ws.receive_json(timeout=1)
                original = list(stream.allocation.channels)
                encoders = [c.encoder for c in original]
                revision = stream.subscription_revision
                await ws.close()
                await until(lambda: not stream.peers)
                await asyncio.sleep(.07)  # Allow several empty-demand writer iterations.
                assert stream.allocation.channels == original
                assert len(opened) == 5 and not closed
                assert stream.subscription_revision == revision
                assert json.loads(writes[-1]) == request
                if ending == 'expire':
                    now[0] = 599.999
                    await asyncio.sleep(.06)
                    assert stream.allocation.channels == original
                    now[0] = 600.001
                    await until(lambda: not stream.allocation.channels)
                    assert stream.requested_views == [] and writes[-1] == b'[]'
                    assert closed == original
                elif ending == 'stop':
                    await stream.close()
                    assert stream.closing and not stream.allocation.channels
                    assert writes[-1] == b'[]' and closed == original
                    assert not stream.disconnect_holds
                else:
                    # Allocation delivery must not depend on the next rendered frame.
                    paused[0] = True
                    ws = await client.ws_connect('/aux-video')
                    await ws.send_json(request)
                    assert await ws.receive_json(timeout=1) == first
                    assert all(a is b for a, b in zip(stream.allocation.channels, original))
                    assert [c.encoder for c in original] == encoders
                    assert len(opened) == 5 and not closed
                    paused[0] = False
                    counts = [c.encoded_count for c in original]
                    await until(lambda: all(c.encoded_count > n for c, n in zip(original, counts)))
                    if ending == 'unsubscribe':
                        await ws.send_json(dict(views=[]))
                        await until(lambda: not stream.allocation.channels)
                        assert stream.peers and closed == original
                        assert writes[-1] == b'[]'
                    else:
                        now[0] = 601.
                        await asyncio.sleep(.06)
                        assert stream.allocation.channels == original
                        assert not closed  # Rejoin cancels the old deadline.
                if ending != 'stop':
                    await stream.close()
            finally:
                if not stream.closing:
                    await stream.close()
    asyncio.run(run())


def test_holds_are_per_view_and_live_unsubscribe_does_not_start_a_hold():
    stream = streams.AuxiliaryStreams.__new__(streams.AuxiliaryStreams)
    stream.cfg = {'auxiliary_views': ['face', 'table']}
    now = [0.]
    stream.disconnect_clock = lambda: now[0]
    stream.demand = SimpleNamespace(write=lambda data: None)
    stream.peers = {'a': dict(views=['face', 'table']), 'b': dict(views=['table'])}
    stream._update_demand()
    del stream.peers['a']
    stream._update_demand()
    assert set(stream.disconnect_holds) == {'face'}
    stream.peers['b']['views'] = []
    stream._update_demand()
    assert stream.requested_views == ['face']
    now[0] = 500.
    stream._update_demand()
    now[0] = 600.
    stream._update_demand()
    assert stream.requested_views == []  # Updates never extend a disconnected hold.
