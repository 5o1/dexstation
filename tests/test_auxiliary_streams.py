"""NVENC allocation policy, isolated from rendering and hardware."""
import asyncio
from types import SimpleNamespace

import pytest

from dexstation.render import operator_stream as streams


class Factory:
    def __init__(self, slots):
        self.slots = slots
        self.active = []
        self.opened = []
        self.closed = []
        self.attempts = []
        self.now = 0.
        # Main is an external session, inaccessible to the allocator.
        self.main = object()

    async def count(self):
        return len(self.active) + 1

    async def __call__(self, names, atlas):
        self.attempts.append((list(names), atlas))
        if len(self.active) >= self.slots:
            raise streams.EncoderSessionExhausted('OpenEncodeSessionEx failed: incompatible client key (21)')
        channel = SimpleNamespace(names=list(names), atlas=atlas)
        async def close():
            assert channel in self.active
            self.active.remove(channel)
            self.closed.append(channel)
        channel.close = close
        self.active.append(channel)
        self.opened.append(channel)
        return channel

    def allocator(self):
        return streams.AuxiliaryAllocation(self, self.count, lambda: self.now)


@pytest.mark.parametrize('slots', [6, 5, 3, 2, 1])
def test_failure_driven_allocation_and_main_is_never_evicted(slots):
    async def run():
        factory = Factory(slots)
        allocator = factory.allocator()
        names = ['face', 'back', 'left', 'right', 'table']
        try:
            await allocator.allocate(names)
            direct = len(names) if slots >= len(names) else slots - 1
            assert [c.names for c in allocator.separate] == [[n] for n in names[:direct]]
            assert (allocator.atlas.names if allocator.atlas else []) == names[direct:]
            assert len(factory.active) <= slots
            assert factory.main not in factory.closed
            assert [n for c in allocator.channels for n in c.names] == names
        finally:
            await allocator.close()
        assert not factory.active
    asyncio.run(run())


def test_demotes_exactly_the_last_opened_stream_to_make_room_for_atlas():
    async def run():
        factory = Factory(3)
        allocator = factory.allocator()
        await allocator.allocate(['a', 'b', 'c', 'd', 'e'])
        assert [c.names for c in factory.closed] == [['c']]
        assert factory.attempts == [(['a'], False), (['b'], False), (['c'], False),
            (['d'], False), (['d', 'e'], True), (['c', 'd', 'e'], True)]
        await allocator.close()
    asyncio.run(run())


def test_promotion_after_freed_session_preserves_priority_and_closes_empty_atlas():
    async def run():
        factory = Factory(2)
        allocator = factory.allocator()
        await allocator.allocate(['a', 'b', 'c', 'd'])
        # External use drops by two relative to the observed failure ceiling.
        factory.slots = 4
        async def freed_count(): return len(factory.active) - 1
        allocator.count = freed_count
        for expected in ['b', 'c', 'd']:
            factory.now += 5
            assert await allocator.promote()
            assert allocator.separate[-1].names == [expected]
        assert allocator.atlas is None
        assert [c.names for c in allocator.channels] == [['a'], ['b'], ['c'], ['d']]
        await allocator.close()
    asyncio.run(run())


def test_full_gpu_is_rate_limited_and_unknown_count_retries_only_every_five_seconds():
    async def run():
        factory = Factory(1)
        allocator = factory.allocator()
        await allocator.allocate(['a', 'b'])
        attempts = len(factory.attempts)
        factory.now = 4.99
        assert not await allocator.promote()
        factory.now = 5
        assert not await allocator.promote()  # NVML says still full: no open.
        assert len(factory.attempts) == attempts
        async def unknown(): return None
        allocator.count = unknown
        for _ in range(10):
            assert not await allocator.promote()
        assert len(factory.attempts) == attempts
        factory.now = 10
        assert not await allocator.promote()  # One failure, no busy retry loop.
        assert len(factory.attempts) == attempts + 1
        await allocator.close()
    asyncio.run(run())


def test_non_exhaustion_errors_propagate_instead_of_silently_using_atlas():
    async def run():
        async def broken(names, atlas): raise RuntimeError('invalid pixel format')
        allocator = streams.AuxiliaryAllocation(broken)
        with pytest.raises(RuntimeError, match='invalid pixel format'):
            await allocator.allocate(['a'])
        assert not allocator.channels
    asyncio.run(run())


def test_only_specific_open_session_error_is_exhaustion():
    assert streams.nvenc_session_exhausted('[h264_nvenc] OpenEncodeSessionEx failed: incompatible client key (21)\nNo capable devices found')
    for error in ['No capable devices found', 'OpenEncodeSessionEx failed: out of memory (10)',
                  'Cannot load libcuda.so.1', 'invalid pixel format']:
        assert not streams.nvenc_session_exhausted(error)


def test_split_and_repack_preserve_each_camera_pixels():
    import numpy as np
    from dexstation.render.auxiliary_views import atlas_tiles
    cfg = {'auxiliary_views': ['a', 'b', 'c'], 'runtime_scene': {'task': {'auxiliary_cameras': [
        {'id': n, 'atlas_slot': i} for i, n in enumerate(['a', 'b', 'c'])]}}}
    tiles = atlas_tiles(cfg, names=['a', 'b', 'c'], sizes={n: [16, 10] for n in ['a', 'b', 'c']})
    rgb = np.arange(18*32*3, dtype=np.uint8).reshape(18, 32, 3)
    stream = streams.AuxiliaryStreams.__new__(streams.AuxiliaryStreams)
    stream.cfg = cfg
    stream.source = dict(width=32, height=18, views=list(tiles), tiles=tiles), rgb.tobytes()
    for names in [['a'], ['b', 'c']]:
        meta, raw = stream._frame(names)
        result = np.frombuffer(raw, dtype=np.uint8).reshape(meta['height'], meta['width'], 3)
        for n in names:
            t, old = meta['tiles'][n], tiles[n]
            assert np.array_equal(result[t['y']:t['y']+t['height'], t['x']:t['x']+t['width']],
                rgb[old['y']:old['y']+old['height'], old['x']:old['x']+old['width']])


def test_main_readiness_shared_demand_and_explicit_unsubscribe(monkeypatch):
    import json
    import sys
    from dexstation.render.auxiliary_views import atlas_tiles
    async def run():
        names = ['a', 'b']
        cfg = {'auxiliary_views': names, 'runtime_scene': {'task': {'auxiliary_cameras': [
            {'id': n, 'atlas_slot': i} for i, n in enumerate(names)]}}}
        sent = []
        stream = streams.AuxiliaryStreams.__new__(streams.AuxiliaryStreams)
        stream.cfg = cfg
        stream.peers = {'page1': dict(views=['a'], key=False), 'page2': dict(views=['b'], key=False)}
        stream.demand = SimpleNamespace(write=sent.append)
        stream.requested_views = []
        stream.requested_sizes = None
        stream.subscription_revision = 0
        stream._update_demand()
        assert json.loads(sent[-1]) == names
        factory = Factory(2)
        stream.allocation = factory.allocator()
        stream.allocation_revision = -1
        ready = [False]
        stream.main_ready = lambda: ready[0]
        meta = dict(views=names, tiles=atlas_tiles(cfg, names=names), width=1920, height=540)
        stream.frames = SimpleNamespace(read=lambda: (1, (meta, b'')))
        monkeypatch.setitem(sys.modules, 'xbox_gamepad_physics.teleop.stream.ipc', SimpleNamespace(unpack=lambda v: v))
        async def announce(): pass
        stream.announce = announce
        stream._frame = lambda names: (dict(views=names), b'')
        original_factory = stream.allocation.factory
        async def open_channel(names, atlas):
            channel = await original_factory(names, atlas)
            async def feed(*args): pass
            channel.feed = feed
            channel.encoded_count = 1
            return channel
        stream.allocation.factory = open_channel
        writer = asyncio.create_task(stream.raw_writer())
        try:
            await asyncio.sleep(.06)
            assert not factory.attempts  # Auxiliary cannot race the main open.
            ready[0] = True
            async def wait_for_channels():
                while len(factory.active) != 2:
                    if writer.done(): writer.result()
                    await asyncio.sleep(.005)
            await asyncio.wait_for(wait_for_channels(), 1)
            for peer in stream.peers.values():
                peer['views'] = []
            stream._update_demand()
            await asyncio.sleep(.06)
            assert not factory.active
        finally:
            writer.cancel()
            await asyncio.gather(writer, return_exceptions=True)
            await stream.allocation.close()
    asyncio.run(run())


def test_control_announces_exact_paths_and_tiles_without_frame_telemetry():
    async def run():
        stream = streams.AuxiliaryStreams.__new__(streams.AuxiliaryStreams)
        messages = []
        diagnostics = []
        async def send(value): messages.append(value)
        stream.peers = {type('Peer', (), {'send_json': staticmethod(send)})(): {}}
        stream.allocation_log = SimpleNamespace(json=diagnostics.append)
        stream.subscription_revision = 3
        stream.allocation_serial = 0
        stream.allocation = SimpleNamespace(channels=[SimpleNamespace(name='aux-7', names=['a', 'b'], atlas=True,
            latest={'tiles': {'a': dict(x=0, y=0, width=320, height=180),
                              'b': dict(x=320, y=0, width=320, height=180)}})])
        await stream.announce()
        assert messages == [dict(type='allocation', revision=1, streams=[dict(id='aux-7', path='/aux-video?stream=aux-7',
            views=['a', 'b'], atlas=True, tiles=stream.allocation.channels[0].latest['tiles'])])]
        assert diagnostics[0]['event'] == 'allocation'
        assert diagnostics[1]['event'] == 'allocation_sent'
        assert diagnostics[1]['revision'] == 1
    asyncio.run(run())


def test_cancelled_close_and_repeated_close_share_one_cleanup():
    async def run():
        channel = streams.AuxiliaryChannel.__new__(streams.AuxiliaryChannel)
        channel.close_task = None
        entered, release = asyncio.Event(), asyncio.Event()
        calls = []
        async def cleanup():
            calls.append('started')
            entered.set()
            await release.wait()
            calls.append('finished')
        channel._close = cleanup
        first = asyncio.create_task(channel.close())
        await entered.wait()
        first.cancel()
        await asyncio.gather(first, return_exceptions=True)
        second = asyncio.create_task(channel.close())
        release.set()
        await second
        await channel.close()
        assert calls == ['started', 'finished']
    asyncio.run(run())


def test_resubscription_reannounces_even_when_shared_union_is_unchanged():
    from aiohttp import web
    from aiohttp.test_utils import TestClient, TestServer
    async def run():
        stream = streams.AuxiliaryStreams.__new__(streams.AuxiliaryStreams)
        stream.closing = False
        stream.allocation_log = SimpleNamespace(json=lambda value: None)
        stream.allocation_serial = 0
        stream.auxiliary = True
        stream.cfg = {'auxiliary_views': ['table']}
        stream.peers = {}
        writes = []
        stream.demand = SimpleNamespace(write=writes.append)
        stream.requested_views = []
        stream.requested_sizes = None
        stream.subscription_revision = 0
        app = web.Application()
        app.router.add_get('/aux-video', stream.video)
        async with TestClient(TestServer(app)) as client:
            ws = await client.ws_connect('/aux-video')
            async def subscribe():
                expected = len(writes) + 1
                await ws.send_json({'views': ['table']})
                async def delivered():
                    while len(writes) < expected: await asyncio.sleep(.001)
                await asyncio.wait_for(delivered(), 1)
            await subscribe()
            peer = next(iter(stream.peers.values()))
            revision = stream.subscription_revision
            peer['key'] = False
            await subscribe()
            assert peer['key']  # Page-local toggles still receive the shared plan.
            assert stream.subscription_revision == revision
            await ws.close()
    asyncio.run(run())


def test_stale_low_ceiling_cannot_block_promotion_beyond_sixty_seconds():
    async def run():
        factory = Factory(1)
        allocator = factory.allocator()
        await allocator.allocate(['a', 'b', 'c'])
        assert allocator.ceiling == 2
        factory.slots = 3  # Physical room appears; NVML remains stale at the ceiling.
        async def stale_nvml(): return 2
        allocator.count = stale_nvml
        attempts = len(factory.attempts)
        factory.now = 59.999
        assert not await allocator.promote()
        assert len(factory.attempts) == attempts
        factory.now = 60
        assert await allocator.promote()
        assert allocator.separate[0].names == ['a']
        assert allocator.atlas.names == ['b', 'c']
        assert allocator.ceiling is None
        assert factory.main not in factory.closed
        await allocator.close()
    asyncio.run(run())


def test_unconditional_probe_is_one_open_and_rearms_for_sixty_seconds_after_failure():
    async def run():
        factory = Factory(1)
        allocator = factory.allocator()
        await allocator.allocate(['a', 'b'])
        attempts = len(factory.attempts)
        closed = list(factory.closed)
        factory.now = 60
        assert not await allocator.promote()
        assert len(factory.attempts) == attempts + 1
        assert factory.closed == closed  # Failed probe leaves the current atlas running.
        factory.now = 65
        assert not await allocator.promote()
        assert len(factory.attempts) == attempts + 1
        factory.now = 120
        assert not await allocator.promote()
        assert len(factory.attempts) == attempts + 2
        await allocator.close()
    asyncio.run(run())


@pytest.mark.parametrize('change', ['identical', 'add', 'remove'])
def test_reconciliation_retains_unchanged_channel_objects_and_ids(change):
    async def run():
        factory = Factory(6)
        allocator = factory.allocator()
        await allocator.allocate(['a', 'b', 'c'])
        for i, channel in enumerate(allocator.channels):
            channel.name = f'aux-{i}'
        original = {c.names[0]: c for c in allocator.channels}
        names = ['a', 'b', 'c']
        if change == 'add':
            names.append('d')
        elif change == 'remove':
            names.remove('b')
        await allocator.allocate(names)
        current = {c.names[0]: c for c in allocator.channels}
        for n in names:
            if n in original:
                assert current[n] is original[n]
                assert current[n].name == original[n].name
        assert factory.closed == ([original['b']] if change == 'remove' else [])
        assert len(factory.opened) == (4 if change == 'add' else 3)
        await allocator.close()
    asyncio.run(run())


def test_reconciliation_retains_overflow_and_promotes_after_demand_change():
    async def run():
        factory = Factory(2)
        allocator = factory.allocator()
        await allocator.allocate(['a', 'b', 'c'])
        original = allocator.channels
        await allocator.allocate(['a', 'b', 'c'])
        assert all(a is b for a, b in zip(allocator.channels, original))
        await allocator.allocate(['a', 'b', 'c', 'd'])
        assert allocator.separate[0] is original[0]
        assert allocator.atlas.names == ['b', 'c', 'd']
        factory.slots = 4
        factory.now = 60
        assert await allocator.promote()
        assert allocator.separate[0] is original[0]
        assert allocator.separate[1].names == ['b']
        await allocator.close()
    asyncio.run(run())


@pytest.mark.parametrize('change', ['rejoin', 'resize', 'during_open'])
def test_writer_retains_channels_across_demand_revisions(monkeypatch, change):
    import sys
    from dexstation.render.auxiliary_views import atlas_tiles
    async def run():
        names = ['a', 'b']
        stream = streams.AuxiliaryStreams.__new__(streams.AuxiliaryStreams)
        stream.cfg = {'auxiliary_views': names, 'runtime_scene': {'task': {'auxiliary_cameras': [
            {'id': n, 'atlas_slot': i} for i, n in enumerate(names)]}}}
        stream.peers = {'old': dict(views=names, key=False)}
        stream.demand = SimpleNamespace(write=lambda value: None)
        stream.requested_views, stream.requested_sizes = [], None
        stream.subscription_revision = 0
        stream._update_demand()
        factory = Factory(6)
        stream.allocation = factory.allocator()
        serial = [0]
        def metadata():
            return dict(views=stream.requested_views, tiles=atlas_tiles(stream.cfg,
                names=stream.requested_views, sizes=stream.requested_sizes))
        def read():
            serial[0] += 1
            return serial[0], (metadata(), b'')
        stream.frames = SimpleNamespace(read=read)
        stream.main_ready = lambda: True
        stream.allocation_revision = -1
        stream._frame = lambda names: (dict(views=names), b'')
        announced = []
        async def announce(): announced.append(list(stream.allocation.channels))
        stream.announce = announce
        async def send(ws): pass
        stream._send_allocation = send
        opening = stream.allocation.factory
        async def factory_with_feed(names, atlas):
            channel = await opening(names, atlas)
            if change == 'during_open' and len(factory.opened) == 1:
                stream.peers.clear()
                stream._update_demand()
                stream.peers['new'] = dict(views=stream.cfg['auxiliary_views'], key=True)
                stream._update_demand()
            channel.name = 'aux-' + str(len(factory.opened))
            channel.encoded_count = 1
            async def feed(*args): await asyncio.sleep(.001)
            channel.feed = feed
            return channel
        stream.allocation.factory = factory_with_feed
        monkeypatch.setitem(sys.modules, 'xbox_gamepad_physics.teleop.stream.ipc', SimpleNamespace(unpack=lambda v: v))
        writer = asyncio.create_task(stream.raw_writer())
        try:
            async def settled():
                while stream.allocation_revision != stream.subscription_revision:
                    if writer.done(): writer.result()
                    await asyncio.sleep(.001)
            await asyncio.wait_for(settled(), 1)
            original = list(stream.allocation.channels)
            if change == 'resize':
                stream.peers['old']['sizes'] = {'a': [480, 270], 'b': [960, 540]}
            else:
                stream.peers.clear()
                stream._update_demand()
                assert stream.requested_views == names
                stream.peers['new'] = dict(views=names, key=True)
            stream._update_demand()
            await asyncio.wait_for(settled(), 1)
            current = stream.allocation.channels
            assert current[1] is original[1]
            assert current[1].name == original[1].name
            if change == 'resize':
                assert current[0] is not original[0]
                assert factory.closed == [original[0]]
            else:
                assert current[0] is original[0]
                assert not factory.closed
            if change == 'during_open':
                assert len(announced) == 1  # Rejoin keeps the original demand revision.
        finally:
            writer.cancel()
            await asyncio.gather(writer, return_exceptions=True)
            await stream.allocation.close()
    asyncio.run(run())
