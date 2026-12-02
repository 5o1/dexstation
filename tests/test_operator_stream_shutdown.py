"""Encoder shutdown must drain stdout after the normal stream reader stops."""
import asyncio
from struct import pack_into
import sys
from types import SimpleNamespace

from dexstation.render.operator_stream import OperatorStream


def test_frame_poll_copies_only_a_new_completed_generation():
    stream = OperatorStream.__new__(OperatorStream)
    memory = bytearray(16)
    copies = []

    def read():
        copies.append(True)
        return 4, b'pixels'

    stream.frames = SimpleNamespace(memory=memory, read=read)
    for generation in (2, 3):
        pack_into('<Q', memory, 0, generation)
        assert stream.read_frame(2) is None
    pack_into('<Q', memory, 0, 4)
    assert stream.read_frame(2) == (4, b'pixels')
    assert copies == [True]


def test_main_packet_is_available_before_the_next_access_unit():
    async def scenario():
        stream = OperatorStream.__new__(OperatorStream)
        stream.auxiliary = False
        stdout = asyncio.StreamReader()
        units = stream.encoded_units(stdout)
        keyframe = b'\x00\x00\x00\x01\x09\x10\x00\x00\x01\x65' + b'x' * 80_000
        stdout.feed_data(b'#tb 0: 1/60\n#media_type 0: video\n')
        stdout.feed_data(f'0, 0, 0, 1, {len(keyframe)}, 0x12345678\n'.encode())
        stdout.feed_data(keyframe[:65_536])
        first = asyncio.create_task(anext(units))
        await asyncio.sleep(0)
        assert not first.done()
        stdout.feed_data(keyframe[65_536:])
        assert await asyncio.wait_for(first, 1) == keyframe

        delta = b'\x00\x00\x01\x09\x10\x00\x00\x01\x41\n'
        stdout.feed_data(f'0, 1, 1, 1, {len(delta)}, 0xabcdef00\n'.encode() + delta)
        stdout.feed_eof()
        assert [unit async for unit in units] == [delta]

    asyncio.run(scenario())


def test_close_drains_backpressured_encoder_stdout_without_hanging():
    async def scenario():
        encoder=await asyncio.create_subprocess_exec(sys.executable,'-u','-c',
            'import sys;sys.stdout.buffer.write(b"x"*1048576);sys.stdout.flush();sys.stdin.buffer.read()',
            stdin=asyncio.subprocess.PIPE,stdout=asyncio.subprocess.PIPE)
        stream=OperatorStream.__new__(OperatorStream)
        stream.tasks=[];stream.peers={};stream.encoder=encoder;stream.demand=None
        stream.reader=None;stream.fifo=asyncio.Queue()
        closed=[]
        for key in ('frames','encoder_log','timing','recording'):
            setattr(stream,key,SimpleNamespace(close=lambda k=key:closed.append(k)))
        try:
            # Reach an actual full StreamReader buffer, not just a fake process.
            async def full_pipe():
                while len(encoder.stdout._buffer)<=131072:
                    await asyncio.sleep(.01)
            await asyncio.wait_for(full_pipe(),3)
            await asyncio.wait_for(stream.close(),2)
            assert encoder.returncode==0
            assert set(closed)=={'frames','encoder_log','timing','recording'}
        finally:
            if encoder.returncode is None:encoder.kill()
            await asyncio.wait_for(encoder.communicate(),3)
    asyncio.run(scenario())


def test_closing_stream_rejects_browser_reconnects():
    import pytest
    pytest.importorskip('aiohttp')
    from aiohttp import ClientSession, WSServerHandshakeError, web
    from aiohttp.test_utils import TestServer
    async def scenario():
        stream=OperatorStream.__new__(OperatorStream)
        stream.tasks=[];stream.peers={};stream.encoder=None;stream.demand=None
        stream.reader=None;stream.fifo=asyncio.Queue()
        stream.closing=False;stream.auxiliary=False
        for key in ('frames','encoder_log','timing','recording'):
            setattr(stream,key,SimpleNamespace(close=lambda:None))
        app=web.Application();app.router.add_get('/video',stream.video)
        server=TestServer(app);await server.start_server()
        try:
            async with ClientSession() as client:
                ws=await client.ws_connect(server.make_url('/video'))
                close=asyncio.create_task(stream.close())
                await asyncio.sleep(0)
                with pytest.raises(WSServerHandshakeError) as rejected:
                    await client.ws_connect(server.make_url('/video'))
                assert rejected.value.status==503
                await ws.receive()
                await asyncio.wait_for(close,1)
                assert not stream.peers
        finally:await server.close()
    asyncio.run(scenario())


def test_view_child_environment_preserves_explicit_paths(tmp_path, monkeypatch):
    from dexstation.render.operator_view import child_environment
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv('PYTHONPATH', 'parent-only')
    supplied = {'PYTHONPATH': 'public-src:private-src', 'PATH': '/usr/bin'}
    env = child_environment(supplied)
    assert env['PYTHONPATH'].split(':') == [str(tmp_path/'public-src'), str(tmp_path/'private-src')]
    assert supplied['PYTHONPATH'] == 'public-src:private-src'
    assert child_environment()['PYTHONPATH'] == str(tmp_path/'parent-only')
