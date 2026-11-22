"""Packed live atlases retain native camera pixels and restart encoding on demand."""
import asyncio
import json
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from helpers import gamepad_camera_task
from dexstation.render.auxiliary_views import AuxiliaryCameras, atlas_tiles


@pytest.mark.parametrize('names,shape',[
    (['table'],(540,960,3)),
    (['table','right'],(540,1920,3)),
    (['table','right','back'],(1080,1920,3)),
    (['table','right','left','back','face'],(1620,1920,3)),
])
def test_packing_preserves_native_tile_pixels(monkeypatch,names,shape):
    monkeypatch.setitem(sys.modules,'xbox_gamepad_physics.examples.scene',SimpleNamespace(look_at=lambda *a:a))
    from dexstation.cameras import image
    monkeypatch.setattr(image,'color_to_rgb8',lambda x:x)
    originals={}
    class Camera:
        entity=SimpleNamespace(set_pose=lambda pose:None)
        def __init__(self,name,w,h):
            # Nonuniform bytes expose accidental resizing, cropping, or channel changes.
            self.rgb=(np.arange(w*h*3,dtype=np.uint32).reshape(h,w,3)+len(originals)*37).astype(np.uint8)
            originals[name.removeprefix('aux_')]=self.rgb.copy()
        def take_picture(self):pass
        def get_picture(self,kind):assert kind=='Color';return self.rgb
    backend=SimpleNamespace(table=SimpleNamespace(per_scene_id=1),fixtures=[],
        scene=SimpleNamespace(add_camera=lambda name,w,h,*a:Camera(name,w,h),update_render=lambda:None))
    cfg={'runtime_scene':{'task':gamepad_camera_task()}}
    cameras=AuxiliaryCameras(backend,cfg)
    cameras.gpu_background=True;cameras.shader_dir='unused'
    monkeypatch.setitem(sys.modules,'sapien',SimpleNamespace(render=SimpleNamespace(set_camera_shader_dir=lambda p:None)))
    cameras.framing=SimpleNamespace(vectors=lambda *a:())
    atlas=cameras.capture(names)
    assert atlas.shape==shape
    tiles=atlas_tiles(cfg,backend,names)
    stable=[n for n in ('face','back','left','right','table') if n in names]
    assert list(tiles)==stable
    for index,name in enumerate(stable):
        t=tiles[name]
        assert t==dict(x=index%min(len(names),2)*960,y=index//2*540,width=960,height=540)
        assert np.array_equal(atlas[t['y']:t['y']+540,t['x']:t['x']+960],originals[name])
    assert set(cameras.cameras)==set(names)


def test_subscription_changes_restart_encoder_before_new_size_key(monkeypatch,tmp_path):
    """Exercise raw writer, encoded reader, stale mmap, and pending output together."""
    from dexstation.render.operator_stream import OperatorStream
    # Small fake wire codec keeps this an IPC/lifecycle test without running ffmpeg.
    def packet(meta,rgb):return json.dumps(meta).encode()+b'\n'+rgb
    def unpack(data):
        meta,rgb=data.split(b'\n',1);return json.loads(meta),rgb
    class Parser:
        def feed(self,data):return [data]
    monkeypatch.setitem(sys.modules,'xbox_gamepad_physics.teleop.stream.ipc',SimpleNamespace(unpack=unpack,packet=packet))
    monkeypatch.setitem(sys.modules,'xbox_gamepad_physics.teleop.stream.h264',SimpleNamespace(AccessUnits=Parser,info=lambda u:(u==b'key','avc1.fake')))
    async def operation(awaitable,timeout):return await awaitable
    monkeypatch.setitem(sys.modules,'xbox_gamepad_physics.teleop.stream.gateway',SimpleNamespace(client_operation=operation))

    async def scenario():
        processes=[];sent=[];writes=[]
        class Process:
            returncode=None
            def __init__(self,args):
                self.size=args[args.index('-video_size')+1];self.stdout=asyncio.StreamReader();self.first=True
                self.bitrate=args[args.index('-b:v')+1]
                self.stdin=SimpleNamespace(write=self.write,drain=self.drain,close=lambda:None)
            def write(self,data):
                writes.append((self.size,len(data)))
                self.stdout.feed_data(b'key' if self.first else b'delta');self.first=False
            async def drain(self):await asyncio.sleep(0)
            async def communicate(self):self.returncode=0;return b'',b''
        async def spawn(*args,**kwargs):
            proc=Process(args);processes.append(proc);return proc
        monkeypatch.setattr(asyncio,'create_subprocess_exec',spawn)
        async def send(data):sent.append(unpack(data)[0])
        peer=type('Peer',(),{'send_bytes':staticmethod(send)})()
        current=[None]
        stream=OperatorStream.__new__(OperatorStream)
        stream.run=tmp_path;stream.cfg={'auxiliary_views':['face','back','left','right','table']}
        stream.auxiliary=True;stream.name='aux';stream.width=1920;stream.height=1620;stream.fps=20
        stream.peers={peer:dict(key=True,views=['table'])}
        stream.demand=SimpleNamespace(write=lambda data:None)
        stream.requested_views=[];stream.subscription_revision=0;stream._update_demand()
        stream.frames=SimpleNamespace(read=lambda:current[0])
        stream.encoder=None;stream.reader=None;stream.encoder_subscription=None;stream.codec=None
        stream.fifo=asyncio.Queue(maxsize=3);stream.encoder_ready=asyncio.Event()
        stream.encoder_log=None;stream.encoded_count=0;stream.recent=[];stream.latest={}
        stream.recording=SimpleNamespace(write=lambda data:None);stream.timing=SimpleNamespace(json=lambda meta:None)
        stream.start()
        seq=0
        def publish(names,width,height):
            nonlocal seq
            seq+=1
            meta=dict(frame_id=seq,width=width,height=height,views=names,applied_ns=0)
            current[0]=(seq,packet(meta,b'x'*(width*height*3)))
        async def until(predicate):
            async def wait():
                while not predicate():
                    for task in stream.tasks:
                        if task.done():task.result()
                    await asyncio.sleep(.002)
            await asyncio.wait_for(wait(),2)
        try:
            publish(['table'],960,540);await until(lambda:len(sent)==1)
            publish(['table'],960,540);await until(lambda:len(sent)==2)
            assert [m['key'] for m in sent]==[True,False]
            # Old output already buffered when demand changes must be discarded.
            await stream.fifo.put(dict(sent[-1]))
            processes[0].stdout.feed_data(b'delta')
            stream.peers[peer]['views']=['face','table'];stream._update_demand()
            publish(['table'],960,540)
            await asyncio.sleep(.02)
            assert len(sent)==2 and len(processes)==1
            publish(['face','table'],1920,540);await until(lambda:len(sent)==3)
            assert sent[-1]['key'] and (sent[-1]['width'],sent[-1]['height'])==(1920,540)
            assert processes[0].returncode==0
            publish(['face','table'],1920,540);await until(lambda:len(sent)==4)
            # Same dimensions but different camera membership also starts with a key.
            stream.peers[peer]['views']=['back','table'];stream._update_demand()
            publish(['back','table'],1920,540);await until(lambda:len(sent)==5)
            assert sent[-1]['key'] and len(processes)==3
            stream.peers[peer]['views']=[];stream._update_demand()
            publish([],0,0);await asyncio.sleep(.07)
            assert len(sent)==5
            stream.peers[peer]['views']=['table'];stream._update_demand()
            publish(['table'],960,540);await until(lambda:len(sent)==6)
            assert sent[-1]['key'] and len(processes)==4
            assert writes==[('960x540',960*540*3)]*2+[('1920x540',1920*540*3)]*3+[('960x540',960*540*3)]
            assert [p.bitrate for p in processes]==['1125k','2250k','2250k','1125k']
        finally:
            for task in stream.tasks:task.cancel()
            await asyncio.gather(*stream.tasks,return_exceptions=True)
            if stream.encoder:
                stream.encoder.stdin.close()
                await stream.encoder.communicate()
    asyncio.run(scenario())
