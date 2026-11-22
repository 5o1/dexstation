"""Live display-sized tiles, subscriber aggregation, framing and resize boundaries."""
import asyncio
import json
import math
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest
from helpers import gamepad_camera_task
from dexstation.render.auxiliary_views import AuxiliaryCameras, atlas_tiles
from dexstation.render.operator_stream import OperatorStream


def config():
    return dict(runtime_scene=dict(task=gamepad_camera_task()),
                auxiliary_views=['face','back','left','right','table'])


@pytest.mark.parametrize('requested,expected', [
    ([320,180], (320,180)), ([2000,1200], (960,540)),
    ([640,200], (354,200)), ([300,600], (300,168)),
])
def test_live_tile_fits_request_and_declared_cap_with_even_aspect_rounding(requested,expected):
    tiles=atlas_tiles(config(),names=['table'],sizes={'table':requested})
    tile=tiles['table']
    assert (tile['width'],tile['height'])==expected
    assert tile['width']<=min(960,requested[0]) and tile['height']<=min(540,requested[1])
    assert tile['width']%2==tile['height']%2==0
    assert abs(tile['width']-tile['height']*16/9)<4  # At most one even-pixel rounding per axis.


def test_mixed_shelf_packing_is_slot_ordered_and_pixels_match_metadata(monkeypatch):
    from dexstation.cameras import image
    monkeypatch.setattr(image,'color_to_rgb8',lambda x:x)
    monkeypatch.setitem(sys.modules,'xbox_gamepad_physics.examples.scene',NS(look_at=lambda *a:a))
    monkeypatch.setitem(sys.modules,'sapien',NS(render=NS(set_camera_shader_dir=lambda p:None)))
    made={}
    class Camera:
        entity=NS(set_pose=lambda pose:None)
        def __init__(self,name,w,h):self.rgb=np.full((h,w,3),len(made)+1,np.uint8);made[name]=self
        def set_perspective_parameters(self,*args):self.intr=args
        def take_picture(self):pass
        def get_picture(self,kind):assert kind=='Color';return self.rgb
    backend=NS(table=NS(per_scene_id=1),fixtures=[],scene=NS(add_camera=lambda n,w,h,*a:Camera(n,w,h),update_render=lambda:None))
    cameras=AuxiliaryCameras(backend,config());cameras.gpu_background=True;cameras.shader_dir='unused'
    cameras.framing=NS(vectors=lambda *a:())
    sizes={'face':[320,180],'back':[640,360],'left':[320,180],'right':[960,540],'table':[320,180]}
    names=['table','right','back','face','left']
    atlas=cameras.capture(names,sizes)
    tiles=atlas_tiles(config(),names=names,sizes=sizes)
    assert tiles=={
        'face':dict(x=0,y=0,width=320,height=180),
        'back':dict(x=320,y=0,width=640,height=360),
        'left':dict(x=960,y=0,width=320,height=180),
        'right':dict(x=0,y=360,width=960,height=540),
        'table':dict(x=960,y=360,width=320,height=180)}
    assert tiles==atlas_tiles(config(),names=list(reversed(names)),sizes=dict(reversed(list(sizes.items()))))
    assert atlas.shape==(900,1280,3)
    coverage=np.zeros(atlas.shape[:2],np.uint8)
    for name,t in tiles.items():
        target=np.s_[t['y']:t['y']+t['height'],t['x']:t['x']+t['width']]
        coverage[target]+=1
        np.testing.assert_array_equal(atlas[target],made['aux_'+name].rgb)
    assert coverage.max()==1 and not atlas[coverage==0].any()


def test_camera_resize_scales_intrinsics_keeps_pose_and_offline_declared_size(monkeypatch):
    monkeypatch.setitem(sys.modules,'xbox_gamepad_physics.examples.scene',NS(look_at=lambda *a:a))
    from dexstation.cameras import image
    monkeypatch.setattr(image,'color_to_rgb8',lambda x:x)
    monkeypatch.setitem(sys.modules,'sapien',NS(render=NS(set_camera_shader_dir=lambda p:None)))
    made=[];removed=[];framing=[]
    class Camera:
        entity=NS(set_pose=lambda pose:None)
        def __init__(self,n,w,h):self.width,self.height=w,h;made.append(self)
        def set_perspective_parameters(self,*args):self.intr=args
        def take_picture(self):pass
        def get_picture(self,kind):return np.zeros((self.height,self.width,3),np.uint8)
    backend=NS(table=NS(per_scene_id=1),fixtures=[],scene=NS(add_camera=lambda *a:Camera(*a[:3]),remove_camera=removed.append,update_render=lambda:None))
    cameras=AuxiliaryCameras(backend,config());cameras.gpu_background=True;cameras.shader_dir='unused'
    cameras.framing=NS(vectors=lambda *a:framing.append(a) or ())
    cameras.capture(['table'],{'table':[300,600]})
    small=made[-1];assert (small.width,small.height)==(300,168)
    assert small.intr[2]/300==pytest.approx((540/(2*math.tan(math.radians(25))))/960)
    assert small.intr[3]/168==pytest.approx(1/(2*math.tan(math.radians(25))))
    cameras.capture(['table'],{'table':[300,600]});assert len(made)==1
    cameras.capture(['table'],{'table':[2000,1200]});assert removed==[small]
    assert (made[-1].width,made[-1].height)==(960,540)
    assert framing==[('table',960,540)]*3
    # Offline/default callers do not supply live sizes and keep configured pixels.
    cfg=config();cfg['auxiliary']=dict(width=2560,height=2160)
    assert atlas_tiles(cfg,names=['table'])['table']['width']==1280
    assert atlas_tiles(cfg,names=['table'])['table']['height']==720


def test_largest_subscriber_wins_and_disconnect_restores_remaining_size():
    from aiohttp import web
    from aiohttp.test_utils import TestClient,TestServer
    async def scenario():
        stream=OperatorStream.__new__(OperatorStream);stream.closing=False;stream.auxiliary=True
        stream.cfg=config();stream.peers={};demands=asyncio.Queue()
        stream.demand=NS(write=lambda data:demands.put_nowait(json.loads(data)))
        app=web.Application();app.router.add_get('/aux-video',stream.video)
        async def demand():return await asyncio.wait_for(demands.get(),2)
        async with TestClient(TestServer(app)) as client:
            small=await client.ws_connect('/aux-video');large=await client.ws_connect('/aux-video')
            await small.send_json(dict(views=['table'],sizes={'table':[320,180]}))
            assert (await demand())==dict(views=['table'],sizes={'table':[320,180]})
            await large.send_json(dict(views=['table'],sizes={'table':[1280,720]}))
            assert (await demand())==dict(views=['table'],sizes={'table':[960,540]})
            await large.close();assert (await demand())==dict(views=['table'],sizes={'table':[320,180]})
            # A legacy subscriber with no size asks for the declared live cap.
            legacy=await client.ws_connect('/aux-video');await legacy.send_json(dict(views=['table']))
            assert (await demand())==dict(views=['table'],sizes={'table':[960,540]})
            await legacy.close();assert (await demand())==dict(views=['table'],sizes={'table':[320,180]})
            await small.close();assert (await demand())==[]
    asyncio.run(scenario())


def test_size_demand_rejects_stale_same_view_frames_and_restarts_at_key(monkeypatch,tmp_path):
    def packet(meta,rgb):return json.dumps(meta).encode()+b'\n'+rgb
    def unpack(data):meta,rgb=data.split(b'\n',1);return json.loads(meta),rgb
    class Parser:
        def feed(self,data):return [data]
    monkeypatch.setitem(sys.modules,'xbox_gamepad_physics.teleop.stream.ipc',NS(unpack=unpack,packet=packet))
    monkeypatch.setitem(sys.modules,'xbox_gamepad_physics.teleop.stream.h264',NS(AccessUnits=Parser,info=lambda u:(u==b'key','avc1.fake')))
    async def operation(awaitable,timeout):return await awaitable
    monkeypatch.setitem(sys.modules,'xbox_gamepad_physics.teleop.stream.gateway',NS(client_operation=operation))
    async def scenario():
        sent=[];processes=[];current=[None]
        class Process:
            returncode=None
            def __init__(self):
                self.first=True;self.stdout=asyncio.StreamReader()
                self.stdin=NS(write=self.write,drain=self.drain,close=lambda:None)
            def write(self,data):self.stdout.feed_data(b'key' if self.first else b'delta');self.first=False
            async def drain(self):await asyncio.sleep(0)
            async def communicate(self):self.returncode=0;return b'',b''
        async def spawn(*a,**k):p=Process();processes.append(p);return p
        monkeypatch.setattr(asyncio,'create_subprocess_exec',spawn)
        async def send(data):sent.append(unpack(data)[0])
        peer=type('Peer',(),{'send_bytes':staticmethod(send)})()
        s=OperatorStream.__new__(OperatorStream)
        s.cfg=config();s.run=tmp_path;s.auxiliary=True;s.name='aux';s.width=960;s.height=540;s.fps=20
        s.peers={peer:dict(key=True,views=['table'],sizes={'table':[320,180]})}
        s.demand=NS(write=lambda data:None);s._update_demand();s.frames=NS(read=lambda:current[0])
        s.encoder=None;s.reader=None;s.encoder_subscription=None;s.codec=None;s.encoder_log=None
        s.fifo=asyncio.Queue(maxsize=3);s.encoded_count=0;s.recent=[];s.latest={}
        s.recording=NS(write=lambda data:None);s.timing=NS(json=lambda m:None);s.start()
        seq=0
        def publish(size):
            nonlocal seq
            seq+=1
            tiles={'table':dict(x=0,y=0,width=size[0],height=size[1])}
            meta=dict(frame_id=seq,width=size[0],height=size[1],views=['table'],tiles=tiles,applied_ns=0)
            current[0]=(seq,packet(meta,b'pixels'))
        async def until(count):
            async def wait():
                while len(sent)<count:
                    for t in s.tasks:
                        if t.done():t.result()
                    await asyncio.sleep(.002)
            await asyncio.wait_for(wait(),2)
        try:
            publish([320,180]);await until(1);publish([320,180]);await until(2)
            assert [m['key'] for m in sent]==[True,False]
            old_revision=s.subscription_revision
            s.peers[peer]['sizes']={'table':[640,360]};s._update_demand()
            assert s.subscription_revision>old_revision
            publish([320,180]);await asyncio.sleep(.03)
            assert len(sent)==2 and len(processes)==1
            publish([640,360]);await until(3)
            assert sent[-1]['key'] and processes[0].returncode==0 and len(processes)==2
            assert sent[-1]['tiles']['table']['width']==640
        finally:
            for task in s.tasks:task.cancel()
            await asyncio.gather(*s.tasks,return_exceptions=True)
            if s.encoder:await s.encoder.communicate()
    asyncio.run(scenario())
