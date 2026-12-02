"""Geometry, independent panes and disabled-camera scheduling."""
from helpers import gamepad_camera_task
import sys
from types import SimpleNamespace
import numpy as np
import pytest
from dexstation.render.auxiliary_views import AUXILIARY_VIEWS, ATLAS_WIDTH, ATLAS_HEIGHT, TABLE_VIEW, AuxiliaryCameras, atlas_tiles, camera_vectors, selected_views, frame_capacity


def test_gamepad_relative_views_follow_full_scene_pose():
    base=np.eye(4)
    moved=np.array([[0.,-1.,0.,.65],[1.,0.,0.,.62],[0.,0.,1.,.99],[0.,0.,0.,1.]])
    for camera in gamepad_camera_task()['auxiliary_cameras']:
        old=camera_vectors(base,camera);new=camera_vectors(moved,camera)
        for i in (0,1):assert np.allclose(new[i],moved[:3,:3]@old[i]+moved[:3,3])
        assert np.allclose(new[2],moved[:3,:3]@old[2])


def test_packed_tiles_do_not_overlap_and_fit_existing_mmap():
    cfg={'runtime_scene':{'task':gamepad_camera_task()}}
    tiles=atlas_tiles(cfg);coverage=np.zeros((ATLAS_HEIGHT,ATLAS_WIDTH),np.uint8)
    for t in tiles.values():coverage[t['y']:t['y']+t['height'],t['x']:t['x']+t['width']]+=1
    assert len(tiles)==5 and coverage.max()==1
    assert not coverage[1080:1620,960:].any()  # Only the last row's spare cell is empty.
    assert np.count_nonzero(coverage)==ATLAS_WIDTH*ATLAS_HEIGHT*5//6
    assert frame_capacity(ATLAS_WIDTH,ATLAS_HEIGHT)==ATLAS_WIDTH*ATLAS_HEIGHT*3+65536
    for width,height in ((1920,1620),(2560,2160)):
        coverage=np.zeros((height,width),np.uint8)
        for t in atlas_tiles(dict(cfg,auxiliary=dict(width=width,height=height))).values():
            coverage[t['y']:t['y']+t['height'],t['x']:t['x']+t['width']]+=1
        assert coverage.max()==1 and np.count_nonzero(coverage)==width*height*5//6
        assert all(t['width']*9==t['height']*16 for t in atlas_tiles(dict(cfg,auxiliary=dict(width=width,height=height))).values())
    assert selected_views(['right','face','right'],list(tiles))==['face','right']
    for value in ('face',None,['bogus'],['front']):
        with pytest.raises(ValueError):selected_views(value)


@pytest.mark.parametrize('size',[(1920,1620),(2560,2160)])
def test_closed_cameras_never_take_picture(monkeypatch,size):
    monkeypatch.setitem(sys.modules,'cv2',None)
    monkeypatch.setitem(sys.modules,'xbox_gamepad_physics.examples.scene',SimpleNamespace(look_at=lambda *args:args))
    def unexpected(*args):pytest.fail('Closed cameras must not publish or take pictures')
    backend=SimpleNamespace(table=SimpleNamespace(per_scene_id=1),fixtures=[],
        scene=SimpleNamespace(add_camera=unexpected,update_render=unexpected))
    cameras=AuxiliaryCameras(backend,{'auxiliary':dict(width=size[0],height=size[1])})
    assert not cameras.capture([]).any()
    assert cameras.cameras=={}


@pytest.mark.parametrize('size',[(1920,1620),(2560,2160)])
def test_selected_cameras_submit_before_readback(monkeypatch,size):
    pytest.importorskip('cv2')
    # Test scheduling with real pixel assembly and fake camera calls, no renderer needed.
    scene_module=SimpleNamespace(look_at=lambda *args:args)
    monkeypatch.setitem(sys.modules,'xbox_gamepad_physics.examples.scene',scene_module)
    from dexstation.cameras import image as collection_camera
    monkeypatch.setattr(collection_camera,'color_to_rgb8',lambda value:value)
    calls=[];events=[]
    class Camera:
        entity=SimpleNamespace(set_pose=lambda pose:None)
        def __init__(self,name,w,h):self.name,self.w,self.h=name,w,h
        def take_picture(self):calls.append(self.name);events.append(('take',self.name))
        def get_picture(self,kind):
            events.append((kind,self.name))
            return np.ones((self.h,self.w,4 if kind=='Segmentation' else 3),np.uint8)
    scene=SimpleNamespace(add_camera=lambda name,w,h,*args:Camera(name,w,h),update_render=lambda:None)
    backend=SimpleNamespace(scene=scene,spec=SimpleNamespace(gamepad=SimpleNamespace(root_pose=(0,0,0,1,0,0,0))))
    from helpers import fake_mesh
    fake_mesh(backend,monkeypatch)
    cameras=AuxiliaryCameras(backend,{'cap_letters':False, 'auxiliary':dict(width=size[0],height=size[1])})
    assert not cameras.capture([]).any() and calls==[]
    cameras.capture(['face','right']);cameras.capture(['right'])
    assert calls==['aux_face','aux_right','aux_right']
    assert events[:4]==[('take','aux_face'),('take','aux_right'),('Color','aux_face'),('Segmentation','aux_face')]
    assert set(cameras.cameras)=={'face','right'}


@pytest.mark.parametrize('dtype',[np.uint8,np.float32])
def test_background_composite_matches_boolean_assignment(dtype):
    pytest.importorskip('cv2')
    from dexstation.cameras.image import color_to_rgb8
    from dexstation.render.auxiliary_views import auxiliary_rgb
    rng=np.random.default_rng(41)
    color=rng.integers(0,256,(48,64,4),dtype=np.uint8)
    if dtype==np.float32:color=color.astype(dtype)/255
    seg=rng.choice([0,3,8,17,65537],(48,64,4)).astype(np.uint32)
    original=color.copy()
    camera=SimpleNamespace(get_picture=lambda kind:color if kind=='Color' else seg)
    expected=color_to_rgb8(color)
    expected[np.isin(seg[...,1],(0,8,65537))]=[18,52,86]
    background=np.empty_like(expected);background[:]=[18,52,86]
    for cached in (None,background):
        actual=auxiliary_rgb(camera,{'auxiliary':{'background_color':'#123456'}},[8,65537],background=cached)
        assert np.array_equal(actual,expected)
        assert np.array_equal(color,original)


def test_auxiliary_shader_keeps_relative_common_includes(tmp_path,monkeypatch):
    from dexstation.render.auxiliary_views import auxiliary_shader
    package=tmp_path/'sapien'
    default=package/'vulkan_shader/default';default.mkdir(parents=True)
    common=default.parent/'common';common.mkdir()
    (common/'lights.glsl').write_text('// original shared lighting\n')
    original='// original license\n#include "../common/lights.glsl"\nvoid main() { outColor = lighting; }\n'
    (default/'composite0.frag').write_text(original)
    monkeypatch.setitem(sys.modules,'sapien',SimpleNamespace(__file__=str(package/'__init__.py')))
    shader=auxiliary_shader(tmp_path/'generated',[8,65537],'#123456')
    assert (shader/'../common/lights.glsl').read_text()=='// original shared lighting\n'
    assert (shader/'composite0.frag').read_text().startswith(original[:original.rindex('}')])
    assert (default/'composite0.frag').read_text()==original




def test_table_view_is_world_fixed_top_down_and_configurable():
    import numpy as np
    from dexstation.render.auxiliary_views import AuxiliaryFraming, table_vectors, atlas_tiles
    assert AUXILIARY_VIEWS[-1] == 'table'
    position, target, up = table_vectors()
    assert np.allclose(position - target, np.asarray(TABLE_VIEW['position']) - TABLE_VIEW['target']) and np.allclose(up, [1, 0, 0])
    custom = table_vectors(dict(overview=dict(position=[0, 0, 3], target=[0, 0, 1], width=480)))
    assert np.allclose(custom[0], [0, 0, 3]) and np.allclose(custom[1], [0, 0, 1])
    framing = AuxiliaryFraming.__new__(AuxiliaryFraming)
    framing.table = table_vectors()
    assert framing.vectors('table', 960, 540) is framing.table
    tiles = atlas_tiles()
    assert len({(t['x'], t['y']) for t in tiles.values()}) == 1


def test_empty_hides_gamepad_cameras_and_keeps_table(monkeypatch):
    from dexstation.render.auxiliary_views import AuxiliaryFraming, available_views
    backend=SimpleNamespace(spec=SimpleNamespace(gamepad=None))
    assert available_views(backend)==('table',)
    framing=AuxiliaryFraming(backend)
    assert np.allclose(framing.vectors('table',960,540)[0],TABLE_VIEW['position'])


def test_overview_is_not_a_declared_or_rendered_camera():
    from dexstation.render.auxiliary_views import available_views
    from helpers import camera_backend
    backend = camera_backend(SimpleNamespace())
    assert available_views(backend) == ('face', 'back', 'left', 'right', 'table')
    assert 'overview' not in atlas_tiles(backend=backend)
    with pytest.raises(ValueError):
        selected_views(['overview'], available_views(backend))
