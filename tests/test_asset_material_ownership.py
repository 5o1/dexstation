"""Asset declarations anchor platform encoding; native asset shapes are read-only."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace as N

import pytest

from dexstation.model.physics import material_encoding
from dexstation.profiles.physics_materials import apply_material_regions

ROOT=Path(__file__).parents[1]
DATA=ROOT/'src/dexstation/examples/ar5_g20/data/workbench.json'
KEYS=('static_friction','dynamic_friction','restitution')


class Shape:
    def __init__(self,values):
        self.material=N(**values);self.material_writes=0
        self.contact_offset=.0002;self.rest_offset=0.
    def get_physical_material(self):return self.material
    def set_physical_material(self,value):self.material=value;self.material_writes+=1


def setup():
    contact=deepcopy(json.loads(DATA.read_text())['mechanics']['simulation']['contact'])
    asset_shape=Shape(dict(static_friction=.5,dynamic_friction=.4,restitution=.05))
    finger=Shape(dict(static_friction=.3,dynamic_friction=.3,restitution=.1))
    asset=dict(asset_id='xbox_one_s',source='xbox_gamepad_physics0.4.3 manifest synthetic/manifest.json#/contact_material',
        classes={'controller':dict(owner='asset',asset_status='simulation_assumption_pending_fingertip_pair_identification',
        declared=dict(static_friction=.5,dynamic_friction=.4,restitution=.05,contact_offset_m=.0002,rest_offset_m=0.))})
    link=lambda name,s:N(name=name,get_collision_shapes=lambda:[s])
    obj=N(gamepad=N(asset_id='xbox_one_s'),asset_materials=asset,links=lambda:[link('arbitrary_asset_link',asset_shape)])
    spec=N(mechanics={'simulation':dict(contact=contact,material_regions={'left':[dict(links=['arbitrary_tip'],material='fingertip',source='pair target')]} )})
    scene=N(create_physical_material=lambda **kw:N(**kw))
    return scene,spec,{'left':[link('arbitrary_tip',finger)]},{'asset_instance':obj},asset_shape,finger


def test_derive_fingertip_from_asset_anchor():
    c=json.loads(DATA.read_text())['mechanics']['simulation']['contact']
    v=material_encoding(c,{'controller':dict(static_friction=.5,dynamic_friction=.4,restitution=.05)})
    assert v['fingertip']==pytest.approx(dict(static_friction=1.1,dynamic_friction=.8,restitution=.55))
    assert len(c['pairs'])==1 and c['pairs'][0]['materials']==['fingertip','controller']


def test_asset_shapes_are_never_overwritten_and_fingertips_are_derived():
    scene,spec,robots,objects,asset,finger=setup()
    loaded={k:getattr(asset.material,k) for k in KEYS}
    record=apply_material_regions(scene,spec,robots,objects)
    assert {k:getattr(asset.material,k) for k in KEYS}==loaded and asset.material_writes==0
    assert (asset.contact_offset,asset.rest_offset)==(.0002,0.)
    assert {k:getattr(finger.material,k) for k in KEYS}==pytest.approx(dict(static_friction=1.1,dynamic_friction=.8,restitution=.55))
    asset_row=record['shapes']['asset_instance:arbitrary_asset_link:shape0']
    assert asset_row['owner']=='asset' and asset_row['asset_status']=='simulation_assumption_pending_fingertip_pair_identification'
    assert record['shapes']['left:arbitrary_tip:shape0']['status']=='derived'
    assert record['unapplied_estimates'][0]['applied'] is False


def test_task_outside_fixture_fields_matches_the_asset_owners_version():
    # FX35 permits fixture fields. A5-MOVE also permits the gamepad release pin and the
    # backends.*.package pins; PAGE-CFG the workbenches list (autopilot session authorization, 2026-11-30).
    path = ROOT / 'src/dexstation/task_plugins/xbox_gamepad_v3_4/data/task.json'
    task = json.loads(path.read_text())
    gamepad = next(obj for obj in task['objects'] if obj['name'] == 'gamepad')
    del task['title'], task['appearance'], gamepad['initial_pose']
    del gamepad['geometry']['release']
    for backend in task['backends'].values():
        del backend['package']
    # PAGE-CFG: tasks declare compatible workbench ancestors (autopilot session authorization, 2026-11-30).
    del task['workbenches']
    # TS-DEFAULT: the default task set declaration (autopilot session request, 2026-11-30)
    for source in task['sources']:
        source.pop('default_task_set', None)
    # The platform owns camera recording and display rates, including the table pane.
    task['auxiliary_cameras'] = [
        {key: value for key, value in camera.items() if key not in ('record', 'fps')}
        for camera in task['auxiliary_cameras'] if camera['id'] != 'table']
    protected = json.dumps(task, sort_keys=True, separators=(',', ':')).encode()
    assert hashlib.sha256(protected).hexdigest() == 'b8f52805afdfad5e504ccd5106deca9f0884f7bc926494d86152b59a368a4c0d'


def test_missing_asset_material_declaration_names_the_asset():
    scene,spec,robots,objects,asset,finger=setup()
    objects['asset_instance'].asset_materials['classes']={}
    with pytest.raises(ValueError,match='asset xbox_one_s:.*material.*declaration'):
        apply_material_regions(scene,spec,robots,objects)
    assert asset.material_writes==finger.material_writes==0


def test_invalid_derived_values_stop_without_clamping_or_writes():
    scene,spec,robots,objects,asset,finger=setup()
    spec.mechanics['simulation']['contact']['pairs'][0]['restitution']['value']=.6
    with pytest.raises(ValueError,match='no exact feasible'):
        apply_material_regions(scene,spec,robots,objects)
    assert asset.material_writes==finger.material_writes==0


def test_undeclared_fingertip_surface_pairs_are_unknown():
    from dexstation.model.physics import material_pair_readback
    scene,spec,robots,objects,asset,finger=setup()
    m=apply_material_regions(scene,spec,robots,objects)
    def row(sid,shape,encoding=None):
        return dict(id=sid,material_encoding=encoding,collision_groups={'value':[3,3,0,0]},material={k:{'value':getattr(shape.material,k)} for k in KEYS})
    f=m['shapes']['left:arbitrary_tip:shape0'];a=m['shapes']['asset_instance:arbitrary_asset_link:shape0']
    pairs=material_pair_readback([row('left:tip:shape0',finger,f),row('right:tip:shape0',finger,f),
        row('environment:surface:shape0',Shape(dict(static_friction=.4,dynamic_friction=.3,restitution=.1))),
        row('asset_instance:any:shape0',asset,a)],m)
    assert any(p['status']=='estimate' for p in pairs)
    for p in pairs:
        if 'asset_instance' not in p['surface_owners']:
            assert p['status']=='unknown' and p['label']=='unknown pair'
