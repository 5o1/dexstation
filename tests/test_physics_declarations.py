"""Declared mechanics behavior; arbitrary fixture names exercise generic consumers."""
from copy import deepcopy
from dataclasses import replace
import importlib
import json
from pathlib import Path
from types import SimpleNamespace as N
import xml.etree.ElementTree as ET

import pytest

from dexstation.model.mechanics import mechanical_parameters
from dexstation.model.robot_description import compose_robot_urdf
from dexstation.model.spec import FixtureSpec
from mechanics_helpers import physical_spec

DATA = Path(__file__).parents[1]/'src/dexstation/examples/ar5_g20/data/workbench.json'


def declarations():
    return dict(source='test owner', modes=['simulation'], backends=['sapien'],
        frame_only_links={}, fixed_interfaces=[], adapters={}, material_regions={},
        contact=dict(source='test estimates', combine='average', anchors={}, pairs=[], encoding_note='test'))


def declared_spec(tmp_path):
    spec = physical_spec(tmp_path)
    parameters = mechanical_parameters(spec)
    parameters['simulation'] = declarations()
    return replace(spec, mechanics=parameters)


def test_frame_only_links_remove_collision_but_preserve_frames_and_inertia(tmp_path):
    spec = declared_spec(tmp_path)
    source = Path(spec.left_arm.urdf)
    tree = ET.parse(source)
    link = tree.getroot().find("link[@name='link7']")
    ET.SubElement(ET.SubElement(ET.SubElement(link,'collision'),'geometry'),'box',size='.1 .1 .1')
    tree.write(source)
    spec.mechanics['simulation']['frame_only_links'] = {'left':['link7'], 'right':['link7']}
    for side in ('left','right'):
        root = ET.parse(compose_robot_urdf(spec,tmp_path/(side+'_composed.urdf'),side)).getroot()
        frame = root.find("link[@name='link7']")
        assert frame is not None and frame.find('inertial') is not None
        assert frame.find('collision') is None
        assert root.find("joint[@name='workcell_hand_mount']/parent").get('link') == 'link7'


def test_rigid_attachment_has_no_relative_dof_and_no_part_name_exception(tmp_path):
    physics = importlib.import_module('dexstation.model.physics')
    spec = declared_spec(tmp_path)
    socket = FixtureSpec('socket','box',(0,0,0,1,0,0,0),True,'design','test',(.1,.1,.1))
    spec = replace(spec,fixtures=(socket,))
    record = dict(id='bolted',kind='rigid_attachment',side='left',link='base',fixture='socket',source='fixed model',evidence={})
    spec.mechanics['simulation']['fixed_interfaces']=[record]
    assert physics.validate_fixed_interfaces(spec) == [record]
    assert physics.rigid_attachment(spec,'left','base','socket')
    assert not physics.rigid_attachment(spec,'left','link1','socket')
    record['link']='link1'
    with pytest.raises(ValueError,match='fixed joint chain'):
        physics.validate_fixed_interfaces(spec)
    source = Path(importlib.import_module('dexstation.control.workspace_limits').__file__).read_text()
    assert 'station_column_mount_' not in source


def test_adapter_is_declared_unknown_without_invented_dimensions():
    data=json.loads(DATA.read_text())
    adapters=data['mechanics'].get('simulation',{}).get('adapters',{})
    assert set(adapters)=={'left','right'}
    for adapter in adapters.values():
        assert adapter['status']=='unknown' and adapter['source']
        assert len(adapter['required_measurements']) >= 5
        assert not {'radius','height','mesh','dimensions'} & adapter.keys()


class Joint:
    def __init__(self,name):
        self.name=name;self.type='revolute';self.dof=1
        self.stiffness=200.;self.damping=4.;self.force_limit=3.402823466e38
        self.armature=[1e-4];self.velocity=100.
    def set_drive_property(self,**kw):
        self.stiffness=kw['stiffness'];self.damping=kw['damping'];self.force_limit=kw['force_limit']
    def set_max_velocity(self,value):self.velocity=value
    def get_max_velocity(self):return self.velocity


class Art:
    def __init__(self,names):self.joints=[Joint(n) for n in names]
    def get_active_joints(self):return self.joints
    def get_joints(self):return self.joints
    def get_solver_position_iterations(self):return 10
    def get_solver_velocity_iterations(self):return 1


def small_urdf(tmp_path):
    path=tmp_path/'arbitrary.urdf'
    path.write_text('''<robot name="test"><link name="root"/><link name="one"/><link name="two"/>
<joint name="swing" type="revolute"><parent link="root"/><child link="one"/><limit effort="1" velocity="10" lower="0" upper="1"/></joint>
<joint name="follower" type="revolute"><parent link="one"/><child link="two"/><limit effort="1" velocity="3" lower="0" upper="1"/><mimic joint="swing" multiplier=".89" offset=".01"/></joint></robot>''')
    return path


def test_velocity_import_for_load_and_parse_and_length_scaling(tmp_path):
    module=importlib.import_module('dexstation.profiles.urdf_import')
    path=small_urdf(tmp_path)
    class Loader:
        scale=2.
        def load(self,path):return Art(['swing','follower'])
        def parse(self,path):return [N(build=lambda:Art(['swing','follower']))],[],[]
    records={};loader=module.DeclaredUrdfLoader(Loader(),records)
    art=loader.load(path)
    assert [j.velocity for j in art.joints]==[10,3]
    builders,_,_=loader.parse(path)
    assert [j.velocity for j in builders[0].build().joints]==[10,3]
    tree=ET.parse(path);tree.getroot().find("joint[@name='swing']").set('type','prismatic');tree.write(path)
    assert loader.load(path).joints[0].velocity==20
    assert records


def test_urdf_followers_have_no_drive_and_keep_authored_coupling(tmp_path):
    model=importlib.import_module('dexstation.model.physics').joint_model(small_urdf(tmp_path))
    art=Art(['swing','follower'])
    importlib.import_module('dexstation.profiles.urdf_import').apply_joint_model(art,model)
    assert (art.joints[0].stiffness,art.joints[0].damping)==(200,4)
    assert (art.joints[1].stiffness,art.joints[1].damping,art.joints[1].force_limit)==(0,0,0)
    assert art.joints[1].armature==[1e-4]  # B1 does not change inertias.
    assert model['follower']['mimic']['multiplier']==.89
    assert model['follower']['mimic']['offset']==.01


def test_contact_estimates_have_an_exact_feasible_encoding():
    module=importlib.import_module('dexstation.model.physics')
    declaration=json.loads(DATA.read_text())['mechanics']['simulation']['contact']
    encoded=module.material_encoding(declaration)
    for pair in declaration['pairs']:
        a,b=pair['materials']
        for key in ('static_friction','dynamic_friction','restitution'):
            assert (encoded[a][key]+encoded[b][key])/2==pytest.approx(pair[key]['value'],abs=1e-12)
            assert pair[key]['status']=='estimate'
            assert pair[key]['label']=='estimate, literature-based'
            assert len(pair[key]['range'])==2 and pair[key]['source']
    contradictory=deepcopy(declaration)
    contradictory['anchors']['hard_polymer']=dict(static_friction=5,dynamic_friction=4,restitution=.5)
    with pytest.raises(ValueError,match='no exact'):
        module.material_encoding(contradictory)


def test_platform_readback_keeps_unidentified_limits_unknown(tmp_path):
    model=importlib.import_module('dexstation.model.physics').joint_model(small_urdf(tmp_path))
    art=Art(['swing','follower'])
    importlib.import_module('dexstation.profiles.urdf_import').apply_joint_model(art,model)
    read=importlib.import_module('dexstation.backends.physics_readback').articulation_readback(art,model)
    active,passive=read['joints']
    assert active['force_limit']['value']>1e38 and active['force_limit']['status']=='unknown'
    assert active['velocity_limit']['value']==10 and active['velocity_limit']['source'].endswith('/limit.velocity')
    assert active['velocity_limit']['physical_rating_status']=='unknown'
    assert active['armature']['status']=='unknown'
    assert passive['role']=='passive_follower' and passive['force_limit']['value']==0
    assert passive['coupling']['multiplier']==.89


def test_rigid_attachment_filter_preserves_all_other_body_pairs():
    encode=importlib.import_module('dexstation.profiles.physics_materials').encode_rigid_attachments
    class Shape:
        def __init__(self,g):self.g=g
        def get_collision_groups(self):return self.g[:]
        def set_collision_groups(self,g):self.g=g[:]
    shapes=[('root',Shape([2,3,4,0])),('moving',Shape([2,3,4,0])),
            ('socket',Shape([1,2,8,7])),('asset',Shape([16,3,8,7])),('other',Shape([2,3,4,1]))]
    def enabled(a,b):
        x,y=a.get_collision_groups(),b.get_collision_groups()
        return ((x[3]>>16)==(y[3]>>16) and bool((x[0]&y[1])|(y[0]&x[1]))
                and not (x[2]&y[2] and (x[3]&65535)==(y[3]&65535)))
    before={(a,b):enabled(sa,sb) for i,(a,sa) in enumerate(shapes) for b,sb in shapes[i+1:]}
    encode(shapes,[('root','socket')])
    for i,(a,sa) in enumerate(shapes):
        for b,sb in shapes[i+1:]:
            assert enabled(sa,sb)==(False if (a,b)==('root','socket') else before[a,b])
