"""Mechanical read contract and independent rigid-body/inertial checks."""
from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace as N
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from mechanics_helpers import physical_spec
from dexstation.model import mechanics as mech
from dexstation.model.robot_description import compose_robot_urdf
from dexstation.model.spec import pose_to_matrix
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from dexstation.profiles.export import link_poses


@pytest.fixture
def robot(tmp_path):
    return physical_spec(tmp_path/'model')


def test_parameters_limits_and_sources(robot):
    p=mech.mechanical_parameters(robot)
    assert p['soft_limit_margin_deg'] == 13
    assert mech.hand_mass(robot,'left')['mass_kg'] == 1.2
    assert mech.hand_mass(robot,'left') == mech.hand_mass(robot,'right')
    for side in ('left','right'):
        bounds=mech.command_limits(robot,side)
        np.testing.assert_allclose(bounds['lower_deg'],[-165,-107,-165,-47,-165,-47,-47])
        np.testing.assert_allclose(bounds['upper_deg'],[165,107,165,132,165,47,47])
        np.testing.assert_allclose(bounds['lower_rad'],np.radians(bounds['lower_deg']))
        assert bounds['source'].endswith('workbench.json#/mechanics')
        k=mech.arm_stiffness(robot,side)
        assert k['values']==[220,220,220,220,30,30,30]
        assert k['source']=='original workstation jointImpedance stiffness'
    bounds['lower_deg'][0]=99
    assert mech.command_limits(robot,'left')['lower_deg'][0] < 0
    with pytest.raises(ValueError,match='side'):
        mech.command_limits(robot,'other')


@pytest.mark.parametrize('field,value',[
    ('soft_limit_margin_deg',True),('soft_limit_margin_deg',-1),('soft_limit_margin_deg',1000),
    ('hand_mass_kg',0),('hand_mass_kg',float('nan')),('command_limits',{}),
    ('drive',{'stiffness_nm_per_rad':[1]*6}),('damping_nm_s_rad',[1]*7),
    ('controller_soft_limits',{'left':{'lower_deg':[0]*7,'upper_deg':[0]*7}})])
def test_mechanics_validation(robot,field,value):
    p=mech.mechanical_parameters(robot);p[field]=value
    with pytest.raises(ValueError):
        mech.validate_mechanics(p)


def test_hand_scaling_ratios_and_com(robot,tmp_path):
    for side in ('left','right'):
        source=ET.parse(getattr(robot,side+'_hand').urdf).getroot()
        built=ET.parse(compose_robot_urdf(robot,tmp_path/(side+'.urdf'),side)).getroot()
        prefix='right_' if side=='right' else ''
        links={e.get('name'):e for e in built.findall('link')}
        before=sum(float(e.get('value')) for e in source.findall('link/inertial/mass'))
        expected=mech.hand_mass(robot,side)['mass_kg'];factor=expected/before
        total=0
        original_com=np.zeros(3);scaled_com=np.zeros(3)
        for element in source.findall('link'):
            a=element.find('inertial');b=links[prefix+element.get('name')].find('inertial')
            if a is None:
                assert b is None
                continue
            mass=float(a.find('mass').get('value'));new=float(b.find('mass').get('value'))
            total+=new
            assert new == pytest.approx(mass*factor)
            assert a.find('origin').attrib==b.find('origin').attrib
            for key,value in a.find('inertia').attrib.items():
                assert float(b.find('inertia').get(key))==pytest.approx(float(value)*factor)
            # Same fixed home FK for each link; proportional weighting must preserve subtree CoM.
            poses=link_poses(getattr(robot,side+'_hand').urdf,
                dict(zip(G20_JOINT_NAMES,
                         getattr(robot,side+'_hand').home_q)),(0,0,0,1,0,0,0))
            xyz=np.fromstring(a.find('origin').get('xyz'),sep=' ')
            world=pose_to_matrix(poses[element.get('name')])@np.r_[xyz,1]
            original_com+=mass*world[:3];scaled_com+=new*world[:3]
        assert total==pytest.approx(expected)
        np.testing.assert_allclose(original_com/before,scaled_com/total,atol=1e-14)
        arm_links={e.get('name'):e for e in ET.parse(getattr(robot,side+'_arm').urdf).getroot().findall('link')}
        for name,link in arm_links.items():
            assert ET.tostring(links[name].find('inertial'))==ET.tostring(link.find('inertial'))


def independent_matrix(path,positions,names):
    """Finite-difference CoM and orientation Jacobians from the independent export FK."""
    from dexstation.model.kinematics import _origin
    identity=(0,0,0,1,0,0,0)
    poses=link_poses(path,positions,identity)
    eps=1e-6
    plus=[];minus=[]
    for name in names:
        q=dict(positions);q[name]+=eps;plus.append(link_poses(path,q,identity))
        q[name]-=2*eps;minus.append(link_poses(path,q,identity))
    result=np.zeros((len(names),len(names)))
    for link in ET.parse(path).getroot().findall('link'):
        inertial=link.find('inertial')
        if inertial is None:continue
        n=link.get('name');offset=_origin(inertial);pose=pose_to_matrix(poses[n])@offset
        linear=[];angular=[]
        for p,m in zip(plus,minus):
            a=pose_to_matrix(p[n])@offset;b=pose_to_matrix(m[n])@offset
            linear.append((a[:3,3]-b[:3,3])/(2*eps))
            skew=((a[:3,:3]-b[:3,:3])/(2*eps))@pose[:3,:3].T
            angular.append([skew[2,1],skew[0,2],skew[1,0]])
        v,w=np.array(linear).T,np.array(angular).T
        x={k:float(v) for k,v in inertial.find('inertia').attrib.items()}
        tensor=np.array([[x['ixx'],x['ixy'],x['ixz']],[x['ixy'],x['iyy'],x['iyz']],[x['ixz'],x['iyz'],x['izz']]])
        rot=pose[:3,:3]
        result+=float(inertial.find('mass').get('value'))*v.T@v+w.T@rot@tensor@rot.T@w
    return result


@pytest.mark.parametrize('side',['left','right'])
def test_derived_damping_independent_scaled_mass_matrix(robot,tmp_path,side):
    path=compose_robot_urdf(robot,tmp_path/'composed.urdf',side)
    positions=mech.initial_joint_positions(robot,side)
    actual,names=mech.urdf_mass_matrix(ET.parse(path).getroot(),positions)
    independent=independent_matrix(path,positions,names)
    np.testing.assert_allclose(actual,independent,rtol=2e-7,atol=1e-8)
    result=mech.arm_drive(robot,side,armature=np.arange(7)/1000)
    indices=[names.index(n) for n in getattr(robot,side+'_arm').joint_names]
    expected=2*np.sqrt(np.array([220]*4+[30]*3)*(np.diag(independent)[indices]+np.arange(7)/1000))
    np.testing.assert_allclose(result['damping']['values'],expected,rtol=1e-7)
    assert result['damping']['source']=='derived: fixed-home diagonal critical damping estimate, not a manufacturer value'
    assert result['q_home']==positions
    assert result['armature_kg_m2']==(np.arange(7)/1000).tolist()


def test_damping_changes_with_hand_mass_and_initial_pose(robot):
    original=mech.arm_drive(robot,'left')
    parameters=mech.mechanical_parameters(robot);parameters['hand_mass_kg']*=2
    heavier=replace(robot,mechanics=parameters)
    changed=mech.arm_drive(heavier,'left')
    assert np.all(np.array(changed['damping']['values'])>original['damping']['values'])
    moved=replace(robot,left_arm=replace(robot.left_arm,home_q=(.3,)*7))
    assert not np.allclose(mech.arm_drive(moved,'left')['damping']['values'],original['damping']['values'])


def test_config_exposes_same_mechanics_api(robot,tmp_path):
    import asyncio
    from aiohttp.test_utils import TestClient,TestServer
    from dexstation.server.handlers.state import APP_STATE
    from dexstation.server.app import make_app,SessionManager
    from dexstation.config.service_defaults import public_services
    async def scenario():
        services=public_services()
        services.safety_check=lambda:dict(safe=True,matches=[],errors=[])
        app=make_app(SessionManager(tmp_path/'sessions',services=services),services=services)
        app[APP_STATE].scene=replace(app[APP_STATE].scene,spec=robot)
        async with TestClient(TestServer(app)) as client:
            response=await client.get('/api/v1/config')
            assert response.status==200
            body=await response.json()
            assert body['mechanics']==mech.mechanics_snapshot(robot)
            assert body['mechanics']['arms']['right']['drive']['damping']['source']==mech.DAMPING_SOURCE
    asyncio.run(scenario())


def test_gate_checks_mechanics_even_without_motion_or_geometry(robot):
    from dexstation.contracts.backend import FakeBackend
    from dexstation.contracts.limits import FakeLimits
    from dexstation.contracts.takeover import FakeTakeover
    from dexstation.runtime.controller import ControlGate,LiveControlGate
    from dexstation.control.commands import ArmCommand
    scene=N(spec=robot)
    backend=FakeBackend();backend.applied_reference={}
    import io
    session=N(control_log=io.StringIO(),writer=None)
    gate=ControlGate(scene,backend,session,FakeLimits(),FakeTakeover())
    q=[0.]*7;q[-1]=np.radians(50)
    result=gate.filter([ArmCommand('left',tuple(q),0)])
    assert not gate.decisions['left']['release']
    np.testing.assert_allclose(result[0].positions,robot.left_arm.home_q)
    live=LiveControlGate(scene,backend,session,FakeLimits(),FakeTakeover())
    assert not live._inside_motion_bounds('left','arm',q)
    assert live._inside_motion_bounds('left','arm',[0.]*7)


def test_workspace_checks_use_mechanics(toy):
    # The shared workspace fixture has real FK and joint checks, with no external meshes.
    toy.angular_enabled=False;toy.spatial_enabled=False
    q=np.zeros(7);q[-1]=np.radians(50)
    report=toy.check({'left':q},{'left':np.zeros(21)})
    assert not report.joint['left'][-1]

# Reuse the existing geometry fixture; its model and obstacle controls stay independent.
from test_workspace_limits import toy


def test_mujoco_export_preserves_scaled_hand_inertials(robot,tmp_path):
    from dexstation.backends.mujoco_export import _robot_urdf
    for side in ('left','right'):
        path=tmp_path/(side+'_mj.urdf')
        _robot_urdf(robot,path,side)
        actual=ET.parse(path).getroot()
        composed=ET.parse(compose_robot_urdf(robot,tmp_path/(side+'_plain.urdf'),side)).getroot()
        expected={e.get('name'):e for e in composed.findall('link')}
        total=0
        for link in actual.findall('link'):
            if link.get('name').startswith(('hand_base_link','finger','right_hand_base_link','right_finger')):
                inertial=link.find('inertial')
                total+=float(inertial.find('mass').get('value'))
                assert ET.tostring(inertial)==ET.tostring(expected[link.get('name')].find('inertial'))
        assert total==pytest.approx(mech.hand_mass(robot,side)['mass_kg'])
