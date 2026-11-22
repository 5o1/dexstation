"""Analytic offline geometry controls; optional FCL never starts physics."""
import numpy as np
import pytest
from types import SimpleNamespace

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.physical.offline import (
    TreeFK,SelfGeometry,convex,signed_distance,invariant_overlap,swept_interior_certificate,
)


@pytest.mark.parametrize('filtered',[False,True])
def test_signed_convex_distance_known_placements(filtered):
    pytest.importorskip('fcl')
    trimesh=pytest.importorskip('trimesh')
    shape=convex(trimesh.creation.box([1,1,1]))
    for displacement,expected in [(2,1),(1,0),(.5,-.5)]:
        p=np.eye(4);p[0,3]=displacement
        assert signed_distance(shape,np.eye(4),shape,p)==pytest.approx(expected,abs=1e-12)


def test_exemption_requires_invariant_interior_not_endpoint_overlap():
    trimesh=pytest.importorskip('trimesh')
    pytest.importorskip('scipy')
    mesh=trimesh.creation.box([1,1,1])
    joint=dict(name='hinge',parent='root',kind='revolute',origin=np.eye(4),axis=np.array([0,0,1]))
    frames={'root':np.eye(4)[None]}
    proof=invariant_overlap(mesh,np.eye(4),mesh,np.eye(4),[joint],frames)
    assert proof['interior_ball_radius_m']==pytest.approx(.5)
    touching=np.eye(4);touching[0,3]=1
    assert invariant_overlap(mesh,np.eye(4),mesh,touching,[joint],frames) is None
    other=dict(joint,name='second',origin=np.eye(4),axis=np.array([1,0,0]))
    proof=invariant_overlap(mesh,np.eye(4),mesh,np.eye(4),[joint,other],frames)
    assert proof['interior_ball_radius_m']==pytest.approx(.5)


def test_analytic_swept_ball_covers_full_joint_interval():
    trimesh=pytest.importorskip('trimesh')
    pytest.importorskip('scipy')
    mesh=trimesh.creation.box([1,1,1])
    joint=dict(name='hinge',parent='root',kind='revolute',origin=np.eye(4),axis=np.array([0,0,1]),bounds=[0.,.1])
    moved=np.eye(4);moved[0,3]=.5
    frames={'root':np.eye(4)[None]}
    assert invariant_overlap(mesh,np.eye(4),mesh,moved,[joint],frames) is None
    proof=swept_interior_certificate(mesh,np.eye(4),mesh,moved,[joint],frames)
    assert proof['interior_ball_radius_m']>0
    assert max(p['maximum'] for p in proof['plane_maxima'])<0


def test_interval_certificate_covers_domain_by_motion_bounds(tmp_path):
    pytest.importorskip('fcl')
    trimesh=pytest.importorskip('trimesh')
    urdf=tmp_path/'hinge.urdf'
    urdf.write_text('''<robot name="test"><link name="root"/><link name="tip"/>
    <joint name="hinge" type="revolute"><parent link="root"/><child link="tip"/>
    <axis xyz="0 0 1"/><limit lower="0" upper="1.5707963267948966"/></joint></robot>''')
    model=SelfGeometry.__new__(SelfGeometry)
    model.fk=TreeFK(urdf)
    a=trimesh.creation.box([1,1,1]);b=a.copy();b.apply_translation([.5,0,0])
    model.shapes=[('root',0,a,convex(a)),('tip',0,b,convex(b))]
    zero=model.fk.frames({'hinge':np.zeros(1)})
    certificate=model.interval_certificate(0,1,model.fk.moving,zero)
    assert certificate['exempt']
    assert certificate['proof']['maximum_upper_distance_bound_m']<0
    b=a.copy();b.apply_translation([2,0,0])
    model.shapes[1]=('tip',0,b,convex(b))
    certificate=model.interval_certificate(0,1,model.fk.moving,zero)
    assert not certificate['exempt'] and certificate['witness']['distance_m']>=0


def test_fk_uses_actual_mimic_coordinates_without_reexpansion(tmp_path):
    path=tmp_path/'tree.urdf'
    path.write_text('''<robot name="test"><link name="root"/><link name="middle"/><link name="tip"/>
    <joint name="one" type="revolute"><parent link="root"/><child link="middle"/><axis xyz="0 0 1"/><limit lower="-1" upper="1"/></joint>
    <joint name="two" type="revolute"><parent link="middle"/><child link="tip"/><axis xyz="0 0 1"/><mimic joint="one" multiplier="1"/><limit lower="-1" upper="1"/></joint></robot>''')
    fk=TreeFK(path)
    frames=fk.frames(dict(one=np.array([.1]),two=np.array([.3])))
    assert np.arctan2(frames['tip'][0,1,0],frames['tip'][0,0,0])==pytest.approx(.4)


def test_physical_writer_includes_task_owned_fixture_and_ignores_abort_allocation(tmp_path):
    from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.physical.evidence import PhysicalEvidence,load_evidence
    class Shape:
        def get_collision_groups(self):return [1,1,0,0]
    class Body:
        def __init__(self,name):self.name=name;self.entity=object();self.shape=Shape()
        def get_collision_shapes(self):return [self.shape]
        def get_entity_pose(self):return SimpleNamespace(p=np.zeros(3),q=np.array([1,0,0,0]))
    class Joint:
        name='coordinate'
        def get_max_velocity(self):return 1000.
        def get_drive_target(self):return 0.
    class Articulation:
        def __init__(self,name):self.body=Body(name)
        def get_active_joints(self):return [Joint()]
        def get_links(self):return [self.body]
        def get_qpos(self):return np.zeros(1)
        def get_qvel(self):return np.zeros(1)
    robot,pad=Articulation('robot'),Articulation('pad')
    fixture=Body('fixture')
    point=SimpleNamespace(separation=-.001,impulse=np.array([0,0,.002]),position=np.zeros(3),normal=np.array([0,0,1]))
    contact=SimpleNamespace(shapes=[robot.body.shape,fixture.shape],
        bodies=[robot.body,fixture],points=[point])
    b=SimpleNamespace(robots={'left':robot},gamepad=SimpleNamespace(articulation=pad,
        gamepad_state=lambda:SimpleNamespace(values=np.arange(32)/32,available_mask=np.ones(32,bool))),
        _fixed_actors=[],objects={'station_fixture':SimpleNamespace(links=lambda:[fixture])},
        motion=None,scene=SimpleNamespace(get_contacts=lambda:[contact]))
    b._ticks=0;b._requested_time=0.
    writer=PhysicalEvidence(b,tmp_path)
    writer.begin(SimpleNamespace(physics_dt=.001,end_s=.01),11)
    writer.capture(0,0.)
    b._ticks=1;b._requested_time=.001
    writer.capture(1,.001)
    writer.finish(dict(planned_samples=11,aborted=True))
    run,layout,arrays,times,values,telemetry=load_evidence(tmp_path)
    assert 'station_fixture:fixture' in layout['bodies']
    assert run['captured_samples']==2 and len(times)==2
    assert arrays['qpos'].shape==(2,2) and values.shape==(2,32)
    np.testing.assert_array_equal(values[0],np.arange(32)/32)
    assert telemetry['coverage']==[] and not run['evidence_complete']
    assert len(telemetry['penetrations'])==1
    assert telemetry['penetrations'][0]['depth_m'][0]==.001
