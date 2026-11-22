"""Analytic offline geometry controls; optional FCL never starts physics."""
import numpy as np
import pytest

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.physical.offline import (
    TreeFK,convex,signed_distance,invariant_overlap,
)


@pytest.mark.parametrize('filtered',[False,True])
def test_signed_convex_distance_known_placements(filtered):
    pytest.importorskip('fcl')
    trimesh=pytest.importorskip('trimesh')
    shape=convex(trimesh.creation.box([1,1,1]))
    for displacement,expected in [(2,1),(1,0),(.5,-.5)]:
        p=np.eye(4);p[0,3]=displacement
        assert signed_distance(shape,np.eye(4),shape,p)==pytest.approx(expected,abs=1e-12)


def test_fk_uses_actual_mimic_coordinates_without_reexpansion(tmp_path):
    path=tmp_path/'tree.urdf'
    path.write_text('''<robot name="test"><link name="root"/><link name="middle"/><link name="tip"/>
    <joint name="one" type="revolute"><parent link="root"/><child link="middle"/><axis xyz="0 0 1"/><limit lower="-1" upper="1"/></joint>
    <joint name="two" type="revolute"><parent link="middle"/><child link="tip"/><axis xyz="0 0 1"/><mimic joint="one" multiplier="1"/><limit lower="-1" upper="1"/></joint></robot>''')
    fk=TreeFK(path)
    frames=fk.frames(dict(one=np.array([.1]),two=np.array([.3])))
    assert np.arctan2(frames['tip'][0,1,0],frames['tip'][0,0,0])==pytest.approx(.4)
