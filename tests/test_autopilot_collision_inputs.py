"""Offline legacy autopilot preparation on single and multiple collision meshes."""
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = Path('scripts/tasks/xbox_gamepad_v3_4')


@pytest.fixture
def scripts(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / SCRIPTS))


def test_hand_points_include_obj_and_stl_in_link_frame(tmp_path, scripts):
    from autopilot_clearance import HandPoints
    from hand_collision_meshes import collision_meshes

    (tmp_path / 'part.obj').write_text(
        'v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3/1 -2/2 -1/3\n')
    (tmp_path / 'part.STL').write_text(
        'solid part\nfacet normal 0 0 1\nouter loop\n'
        'vertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid part\n')
    urdf = tmp_path / 'hand.urdf'
    urdf.write_text('''<robot name="hand"><link name="hand_base_link">
      <collision><origin xyz="1 2 3" rpy="0 0 1.5707963267948966"/>
        <geometry><mesh filename="part.obj" scale="2 3 4"/></geometry></collision>
      <collision><origin xyz="-4 0 0" rpy="1.5707963267948966 0 0"/>
        <geometry><mesh filename="part.STL"/></geometry></collision>
    </link></robot>''')
    pieces = list(collision_meshes(urdf, ET.parse(urdf).find('link')))
    assert [name for name, _ in pieces] == ['part.obj', 'part.STL']
    obj = np.array([[1, 2, 3], [1, 4, 3], [-2, 2, 3]])
    stl = np.array([[-4, 0, 0], [-3, 0, 0], [-4, 0, 1]])
    np.testing.assert_allclose(pieces[0][1], [obj], atol=1e-15)
    np.testing.assert_allclose(pieces[1][1], [stl], atol=1e-15)
    points = HandPoints(urdf).links['hand_base_link']
    np.testing.assert_allclose(points, np.vstack([obj, obj.mean(0), stl, stl.mean(0)]), atol=1e-15)


def test_overlapping_cubes_have_only_outward_union_faces(tmp_path, scripts):
    manifold3d = pytest.importorskip('manifold3d')
    from derive_autopilot_pads import FINGERS, derive
    from hand_collision_meshes import collision_meshes, union_exterior

    size = .004
    offset = np.array([.001, .002, .001])
    cube = manifold3d.Manifold.cube((size,) * 3).to_mesh64()
    # Both URDF elements use the same geometry, at different origins.
    obj = ''.join('v ' + ' '.join(map(str, v)) + '\n' for v in cube.vert_properties)
    obj += ''.join('f ' + ' '.join(map(str, face + 1)) + '\n' for face in cube.tri_verts)
    for name in ('cube.obj', 'shifted.obj'):
        (tmp_path / name).write_text(obj)
    xml = '<robot name="hand">' + ''.join(f'''<link name="{finger}_distal">
      <collision><geometry><mesh filename="cube.obj"/></geometry></collision>
      <collision><origin xyz="0.001 0.002 0.001"/>
        <geometry><mesh filename="shifted.obj"/></geometry></collision>
    </link>''' for finger in FINGERS) + '</robot>'
    for side in ('left', 'right'):
        (tmp_path / f'g20_{side}_candidate_b_contact.urdf').write_text(xml)
    urdf = tmp_path / 'g20_left_candidate_b_contact.urdf'
    pieces = collision_meshes(urdf, ET.fromstring(xml).find('link'))
    triangles = union_exterior(pieces)
    a, b, c = triangles.transpose(1, 0, 2)
    centres = triangles.mean(1)
    normals = np.cross(b - a, c - a)
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)

    def inside_union(points):
        relative = points[:, None, :] - [np.zeros(3), offset]
        return np.any(np.all((relative > 0) & (relative < size), axis=2), axis=1)

    assert np.all(inside_union(centres - 1e-7 * normals))
    assert not np.any(inside_union(centres + 1e-7 * normals))
    result = derive(tmp_path)
    thumb = result['pads']['left']['thumb']
    np.testing.assert_allclose(np.asarray(thumb['point'])[[0, 2]], [size + offset[0], size + offset[2]])
    assert np.dot(thumb['normal'], [1, 0, 1]) > 0
    assert not np.any(inside_union(np.array(thumb['surface'])))
    source = result['source']
    assert 'manifold3d.Manifold.batch_boolean' in source['union']['method']
    assert len(source['union']['links']) == 10
    for name in ('cube.obj', 'shifted.obj'):
        assert source['sha256'][f'left/{name}'] == hashlib.sha256((tmp_path / name).read_bytes()).hexdigest()


def test_pre_robot_coll_bytes(tmp_path):
    """Use the station's pinned L25 inputs and compare both scripts to 65d1b1c."""
    legacy = os.environ.get('REPOSECOLL_LEGACY_URDFS')
    if not legacy:
        pytest.skip('set REPOSECOLL_LEGACY_URDFS to the pre-ROBOT-COLL L25 URDF directory')
    legacy = Path(legacy)
    old = tmp_path / 'old'
    old.mkdir()
    for name in ('autopilot_clearance.py', 'derive_autopilot_pads.py', 'derive_autopilot_controls.py'):
        (old / name).write_bytes(subprocess.check_output(
            ['git', 'show', f'65d1b1c:{SCRIPTS / name}'], cwd=ROOT))
    outputs = []
    for index, scripts_dir in enumerate((old, ROOT / SCRIPTS)):
        pads = tmp_path / f'pads-{index}.json'
        subprocess.run([sys.executable, '-B', str(scripts_dir / 'derive_autopilot_pads.py'),
                        str(legacy), str(pads)], check=True, cwd=scripts_dir)
        points = subprocess.check_output([sys.executable, '-B', '-c', r'''
import sys
from pathlib import Path
from autopilot_clearance import HandPoints

for side in ('left', 'right'):
    urdf = Path(sys.argv[1]) / f'g20_{side}.urdf'
    for size in (.003, .007):
        for name, points in HandPoints(urdf, size).links.items():
            sys.stdout.buffer.write(f'{side}/{size}/{name}/{points.shape}\n'.encode())
            sys.stdout.buffer.write(points.tobytes())
''', str(legacy)], cwd=scripts_dir)
        outputs.append((pads.read_bytes(), points))
    assert outputs[0] == outputs[1]
    for label, data in zip(('pads', 'HandPoints'), outputs[0]):
        print(f'{label}: {len(data)} bytes, SHA-256 {hashlib.sha256(data).hexdigest()}')
