"""P1 acceptance checks for station-generated hand collision assets."""

from dataclasses import replace
import hashlib
import json
import os
from pathlib import Path
from shutil import copytree
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from dexstation.model.fixture_collision import configure_sapien_shapes
from dexstation.model.hand_collision import collision_sha256, read_hand_collision

ROOT = Path(__file__).resolve().parents[1]


def test_c1_repair_area_serialization_is_stable_across_cpu_variation(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / 'scripts'))
    from g20_collision_stages import normalize_repair_areas, write_json

    paths = []
    for name, areas in (
        ('station', (6.594268226200102e-13, 2.5000302800300846e-14)),
        ('node', (6.594268226200103e-13, 2.500030280034245e-14)),
    ):
        repairs = [dict(type='tessellation_seam', area_m2=value) for value in areas]
        reports = {'left': {'link': {'repairs': repairs}}}
        normalize_repair_areas(reports)
        assert [repair['area_m2'] for repair in repairs] == [6.594268226e-13, 2.500030280e-14]
        path = tmp_path / f'{name}.json'
        write_json(path, reports)
        paths.append(path)
    assert paths[0].read_bytes() == paths[1].read_bytes()


def pytest_generate_tests(metafunc):
    if "variant" not in metafunc.fixturenames:
        return
    path = os.environ.get("DEXSTATION_HAND_COLLISION_STORE")
    variants = sorted(p.stem.removeprefix("g20_left_candidate_")
                      for p in Path(path).glob("g20_left_candidate_*.urdf")) if path else ["a", "b"]
    metafunc.parametrize("variant", variants)


def load_json(path):
    return json.loads(path.read_text())


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.fixture(scope="module")
def station_paths():
    # Capture the runner settings before conftest isolates the workstation env.
    return {name: Path(os.environ[key]) for name, key in {
        "store": "DEXSTATION_HAND_COLLISION_STORE",
        "render_free": "DEXSTATION_HAND_COLLISION_RENDER_FREE_STORE",
        "workspace": "DEXSTATION_WORKSPACE",
    }.items() if key in os.environ}


@pytest.fixture(scope='module')
def store(station_paths):
    path = station_paths.get('store')
    if not path:
        pytest.skip('requires a station-generated P1 collision store')
    return path


def test_collision_ancestry(store):
    def walk(stage):
        data = load_json(store / stage / 'manifest.json')
        assert data['stage'] == stage
        assert stage in {'s0', 'task', 'c1', 'c2'}
        for parent in data['upstream']:
            assert sha256(store / parent['stage'] / 'manifest.json') == parent['sha256']
            walk(parent['stage'])

    walk('c2')
    parameters = load_json(store / 'c1/manifest.json')['parameters']
    for side, pairs in parameters['filtered_pairs'].items():
        assert len({tuple(p['links']) for p in pairs}) == 231
        assert sum(p['parent_child'] for p in pairs) == 21
        assert parameters['unfiltered_intra_hand_pairs'][side] == []
    assert parameters['swept_volume_carves'] == []


def test_v1c_readout_matches_resource_and_fixture_pins(store):
    c2 = load_json(store / 'c2/manifest.json')
    if c2['version'] != 'g20_l25_coll_v1c':
        pytest.skip('requires the v1c collision store')
    ledger = load_json(ROOT / 'references/external_resources.json')
    resource = next(entry for entry in ledger['resources'] if entry['id'] == 'g20_l25_collision_v1c')
    c2_hash = sha256(store / resource['collision_manifest'])
    assert c2_hash == resource['collision_manifest_sha256']
    fixture = load_json(ROOT / 'tests/fixtures/ruling20_sdf303_v2_pad_g20.json')
    assert fixture['source']['c2_manifest_sha256'] == c2_hash

    manifest = store / resource['manifest']
    assert sha256(manifest) == resource['manifest_sha256']
    outputs = load_json(manifest)['parameters']['outputs_at_store_root']
    for side in ('left', 'right'):
        urdf = store / f'g20_{side}_candidate_b_contact.urdf'
        declaration = read_hand_collision(urdf)
        for stage, parent in declaration['stages'].items():
            assert parent['sha256'] == sha256(store / stage / 'manifest.json')
        for path in (urdf, urdf.with_suffix('.collision.json')):
            assert outputs[path.name] == sha256(path)


def test_render_free_collision_is_byte_identical(store, station_paths):
    path = station_paths.get('render_free')
    if not path:
        pytest.skip('requires the station render-free regeneration of C1 and C2')
    clean = path
    assert {p.name for p in clean.iterdir()} == {'s0', 'task', 'c1', 'c2'}
    for stage in ('c1', 'c2'):
        expected = {p.relative_to(store / stage): sha256(p)
                    for p in (store / stage).rglob('*') if p.is_file()}
        actual = {p.relative_to(clean / stage): sha256(p)
                  for p in (clean / stage).rglob('*') if p.is_file()}
        assert expected == actual


@pytest.mark.parametrize('side', ('left','right'))
def test_urdf_separates_visual_and_collision_files(store, station_paths, side, variant):
    urdf = store / f'g20_{side}_candidate_{variant}.urdf'
    stage = load_json(store / 'r1/manifest.json')
    source = station_paths['workspace'] / 'assets/derived/g20_l25_d0224b8d'
    original = source / f'g20_{side}.urdf'
    old, new = ET.parse(original), ET.parse(urdf)
    assert [ET.tostring(j) for j in old.findall('joint')] == [ET.tostring(j) for j in new.findall('joint')]
    for a, b in zip(old.findall('link'), new.findall('link'), strict=True):
        assert a.get('name') == b.get('name')
        for orig, candidate in zip(a.findall('visual'), b.findall('visual'), strict=True):
            orig_mesh, mesh = [element.find('geometry/mesh') for element in (orig, candidate)]
            assert sha256(store / mesh.get('filename')) == stage['parameters']['visual_sha256'][mesh.get('filename')]
            assert (source / orig_mesh.get('filename')).resolve() == (store / mesh.get('filename')).resolve()
            mesh.set('filename', orig_mesh.get('filename'))
            assert ET.tostring(orig).strip() == ET.tostring(candidate).strip()
        for geom in b.findall('collision/geometry/mesh'):
            path = store / geom.get('filename')
            assert path.is_relative_to(store / 'c2')
            assert path.is_file()


def verify_shape_set(shapes, link_record, label):
    assert len(shapes) == len(link_record['pieces']), label
    assert link_record['sha256'] == collision_sha256([p['sha256'] for p in link_record['pieces']])
    for piece, shape in zip(link_record['pieces'], shapes, strict=True):
        ctx = (label, piece['piece'], piece['type'])
        assert shape.contact_offset == pytest.approx(piece['contact_offset'], abs=1e-9), ctx
        assert shape.rest_offset == pytest.approx(piece['rest_offset'], abs=1e-9), ctx
        pose = shape.local_pose
        if piece['type'] == 'sphere':
            assert type(shape).__name__ == 'PhysxCollisionShapeSphere', ctx
            assert shape.radius == pytest.approx(piece['radius_m'], abs=1e-8), ctx
            np.testing.assert_allclose(pose.p, piece['center_m'], atol=1e-8, rtol=0, err_msg=str(ctx))
        elif piece["type"] == "capsule":
            assert type(shape).__name__ == "PhysxCollisionShapeCapsule", ctx
            assert shape.radius == pytest.approx(piece["radius_m"], abs=1e-8), ctx
            assert 2 * shape.half_length == pytest.approx(piece["length_m"], abs=1e-8), ctx
            np.testing.assert_allclose(pose.p, piece["center_m"], atol=1e-8, rtol=0, err_msg=str(ctx))
            axis = pose.to_transformation_matrix()[:3, 0]
            assert abs(axis @ piece["axis"]) == pytest.approx(1., abs=1e-6), ctx
        else:
            assert type(shape).__name__ == 'PhysxCollisionShapeConvexMesh', ctx
            np.testing.assert_allclose(pose.to_transformation_matrix(), np.eye(4), atol=1e-8, rtol=0, err_msg=str(ctx))
            native = np.asarray(shape.get_vertices()) * shape.scale
            authored = np.asarray(piece['vertices'], dtype=np.float32)
            assert len(native) == len(authored), (ctx, len(native), len(authored))
            assert {tuple(v) for v in native} == {tuple(v) for v in authored}, ctx


@pytest.mark.parametrize('side', ('left','right'))
def test_declared_shape_set_matches_native_urdf(store, tmp_path, side, variant):
    import sapien
    from dexstation.backends.sapien_physics import _physics_urdf

    source = store / f'g20_{side}_candidate_{variant}.urdf'
    data = read_hand_collision(source)
    assert data['urdf_sha256'] == sha256(source)
    for link in data['links'].values():
        for piece in link['pieces']:
            if piece['type'] == 'convex':
                assert sha256(store / piece['file']) == piece['geometry_sha256']
    path = _physics_urdf(source, tmp_path / 'hand_only.urdf')
    scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    loader = scene.create_urdf_loader()
    loader.load_multiple_collisions_from_file = True
    articulation = loader.load(str(path))
    assert set(data['links']) == {l.name for l in articulation.get_links()}
    for link in articulation.get_links():
        configure_sapien_shapes(link)
        verify_shape_set(link.get_collision_shapes(), data['links'][link.name], (side, variant, link.name))


def test_candidate_lockstep_worker_ignores_missing_visuals(store, station_paths, tmp_path, monkeypatch, variant):
    from dexstation.backends.sapien_physics import CollectionSapienBackend
    from dexstation.profiles.compose import compose, load_task, load_workbench

    monkeypatch.setenv('DEXSTATION_WORKSPACE', str(station_paths['workspace']))
    workbench = tmp_path / 'workbench'
    copytree(ROOT / 'src/dexstation/examples/ar5_g20/data', workbench)
    scene = compose(load_workbench(workbench),
                    load_task('xbox_gamepad_v3_4'), 'sapien', seed=0)
    updates, declarations = {}, {}
    for side in ('left', 'right'):
        source = store / f'g20_{side}_candidate_{variant}.urdf'
        declarations[side] = read_hand_collision(source)['links']
        root = ET.parse(source)
        for mesh in root.iterfind('.//visual/geometry/mesh'):
            mesh.set('filename', str(tmp_path / 'visuals_are_unmounted.glb'))
        for mesh in root.iterfind('.//collision/geometry/mesh'):
            mesh.set('filename', str(store / mesh.get('filename')))
        path = tmp_path / f'{side}.urdf'
        root.write(path)
        name = f'{side}_hand'
        updates[name] = replace(getattr(scene.spec, name), urdf=str(path))
    scene = replace(scene, spec=replace(scene.spec, **updates))
    worker = CollectionSapienBackend(scene, work_dir=tmp_path / 'worker')
    try:
        for side in ('left','right'):
            assert not ET.parse(tmp_path / f'worker/{side}_physics.urdf').findall('.//visual')
            for name, declaration in declarations[side].items():
                link = worker.links[side][('right_' if side == 'right' else '')+name]
                verify_shape_set(link.get_collision_shapes(), declaration, (side, variant, name))
    finally:
        worker.close()


def test_production_workbench_collision_consumers(store, station_paths, tmp_path, monkeypatch):
    import sapien
    from dexstation.backends.sapien_physics import CollectionSapienBackend
    from dexstation.control.workspace_limits import RobotGeometry, surface_points
    from dexstation.profiles.compose import compose, load_task, load_workbench
    from dexstation.profiles.export import export_scene, load_sapien_scene
    from dexstation.profiles.urdf_import import DeclaredUrdfLoader
    from dexstation.recording.episode import fingertip_offsets

    monkeypatch.setenv('DEXSTATION_WORKSPACE', str(station_paths['workspace']))
    scene = compose(load_workbench('ar5_08_g20_bench_bimanual'), load_task('xbox_gamepad_v3_4'), 'sapien', seed=0)
    worker = CollectionSapienBackend(scene, work_dir=tmp_path / 'worker')
    try:
        bundle_path = tmp_path / 'bundle'
        bundle = export_scene(scene, bundle_path, format='sapien', control_hz=30,
                              resource_root=os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'])
        _, exported, _, _ = load_sapien_scene(bundle_path, work_dir=tmp_path / 'native')
        assert bundle['fingertip_offsets'] == fingertip_offsets(scene.spec)
        single_scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
        for side in ('left', 'right'):
            hand = getattr(scene.spec, side + '_hand')
            urdf = Path(hand.urdf)
            assert urdf == store / f'g20_{side}_candidate_b_contact.urdf'
            declaration = read_hand_collision(urdf)
            guard = RobotGeometry(scene.spec, side)
            portable = bundle_path / bundle['spec'][side + '_hand']['urdf']
            bundled = read_hand_collision(portable)
            assert bundled['urdf_sha256'] == sha256(portable)
            bundled_hand = replace(hand, urdf=str(portable))
            bundled_spec = replace(scene.spec, **{side + '_hand': bundled_hand})
            bundled_guard = RobotGeometry(bundled_spec, side)
            native_links = {link.name: link for link in exported[side].get_links()}
            for name, expected in declaration['links'].items():
                label = ('right_' if side == 'right' else '') + name
                verify_shape_set(worker.links[side][label].get_collision_shapes(), expected, (side, 'worker', name))
                verify_shape_set(native_links[label].get_collision_shapes(), expected, (side, 'export', name))
                pieces = bundled['links'][name]['pieces']
                assert [p['geometry_sha256'] for p in pieces] == [p['geometry_sha256'] for p in expected['pieces']]
                assert [p['vertices'] for p in pieces] == [p['vertices'] for p in expected['pieces']]
                points = np.concatenate([surface_points(np.asarray(p['vertices'])[p['faces']])
                                         for p in expected['pieces']])
                np.testing.assert_array_equal(guard.hand_points[name], points)
                np.testing.assert_array_equal(bundled_guard.hand_points[name], points)
            loader = DeclaredUrdfLoader(single_scene.create_urdf_loader())
            loader.fix_root_link = True
            loader.native_mimic_joints = True
            loader.load_multiple_collisions_from_file = False
            single = loader.load(str(tmp_path / 'worker' / f'{side}_physics.urdf'))
            for link in single.get_links():
                if not link.name.startswith('AR5_'):
                    continue
                old = link.get_collision_shapes()
                new = worker.links[side][link.name].get_collision_shapes()
                for a, b in zip(old, new, strict=True):
                    assert type(a) is type(b)
                    assert {tuple(v) for v in a.get_vertices() * a.scale} == {tuple(v) for v in b.get_vertices() * b.scale}
    finally:
        worker.close()
