"""C1 meshbases and C2 candidates. Import only inside the tooling environment."""

from itertools import combinations
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import coacd
import manifold3d as mf
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import trimesh

from g20_collision_convex import canonical_hull, store_obj
from g20_collision_meshbase import meshbase, native, triangles, SEAM_AREA_M2, OPENING_PROBE_M, OPENING_NORMAL_DOT
from g20_collision_stages import BUDGET_MM, VERSION, SEED, SIDES, TOOLS, read_json, record, upstream, write_json

PAD_RADIUS = 0.004
PAD_BACK_DEPTH = 0.0015
PAD_NORMAL_COS = 0.5
COACD = dict(threshold=0.05, max_convex_hull=24, preprocess_mode='on', preprocess_resolution=20,
             resolution=400, mcts_nodes=4, mcts_iterations=12, mcts_max_depth=2,
             merge=True, decimate=True, max_ch_vertex=40, seed=SEED)


def origin(element):
    transform = np.eye(4)
    if element is not None:
        transform[:3, :3] = Rotation.from_euler('xyz', np.fromstring(element.get('rpy', '0 0 0'), sep=' ')).as_matrix()
        transform[:3, 3] = np.fromstring(element.get('xyz', '0 0 0'), sep=' ')
    return transform


def source_mesh(path, link):
    collisions = link.findall('collision')
    if len(collisions) != 1:
        raise ValueError(f'{link.get("name")} needs exactly one S0 CAD mesh')
    mesh = collisions[0].find('geometry/mesh')
    cad = trimesh.load_mesh(path.parent / mesh.get('filename'), process=False)
    cad.apply_scale(np.fromstring(mesh.get('scale', '1 1 1'), sep=' '))
    cad.apply_transform(origin(collisions[0].find('origin')))
    return cad


def approximate(solid, budget):
    result = []
    for part in solid.decompose():
        if part.volume() <= 1e-15:
            continue
        mesh = triangles(part.simplify(budget / 4))
        pieces = coacd.run_coacd(coacd.Mesh(mesh.vertices, mesh.faces), **COACD)
        result.extend(canonical_hull(vertices) for vertices, _ in pieces)
    if not result:
        raise ValueError('CoACD did not return any convex pieces for the non-pad solid')
    return sorted(result, key=lambda m: tuple(m.vertices.mean(axis=0)))


def mask_patch(mesh, point, normal, directions=True):
    local = np.linalg.norm(mesh.triangles_center - point, axis=1) <= PAD_RADIUS
    if directions:
        local &= mesh.face_normals @ normal >= PAD_NORMAL_COS
    return np.flatnonzero(local)


def sample(mesh, count, seed=SEED):
    return mesh.sample(count, seed=seed)


def sphere_fit(cad, point, normal):
    faces = mask_patch(cad, point, normal)
    if not len(faces):
        raise ValueError(f'No CAD faces in pad patch around {point}')
    patch = cad.submesh([faces], append=True)
    samples = sample(patch, 2048) * 1000
    start = np.r_[(point - normal*.006)*1000, 6.]
    fit = least_squares(lambda p: np.linalg.norm(samples-p[:3], axis=1)-p[3], start,
                        bounds=(np.r_[point*1000 - 28, 1.], np.r_[point*1000 + 28, 20.]))
    if not fit.success:
        raise ValueError('Sphere fit failed')
    return (fit.x[:3]/1000).tolist(), float(fit.x[3]/1000)


def sphere_mesh(centre, radius):
    # Used only for cross-sectional measurements. The URDF retains the exact primitive.
    return trimesh.creation.icosphere(subdivisions=3, radius=radius).apply_translation(centre)


def pad_pieces(cad, solid, regions, budget):
    skin = {'a': [], 'b': []}
    base = solid
    for region in regions:
        point, normal = np.asarray(region['point_m']), np.asarray(region['normal'])
        patch_window = mf.Manifold.sphere(PAD_RADIUS, 32).translate(point)
        window = patch_window.trim_by_plane(normal, float(normal @ point) - PAD_BACK_DEPTH)
        cap = base ^ window
        if cap.is_empty():
            raise ValueError(f'Pad patch around {point} does not meet the C1 solid')
        base = base - window
        centre, radius = sphere_fit(cad, point, normal)
        skin['a'].append((region['region'], sphere_mesh(centre, radius), {
            'type': 'sphere', 'center_m': centre, 'radius_m': radius}))
        projected = triangles(cap).vertices
        tangent = projected-point - ((projected-point) @ normal)[:, None] * normal
        long_axis = np.linalg.svd(tangent, full_matrices=False)[2][0]
        a, b = (projected @ long_axis).min(), (projected @ long_axis).max()
        top, bottom = cap.split_by_plane(long_axis, float((2*a+b)/3))
        top, middle = top.split_by_plane(long_axis, float((a+2*b)/3))
        for piece in (bottom, middle, top):
            mesh = canonical_hull(triangles(piece).vertices)
            skin['b'].append((region['region'], mesh, {'type': 'convex'}))
    body = [(None, mesh, {'type': 'convex'}) for mesh in approximate(base, budget)]
    return {key: body + parts for key, parts in skin.items()}


def cook_candidates(candidates, sapien_python):
    variants = tuple(candidates)
    raw = {}
    for variant in variants:
        for _, mesh, parameters in candidates[variant]:
            if parameters["type"] == "convex":
                raw.setdefault(mesh.vertices.tobytes(), mesh.vertices.tolist())
    process = subprocess.run([str(sapien_python), "-B", str(Path(__file__).with_name("g20_collision_cook.py"))],
                             input=json.dumps(list(raw.values())), text=True, stdout=subprocess.PIPE, check=True)
    cooked = json.loads(process.stdout)
    meshes = {key: canonical_hull(vertices) for key, vertices in zip(raw, cooked.pop("pieces"), strict=True)}
    return {variant: [(region, meshes[mesh.vertices.tobytes()] if params["type"] == "convex" else mesh, params)
                      for region, mesh, params in candidates[variant]] for variant in variants}, cooked


def shape_report(mesh, primitive=False):
    return {
        'analytic_sphere': primitive, 'watertight': bool(mesh.is_watertight),
        'oriented_manifold': bool(mesh.is_watertight and mesh.is_winding_consistent),
        'outward': bool(mesh.is_volume), 'convex': primitive or bool(mesh.is_convex),
        'vertices': None if primitive else len(mesh.vertices), 'faces': None if primitive else len(mesh.faces),
        'volume_mm3': float(mesh.volume*1e9),
    }


def source_links(output, side):
    urdf = output / f's0/{side}/kinematics.urdf'
    return urdf, ET.parse(urdf).getroot()


def budget_for(name):
    return 'palm' if name == 'hand_base_link' else 'finger'


def build_c1(output, *, version_id=VERSION):
    task = read_json(output / 'task/pads.json')['pads']
    c1 = output / 'c1'
    c1.mkdir()
    reports, filtered = {}, {}
    for side in SIDES:
        urdf, root = source_links(output, side)
        links = root.findall('link')
        names = sorted(link.get('name') for link in links)
        parents = {tuple(sorted((j.find('parent').get('link'), j.find('child').get('link'))))
                   for j in root.findall('joint')}
        filtered[side] = [{'links': [a, b], 'parent_child': (a, b) in parents}
                          for a, b in combinations(names, 2)]
        side_dir = c1 / side
        side_dir.mkdir()
        reports[side] = {}
        for link in links:
            name = link.get('name')
            cad = source_mesh(urdf, link)
            budget = BUDGET_MM['pad' if task[side].get(name) else budget_for(name)] / 1000
            c1_solid, cleanup = meshbase(cad, budget)
            base = triangles(c1_solid)
            if not base.is_volume:
                raise ValueError(f'{side}/{name}: C1 is not a closed outward manifold')
            (side_dir / f'{name}.ply').write_bytes(trimesh.exchange.ply.export_ply(base))
            reports[side][name] = {**shape_report(base), **cleanup}
    write_json(c1 / 'links.json', reports)
    record(c1, 'c1', [upstream(output, 's0'), upstream(output, 'task')], tools=TOOLS, version_id=version_id,
           parameters={'filter_source': 'src/dexstation/backends/sapien_physics.py:299',
                       'filtered_pairs': filtered, 'unfiltered_intra_hand_pairs': {'left': [], 'right': []},
                       'swept_volume_carves': [],
                       'independent_pairs_outside_sweep': ['other hand', 'gamepad', 'fixture', 'table'],
                       'seam_area_m2': SEAM_AREA_M2, 'cap_probe_m': OPENING_PROBE_M,
                       'cap_normal_dot': OPENING_NORMAL_DOT, 'decoration_budget_mm': BUDGET_MM,
                       'decoration_rule': 'component diagonal below budget, or minimum extent below budget and absolute volume below budget cubed'})


def build_c2(output, sapien_python):
    from g20_collision_metrics import (compare, mirror_report, PIECE_SAMPLES, REFERENCE_SAMPLES, SURFACE_EPS_M)
    coacd.set_log_level('error')
    task = read_json(output / 'task/pads.json')['pads']
    c2 = output / 'c2'
    c2.mkdir()
    reports, mirrors = {}, {}
    cache = {}
    for side in SIDES:
        urdf, root = source_links(output, side)
        reports[side] = {}
        for link in root.findall('link'):
            name = link.get('name')
            print('C2', side, name, flush=True)
            cad = source_mesh(urdf, link)
            regions = task[side].get(name, [])
            budget_class = budget_for(name)
            budget = BUDGET_MM[budget_class] / 1000
            base = trimesh.load_mesh(output / f'c1/{side}/{name}.ply', process=False)
            key = (base.vertices.tobytes(), base.faces.tobytes(),
                   tuple((tuple(p['point_m']), tuple(p['normal']), p['region']) for p in regions), budget)
            if key not in cache:
                cache[key] = cook_candidates(pad_pieces(cad, native(base.vertices, base.faces), regions, budget), sapien_python)
            sides_report = reports[side][name] = {}
            candidates, cooker = cache[key]
            for variant, pieces in candidates.items():
                directory = c2 / variant / side / name
                directory.mkdir(parents=True)
                shapes = []
                for i, (region, mesh, params) in enumerate(pieces):
                    shape = {'piece': i, 'region': region, 'budget_class': 'pad' if region else budget_class,
                             **params, 'structure': shape_report(mesh, params['type'] == 'sphere')}
                    if params['type'] == 'convex':
                        file = directory / f'{i:03d}.obj'
                        store_obj(file, mesh, cooker["units_per_metre"])
                        shape["mesh_scale"] = 1/cooker["units_per_metre"]
                        shape['file'] = file.relative_to(output).as_posix()
                    shapes.append(shape)
                sides_report[variant] = compare(cad, base, pieces, shapes, regions, budget_class, BUDGET_MM)
            if side == 'right':
                mirrors[name] = mirror_report(output, name, cad, native(base.vertices, base.faces),
                                              regions, budget, reports, sapien_python)
    write_json(c2 / 'links.json', reports)
    write_json(c2 / 'mirror.json', mirrors)
    record(c2, 'c2', [upstream(output, 's0'), upstream(output, 'c1'), upstream(output, 'task')], tools=TOOLS,
           parameters={'CoACD': COACD, 'cad_and_decomposition_threads': 1, 'native_cooker': cooker,
                       'coacd_input_simplification': 'non-pad budget / 4 in metres',
                       'pad_patch_radius_m': PAD_RADIUS, 'pad_normal_cos': PAD_NORMAL_COS,
                       'pad_back_depth_m': PAD_BACK_DEPTH, 'pad_variant_a': 'sphere least squares',
                       'pad_variant_b': 'three convex regions along tangent principal axis',
                       'budgets_mm': BUDGET_MM, 'seed': SEED, 'piece_samples': PIECE_SAMPLES,
                       'reference_samples': REFERENCE_SAMPLES, 'surface_epsilon_m': SURFACE_EPS_M})
