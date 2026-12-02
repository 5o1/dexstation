"""C1 meshbases and native convex cooking for the collision pipeline."""

from itertools import combinations
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

from g20_collision_convex import canonical_hull
from g20_collision_meshbase import meshbase, triangles, SEAM_AREA_M2, OPENING_PROBE_M, OPENING_NORMAL_DOT
from g20_collision_stages import (
    BUDGET_MM, SEED, SIDES, TOOLS, normalize_repair_areas, read_json, record, upstream, write_json,
)

PAD_RADIUS = 0.004
PAD_BACK_DEPTH = 0.0015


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


def sample(mesh, count, seed=SEED):
    return mesh.sample(count, seed=seed)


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


def shape_report(mesh):
    return {
        'analytic_sphere': False, 'watertight': bool(mesh.is_watertight),
        'oriented_manifold': bool(mesh.is_watertight and mesh.is_winding_consistent),
        'outward': bool(mesh.is_volume), 'convex': bool(mesh.is_convex),
        'vertices': len(mesh.vertices), 'faces': len(mesh.faces),
        'volume_mm3': float(mesh.volume*1e9),
    }


def source_links(output, side):
    urdf = output / f's0/{side}/kinematics.urdf'
    return urdf, ET.parse(urdf).getroot()


def budget_for(name):
    return 'palm' if name == 'hand_base_link' else 'finger'


def build_c1(output):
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
    normalize_repair_areas(reports)
    write_json(c1 / 'links.json', reports)
    record(c1, 'c1', [upstream(output, 's0'), upstream(output, 'task')], tools=TOOLS,
           parameters={'filter_source': 'src/dexstation/backends/sapien_physics.py:299',
                       'filtered_pairs': filtered, 'unfiltered_intra_hand_pairs': {'left': [], 'right': []},
                       'swept_volume_carves': [],
                       'independent_pairs_outside_sweep': ['other hand', 'gamepad', 'fixture', 'table'],
                       'seam_area_m2': SEAM_AREA_M2, 'cap_probe_m': OPENING_PROBE_M,
                       'cap_normal_dot': OPENING_NORMAL_DOT, 'decoration_budget_mm': BUDGET_MM,
                       'decoration_rule': 'component diagonal below budget, or minimum extent below budget and absolute volume below budget cubed'})
