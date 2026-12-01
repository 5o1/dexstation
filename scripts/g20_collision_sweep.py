"""Compare source and candidate intra-hand overlap without applying a filter."""

import argparse
from itertools import combinations, product
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import manifold3d as mf
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats.qmc import LatinHypercube

from g20_collision_geometry import origin, source_mesh, triangles
from g20_collision_meshbase import native, recover, union
from g20_collision_stages import ROOT, SEED, SIDES, upstream, write_json

VOLUME_EPS_MM3 = 1e-5
RANDOM_POSES = 96


def source_solid(cad):
    solid, repairs = recover(cad)
    parts = solid.decompose()
    positive = union([part for part in parts if part.volume() > 0])
    void_meshes = [triangles(part) for part in parts if part.volume() < 0]
    if void_meshes:
        positive -= union([native(m.vertices, m.faces[:, ::-1]) for m in void_meshes])
    return positive, repairs


def shape_solid(record):
    if record['type'] == 'sphere':
        return mf.Manifold.sphere(record['radius_m'], 64).translate(record['center_m'])
    if record["type"] == "capsule":
        from g20_collision_p1b import capsule_mesh
        mesh = capsule_mesh(record)
        return native(mesh.vertices, mesh.faces)
    return native(record['vertices'], record['faces'])


def poses(joints, root_link):
    active = [j for j in joints if j.find('mimic') is None]
    parents = {j.find('child').get('link'): j.find('parent').get('link') for j in joints}
    bounds = np.array([[float(j.find('limit').get(key)) for key in ('lower', 'upper')] for j in active])
    names = [j.get('name') for j in active]
    levels = [np.zeros(len(active)), bounds.mean(axis=1), bounds[:, 0], bounds[:, 1]]
    for index in range(len(active)):
        for end in range(2):
            q = np.zeros(len(active))
            q[index] = bounds[index, end]
            levels.append(q)
    rolls = [i for i, name in enumerate(names) if name.endswith('_mcp_roll')]
    for pair in combinations(rolls, 2):
        for endpoints in product(range(2), repeat=2):
            q = np.zeros(len(active))
            for index, end in zip(pair, endpoints):
                q[index] = bounds[index, end]
            levels.append(q)
    levels.extend(bounds[:, 0] + LatinHypercube(len(active), seed=SEED).random(RANDOM_POSES) *
                  (bounds[:, 1]-bounds[:, 0]))
    axis = {j.get('name'): np.fromstring(j.find('axis').get('xyz'), sep=' ') for j in joints}
    anchor = {j.get('name'): origin(j.find('origin')) for j in joints}
    limits = {j.get('name'): tuple(float(j.find('limit').get(x)) for x in ('lower', 'upper')) for j in joints}
    for values in dict.fromkeys(map(tuple, levels)):
        q = dict(zip(names, values))
        result = {root_link: np.eye(4)}
        for joint in joints:
            name = joint.get('name')
            mimic = joint.find('mimic')
            if mimic is not None:
                q[name] = q[mimic.get('joint')] * float(mimic.get('multiplier')) + float(mimic.get('offset'))
            lo, hi = limits[name]
            if not lo <= q[name] <= hi:
                raise ValueError(f'{name}={q[name]} outside authored limits')
            rot = np.eye(4)
            rot[:3, :3] = Rotation.from_rotvec(axis[name]*q[name]).as_matrix()
            child = joint.find('child').get('link')
            result[child] = result[parents[child]] @ anchor[name] @ rot
        yield q, result


def box(solid):
    low, high = np.asarray(solid.bounding_box()).reshape(2, 3)
    return np.array(list(product(*zip(low, high))))


def overlap(a, b):
    solid_a, box_a = a
    solid_b, box_b = b
    if np.any(box_a.max(axis=0) <= box_b.min(axis=0)) or np.any(box_b.max(axis=0) <= box_a.min(axis=0)):
        return 0.
    common = solid_a ^ solid_b
    if common.status() != mf.Error.NoError:
        raise ValueError(f'Boolean intersection failed: {common.status()}')
    value = common.volume()*1e9
    return value if value > VOLUME_EPS_MM3 else 0.


def sweep(store, side):
    sys.path.insert(0, str(ROOT/'src'))
    from dexstation.model.hand_collision import read_hand_collision
    data = {}
    urdf = store / f's0/{side}/kinematics.urdf'
    root = ET.parse(urdf).getroot()
    raw = {link.get('name'): source_solid(source_mesh(urdf, link)) for link in root.findall('link')}
    data['cad'] = {name: rec[0] for name, rec in raw.items()}
    variants = sorted(p.stem.removeprefix(f'g20_{side}_candidate_')
                      for p in store.glob(f'g20_{side}_candidate_*.urdf'))
    for variant in variants:
        candidate = read_hand_collision(store / f'g20_{side}_candidate_{variant}.urdf')['links']
        data[variant] = {name: union([shape_solid(piece) for piece in record['pieces']])
                         for name, record in candidate.items()}
    bounds = {label: {link: box(solid) for link, solid in solids.items()} for label, solids in data.items()}
    joints = root.findall('joint')
    adjacency = {frozenset((j.find('parent').get('link'), j.find('child').get('link'))) for j in joints}
    pairs = [(a, b) for a, b in combinations(sorted(raw), 2) if frozenset((a, b)) not in adjacency]
    positions, observations = [], []
    for pose_id, (joint_angles, transforms) in enumerate(poses(joints, 'hand_base_link')):
        positions.append(joint_angles)
        world = {}
        for label, solids in data.items():
            world[label] = {}
            for link, solid in solids.items():
                t = transforms[link][:3]
                aabb = bounds[label][link] @ t[:, :3].T + t[:, 3]
                world[label][link] = solid.transform(t), aabb
        for a, b in pairs:
            v = {label: overlap(records[a], records[b]) for label, records in world.items()}
            if any(v.values()):
                observations.append({'links': [a, b], 'pose': pose_id, 'intersection_mm3': v,
                                     'pipeline_only': [k for k in variants if v[k] and not v['cad']]})
        if (pose_id + 1) % 16 == 0:
            print(side, 'completed poses', pose_id + 1, flush=True)
    return {'poses_rad': positions, 'nonadjacent_pairs': pairs, 'observations': observations,
            'cad_surface_repairs': {link: rec[1] for link, rec in raw.items() if rec[1]}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('store', type=Path)
    parser.add_argument('report', type=Path)
    args = parser.parse_args()
    write_json(args.report, {
        'stages': {stage: upstream(args.store, stage) for stage in ('s0','c1','c2','urdf')},
        'comparison': 'sampled, no policy change; source triangles welded and repaired for solid Boolean',
        'sample_seed': SEED, 'latin_hypercube_poses_per_side': RANDOM_POSES,
        'extrema': 'neutral, all lower, all upper, midpoint, single actuator extremes and pairwise roll extrema',
        'sphere_boolean_circular_segments': 64, 'capsule_tessellation': [64,64], 'intersection_resolution_mm3': VOLUME_EPS_MM3,
        'sides': {side: sweep(args.store, side) for side in SIDES}})


if __name__ == '__main__':
    main()
