"""P1b check of the budget-derived CoACD setting on an existing P1 pad region."""

import argparse
from importlib.metadata import version
import json
import math
import os
from pathlib import Path
import subprocess
import sys

COACD_COMMIT = '6700816'
GEOMETRY_SAMPLES = 4096


def coacd_parameters(mesh, budget_m):
    """Derive the threshold and numerical sampling scales in CoACD 1.0.7."""
    extent = float(max(mesh.extents))
    # Model::Normalize, src/model_obj.cpp:617-642, maps the longest side to two.
    threshold = 2 * budget_m / extent
    if not 0.01 <= threshold <= 1:
        raise ValueError(f'CoACD 1.0.7 does not accept the derived threshold {threshold}')
    return {
        'threshold': threshold,
        'max_convex_hull': -1,
        'preprocess_mode': 'auto',
        # If preprocessing is needed, use a voxel no wider than half the budget.
        'preprocess_resolution': max(5, math.ceil(extent / budget_m)),
        'resolution': max(400, math.ceil(float(mesh.area) / budget_m**2)),
        'mcts_nodes': 4,
        'mcts_iterations': 12,
        'mcts_max_depth': 2,
        'merge': True,
        'decimate': True,
        'max_ch_vertex': 255,
        'seed': 347,
    }


def measure(pieces, cad, c1, region, reference_patch):
    import numpy as np
    from g20_collision_geometry import sample
    from g20_collision_metrics import distances, region_mask, residual, sdf, seed_ray_retries

    seed_ray_retries()
    mesh_samples = np.vstack([sample(mesh, GEOMETRY_SAMPLES) for _, mesh, _ in pieces])
    owners = np.repeat(np.arange(len(pieces)), GEOMETRY_SAMPLES)
    inner = distances(pieces, mesh_samples) < -2e-6
    inner[np.arange(len(mesh_samples)), owners] = False
    exposed = mesh_samples[~inner.any(axis=1) & region_mask(mesh_samples, region)]
    return {
        'piece_count': len(pieces),
        'cad': residual(sdf(cad, exposed, closed=False),
                        distances(pieces, reference_patch[0]).min(axis=1)),
        'c1': residual(sdf(c1, exposed),
                       distances(pieces, reference_patch[1]).min(axis=1)),
    }


def run(args):
    import coacd
    import manifold3d
    import numpy as np
    import trimesh

    from g20_collision_convex import canonical_hull
    from g20_collision_geometry import (PAD_BACK_DEPTH, PAD_RADIUS, mask_patch, sample,
                                        source_links, source_mesh)
    from g20_collision_meshbase import native, triangles
    from g20_collision_metrics import clean_cad
    from g20_collision_stages import BUDGET_MM, read_json, upstream, write_json

    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
    from dexstation.model.fixture_collision import convex_objects

    urdf, root = source_links(args.store, args.side)
    cad = clean_cad(source_mesh(urdf, root.find(f"./link[@name='{args.link}']")))
    c1 = trimesh.load_mesh(args.store / f'c1/{args.side}/{args.link}.ply', process=False)
    task = read_json(args.store / 'task/pads.json')
    [region] = [r for r in task['pads'][args.side][args.link] if r['region'] == args.region]
    point, normal = np.asarray(region['point_m']), np.asarray(region['normal'])
    window = manifold3d.Manifold.sphere(PAD_RADIUS, 32).translate(point)
    window = window.trim_by_plane(normal, float(normal @ point) - PAD_BACK_DEPTH)
    cap = native(c1.vertices, c1.faces) ^ window
    source = triangles(cap)
    if not source.is_volume:
        raise ValueError('The P1 pad window did not produce a closed outward C1 part')
    budget = BUDGET_MM['pad'] / 1000
    patches = [sample(mesh.submesh([mask_patch(mesh, point, normal)], append=True),
                      GEOMETRY_SAMPLES) for mesh in (cad, c1)]

    settings = coacd_parameters(source, budget)
    coacd.set_log_level('info')
    print(json.dumps(settings), flush=True)
    parts = coacd.run_coacd(coacd.Mesh(source.vertices, source.faces), **settings)
    pre_cook = [(args.region, canonical_hull(vertices), {'type': 'convex'}) for vertices, _ in parts]
    cooked = subprocess.run(
        [str(args.sapien_python), '-B', str(Path(__file__).with_name('g20_collision_cook.py'))],
        input=json.dumps([mesh.vertices.tolist() for _, mesh, _ in pre_cook]),
        text=True, stdout=subprocess.PIPE, check=True)
    native_record = json.loads(cooked.stdout)
    result = [(args.region, canonical_hull(v), {'type': 'convex'}) for v in native_record.pop('pieces')]

    p1_pieces = read_json(args.store / 'c2/links.json')[args.side][args.link]['b']['pieces']
    baseline = []
    for piece in p1_pieces:
        if piece['region'] == args.region:
            [(vertices, faces)] = convex_objects(args.store / piece['file'])
            vertices = vertices.astype(np.float32) * piece['mesh_scale']
            mesh = trimesh.Trimesh(vertices, faces, process=False)
            baseline.append((args.region, mesh, {'type': 'convex'}))

    data = {
        'region': region, 'side': args.side, 'link': args.link,
        'source_aabb_mm': (source.extents * 1000).tolist(),
        'source_diagonal_mm': float(np.linalg.norm(source.extents) * 1000),
        'budget_mm': budget * 1000,
        'rule': 'threshold = 2 * budget / longest C1 component bounding-box side',
        'coacd_version': version('coacd'), 'coacd_source': COACD_COMMIT,
        'settings': settings, 'native_cooker': native_record,
        'upstream': {stage: upstream(args.store, stage) for stage in ('s0', 'c1', 'c2', 'task')},
        'surface_samples_per_piece': GEOMETRY_SAMPLES,
        'reference_samples_per_patch': GEOMETRY_SAMPLES,
        'p1_b': measure(baseline, cad, c1, region, patches),
        'budget_derived_pre_cook': measure(pre_cook, cad, c1, region, patches),
        'budget_derived_cooked': measure(result, cad, c1, region, patches),
    }
    write_json(args.report, data)
    print(json.dumps(data['budget_derived_cooked']), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('store', type=Path)
    parser.add_argument('report', type=Path)
    parser.add_argument('--sapien-python', type=Path, required=True)
    parser.add_argument('--side', choices=('left', 'right'), required=True)
    parser.add_argument('--link', required=True)
    parser.add_argument('--region', required=True)
    args = parser.parse_args()
    os.environ.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
    os.sched_setaffinity(0, {min(os.sched_getaffinity(0))})
    run(args)


if __name__ == '__main__':
    main()
