"""Compare CoACD's merge modes on the corrected C1 pad surface."""

import argparse
from importlib.metadata import version
import json
import os
from pathlib import Path
import subprocess
import sys

LEGACY_HULL = """
import json, sys
import sapien
scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
loader = scene.create_urdf_loader()
loader.load_multiple_collisions_from_file = False
link = next(link for link in loader.load(sys.argv[1]).get_links() if link.name == sys.argv[2])
[shape] = link.get_collision_shapes()
pose = shape.local_pose.to_transformation_matrix()
vertices = (shape.get_vertices() * shape.scale) @ pose[:3,:3].T + pose[:3,3]
print(json.dumps(vertices.tolist()))
"""


def run(args):
    import coacd
    import numpy as np
    import trimesh

    from g20_collision_budget import coacd_parameters
    from g20_collision_convex import canonical_hull
    from g20_collision_geometry import source_links, source_mesh
    from g20_collision_meshbase import native
    from g20_collision_metrics import clean_cad
    from g20_collision_stages import BUDGET_MM, read_json, upstream, write_json
    from g20_collision_surface import pad_cap, pad_residual

    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
    from dexstation.model.fixture_collision import convex_objects

    urdf, root = source_links(args.store, args.side)
    cad = clean_cad(source_mesh(urdf, root.find(f"./link[@name='{args.link}']")))
    c1 = trimesh.load_mesh(args.store / f'c1/{args.side}/{args.link}.ply', process=False)
    regions = read_json(args.store / 'task/pads.json')['pads'][args.side][args.link]
    [region] = [r for r in regions if r['region'] == args.region]
    cap, inherited = pad_cap(native(c1.vertices, c1.faces), region)
    budget_m = BUDGET_MM['pad'] / 1000
    settings = coacd_parameters(cap, budget_m)
    derived_threshold = settings['threshold']
    settings['threshold'] /= args.divisor
    if not 0.01 <= settings['threshold'] <= 1:
        raise ValueError('Prescribed threshold is outside the CoACD 1.0.7 interval')
    if args.divisor != 1 and args.modes != ['pre-merge']:
        raise ValueError('The divided-threshold prediction uses pre-merge only')

    data = {'side': args.side, 'link': args.link, 'region': args.region,
            'coacd': version('coacd'), 'derived_threshold': derived_threshold,
            'divisor': args.divisor, 'longest_side_mm': float(max(cap.extents) * 1000),
            'budget_mm': budget_m * 1000, 'records': {},
            'upstream': {s: upstream(args.store, s) for s in ('s0','task','c1','c2')}}
    if args.divisor == 1:
        legacy = subprocess.run([str(args.sapien_python), '-B', '-c', LEGACY_HULL, str(urdf), args.link],
                                text=True, stdout=subprocess.PIPE, check=True)
        data['records']['current_hull'] = pad_residual([canonical_hull(json.loads(legacy.stdout))],
                                                       cad, c1, cap, inherited, budget_m)
        p1_pieces = read_json(args.store / 'c2/links.json')[args.side][args.link]['b']['pieces']
        baseline = []
        for piece in p1_pieces:
            if piece['region'] == args.region:
                [(vertices, faces)] = convex_objects(args.store / piece['file'])
                vertices = vertices.astype(np.float32) * piece['mesh_scale']
                baseline.append(trimesh.Trimesh(vertices, faces, process=False))
        data['records']['p1_b'] = pad_residual(baseline, cad, c1, cap, inherited, budget_m)

    coacd.set_log_level('info')
    for mode in args.modes:
        options = dict(settings, merge=mode == 'post-merge')
        print(mode, json.dumps(options), flush=True)
        outputs = coacd.run_coacd(coacd.Mesh(cap.vertices, cap.faces), **options)
        meshes = [canonical_hull(vertices) for vertices, _ in outputs]
        result = subprocess.run(
            [str(args.sapien_python), '-B', str(Path(__file__).with_name('g20_collision_cook.py'))],
            input=json.dumps([mesh.vertices.tolist() for mesh in meshes]), text=True,
            stdout=subprocess.PIPE, check=True)
        cooking = json.loads(result.stdout)
        cooked = [canonical_hull(v) for v in cooking.pop('pieces')]
        data['records'][mode] = {'settings': options, 'native_cooker': cooking,
                                 **pad_residual(cooked, cad, c1, cap, inherited, budget_m)}
        print(mode, json.dumps(data['records'][mode]), flush=True)
    write_json(args.report, data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('store', type=Path)
    parser.add_argument('report', type=Path)
    parser.add_argument('--sapien-python', type=Path, required=True)
    parser.add_argument('--side', choices=('left','right'), required=True)
    parser.add_argument('--link', required=True)
    parser.add_argument('--region', default='distal')
    parser.add_argument('--modes', nargs='+', choices=('pre-merge','post-merge'),
                        default=['pre-merge','post-merge'])
    parser.add_argument('--divisor', type=float, default=1)
    args = parser.parse_args()
    os.environ.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
    os.sched_setaffinity(0, {min(os.sched_getaffinity(0))})
    run(args)


if __name__ == '__main__':
    main()
