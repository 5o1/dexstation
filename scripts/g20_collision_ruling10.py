"""Run the single preregistered right thumb metacarpal fallback trial."""

import argparse
from importlib.metadata import version
import os
from pathlib import Path
import sys

import coacd
import numpy as np

from g20_collision_convex import store_obj
from g20_collision_geometry import cook_candidates
from g20_collision_meshbase import native, triangles
from g20_collision_p1b import decompose, inherited_surface, load_link, measured
from g20_collision_stages import P2_VERSION, TOOLS, read_json, record, sha256, upstream, write_json


def run(c1_store, output):
    prereg_path = Path(__file__).with_suffix('.json')
    trial = read_json(prereg_path)
    side, link = trial['hand'], trial['link']
    reference = c1_store / 'c1' / side / f'{link}.ply'
    if sha256(reference) != trial['c1_mesh_sha256']:
        raise ValueError('The preregistration requires the recorded C1 mesh')
    resources = Path(os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'])
    if version('xbox-gamepad-physics') != '0.5.1' or not resources.is_dir() or os.access(resources, os.W_OK):
        raise ValueError('The fallback requires a5-xgp0.5.1 with read-only v0.5.1 resources')
    cad, c1 = load_link(c1_store, side, link)
    solid = native(c1.vertices, c1.faces)
    [component] = [part for part in solid.decompose()
                   if part.volume() > 1e-15 and np.allclose(
                       triangles(part).extents * 1000, trial['component_aabb_mm'], rtol=0, atol=1e-10)]
    surface, real = inherited_surface(component, solid)
    if not real.all():
        raise ValueError('Expected the C1 component to contain only inherited faces')
    output.mkdir(exist_ok=False)
    write_json(output / 'preregistration.json', trial)
    coacd.set_log_level('info')
    budget = trial['budget_mm']
    pieces, recipe = decompose(triangles(component), budget, is_pad=False,
                               plan={'preprocessing_rule': 'quarter_budget'}, merge=trial['merge'])
    for key in ('threshold', 'preprocess_mode', 'preprocess_resolution', 'merge'):
        if recipe['parameters'][key] != trial[key]:
            raise ValueError(f'Unexpected preregistered parameter {key}')
    write_json(output / 'raw.json', [mesh.vertices.tolist() for mesh in pieces])
    raw = [(None, mesh, {'type': 'convex'}) for mesh in pieces]
    cooked, cooker = cook_candidates({'body': raw}, Path(sys.executable))
    meshes = [mesh for _, mesh, _ in cooked['body']]
    directory = output / 'pieces'
    directory.mkdir()
    for index, mesh in enumerate(meshes):
        store_obj(directory / f'{index:03d}.obj', mesh, cooker['units_per_metre'])
    metric = measured(meshes, cad, c1, surface, real, budget)
    write_json(output / 'result.json', {
        'measurement': metric, 'coacd_parameters': recipe, 'native_cooker': cooker,
        'python': sys.executable, 'resources': str(resources),
    })
    record(output, 'ruling10_component_trial', [upstream(c1_store, 'c1')],
           parameters={'preregistration_sha256': sha256(prereg_path), 'coacd_parameters': recipe,
                       'native_cooker': cooker}, tools=TOOLS, version_id=P2_VERSION)
    print('Ruling 10 right thumb metacarpal', metric['pieces'],
          'pieces; C1 outward max (mm)', metric['c1']['outward_max_mm'], flush=True)
    return 0 if metric['c1']['outward_max_within_budget'] else 3


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('c1_store', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    sys.exit(run(args.c1_store, args.output))
