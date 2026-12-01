"""Test the P2 palm change against the frozen contact-only C1 reference."""

import argparse
from importlib.metadata import version
import os
from pathlib import Path
import sys


def run(store, output, *, preregistration=None, pieces_directory=None, preprocessing_rule=None):
    from g20_collision_convex import store_obj
    from g20_collision_geometry import cook_candidates
    from g20_collision_p1b import decompose_palm_contact, load_link, measured, pad_records
    from g20_collision_stages import BUDGET_MM, read_json, sha256, upstream, write_json

    if version('xbox-gamepad-physics') != '0.5.1':
        raise ValueError('P2 requires xbox-gamepad-physics 0.5.1')
    resources = Path(os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'])
    if not resources.is_dir() or os.access(resources, os.W_OK):
        raise ValueError('P2 requires the read-only 0.5.1 resource store')

    frozen = read_json(store / 'task/p1b-plan.json')
    bounds = frozen['palm_contact_bounds_m']
    plan = dict(frozen, palm_contact_merge=False)
    trial = None
    if preprocessing_rule is not None:
        if output.exists() or pieces_directory is None or preregistration is not None:
            raise ValueError('The preprocessing gate requires unused paths and the original threshold')
        plan.update(preprocessing_rule=preprocessing_rule, palm_contact_threshold_divisor=1.0)
    if preregistration is not None:
        if output.exists() or pieces_directory is None:
            raise ValueError('The preregistered run needs unused output and piece paths')
        trial = read_json(preregistration)
        plan['palm_contact_threshold_divisor'] = trial['threshold_divisor']
    if pieces_directory is not None:
        pieces_directory.mkdir()
    side, link = 'right', 'hand_base_link'
    cad, c1 = load_link(store, side, link)
    patches, _ = pad_records(c1, [], bounds)
    _, patch, inherited, solid = patches['palm_contact']
    pieces, recipe = decompose_palm_contact(solid, plan)
    raw = [(None, mesh, {'type': 'convex'}) for mesh in pieces]
    cooked, cooker = cook_candidates({'palm': raw}, Path(sys.executable))
    new = measured([mesh for _, mesh, _ in cooked['palm']], cad, c1, patch,
                   inherited, BUDGET_MM['palm'])
    geometry = []
    if pieces_directory is not None:
        for index, (_, mesh, _) in enumerate(cooked['palm']):
            path = pieces_directory / f'{index:03d}.obj'
            store_obj(path, mesh, cooker['units_per_metre'])
            geometry.append({'name': path.name, 'sha256': sha256(path),
                             'mesh_scale': 1 / cooker['units_per_metre']})
    old = read_json(store / 'c2/links.json')[side][link]['b_contact']['pad_regions']['palm_contact']
    result = {
        'python': sys.executable,
        'resources': str(resources),
        'tool_versions': {key: version(key) for key in
                          ('sapien','xbox-gamepad-physics','coacd','manifold3d','numpy','trimesh','scipy','rtree')},
        'upstream': {stage: upstream(store, stage) for stage in ('s0','task','c1','c2')},
        'trial': None if trial is None else {'record': trial, 'sha256': sha256(preregistration)},
        'palm_contact_threshold_divisor': plan.get('palm_contact_threshold_divisor', 1.0),
        'preprocessing_rule': plan.get('preprocessing_rule'),
        'cooked_geometry': geometry,
        'scoped_palm_contact': {
            'left': {'status': 'no palm contact region in the frozen v1b contact map'},
            'right': {'bounds_m': bounds, 'link': link, 'reference_budget_mm': BUDGET_MM['palm'],
                      'baseline_v1b_merge_enabled': old, 'p2_merge_disabled': new,
                      'coacd_parameters': recipe, 'native_cooker': cooker},
        },
    }
    write_json(output, result)
    print('P2 palm maximum (mm)', new['c1']['outward_max_mm'], flush=True)
    return 0 if new['c1']['outward_max_within_budget'] else 3


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('store', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--preregistration', type=Path)
    parser.add_argument('--pieces-directory', type=Path)
    parser.add_argument('--preprocessing-rule', choices=('off', 'quarter_budget'))
    args = parser.parse_args()
    os.environ.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
    os.sched_setaffinity(0, {min(os.sched_getaffinity(0))})
    sys.exit(run(args.store, args.output, preregistration=args.preregistration,
                 pieces_directory=args.pieces_directory, preprocessing_rule=args.preprocessing_rule))
