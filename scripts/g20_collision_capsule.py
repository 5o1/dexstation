"""Fit the distal-axis capsule and certify its C1 envelope before assembly."""

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree
import trimesh

from g20_collision_geometry import sample
from g20_collision_meshbase import native, triangles
from g20_collision_metrics import residual
from g20_collision_surface import (GEOMETRY_SAMPLES, QUERY_UNITS_PER_METRE,
                                   distance_summary, nearest, on_real_patch,
                                   patch_window, query_mesh, signed_c1_distance)

FIT_NODES = 65
CERTIFY_NODES = 257
CLEARANCE_MM = 0.002


def segment_distance(points, center_xy, z0, z1):
    axis = np.column_stack((np.repeat([center_xy], len(points), axis=0),
                            np.clip(points[:, 2], z0, z1)))
    delta = points - axis
    return np.linalg.norm(delta, axis=1), axis


def nonpad_query(solid, region):
    exterior = solid - patch_window(region)
    mesh = exterior.to_mesh()
    source = solid.to_mesh().run_original_id
    real = np.repeat(np.isin(mesh.run_original_id, source), np.diff(mesh.run_index) // 3)
    away = triangles(exterior).submesh([np.flatnonzero(real)], append=True)
    return query_mesh(away)


def fit_capsule(cad, c1, cap, inherited, region, budget_mm):
    """A certificate bounds the entire swept sphere from centreline samples."""
    solid = native(c1.vertices, c1.faces)
    c1_query = query_mesh(c1)
    nonpad = nonpad_query(solid, region)
    patch = cap.submesh([np.flatnonzero(inherited)], append=True)
    reference = sample(patch, GEOMETRY_SAMPLES)
    points_mm = reference * 1000
    lo, hi = c1.bounds * 1000

    def margins(x, nodes):
        cx, cy, z0, z1, radius = x
        array = np.linspace([cx, cy, z0], [cx, cy, z1], nodes) / 1000
        _, d, _ = nearest(c1_query, array)
        signed, disagreements = signed_c1_distance(c1, array, d, solid=solid)
        clearance = -1000 * signed
        _, away, _ = nearest(nonpad, array)
        away *= 1000
        # A wholly inscribed ball is valid. If it crosses C1, its depth is
        # bounded by radius - clearance and every non-pad face remains
        # farther than budget_mm from the ball. Each distance bound is
        # 1-Lipschitz along the centreline.
        allowed = np.maximum(clearance, np.minimum(clearance + budget_mm, away - budget_mm))
        half_step = abs(z1 - z0) / (2 * (nodes - 1))
        return np.array([clearance.min() - half_step - CLEARANCE_MM,
                         allowed.min() - half_step - CLEARANCE_MM - radius,
                         z1 - z0 - 0.001]), disagreements

    def score(x):
        radii, _ = segment_distance(points_mm, x[:2], x[2], x[3])
        residuals = radii - x[4]
        return float(np.mean(residuals * residuals))

    zmid = float(np.median(points_mm[:, 2]))
    section = c1_query.section(plane_origin=[0, 0, zmid * QUERY_UNITS_PER_METRE / 1000],
                               plane_normal=[0, 0, 1])
    if section is None:
        return {'qualified': False, 'status': 'no C1 cross-section at the pad median'}
    xy = section.bounds[:, :2].mean(axis=0) * 1000 / QUERY_UNITS_PER_METRE
    z0 = float(np.quantile(points_mm[:, 2], 0.25))
    z1 = zmid
    radius_bound = min((hi - lo)[:2]) / 2 + budget_mm
    x = np.array([*xy, z0, z1, 0.])
    radius, _ = segment_distance(points_mm, xy, z0, z1)
    start, _ = margins(x, FIT_NODES)
    x[4] = np.clip(min(float(radius.mean()), start[1]), 0.001, radius_bound)
    bounds = [*zip(lo[:2], hi[:2]), (lo[2], hi[2]), (lo[2], hi[2]), (0.001, radius_bound)]
    fit = minimize(score, x, bounds=bounds, method='SLSQP',
                   constraints=[{'type': 'ineq', 'fun': lambda p: margins(p, FIT_NODES)[0]}],
                   options={'maxiter': 120, 'ftol': 1e-8, 'eps': 1e-4})
    cx, cy, z0, z1, r = fit.x
    proof, ambiguous = margins(fit.x, CERTIFY_NODES)
    result = {'solver_success': bool(fit.success), 'solver_status': str(fit.message),
              'fit_rmse_mm': float(np.sqrt(fit.fun)), 'certificate_margins_mm': proof.tolist(),
              'centreline_ray_disagreements': ambiguous, 'qualified': False}
    if z1 <= z0 or r <= 0:
        return result
    center_xy = np.array([cx, cy]) / 1000
    z0, z1, r = z0 / 1000, z1 / 1000, r / 1000
    mesh = trimesh.creation.capsule(height=(z1-z0)/r, radius=1., count=(64, 64)).apply_scale(r)
    mesh.apply_translation([*center_xy, z0])
    points = sample(mesh, GEOMETRY_SAMPLES)
    radii, axis = segment_distance(points, center_xy, z0, z1)
    points = axis + (points-axis) * (r/radii)[:, None]
    eligible_mask = np.zeros(len(points), dtype=bool)
    eligible_mask[on_real_patch(c1_query, query_mesh(cap), inherited, points)] = True
    _, magnitudes, _ = nearest(c1_query, points)
    signed, disagreements = signed_c1_distance(c1, points, magnitudes, solid=solid)
    nonpad_outside = signed[~eligible_mask]
    eligible = points[eligible_mask]
    result['parameters'] = {'type': 'capsule', 'center_m': [*center_xy, (z0+z1)/2],
                            'radius_m': r, 'length_m': z1-z0, 'axis': [0,0,1]}
    result['outside_nonpad_samples'] = int((nonpad_outside > 0).sum())
    result['outside_nonpad_max_mm'] = float(nonpad_outside.max(initial=0) * 1000)
    result['surface_ray_disagreements'] = disagreements
    if len(eligible):
        inward, _ = segment_distance(reference, center_xy, z0, z1)
        covered = inward <= r
        inward = cKDTree(eligible).query(reference)[0]
        inward[covered] = 0
        result['c1'] = residual(signed[eligible_mask], inward)
        result['cad_unsigned'] = distance_summary(nearest(query_mesh(cad), eligible)[1])
        result['qualified'] = bool(fit.success and np.all(proof >= 0) and
                                   not ambiguous and not disagreements and
                                   result['outside_nonpad_samples'] == 0 and
                                   result['c1']['outward_max_mm'] <= budget_mm)
    return result


def fit_store(store, output, selected_side=None):
    """Measure candidate C on the distal regions from an existing collision store."""
    from g20_collision_geometry import source_links, source_mesh
    from g20_collision_metrics import clean_cad
    from g20_collision_stages import BUDGET_MM, SIDES, read_json, upstream, write_json
    from g20_collision_surface import pad_cap

    task = read_json(store / 'task/pads.json')['pads']
    fits = {}
    for side in (selected_side,) if selected_side else SIDES:
        urdf, root = source_links(store, side)
        fits[side] = {}
        for link, regions in sorted(task[side].items()):
            fits[side][link] = {}
            for region in regions:
                name = region['region']
                if not link.endswith('_distal'):
                    result = {'qualified': False, 'status': 'region is on the proximal phalanx'}
                else:
                    cad = clean_cad(source_mesh(urdf, root.find(f"./link[@name='{link}']")))
                    c1 = trimesh.load_mesh(store / f'c1/{side}/{link}.ply', process=False)
                    cap, real = pad_cap(native(c1.vertices, c1.faces), region)
                    result = fit_capsule(cad, c1, cap, real, region, BUDGET_MM['pad'])
                fits[side][link][name] = result
                print(side, link, name, result.get('qualified'), result.get('solver_status', result.get('status')),
                      result.get('c1'), flush=True)
    write_json(output, {'stages': {stage: upstream(store, stage) for stage in ('s0','task','c1')},
                        'fits': fits, 'axis': 'distal-link positive Z',
                        'fit_nodes': FIT_NODES, 'certificate_nodes': CERTIFY_NODES,
                        'certificate_clearance_mm': CLEARANCE_MM})


if __name__ == '__main__':
    import argparse
    from pathlib import Path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('store', type=Path)
    parser.add_argument('report', type=Path)
    parser.add_argument("--side", choices=("left", "right"))
    args = parser.parse_args()
    fit_store(args.store, args.report, args.side)
