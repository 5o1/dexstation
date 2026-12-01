"""Seeded C1/C2 geometry measurements on the station."""

import xml.etree.ElementTree as ET

import numpy as np
import trimesh

from g20_collision_stages import SEED
from g20_collision_geometry import (PAD_RADIUS, PAD_BACK_DEPTH, cook_candidates, mask_patch, pad_pieces, sample,
                                    source_mesh)

PIECE_SAMPLES = 192
REFERENCE_SAMPLES = 1024
SURFACE_EPS_M = 2e-6


def seed_ray_retries():
    # Trimesh uses a separate shared generator for ambiguous containment rays.
    generator = trimesh.util.random_generator()
    generator.bit_generator.state = np.random.default_rng(SEED).bit_generator.state


def batches(points, size=192):
    for i in range(0, len(points), size):
        yield points[i:i+size]


def sdf(mesh, points, closed=True):
    # Positive outside. CAD is an authored triangle soup with overlapping
    # subassemblies, so its sign uses the nearest oriented CAD triangle.
    if not len(points):
        return np.empty(0)
    parts = []
    for batch in batches(points):
        if closed:
            parts.append(-mesh.nearest.signed_distance(batch))
        else:
            closest, distance, faces = mesh.nearest.on_surface(batch)
            normal = mesh.face_normals[faces]
            sign = np.where(np.einsum('ij,ij->i', batch-closest, normal) < 0, -1, 1)
            parts.append(distance * sign)
    return np.concatenate(parts)


def shape_sdf(mesh, params, points):
    if params['type'] == 'sphere':
        return np.linalg.norm(points-params['center_m'], axis=1) - params['radius_m']
    return sdf(mesh, points)


def surface_samples(mesh, params, count):
    points = sample(mesh, count)
    if params['type'] == 'sphere':
        centre = np.asarray(params['center_m'])
        direction = points - centre
        points = centre + direction / np.linalg.norm(direction, axis=1)[:, None] * params['radius_m']
    return points


def residual(outward, inward):
    pos = np.maximum(outward, 0) * 1000
    return {'outward_max_mm': float(pos.max()) if len(pos) else None,
            'outward_p95_mm': float(np.percentile(pos, 95)) if len(pos) else None,
            'inward_max_mm': float(np.maximum(inward, 0).max(initial=0)*1000),
            'outward_samples': len(outward), 'inward_samples': len(inward)}


def budget_residual(values, budget):
    return {**values, 'budget_mm': budget,
            'outward_max_within_budget': (values['outward_max_mm'] <= budget
                                           if values['outward_max_mm'] is not None else None)}


def clean_cad(mesh):
    return mesh.submesh([np.flatnonzero(mesh.nondegenerate_faces())], append=True)


def region_mask(points, region):
    anchor = np.asarray(region['point_m'])
    normal = np.asarray(region['normal'])
    offsets = points-anchor
    return (np.linalg.norm(offsets, axis=1) <= PAD_RADIUS) & (offsets @ normal >= -PAD_BACK_DEPTH)


def distances(pieces, points):
    return np.column_stack([shape_sdf(mesh, params, points) for _, mesh, params in pieces])


def compare(cad, base, pieces, declarations, regions, budget_class, budgets):
    seed_ray_retries()
    cad = clean_cad(cad)
    surface_points = [surface_samples(mesh, params, PIECE_SAMPLES) for _, mesh, params in pieces]
    all_points = np.vstack(surface_points)
    owners = np.repeat(np.arange(len(pieces)), [len(a) for a in surface_points])
    inside = distances(pieces, all_points) < -SURFACE_EPS_M
    inside[np.arange(len(all_points)), owners] = False
    exposed = ~inside.any(axis=1)

    by_reference = {}
    pad_results = {r['region']: {} for r in regions}
    for label, reference in [('cad', cad), ('c1', base)]:
        points = sample(reference, REFERENCE_SAMPLES)
        forward = sdf(reference, all_points, closed=label == 'c1')
        reverse = distances(pieces, points)
        assignment = np.abs(reverse).argmin(axis=1)
        reference_outside = reverse.min(axis=1)
        body_mask = np.ones(len(all_points), dtype=bool)
        reference_body_mask = np.ones(len(points), dtype=bool)
        for region in regions:
            rid = region['region']
            patch_faces = mask_patch(reference, region['point_m'], region['normal'])
            if not len(patch_faces):
                raise ValueError(f'No {label} samples for pad {rid}')
            local_reference = reference.submesh([patch_faces], append=True)
            reference_patch = sample(local_reference, REFERENCE_SAMPLES)
            ref_reverse = distances(pieces, reference_patch).min(axis=1)
            in_region = region_mask(all_points, region)
            pad_of = np.isin(owners, [i for i, p in enumerate(pieces) if p[0] == rid])
            pad_forward = sdf(reference, all_points[in_region & pad_of], closed=label == 'c1')
            union_forward = forward[in_region & exposed]
            pad_results[rid][label] = {
                'pad_pieces': budget_residual(residual(pad_forward, ref_reverse), budgets['pad']),
                'exposed_link_surface': budget_residual(residual(union_forward, ref_reverse), budgets['pad']),
            }
            body_mask &= ~in_region
            reference_body_mask &= ~region_mask(points, region)
        by_reference[label] = {
            'whole_link': residual(forward[exposed], reference_outside),
            'other_surfaces': budget_residual(residual(forward[exposed & body_mask],
                                                       reference_outside[reference_body_mask]), budgets[budget_class]),
        }
        for i, shape in enumerate(declarations):
            piece_error = residual(forward[owners == i], reference_outside[assignment == i])
            shape.setdefault('error', {})[label] = budget_residual(piece_error, budgets[shape['budget_class']])

    return {'pieces': declarations, 'piece_count': len(pieces), 'pad_regions': pad_results,
            'link_error': by_reference, 'budget_class': budget_class}


def mirror_report(output, name, right_cad, right_base, regions, budget, reports, sapien_python):
    reflection = np.array([1, -1, 1])
    reflected_regions = [{**region, 'point_m': region['point_m']*reflection,
                          'normal': region['normal']*reflection} for region in regions]
    reflected = right_cad.copy().apply_scale(reflection)
    raw = pad_pieces(reflected, right_base.mirror([0, 1, 0]), reflected_regions, budget)
    candidates, _ = cook_candidates(raw, sapien_python)
    seed_ray_retries()
    left_urdf = output / 's0/left/kinematics.urdf'
    left = clean_cad(source_mesh(left_urdf, ET.parse(left_urdf).find(f"./link[@name='{name}']")))
    base = trimesh.load_mesh(output / f'c1/left/{name}.ply', process=False)
    result = {}
    for variant, pieces in candidates.items():
        record = reports['left'][name][variant]
        points = np.vstack([surface_samples(m, p, PIECE_SAMPLES) for _, m, p in pieces])
        result[variant] = {'left_piece_count': record['piece_count'],
                           'mirrored_right_piece_count': len(pieces), 'left_error': record['link_error'],
                           'mirrored_right_vs_left_cad': residual(sdf(left, points, closed=False),
                                distances(pieces, sample(left, REFERENCE_SAMPLES)).min(axis=1)),
                           'mirrored_right_vs_left_c1': residual(sdf(base, points),
                                distances(pieces, sample(base, REFERENCE_SAMPLES)).min(axis=1))}
    return result
