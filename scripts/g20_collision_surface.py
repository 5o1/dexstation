"""C1 pad surface measurements and the unsigned CAD provenance audit."""

import csv
from pathlib import Path

import manifold3d as mf
import numpy as np
from scipy.spatial import cKDTree
import trimesh

from g20_collision_budget import GEOMETRY_SAMPLES
from g20_collision_geometry import PAD_BACK_DEPTH, PAD_RADIUS, sample, source_links, source_mesh
from g20_collision_meshbase import meshbase, native, triangles
from g20_collision_metrics import batches, clean_cad, residual
from g20_collision_stages import BUDGET_MM, SIDES, read_json, upstream, write_json

SURFACE_TOLERANCE_M = 2e-6
QUERY_UNITS_PER_METRE = 1_000_000


def patch_window(region):
    point = np.asarray(region['point_m'])
    normal = np.asarray(region['normal'])
    return mf.Manifold.sphere(PAD_RADIUS, 32).translate(point).trim_by_plane(
        normal, float(normal @ point) - PAD_BACK_DEPTH)


def pad_cap(solid, region):
    """Clip the P1 window while retaining a mask of its inherited C1 faces."""
    inherited_ids = solid.to_mesh().run_original_id
    cut = solid ^ patch_window(region)
    mesh = cut.to_mesh()
    lengths = np.diff(mesh.run_index) // 3
    inherited = np.repeat(np.isin(mesh.run_original_id, inherited_ids), lengths)
    result = triangles(cut)
    if not result.is_volume or len(inherited) != len(result.faces) or not inherited.any() or inherited.all():
        raise ValueError('Expected a closed cap with both real C1 faces and window-cut faces')
    c1_query, cap_query = query_mesh(triangles(solid)), query_mesh(result)
    centres = result.triangles_center
    selected, _ = real_patch_distances(c1_query, cap_query, inherited, centres)
    if not np.array_equal(selected, np.flatnonzero(inherited)):
        raise ValueError("C1 pad face controls failed at the configured query scale")
    return result, inherited


def query_mesh(mesh):
    # Trimesh applies absolute tolerances in its triangle projection and
    # closest-face tie logic. Micrometre coordinates keep those tolerances
    # below the small clipped triangles while preserving face indices.
    return trimesh.Trimesh(mesh.vertices * QUERY_UNITS_PER_METRE, mesh.faces, process=False)


def nearest(mesh, points):
    """Bound R-tree query working memory on the station."""
    if not len(points):
        return np.zeros((0, 3)), np.empty(0), np.empty(0, dtype=int)
    rows = list(zip(*(mesh.nearest.on_surface(batch * QUERY_UNITS_PER_METRE)
                      for batch in batches(points)), strict=True))
    return (np.vstack(rows[0]) / QUERY_UNITS_PER_METRE,
            np.concatenate(rows[1]) / QUERY_UNITS_PER_METRE, np.concatenate(rows[2]))


def distance_summary(values):
    return {'max_mm': float(values.max() * 1000) if len(values) else None,
            'p95_mm': float(np.percentile(values, 95) * 1000) if len(values) else None,
            'samples': len(values)}


def inside_convex(mesh, points, tolerance=0.):
    # For a convex polyhedron the minimum inward clearance is the minimum
    # distance to its supporting planes. AABB rejection avoids dense products.
    lower, upper = mesh.bounds
    draws = np.flatnonzero(np.all((points > lower + tolerance) & (points < upper - tolerance), axis=1))
    answer = np.zeros(len(points), dtype=bool)
    normals = mesh.face_normals
    offsets = np.einsum('ij,ij->i', normals, mesh.vertices[mesh.faces[:, 0]])
    for indices in batches(draws, size=512):
        answer[indices] = np.all(points[indices] @ normals.T - offsets < -tolerance, axis=1)
    return answer


def exposed_samples(meshes, samples_per_piece=GEOMETRY_SAMPLES, *, total_samples=None):
    counts = np.full(len(meshes), samples_per_piece, dtype=int)
    if total_samples is not None:
        budget = max(total_samples, len(meshes))
        areas = np.asarray([mesh.area for mesh in meshes])
        quota = (budget - len(meshes)) * areas / areas.sum()
        counts = np.floor(quota).astype(int) + 1
        remainder = budget - counts.sum()
        largest = np.argsort(-(quota - np.floor(quota)), kind='stable')[:remainder]
        counts[largest] += 1
    points = np.vstack([sample(mesh, int(count)) for mesh, count in zip(meshes, counts, strict=True)])
    owners = np.repeat(np.arange(len(meshes)), counts)
    keep = np.ones(len(points), dtype=bool)
    for index, mesh in enumerate(meshes):
        keep &= (owners == index) | ~inside_convex(mesh, points, SURFACE_TOLERANCE_M)
    return points[keep]


def real_patch_distances(c1, cap, inherited, points):
    """Require a global C1 nearest point represented by a non-cut cap face."""
    _, cap_distance, face = nearest(cap, points)
    eligible = np.flatnonzero(inherited[face])
    _, distance, _ = nearest(c1, points[eligible])
    keep = cap_distance[eligible] <= distance + SURFACE_TOLERANCE_M
    return eligible[keep], distance[keep]


def on_real_patch(c1, cap, inherited, points):
    return real_patch_distances(c1, cap, inherited, points)[0]


def signed_c1_distance(c1, points, magnitudes, *, solid=None):
    """Use the volume's ray parity for sign and the nearest surface for magnitude."""
    solid = native(c1.vertices, c1.faces) if solid is None else solid
    lo, hi = c1.bounds
    directions = np.array([[1, .41, .53], [-.29, 1, .17], [.37, .23, 1]])
    travel = 3 * np.linalg.norm(hi - lo)
    directions *= travel / np.linalg.norm(directions, axis=1)[:, None]
    near = magnitudes <= SURFACE_TOLERANCE_M
    inside_box = np.all((points >= lo) & (points <= hi), axis=1)
    signs = np.ones(len(points))
    signs[near] = 0
    disagreements = 0
    for index in np.flatnonzero(inside_box & ~near):
        origin = points[index]
        votes = sum(len(solid.ray_cast(origin, origin + direction)) % 2
                    for direction in directions)
        disagreements += votes in (1, 2)
        if votes >= 2:
            signs[index] = -1
    return signs * magnitudes, disagreements


def pad_residual(meshes, cad, c1, cap, inherited, budget_m, *,
                 samples_per_piece=GEOMETRY_SAMPLES, total_samples=None):
    points = exposed_samples(meshes, samples_per_piece, total_samples=total_samples)
    patch = cap.submesh([np.flatnonzero(inherited)], append=True)
    reference = sample(patch, GEOMETRY_SAMPLES)
    c1_query = query_mesh(c1)
    if cap is c1:
        eligible = points
        _, magnitudes, _ = nearest(c1_query, eligible)
    else:
        retained, magnitudes = real_patch_distances(c1_query, query_mesh(cap), inherited, points)
        eligible = points[retained]
    if not len(eligible):
        return {'pieces': len(meshes), 'c1': {
                    'outward_max_mm': None, 'outward_p95_mm': None, 'inward_max_mm': None,
                    'outward_samples': 0, 'inward_samples': 0, 'outward_max_within_budget': None},
                'cad_unsigned': distance_summary(np.empty(0)),
                'exposed_samples_before_patch_filter': len(points),
                'c1_real_patch_faces': int(inherited.sum()),
                'window_cut_faces': int((~inherited).sum()), 'c1_parity_disagreements': 0}
    forward, disagreements = signed_c1_distance(c1, eligible, magnitudes)
    # Reverse comparison uses only eligible exposed candidate samples.
    # Containment of a C1 sample is evaluated against the convex union.
    inward = cKDTree(eligible).query(reference)[0]
    covered = np.logical_or.reduce([inside_convex(mesh, reference) for mesh in meshes])
    inward[covered] = 0
    c1_result = residual(forward, inward)
    c1_result['outward_max_within_budget'] = c1_result['outward_max_mm'] <= budget_m * 1000
    if forward.max() > 0:
        c1_result['outward_max_witness_m'] = eligible[forward.argmax()].tolist()
    return {'pieces': len(meshes), 'c1': c1_result,
            'cad_unsigned': distance_summary(nearest(query_mesh(cad), eligible)[1]),
            'exposed_samples_before_patch_filter': len(points),
            'c1_real_patch_faces': int(inherited.sum()),
            'window_cut_faces': int((~inherited).sum()),
            'c1_parity_disagreements': disagreements}


def audit_c1(store, output, *, contact_regions=False):
    """Reproduce P1 C1 exactly and exclude the surviving occupied-opening faces."""
    task = read_json(store / 'task/pads.json')['pads']
    rows, openings, region_rows = [], [], []
    if contact_regions:
        from g20_collision_p1b import pad_records
        plan = read_json(store / 'task/p1b-plan.json')
    for side in SIDES:
        urdf, root = source_links(store, side)
        for link in root.findall('link'):
            name = link.get('name')
            cad = source_mesh(urdf, link)
            budget_class = 'pad' if task[side].get(name) else ('palm' if name == 'hand_base_link' else 'finger')
            solid, notes = meshbase(cad, BUDGET_MM[budget_class] / 1000)
            regenerated = triangles(solid)
            original = trimesh.load_mesh(store / f'c1/{side}/{name}.ply', process=False)
            if not (np.array_equal(original.vertices, regenerated.vertices) and
                    np.array_equal(original.faces, regenerated.faces)):
                raise ValueError(f'{side} {name}: C1 reproduction differs')
            face_ids = np.asarray(solid.to_mesh().face_id)
            keep = np.ones(len(original.faces), dtype=bool)
            for repair in notes['repairs']:
                if repair['type'] == 'occupied_cap':
                    first, last = repair['source_face_range']
                    inherited = (face_ids >= first) & (face_ids < last)
                    keep &= ~inherited
                    openings.append(dict(hand=side, link=name, **repair,
                                         surviving_c1_faces=int(inherited.sum())))
            authored = original.submesh([np.flatnonzero(keep)], append=True)
            points = sample(authored, GEOMETRY_SAMPLES)
            cad_query = query_mesh(clean_cad(cad))
            data = distance_summary(nearest(cad_query, points)[1])
            rows.append(dict(hand=side, link=name, excluded_c1_faces=int((~keep).sum()), **data))
            if contact_regions:
                regions = task[side].get(name, [])
                palm = plan['palm_contact_bounds_m'] if (side, name) == ('right', 'hand_base_link') else None
                if regions or palm is not None:
                    patches, _ = pad_records(original, regions, palm)
                    c1_query = query_mesh(original)
                    for region, (_, closed_patch, real, _) in patches.items():
                        patch = closed_patch.submesh([np.flatnonzero(real)], append=True)
                        draws = sample(patch, GEOMETRY_SAMPLES)
                        _, _, faces = nearest(c1_query, draws)
                        eligible = draws[keep[faces]]
                        data = distance_summary(nearest(cad_query, eligible)[1])
                        region_rows.append(dict(hand=side, link=name, region=region,
                                                excluded_samples=int((~keep[faces]).sum()), **data))
            print(side, name, flush=True)
    output.mkdir(parents=True, exist_ok=False)
    with (output / 'c1_vs_cad.csv').open('w') as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    write_json(output / 'openings.json', {'upstream': upstream(store, 'c1'), 'openings': openings})
    if region_rows:
        with (output / 'contact_c1_vs_cad.csv').open('w') as file:
            writer = csv.DictWriter(file, fieldnames=list(region_rows[0]), lineterminator='\n')
            writer.writeheader()
            writer.writerows(region_rows)


if __name__ == '__main__':
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('store', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--contact-regions', action='store_true')
    args = parser.parse_args()
    audit_c1(args.store, args.output, contact_regions=args.contact_regions)
