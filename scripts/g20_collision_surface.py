"""Inherited C1 contact patches and cooked-piece surface residuals."""

import manifold3d as mf
import numpy as np
from scipy.spatial import cKDTree
import trimesh

from g20_collision_budget import GEOMETRY_SAMPLES
from g20_collision_geometry import PAD_BACK_DEPTH, PAD_RADIUS, sample
from g20_collision_meshbase import native, triangles
from g20_collision_metrics import batches, residual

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
