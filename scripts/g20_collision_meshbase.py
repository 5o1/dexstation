"""Recover solids from the G20 triangle soup and cap occupied open rims."""

from collections import Counter, defaultdict

import manifold3d as mf
import numpy as np
import trimesh

SEAM_AREA_M2 = 1e-9
OPENING_PROBE_M = 0.0002
OPENING_NORMAL_DOT = 0.8


def native(vertices, faces):
    return mf.Manifold(mf.Mesh(np.array(vertices, dtype=np.float32),
                               np.array(faces, dtype=np.uint32)))


def union(parts):
    solid = mf.Manifold.batch_boolean(parts, mf.OpType.Add)
    if solid.status() != mf.Error.NoError:
        raise ValueError(f'Manifold union failed: {solid.status()}')
    return solid


def triangles(solid):
    mesh = solid.to_mesh()
    return trimesh.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts, process=False)


def merge_soup(mesh):
    native_mesh = mf.Mesh(np.asarray(mesh.vertices, dtype=np.float32),
                          np.asarray(mesh.faces, dtype=np.uint32))
    native_mesh.merge()
    return mf.Manifold(native_mesh)


def directed_rims(faces):
    counts = Counter(map(tuple, faces[:, [(0, 1), (1, 2), (2, 0)]].reshape(-1, 2)))
    excess = counts - Counter({(j, i): count for (i, j), count in counts.items()})
    outgoing = defaultdict(list)
    for (i, j), count in excess.items():
        outgoing[i].extend([j] * count)
    while outgoing:
        start = min(outgoing)
        rim = [start]
        while True:
            i = rim[-1]
            if i not in outgoing:
                raise ValueError('An oriented CAD rim is not a cycle')
            j = outgoing[i].pop()
            if not outgoing[i]:
                del outgoing[i]
            if j == start:
                break
            rim.append(j)
        yield rim


def triangulate_rim(points):
    centre = points.mean(axis=0)
    _, _, basis = np.linalg.svd(points - centre, full_matrices=False)
    area = trimesh.triangles.cross(np.stack([np.zeros_like(points), points-centre,
                                            np.roll(points-centre, -1, axis=0)], axis=1)).sum(axis=0)
    projected_area = abs(area @ basis[2]) / 2
    # Orient new faces opposite the open rim. The authored convex apertures
    # and tessellation seams can both be closed with a centroid fan.
    return centre, projected_area, basis[2]


def occupied_rim(mesh, points, centre, normal):
    # Probe the cap interior, at the centroid and half-way to each edge.
    # A separate, approximately coplanar triangle spanning the interior
    # is the evidence of a same-link part seated in the aperture.
    probes = np.vstack([centre, (2*centre + points + np.roll(points, -1, axis=0))/4])
    origins = np.vstack([probes - OPENING_PROBE_M * normal, probes + OPENING_PROBE_M * normal])
    directions = np.repeat([normal, -normal], len(probes), axis=0)
    hits, ray, face = mesh.ray.intersects_location(origins, directions, multiple_hits=True)
    distance = np.linalg.norm(hits - np.vstack([probes, probes])[ray], axis=1)
    aligned = abs(mesh.face_normals[face] @ normal) >= OPENING_NORMAL_DOT
    # Existing rim triangles alone cannot qualify.
    _, nearby = trimesh.proximity.ProximityQuery(mesh).vertex(points)
    on_rim = np.isin(mesh.faces[face], nearby).any(axis=1)
    return int(np.unique(ray[(distance <= OPENING_PROBE_M) & aligned & ~on_rim] % len(probes)).size)


def recover(mesh):
    solid = merge_soup(mesh)
    repairs = []
    if solid.status() == mf.Error.NoError:
        return solid, repairs
    merged = mf.Mesh(np.asarray(mesh.vertices, dtype=np.float32),
                     np.asarray(mesh.faces, dtype=np.uint32))
    merged.merge()
    mapping = np.arange(len(mesh.vertices))
    mapping[merged.merge_from_vert] = merged.merge_to_vert
    while np.any(mapping[mapping] != mapping):
        mapping = mapping[mapping]
    welded = trimesh.Trimesh(mesh.vertices, mapping[mesh.faces], process=False)
    welded.update_faces(welded.nondegenerate_faces())
    welded.remove_unreferenced_vertices()
    vertices, inverse = np.unique(welded.vertices, axis=0, return_inverse=True)
    faces = inverse[welded.faces]
    topology = trimesh.Trimesh(vertices, faces, process=False)
    extra_vertices, caps = [], []
    for rim in directed_rims(faces):
        points = vertices[rim]
        centre, area, normal = triangulate_rim(points)
        first_face = len(faces) + len(caps)
        if area <= SEAM_AREA_M2:
            repairs.append({'type': 'tessellation_seam', 'area_m2': area, 'edges': len(rim)})
        else:
            evidence = occupied_rim(topology, points, centre, normal)
            if not evidence:
                raise ValueError(f'Open CAD rim with no occupying part, area {area:.6g} m² at {centre}')
            repairs.append({'type': 'occupied_cap', 'area_m2': area, 'edges': len(rim),
                            'occupied_interior_probes': evidence})
        repairs[-1].update(centre_m=centre.tolist(),
                           source_face_range=[first_face, first_face + len(rim)])
        hub = len(vertices) + len(extra_vertices)
        extra_vertices.append(centre)
        caps.extend(zip(np.roll(rim, -1), rim, [hub] * len(rim)))
    if caps:
        vertices = np.vstack([vertices, extra_vertices])
        faces = np.vstack([faces, caps])
    # A triangle soup is required here so merge() can distinguish coincident
    # subassemblies, which a global vertex weld would join into four-face edges.
    soup = vertices[faces].reshape(-1, 3)
    solid = merge_soup(trimesh.Trimesh(soup, np.arange(len(soup)).reshape(-1, 3), process=False))
    if solid.status() != mf.Error.NoError:
        raise ValueError(f'Could not recover the authored CAD solids: {solid.status()}')
    return solid, repairs


def meshbase(mesh, budget_m):
    solid, repairs = recover(mesh)
    parts, dropped = [], []
    for component in solid.decompose():
        bounds = np.array(component.bounding_box()).reshape(2, 3)
        extent = np.linalg.norm(bounds[1] - bounds[0])
        volume = component.volume()
        thin_detail = min(bounds[1] - bounds[0]) < budget_m and abs(volume) < budget_m**3
        if extent < budget_m or thin_detail:
            dropped.append({'extent_m': extent, 'volume_m3': volume})
        elif volume > 0:
            parts.append(component)
        elif volume < 0:
            raise ValueError('Significant inward-wound CAD component')
    result = union(parts)
    if result.is_empty():
        raise ValueError('C1 meshbase is empty')
    return result, {'repairs': repairs, 'dropped_components': dropped}
