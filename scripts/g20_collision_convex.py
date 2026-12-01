"""Canonical convex OBJ serialization shared by the offline workers."""

import numpy as np
from scipy.spatial import ConvexHull
import trimesh


def canonical_hull(points):
    # Represent the coordinates as the float32 values passed to native PhysX.
    points = np.unique(np.asarray(points, dtype=np.float32), axis=0).astype(np.float64)
    hull = ConvexHull(points)
    keep = np.sort(hull.vertices)
    f = hull.simplices.copy()
    t = points[f]
    normal = np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0])
    flip = np.einsum('ij,ij->i', normal, hull.equations[:, :3]) < 0
    f[flip] = f[flip][:, [0, 2, 1]]
    f = np.searchsorted(keep, f)
    f = np.column_stack([f[np.arange(len(f)), (np.argmin(f, axis=1)+i) % 3] for i in range(3)])
    f = f[np.lexsort((f[:, 2], f[:, 1], f[:, 0]))]
    mesh = trimesh.Trimesh(points[keep], f, process=False)
    if not mesh.is_volume or len(mesh.vertices) > 255:
        raise ValueError('A C2 piece is not an outward convex mesh with at most 255 vertices')
    return mesh


def store_obj(path, mesh, units_per_metre):
    with path.open('w') as file:
        file.write('o convex\n')
        for v in mesh.vertices * units_per_metre:
            file.write('v ' + ' '.join(format(x, '.10g') for x in v) + '\n')
        for face in mesh.faces:
            file.write('f ' + ' '.join(str(x+1) for x in face) + '\n')
