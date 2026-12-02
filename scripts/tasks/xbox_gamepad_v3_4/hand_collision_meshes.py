"""Read the hand's URDF collision triangles in their link frames."""
from pathlib import Path
import struct

import numpy as np

def load_stl(path):
    data = path.read_bytes()
    if len(data) >= 84:
        count = struct.unpack('<I', data[80:84])[0]
        if 84 + 50 * count == len(data):
            record = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
            return np.frombuffer(data[84:], dtype=record)['v'].astype(float)
    values = [list(map(float, line.split()[1:4])) for line in data.decode().splitlines()
              if line.strip().startswith('vertex')]
    return np.asarray(values).reshape(-1, 3, 3)


def load_obj(path):
    vertices, faces = [], []
    for line in path.read_text().splitlines():
        fields = line.partition('#')[0].split()
        if not fields:
            continue
        if fields[0] == 'v':
            vertices.append([float(value) for value in fields[1:4]])
        elif fields[0] == 'f':
            indices = [int(field.split('/')[0]) for field in fields[1:]]
            indices = [index - 1 if index > 0 else len(vertices) + index for index in indices]
            faces.extend((indices[0], a, b) for a, b in zip(indices[1:], indices[2:]))
    return np.asarray(vertices, dtype=float)[np.asarray(faces, dtype=int).reshape(-1, 3)]


def collision_meshes(urdf, link):
    """Yield (URDF filename, triangles) for each mesh collision in document order."""
    loaders = {'.obj': load_obj, '.stl': load_stl}
    for collision in link.findall('collision'):
        mesh = collision.find('geometry/mesh')
        if mesh is None:
            continue
        filename = mesh.get('filename')
        path = Path(urdf).parent / filename
        triangles = loaders[path.suffix.lower()](path)
        scale = tuple(map(float, mesh.get('scale', '1 1 1').split()))
        if scale != (1., 1., 1.):
            triangles = triangles * scale
        origin = collision.find('origin')
        if origin is not None:
            xyz = tuple(map(float, origin.get('xyz', '0 0 0').split()))
            rpy = tuple(map(float, origin.get('rpy', '0 0 0').split()))
            if any(rpy):
                from dexstation.model.kinematics import rpy_to_matrix

                triangles = triangles @ rpy_to_matrix(rpy).T
            if any(xyz):
                triangles = triangles + xyz
        yield filename, triangles


def union_exterior(pieces):
    """Return outward-wound triangles for the boolean union of closed pieces."""
    from manifold3d import Error, Manifold, Mesh64, OpType

    solids = []
    for filename, triangles in pieces:
        vertices, indices = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
        faces = indices.reshape(-1, 3)
        # Normalize winding before the boolean, including for reflected mesh scales.
        a, b, c = (triangles - vertices[0]).transpose(1, 0, 2)
        if np.einsum('ij,ij->', a, np.cross(b, c)) < 0:
            faces = faces[:, ::-1]
        solid = Manifold(Mesh64(vertices, np.ascontiguousarray(faces, dtype=np.uint64)))
        if solid.status() != Error.NoError or solid.is_empty():
            raise ValueError(f'Invalid closed collision piece {filename}: {solid.status()}')
        solids.append(solid)
    union = Manifold.batch_boolean(solids, OpType.Add)
    if union.status() != Error.NoError or union.is_empty():
        raise ValueError(f'Invalid hand collision union: {union.status()}')
    mesh = union.to_mesh64()
    return mesh.vert_properties[mesh.tri_verts]
