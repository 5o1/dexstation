"""Euclidean separation of authored triangle geometry and box solids."""
from functools import cached_property, reduce
from itertools import product
from operator import add

import numpy as np
from scipy.spatial import ConvexHull, QhullError

from dexstation.control.workspace_limits import _InitialShape, _mesh_contains, _triangle_closest_exact

from .geometry import apply


def box_gap(a_lo, a_hi, b_lo, b_hi):
    gap = np.maximum(0., np.maximum(a_lo - b_hi, b_lo - a_hi))
    return np.linalg.norm(gap, axis=-1)


def dot(a, b):
    return np.sum(a * b, axis=-1)


def edge_distance(a, b, c, d):
    def point_edge(point, start, end):
        edge = end - start
        norm = dot(edge, edge)
        numerator = dot(point - start, edge)
        t = np.divide(numerator, norm, out=np.zeros_like(numerator), where=norm > 0.)
        return np.linalg.norm(point - start - np.clip(t, 0., 1.)[..., None] * edge, axis=-1)

    best = np.minimum.reduce([point_edge(a, c, d), point_edge(b, c, d),
                              point_edge(c, a, b), point_edge(d, a, b)])
    u, v, w = b - a, d - c, a - c
    normal = np.cross(u, v)
    norm = dot(normal, normal)
    s_num = dot(np.cross(v, w), normal)
    t_num = dot(np.cross(u, w), normal)
    s = np.divide(s_num, norm, out=np.zeros_like(s_num), where=norm > 0.)
    t = np.divide(t_num, norm, out=np.zeros_like(t_num), where=norm > 0.)
    inner = (norm > 0.) & (s >= 0.) & (s <= 1.) & (t >= 0.) & (t <= 1.)
    return np.where(inner, np.minimum(best, np.linalg.norm(w + s[..., None]*u - t[..., None]*v, axis=-1)), best)


def crosses_triangle(start, end, triangle):
    a, b, c = triangle.transpose(1, 0, 2)
    normal = np.cross(b - a, c - a)
    lo, hi = dot(start - a, normal), dot(end - a, normal)
    segment = ((lo <= 0.) & (hi >= 0.)) | ((hi <= 0.) & (lo >= 0.))
    t = np.divide(lo, lo - hi, out=np.zeros_like(lo), where=lo != hi)
    point = start + t[:, None] * (end - start)
    for u, v in ((a, b), (b, c), (c, a)):
        segment &= dot(np.cross(v - u, point - u), normal) >= 0.
    return segment & (lo != hi)


def triangle_distance(a, b, bound):
    """Reduce a batch of triangle pairs to their minimum separation."""
    a_edges, b_edges = np.roll(a, -1, axis=1), np.roll(b, -1, axis=1)
    overlap = box_gap(a.min(1), a.max(1), b.min(1), b.max(1)) == 0.
    if np.any(overlap):
        x, y = a[overlap], b[overlap]
        for i in range(3):
            if (crosses_triangle(x[:, i], x[:, (i+1) % 3], y).any()
                    or crosses_triangle(y[:, i], y[:, (i+1) % 3], x).any()):
                return 0.
    for i in range(3):
        for points, triangles in ((a[:, i], b), (b[:, i], a)):
            nearest = _triangle_closest_exact(triangles, points)
            bound = min(bound, float(np.linalg.norm(nearest - points, axis=1).min()))
        for j in range(3):
            bound = min(bound, float(edge_distance(a[:, i], a_edges[:, i], b[:, j], b_edges[:, j]).min()))
    return bound


class Mesh:
    """A link's collision pieces, with bounding boxes used to prune mesh queries."""

    def __init__(self, pieces):
        self.pieces = pieces
        tri = np.concatenate(pieces)
        center = tri.mean(1)
        self.levels = []
        batches = [np.arange(len(tri))]
        order = []
        while batches:
            lo, hi, first, count, branches = [], [], [], [], []
            for ids in batches:
                vertices = tri[ids].reshape(-1, 3)
                lo.append(vertices.min(0))
                hi.append(vertices.max(0))
                if len(ids) <= 12:
                    first.append(len(order))
                    count.append(len(ids))
                    order.extend(ids)
                else:
                    first.append(len(branches))
                    count.append(0)
                    axis = np.argmax(hi[-1] - lo[-1])
                    middle = len(ids) // 2
                    partition = ids[np.argpartition(center[ids, axis], middle)]
                    branches.extend((partition[:middle], partition[middle:]))
            lo, hi = np.asarray(lo), np.asarray(hi)
            self.levels.append(((lo + hi) / 2, (hi - lo) / 2, np.asarray(first), np.asarray(count)))
            batches = branches
        self.triangles = tri[order]
        self.probes = self.triangles[::max(1, len(tri) // 64), 0]
        vertices = tri.reshape(-1, 3)
        try:
            self.support = vertices[ConvexHull(vertices).vertices]
        except QhullError:
            self.support = vertices
        self._components = None

    @cached_property
    def solid(self):
        parts = [_InitialShape(piece) for piece in self.pieces]
        if any(not part.mesh.is_watertight for part in parts):
            return None
        try:
            return reduce(add, (part.solid() for part in parts))
        except ValueError:
            # Use the original triangles when the platform solid kernel does
            # not accept a closed mesh's topology.
            return None

    @property
    def components(self):
        if self._components is None:
            self._components = []
            for piece in self.pieces:
                part = _InitialShape(piece)
                components = (part.mesh,) if part.mesh.is_watertight else part.mesh.split(only_watertight=True)
                self._components.extend(components)
        return self._components


class PlacedMesh:
    def __init__(self, mesh, pose):
        self.mesh = mesh
        self.pose = pose
        self.lo, self.hi = (box[0] for box in self.bounds(0))
        self.probes = apply(pose, mesh.probes)
        self.support = apply(pose, mesh.support)

    @cached_property
    def solid(self):
        return None if self.mesh.solid is None else self.mesh.solid.transform(self.pose[:3, :4])

    def bounds(self, level, ids=slice(None)):
        centers, radii, _, _ = self.mesh.levels[level]
        center = apply(self.pose, centers[ids])
        radius = radii[ids] @ np.abs(self.pose[:3, :3]).T
        return center - radius, center + radius

    def contains(self, other):
        inverse = np.linalg.inv(self.pose)
        for component in other.mesh.pieces:
            point = apply(inverse @ other.pose, component[:1, 0])
            for solid in self.mesh.components:
                if _mesh_contains(solid, point).any():
                    return True
        return False


def separating_axis(a, b, vector, bound):
    """Improve a lower bound using supporting planes of the input vertices."""
    best, axis = 0., np.zeros(3)
    for _ in range(20):
        norm = np.linalg.norm(vector)
        if norm == 0.:
            break
        unit = vector / norm
        move = b.support[np.argmin(b.support @ unit)] - a.support[np.argmax(a.support @ unit)]
        gap = float(move @ unit)
        if gap > best:
            best, axis = gap, unit
        if best > bound or norm - best < 1e-6:
            break
        delta = move - vector
        squared = delta @ delta
        if squared == 0.:
            break
        step = np.clip(-(vector @ delta) / squared, 0., 1.)
        vector = vector + step * delta
    return best, axis


def projected_triangles(a, b, axis, bound):
    """Discard triangles that cannot improve the current sampled distance."""
    ta, tb = (apply(part.pose, part.mesh.triangles) for part in (a, b))
    lo = (tb @ axis).min(1)
    hi = (ta @ axis).max(1)
    ta = ta[hi >= lo.min() - bound]
    tb = tb[lo <= hi.max() + bound]
    if len(ta) * len(tb) > 150000:
        return None
    if not len(ta) or not len(tb):
        return bound
    alo, ahi, blo, bhi = ta.min(1), ta.max(1), tb.min(1), tb.max(1)
    gaps = box_gap(alo[:, None], ahi[:, None], blo, bhi)
    i, j = np.where(gaps <= bound)
    for begin in range(0, len(i), 4096):
        ix, jx = i[begin:begin+4096], j[begin:begin+4096]
        keep = gaps[ix, jx] <= bound
        if keep.any():
            bound = triangle_distance(ta[ix[keep]], tb[jx[keep]], bound)
            if bound == 0.:
                break
    return bound


def mesh_distance(a, b, bound):
    """Traverse paired bounding boxes and evaluate the remaining triangle pairs."""
    lower = box_gap(a.lo, a.hi, b.lo, b.hi)
    if lower > bound:
        return bound
    if bound > 0.:
        differences = b.probes - a.probes[:, None]
        squared = dot(differences, differences)
        closest = np.unravel_index(squared.argmin(), squared.shape)
        bound = min(bound, float(np.sqrt(squared[closest])))
        gap, axis = separating_axis(a, b, differences[closest], bound)
        if gap > bound:
            return bound
        if gap > 0.:
            projected = projected_triangles(a, b, axis, bound)
            if projected is not None:
                return projected
        # Separated AABBs rule out containment. The platform solid mesh
        # distance kernel can then find the same nearest boundary much faster.
        if lower > 0. and a.solid is not None and b.solid is not None:
            return min(bound, float(a.solid.min_gap(b.solid, bound)))
    stack = [(0, 0, np.zeros(1, int), np.zeros(1, int))]
    while stack:
        la, lb, ia, ib = stack.pop()
        alo, ahi = a.bounds(la, ia)
        blo, bhi = b.bounds(lb, ib)
        gaps = box_gap(alo, ahi, blo, bhi)
        keep = gaps <= bound
        if not keep.any():
            continue
        ia, ib = ia[keep], ib[keep]
        af, ac = (v[ia] for v in a.mesh.levels[la][2:])
        bf, bc = (v[ib] for v in b.mesh.levels[lb][2:])
        leaves = (ac != 0) & (bc != 0)
        if leaves.any():
            x = af[leaves, None, None] + np.arange(12)[None, :, None]
            y = bf[leaves, None, None] + np.arange(12)[None, None, :]
            valid = ((np.arange(12)[None, :, None] < ac[leaves, None, None])
                     & (np.arange(12)[None, None, :] < bc[leaves, None, None]))
            for i in range(0, len(valid), 256):
                part = valid[i:i+256]
                ta = apply(a.pose, a.mesh.triangles[np.broadcast_to(x[i:i+256], part.shape)[part]])
                tb = apply(b.pose, b.mesh.triangles[np.broadcast_to(y[i:i+256], part.shape)[part]])
                near = box_gap(ta.min(1), ta.max(1), tb.min(1), tb.max(1)) <= bound
                if near.any():
                    bound = triangle_distance(ta[near], tb[near], bound)
                    if bound == 0.:
                        return 0.
        split_a = (ac == 0) & ((bc != 0) | (la <= lb))
        split_b = ~leaves & ~split_a
        if split_a.any():
            stack.append((la+1, lb, (af[split_a, None] + np.arange(2)).ravel(), np.repeat(ib[split_a], 2)))
        if split_b.any():
            stack.append((la, lb+1, np.repeat(ia[split_b], 2), (bf[split_b, None] + np.arange(2)).ravel()))
    if lower == 0. and (a.contains(b) or b.contains(a)):
        return 0.
    return bound


def box_distance(part, box, half, bound):
    """Use exact support vertices for face separation, then the full geometry."""
    local = np.linalg.inv(box.pose) @ part.pose
    # If an extreme vertex projects onto the opposing face, its axis
    # separation attains the slab lower bound.
    vertices = apply(local, part.mesh.support)
    lo, hi = vertices.min(0), vertices.max(0)
    if np.any(lo > half) or np.any(hi < -half):
        gap = float(box_gap(lo, hi, -half, half))
        if gap > bound:
            return bound
        for axis in range(3):
            for sign in (1., -1.):
                if sign * (lo[axis] if sign > 0. else hi[axis]) < half[axis]:
                    continue
                best = vertices[(sign * vertices[:, axis]).argmin()]
                other = np.arange(3) != axis
                if (np.abs(best[other]) <= half[other]).all():
                    return min(bound, float(sign * best[axis] - half[axis]))
    elif np.any((np.abs(vertices) <= half).all(axis=1)):
        return 0.
    return mesh_distance(part, box, bound)


def box_mesh(half):
    vertices = np.array(list(product(*zip(-half, half))))
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5),
             (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6),
             (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return Mesh([vertices[faces, :]])
