"""Continuous contact charts cut from the station collision geometry."""

from dataclasses import dataclass

import numpy as np
from trimesh.triangles import closest_point

from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import FINGER_JOINTS
from verify import convex_halfspaces


@dataclass(frozen=True)
class Chart:
    name: str
    triangles: np.ndarray
    normals: np.ndarray
    seed: np.ndarray

    def closest(self, point):
        points = closest_point(self.triangles, np.broadcast_to(point, (len(self.triangles), 3)))
        index = int(np.argmin(np.linalg.norm(points - point, axis=1)))
        return points[index], self.normals[index]

    def active_facet(self, point, normal):
        same_normal = np.flatnonzero(np.max(np.abs(self.normals - normal), axis=1) < 1e-12)
        triangle = self.triangles[same_normal]
        closest = closest_point(triangle, np.broadcast_to(point, (len(triangle), 3)))
        index = int(same_normal[np.argmin(np.linalg.norm(closest - point, axis=1))])
        return Chart(self.name, self.triangles[index:index + 1], self.normals[index:index + 1], point)


def triangle_data(triangles):
    normal = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    area = np.linalg.norm(normal, axis=1)
    keep = area > 0
    return triangles[keep], normal[keep] / area[keep, None], area[keep]


def distal_charts(geometry, side):
    """Use the C0-M1 chart seeds, with continuous facets on the v1c exterior.

    Provenance: git show 517ba64:src/dexstation/task_plugins/xbox_gamepad_v3_4/
    contact_autopilot/geometry.py derive_patches and patch_asset.py. Retain
    distal pad, distal tip, and both distal side directions. Use each
    actual v1c piece, drop buried face centers, and extend the four
    resulting seed facets into nearest-normal regions.
    """
    result = {}
    for finger in FINGER_JOINTS:
        pieces = geometry.hand_solids[side][finger + "_distal"]
        preferred = geometry.hands[side].pads[finger][0]
        arrays = []
        halfspaces = [convex_halfspaces(piece) for piece in pieces]
        for index, piece in enumerate(pieces):
            tri = piece.triangles
            center = tri.mean(axis=1)
            exposed = np.ones(len(tri), bool)
            for j, other in enumerate(pieces):
                if index == j:
                    continue
                possible = np.flatnonzero(exposed & (center >= other.low).all(axis=1)
                                          & (center <= other.high).all(axis=1))
                if possible.size:
                    n, offset = halfspaces[j]
                    exposed[possible] &= np.any(center[possible] @ n.T >= offset, axis=1)
            arrays.append(tri[exposed])
        triangles, normals, area = triangle_data(np.concatenate(arrays))
        centers = triangles.mean(axis=1)
        seeds = [int(np.linalg.norm(centers - preferred, axis=1).argmin())]
        for direction in ([0, 0, 1], [0, 1, 0], [0, -1, 0]):
            projected = centers @ direction
            eligible = np.flatnonzero(projected >= projected.max() - 0.001)
            seeds.append(int(eligible[np.argmax(area[eligible])]))
        labels = (normals @ normals[seeds].T).argmax(axis=1)
        options = []
        for i, (name, seed) in enumerate(zip(("pad", "tip", "side", "side"), seeds, strict=True)):
            use = labels == i
            use[seed] = True
            options.append(Chart(name, triangles[use], normals[use], centers[seed]))
        result[finger] = tuple(options)
    return result


@dataclass
class TriggerFace:
    chart: Chart
    origin: np.ndarray
    basis: np.ndarray
    boundary: tuple

    def point(self, coordinate):
        return self.chart.closest(self.origin + self.basis @ coordinate)[0]

    def inset(self, point):
        u, v = self.boundary
        span = v - u
        relative = point - u
        t = np.clip(np.einsum("ij,ij->i", relative, span) / (span * span).sum(axis=1), 0, 1)
        return float(np.linalg.norm(relative - t[:, None] * span, axis=1).min()) - 0.002


def trigger_face(geometry, plate, code):
    """Use the exact front-facing triangles and the exterior chart boundary."""
    button = plate.buttons[code]
    pivot, axis = plate.joint_geometry(button.joint)
    triangles, normals, _ = triangle_data(np.concatenate(
        [m.triangles for m in geometry.rest_controls[button.link]]
    ))
    centers = triangles.mean(axis=1)
    motion = np.cross(axis, centers - pivot)
    lever = np.linalg.norm(motion, axis=1)
    # Reuse the front-face classification of derive_autopilot_controls.py.
    # Its percentiled lever cutoff chose a seed point. The continuous chart
    # instead includes the full connected front surface.
    alignment = np.einsum("ij,ij->i", normals, motion) / np.maximum(lever, np.finfo(float).tiny)
    front = alignment < -0.7
    triangles, normals = triangles[front], normals[front]
    chart = Chart("trigger", triangles, normals, button.point)
    v, i = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    i = i.reshape(-1, 3)
    edges = np.sort(np.concatenate([i[:, [0, 1]], i[:, [1, 2]], i[:, [2, 0]]]), axis=1)
    edges, counts = np.unique(edges, axis=0, return_counts=True)
    u, w = v[edges[counts == 1]].transpose(1, 0, 2)
    tangent = np.cross(axis, button.push)
    tangent /= np.linalg.norm(tangent)
    basis = np.column_stack((axis, tangent))
    return TriggerFace(chart, button.point, basis, (u, w))
