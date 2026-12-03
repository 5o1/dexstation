"""Lazy 0.5 mm signed-distance tiles for the posture NLP."""

from dataclasses import dataclass
from functools import lru_cache
from itertools import product

import numpy as np

from solve_autopilot_poses import MIDLINE_M


CELLS = np.asarray(list(product((0, 1), repeat=3)), dtype=int)
GRID_M = 0.0005


class DistanceGrid:
    """Trilinear distance and analytic spatial gradient in the pad frame."""

    def __init__(self, mesh):
        self.mesh = mesh

    @lru_cache(maxsize=65536)
    def corner(self, x, y, z):
        return self.mesh.point_clearance(GRID_M * np.array([x, y, z]))

    def sample(self, point):
        scaled = point / GRID_M
        base = np.floor(scaled).astype(int)
        u = scaled - base
        corners = np.array([self.corner(*key) for key in base + CELLS]).reshape(2, 2, 2)
        wx, wy, wz = np.column_stack((1 - u, u))
        value = np.einsum("ijk,i,j,k->", corners, wx, wy, wz)
        gradient = np.array([
            np.einsum("jk,j,k->", corners[1] - corners[0], wy, wz),
            np.einsum("ik,i,k->", corners[:, 1] - corners[:, 0], wx, wz),
            np.einsum("ij,i,j->", corners[:, :, 1] - corners[:, :, 0], wx, wy),
        ]) / GRID_M
        return float(value), gradient


@dataclass(frozen=True)
class Probe:
    link: str
    point: np.ndarray
    grid: DistanceGrid | None = None
    sign: int = 1

    def evaluate(self, frames):
        pose = frames[self.link]
        position = pose[:3, :3] @ self.point + pose[:3, 3]
        if self.grid is None:
            return float(self.sign * position[0] - MIDLINE_M), position, np.array([self.sign, 0.0, 0.0])
        value, gradient = self.grid.sample(position)
        return value, position, gradient


class ProbeSet:
    """Select sampled active points by screening with obstacle bounding boxes."""

    def __init__(self, links, clouds, grids):
        self.links = tuple(links)
        self.clouds = tuple(clouds)
        self.local = np.concatenate(self.clouds)
        self.link_index = np.repeat(np.arange(len(self.links)), [len(c) for c in self.clouds])
        self.grids = tuple(grids)
        self.low = np.asarray([grid.mesh.low for grid in self.grids])
        self.high = np.asarray([grid.mesh.high for grid in self.grids])

    def points(self, frames):
        return np.concatenate([c @ frames[n][:3, :3].T + frames[n][:3, 3]
                               for n, c in zip(self.links, self.clouds, strict=True)])

    def minimum(self, points, indices=None):
        if not self.grids:
            return None
        indices = np.arange(len(self.grids)) if indices is None else indices
        gaps = np.maximum(np.maximum(self.low[indices, None] - points, points - self.high[indices, None]), 0)
        lower = np.linalg.norm(gaps, axis=2)
        best, probe = np.inf, None
        # This is a sampled surrogate. It chooses active points for the
        # continuous solver without making a mesh separation claim.
        for j in np.argsort(lower.min(axis=1)):
            distance = lower[j]
            if distance.min() > max(0, best) + GRID_M:
                break
            grid = self.grids[indices[j]]
            count = min(16, len(points))
            nearby = np.argpartition(distance, count - 1)[:count]
            for i in sorted(nearby, key=lambda index: (distance[index], int(index))):
                value, _ = grid.sample(points[i])
                if value < best:
                    best = value
                    probe = Probe(self.links[self.link_index[i]], self.local[i], grid)
        return probe

    def midline(self, points, side):
        sign = -1 if side == "left" else 1
        index = int(np.argmin(sign * points[:, 0]))
        return Probe(self.links[self.link_index[index]], self.local[index], sign=sign)
