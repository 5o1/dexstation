"""Numerical helpers for the C1 and cooked-piece surface comparison."""

import numpy as np


def batches(points, size=192):
    for i in range(0, len(points), size):
        yield points[i:i+size]


def residual(outward, inward):
    pos = np.maximum(outward, 0) * 1000
    return {'outward_max_mm': float(pos.max()) if len(pos) else None,
            'outward_p95_mm': float(np.percentile(pos, 95)) if len(pos) else None,
            'inward_max_mm': float(np.maximum(inward, 0).max(initial=0)*1000),
            'outward_samples': len(outward), 'inward_samples': len(inward)}


def clean_cad(mesh):
    return mesh.submesh([np.flatnonzero(mesh.nondegenerate_faces())], append=True)
