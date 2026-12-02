"""CoACD settings derived from a component's outward-error budget."""

import math

GEOMETRY_SAMPLES = 4096


def coacd_parameters(mesh, budget_m):
    """Derive the threshold and numerical sampling scales in CoACD 1.0.7."""
    extent = float(max(mesh.extents))
    # Model::Normalize, src/model_obj.cpp:617-642, maps the longest side to two.
    threshold = 2 * budget_m / extent
    if not 0.01 <= threshold <= 1:
        raise ValueError(f'CoACD 1.0.7 does not accept the derived threshold {threshold}')
    return {
        'threshold': threshold,
        'max_convex_hull': -1,
        'preprocess_mode': 'auto',
        # If preprocessing is needed, use a voxel no wider than half the budget.
        'preprocess_resolution': max(5, math.ceil(extent / budget_m)),
        'resolution': max(400, math.ceil(float(mesh.area) / budget_m**2)),
        'mcts_nodes': 4,
        'mcts_iterations': 12,
        'mcts_max_depth': 2,
        'merge': True,
        'decimate': True,
        'max_ch_vertex': 255,
        'seed': 347,
    }
