"""Contact, exact separation, and between-tick certification."""
import numpy as np
import pytest

from dexstation.tools.eye_to_hand.clearance import sweep
from dexstation.tools.eye_to_hand.collision_geometry import (
    Mesh, PlacedMesh, box_distance, box_mesh, edge_distance, mesh_distance,
)


def posed(mesh, x=0., y=0., z=0.):
    pose = np.eye(4)
    pose[:3, 3] = x, y, z
    return PlacedMesh(mesh, pose)


def test_closest_points_can_be_inside_both_edges():
    a = np.array([[-1., 0., 0.], [-1., 0., 3.]])
    b = np.array([[1., 0., 0.], [1., 0., 3.]])
    c, d = np.array([0., -1., 1.]), np.array([0., 1., 1.])
    assert np.allclose(edge_distance(a, b, c, d), [1., 2.])


def test_zero_margin_counts_contact_and_preserves_positive_gap():
    half = np.full(3, .125)
    mesh = box_mesh(half)
    table = posed(mesh)
    for x, expected in ((.25, 0.), (.25001, .00001), (.245, 0.)):
        moving = posed(mesh, x=x)
        assert np.isclose(box_distance(moving, table, half, np.inf), expected, atol=1e-15)
        assert np.isclose(mesh_distance(moving, table, np.inf), expected, atol=1e-15)


def test_open_surfaces_cross_even_when_no_vertex_lies_on_the_other_surface():
    a = Mesh([np.array([[[-2., -2., 0.], [2., -2., 0.], [0., 2., 0.]]])])
    b = Mesh([np.array([[[0., 0., -1.], [0., 0., 1.], [0., 4., 1.]]])])
    assert mesh_distance(posed(a), posed(b), np.inf) == 0.


def test_sweep_finds_collision_between_platform_ticks():
    result = sweep(np.array([[0.], [.004]]), np.array([1.]),
                   lambda q: {"pair": max(0., abs(q[0] - .002) - .0001)}, [0])
    assert result["failure"]["pairs"] == ["pair"]
    assert result["largest_between_tick_bound_m"] < .001


def test_sweep_certifies_positive_submillimeter_clearance_without_a_gate():
    result = sweep(np.array([[0.], [.002]]), np.array([1.]),
                   lambda q: {"pair": .00002 + abs(q[0] - .001)}, [0])
    assert "failure" not in result
    assert np.isclose(result["minimum_distances_m"]["pair"], .00002)
    assert result["minimum_distance_lower_bounds_m"]["pair"] > 0.
    assert result["largest_between_tick_bound_m"] < .001


def test_one_of_several_mesh_components_can_be_contained():
    pytest.importorskip("trimesh")
    pytest.importorskip("rtree")
    cube = box_mesh(np.ones(3))
    piece = box_mesh(np.full(3, .125)).pieces[0]
    disconnected = Mesh([np.concatenate([piece + [3., 0., 0.], piece])])
    assert mesh_distance(posed(cube), posed(disconnected), np.inf) == 0.


def test_capped_distances_preserve_the_continuous_minimum_bracket():
    def distance(q):
        return {"close": .0001 + abs(q[0] - .003), "far": .08 + abs(q[0] - .001)}

    def capped(q, caps):
        actual = distance(q)
        return {pair: min(cap, actual[pair]) for pair, cap in caps.items()}

    result = sweep(np.array([[0.], [.002], [.004]]), np.array([1.]),
                   distance, [0], capped=capped)
    assert "failure" not in result
    for pair, minimum in {"close": .0001, "far": .08}.items():
        assert 0 < result["minimum_distance_lower_bounds_m"][pair] <= minimum
        assert minimum <= result["minimum_distances_m"][pair] <= minimum + .0005
