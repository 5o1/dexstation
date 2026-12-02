"""The auxiliary worker must defer each exposure until there is room in a main slot."""
from dexstation.render.frame_budget import AuxiliaryBudget, MAIN_TIMING, time_left


def test_only_completed_live_slots_offer_budget():
    assert time_left(None, 10) == 0
    assert time_left((1, MAIN_TIMING.pack(10, 0, 20)), 11) == 0
    assert time_left((2, MAIN_TIMING.pack(10, 14, 20)), 15) == 5
    assert time_left((2, MAIN_TIMING.pack(10, 14, 20)), 20) == 0
    assert time_left((3, MAIN_TIMING.pack(21, 25, 0)), 26) == 0


def test_rate_cap_and_cost_are_independent_per_camera_and_resolution():
    budget = AuxiliaryBudget({'face': 30, 'table': 15})
    face = ('face', (960, 540))
    smaller = ('face', (480, 270))
    table = ('table', (960, 540))
    assert not budget.fits(face, 6_000_000)
    assert budget.fits(face, 6_750_000)
    budget.observed(face, 0, 4_000_000)
    budget.observed(table, 1, 6_000_001)
    assert not budget.due('face', 33_333_333)
    assert budget.due('face', 33_333_334)
    assert not budget.due('table', 33_333_334)
    assert budget.due('table', 66_666_668)
    budget.observed(face, 40_000_000, 48_000_000)
    assert budget.cost[face] == 5_000_000
    assert budget.fits(face, 5_750_000)
    assert not budget.fits(smaller, 5_750_000)
