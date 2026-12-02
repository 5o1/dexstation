"""The auxiliary worker must defer each exposure until there is room in a main slot."""
from dexstation.render.frame_budget import AuxiliaryBudget, FrameTurn, MAIN_TIMING, completed_slot, time_left


def test_only_completed_live_slots_offer_budget():
    def remaining(timing, now):
        return time_left(completed_slot(timing, now), now, 10)

    assert remaining(None, 10) == 0
    assert remaining((1, MAIN_TIMING.pack(10, 0, 20, 0)), 11) == 0
    assert remaining((2, MAIN_TIMING.pack(10, 14, 20, 3)), 15) == 5
    assert remaining((2, MAIN_TIMING.pack(10, 14, 24, 3)), 14) == 7
    assert remaining((2, MAIN_TIMING.pack(10, 14, 20, 3)), 20) == 0
    assert remaining((3, MAIN_TIMING.pack(21, 25, 0, 3)), 26) == 0


def test_rate_cap_and_cost_are_independent_per_camera_and_resolution():
    budget = AuxiliaryBudget({'face': 30, 'table': 15})
    face = ('face', (960, 540))
    smaller = ('face', (480, 270))
    table = ('table', (960, 540))
    assert not budget.fits(face, 20_000_000)
    budget.seed(face, 4_000_000, 16_666_667)
    budget.seed(smaller, 40_000_000, 16_666_667)
    assert budget.fits(face, 4_750_000)
    assert budget.fits(smaller, 5_000_000)
    budget.observed(face, 0, 4_000_000)
    budget.observed(table, 1, 6_000_001)
    assert not budget.due('face', 33_333_333)
    assert budget.due('face', 33_333_334)
    assert not budget.due('table', 33_333_334)
    assert budget.due('table', 66_666_668)
    budget.observed(face, 40_000_000, 8_000_000)
    assert budget.cost[face] == 5_000_000
    assert budget.fits(face, 5_750_000)
    assert not budget.fits(table, 5_750_000)


def test_minimum_tracks_its_deadline_without_catchup_bursts():
    budget = AuxiliaryBudget({'face': 30, 'table': 1}, minimum_fps=2)
    assert not AuxiliaryBudget({'face': 30}).needs_minimum('face', 0)
    assert budget.needs_minimum('face', 0)
    budget.captured('face', 10_000_000)
    budget.captured('table', 20_000_000)
    assert budget.needs_minimum('face', 510_000_000)
    assert not budget.needs_minimum('table', 510_000_000)
    budget.captured('face', 520_000_000)
    assert budget.needs_minimum('face', 1_010_000_000)
    budget.captured('face', 2_000_000_000)
    assert not budget.needs_minimum('face', 2_000_000_001)
    assert budget.needs_minimum('face', 2_500_000_000)


def test_enabled_turn_waits_for_main_completion_and_releases_on_close(tmp_path):
    main = FrameTurn(tmp_path, True)
    aux = FrameTurn(tmp_path, True)
    assert main.acquire()
    assert not aux.acquire(wait=False)
    assert completed_slot((1, MAIN_TIMING.pack(10, 0, 20, 0)), 21) is None
    main.release()
    assert completed_slot((2, MAIN_TIMING.pack(10, 19, 20, 6)), 21) == (10, 19, 20, 6)
    assert aux.acquire(wait=False)
    assert not main.acquire(wait=False)
    aux.close()
    assert main.acquire(wait=False)
    main.close()
