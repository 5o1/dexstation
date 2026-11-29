"""Evaluator schedules and public disclosure on the exact 1 ms clock."""

from dataclasses import asdict
from fractions import Fraction

import pytest

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.cues import QteRevelation
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.generator import (
    QteSchedule, _conditions, generate, load_profile,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.runner import NullController, run_qte_episode
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial


CAPABILITIES_1708 = CHANNELS[:21]


def test_generator_reproducibility_timing_and_asset_capabilities():
    # 1708 has no misc1 (Share). The same PCG64 seed uses the same cell
    # indices. A positive gap after each decision point separates windows.
    profile = load_profile(CAPABILITIES_1708)
    schedule = generate(242, profile, "development")
    assert schedule == generate(242, profile, "development")
    assert schedule.seed == 242 and schedule.profile_id == "qte-v1-dev"
    assert len(schedule.trials) == 3
    assert schedule.trials[0].reveal_time_exact >= 1
    for previous, trial in zip(schedule.trials, schedule.trials[1:]):
        assert trial.t_c > previous.decision_point
    assert schedule.end_s >= max(trial.decision_point for trial in schedule.trials)
    cells = list(_conditions(profile.record, ("a", "lt", "ls")))
    assert schedule.available_channels == CAPABILITIES_1708
    assert all(t.control != "share" for t in schedule.trials)
    for seed in range(10):
        assert all(t.control != "share" for t in generate(seed, profile, "development").trials)
    assert {cell["lead_L"] for cell in cells} == {0, .2, .5, .8, 1.0}
    assert {cell["T_s"] for cell in cells} == {Fraction(1, 30), Fraction(1, 60)}


def test_grid_keeps_demanding_rows_and_exact_stick_strata():
    # Every row and its matched preview/read settings are possible.
    # Easy sticks have 4 directions x 3 radii and all others 8 x 3.
    profile = load_profile(CAPABILITIES_1708)
    cells = list(_conditions(profile.record, ("lt", "ls")))
    actual_rows = {cell["stratum"] for cell in cells}
    assert {("demo", "repeated_press", 2, 20), ("demo", "repeated_press", 10, 100),
            ("specialist", "repeated_press", 2, 29), ("endurance", "button_hold", 2, 26),
            ("demo", "timed_press", .05, 1)} <= actual_rows
    for difficulty, expected in (("easy", 4), ("intermediate", 8), ("fast", 8), ("demo", 8)):
        stick_cells = [cell for cell in cells if cell["stratum"][0] == difficulty and cell["control"] == "ls"]
        assert len(stick_cells) == expected * 3 * 5 * 2
        assert len({cell["target_theta_rad"] for cell in stick_cells}) == expected
        assert {cell["target_r"] for cell in stick_cells} == {.50, .75, 1.0}
        assert {cell["eps_r"] for cell in stick_cells} == {
            None if difficulty in ("easy", "intermediate") else .10
        }
    # QTE §3.4: timed presses only exist with positive lead; other rows keep L=0.
    timed = {cell["lead_L"] for cell in cells if cell["stratum"][1] == "timed_press"}
    assert timed == {.2, .5, .8, 1.0}
    assert 0 in {cell["lead_L"] for cell in cells if cell["stratum"][1] == "single_press"}
    assert any(cell["control"] == "share" for cell in _conditions(profile.record, ("share",)))
    with pytest.raises(ValueError, match="capability"):
        load_profile(None)
    with pytest.raises(ValueError, match="frozen controller"):
        generate(242, profile, "held_out")


def test_revelation_and_late_poll_keep_original_window():
    # Reveal at 1001 ms. The 60 Hz poll at 1000 ms is too early and the next
    # poll is 1017 ms. With L=0 the delivered lead is therefore -16 ms.
    trial = QteTrial("private evaluator id", "a", "press_n", 1.001, .1, n=1)
    revelation = QteRevelation([trial])
    assert revelation.visible(1) == ()
    cue, = revelation.visible(1.001)
    fields = asdict(cue)
    assert fields["id"] != trial.id
    assert set(fields) == {"id", "control", "kind", "t_c", "T_w", "n", "t", "T_s",
                           "target_r", "target_theta_rad", "eps_theta_rad", "eps_r"}
    assert trial.id not in str(fields)

    class Plant:
        def __init__(self):
            self._ticks = 0

        def step(self, dt):
            assert dt == .001
            self._ticks += 1

        def observe(self):
            return self._ticks

        def apply(self, commands):
            assert commands == ()

    class Controller(NullController):
        def __init__(self):
            self.fresh = []

        def deliver(self, cues, *, origin_s):
            assert origin_s == 0
            self.fresh.extend(cues)

    class Evidence:
        def begin(self, schedule, samples):
            self.ticks = []
            self.samples = samples

        def capture(self, tick, now):
            assert now == tick * .001
            self.ticks.append(tick)

        def finish(self, result):
            assert self.ticks == list(range(self.samples))
            assert result["planned_samples"] == self.samples == 1136

    schedule = QteSchedule((trial,), 1.135, 60, "home", 242, "example",
                           "development", CAPABILITIES_1708, 1, None)
    controller = Controller()
    result = run_qte_episode(schedule, Plant(), controller, Evidence())
    assert not result["aborted"]
    assert controller.fresh == [cue] and cue.t_c == 1.001
    delivery, = result["deliveries"]
    assert delivery["cue"] == fields
    assert delivery["nominal_reveal_s"] == 1.001
    assert delivery["delivery_physics_tick"] == 1017
    assert delivery["delivered_lead_s"] == -.016
