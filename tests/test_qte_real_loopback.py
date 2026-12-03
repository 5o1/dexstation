from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
from xbox_gamepad_physics.state import GamepadState

from dexstation.contracts.versions import SDL3_LAYOUT_V2_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.os_stream import GamepadLedger
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial

SCRIPT = Path(__file__).parents[1] / 'scripts/tasks/xbox_gamepad_v3_4/qte_real_loopback.py'
MODULE_SPEC = spec_from_file_location('qte_real_loopback', SCRIPT)
loopback = module_from_spec(MODULE_SPEC)
MODULE_SPEC.loader.exec_module(loopback)


def test_vdev_loopback_caps_analog_reports_and_preserves_digital_edges():
    stamp = [loopback.T_BASE]
    pad = loopback.LoopbackPad(lambda: stamp[0])
    ledger = GamepadLedger()
    mask = tuple(pad.snapshot()['available_mask'])
    try:
        for tick in range(11):
            stamp[0] = loopback.T_BASE + tick * loopback.TICK_NS
            values = [0.] * 32
            values[4] = 1. if tick >= 2 else .25
            values[6] = float(tick == 2)
            pad.sample(GamepadState(values, mask, mask, 0))
            ledger.ingest(pad.snapshot())
        signals, valid = ledger.grid(loopback.T_BASE, 10)
        assert valid.tolist() == [True] * 10 + [False]
        assert np.flatnonzero(signals[:, 6]).tolist() == [4, 5, 6, 7]
        assert np.flatnonzero(signals[:, 4] > .5).tolist() == list(range(4, 11))
    finally:
        pad.close()


def test_measurements_follow_the_declared_cadences_and_expire():
    seen = []

    def observe():
        seen.append(plant._ticks)
        return NS(robot=NS(arm_q=plant._ticks, hand_q=plant._ticks))

    plant = NS(_ticks=0, observe=observe)
    measured = loopback.Measurements()
    for tick in range(75):
        plant._ticks = tick
        measured.sample(plant)
    assert seen == [0, 20, 34, 40, 60, 67]
    latest = measured.observe(74, None)
    assert (latest.arm_q, latest.hand_q) == (60, 67)
    assert measured.observe(310, None).arm_q == 60
    assert measured.observe(311, None).arm_q is None
    assert [loopback.grid_tick(i, 60) for i in range(5)] == [0, 17, 34, 50, 67]


def test_difference_set_is_calculated_from_sample_evidence():
    times = np.zeros((701, len(CHANNELS)))
    native = times.copy()
    native[100:135, 6] = 1
    native[340:450, 0] = .75
    observed = native.copy()
    observed[100:104, 6] = 0
    observed[340:342, 0] = 0
    trials = (
        QteTrial('press', 'a', 'press_n', .1, .05, n=1),
        QteTrial('stick', 'ls', 'hold_t', .34, .1, t=.03, target_theta_rad=0,
                 target_r=.75, eps_theta_rad=.1),
        QteTrial('clean', 'lb', 'press_n', .55, .05, n=1),
    )
    difference = loopback.predicted_observer_differences(
        trials, native, observed, SDL3_LAYOUT_V2_ID, CHANNELS, {'ls': .02, 'rs': .02}, (),
    )
    assert difference == {'press': {'a': [100, 101, 102, 103]}, 'stick': {'ls': [340, 341]}}
